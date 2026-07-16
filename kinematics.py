#!/usr/bin/env python3
"""
CDPR Kinematics & Tension Allocation Controller (Raspberry Pi Central Node)
Calculates cable lengths and resolves tension distribution for a 4-cable CDPR,
and transmits commands to ESP32 winch nodes over SocketCAN.
"""

import math
import struct
import sys
import time

try:
    import socket
except ImportError:
    socket = None

# ==============================================================================
# 1. PHYSICAL CONFIGURATION
# ==============================================================================
# Field boundaries (meters)
FIELD_WIDTH_X = 300.0
FIELD_LENGTH_Y = 300.0

# Coordinates of the 4 corner pulleys [X, Y, Z]
# P1: (0, 0, Zp), P2: (W, 0, Zp), P3: (W, L, Zp), P4: (0, L, Zp)
MAST_HEIGHT_Z = 7.0
PULLEY_COORDS = [
    [0.0, 0.0, MAST_HEIGHT_Z],                    # P1: Bottom-Left
    [FIELD_WIDTH_X, 0.0, MAST_HEIGHT_Z],          # P2: Bottom-Right
    [FIELD_WIDTH_X, FIELD_LENGTH_Y, MAST_HEIGHT_Z],# P3: Top-Right
    [0.0, FIELD_LENGTH_Y, MAST_HEIGHT_Z]          # P4: Top-Left
]

# Robot Platform Properties
ROBOT_MASS = 50.0  # kg
GRAVITY = 9.81     # m/s^2
WRENCH_EXT = [0.0, 0.0, ROBOT_MASS * GRAVITY] # Force balance: A*T = [0, 0, m*g]^T

# Tension limits (Newtons)
T_MIN = 100.0      # Prevent slack / wind drift
T_MAX = 15000.0    # Peak limit of the masts

# CAN Bus Configuration
CAN_INTERFACE = "can0"
CAN_NODE_IDS = [0x11, 0x12, 0x13, 0x14]  # Winch node IDs (P1 to P4)

# ==============================================================================
# 2. CORE MATH & SOLVER
# ==============================================================================

def solve_inverse_kinematics(pos):
    """
    Given robot position [x, y, z], returns the 4 cable lengths and unit vectors.
    """
    x, y, z = pos
    lengths = []
    unit_vectors = []
    
    for i in range(4):
        px, py, pz = PULLEY_COORDS[i]
        dx = px - x
        dy = py - y
        dz = pz - z
        l = math.sqrt(dx**2 + dy**2 + dz**2)
        if l < 0.01:
            raise ValueError(f"Robot platform is too close to pulley P{i+1}!")
        
        lengths.append(l)
        unit_vectors.append([dx/l, dy/l, dz/l])
        
    return lengths, unit_vectors


def compute_cross_product_3d(v1, v2):
    """Auxiliary 3D cross product."""
    return [
        v1[1]*v2[2] - v1[2]*v2[1],
        v1[2]*v2[0] - v1[0]*v2[2],
        v1[0]*v2[1] - v1[1]*v2[0]
    ]


def compute_dot_product_3d(v1, v2):
    """Auxiliary 3D dot product."""
    return v1[0]*v2[0] + v1[1]*v2[1] + v1[2]*v2[2]


def compute_determinant_3x3(col0, col1, col2):
    """Computes determinant of a 3x3 matrix defined by three column vectors."""
    cp = compute_cross_product_3d(col1, col2)
    return compute_dot_product_3d(col0, cp)


def compute_pseudo_inverse_particular(A, b):
    """
    Solves A * T_0 = b using the right pseudo-inverse: T_0 = A^T * (A * A^T)^-1 * b
    A is a 3x4 matrix (list of 4 column vectors of length 3).
    b is a vector of length 3.
    """
    # Compute M = A * A^T (3x3 symmetric matrix)
    M = [[0.0]*3 for _ in range(3)]
    for r in range(3):
        for c in range(3):
            # Sum over columns of A (which are the 4 unit vectors)
            val = 0.0
            for i in range(4):
                val += A[i][r] * A[i][c]
            M[r][c] = val
            
    # Compute inverse of 3x3 matrix M using Cramer's rule
    det_M = (M[0][0] * (M[1][1]*M[2][2] - M[1][2]*M[2][1]) -
             M[0][1] * (M[1][0]*M[2][2] - M[1][2]*M[2][0]) +
             M[0][2] * (M[1][0]*M[2][1] - M[1][1]*M[2][0]))
             
    if abs(det_M) < 1e-7:
        raise ValueError("Matrix AA^T is singular. Check structural matrix.")
        
    inv_M = [[0.0]*3 for _ in range(3)]
    inv_M[0][0] =  (M[1][1]*M[2][2] - M[1][2]*M[2][1]) / det_M
    inv_M[0][1] = -(M[0][1]*M[2][2] - M[0][2]*M[2][1]) / det_M
    inv_M[0][2] =  (M[0][1]*M[2][1] - M[0][2]*M[1][1]) / det_M
    inv_M[1][0] = -(M[1][0]*M[2][2] - M[1][2]*M[2][0]) / det_M
    inv_M[1][1] =  (M[0][0]*M[2][2] - M[0][2]*M[2][0]) / det_M
    inv_M[1][2] = -(M[0][0]*M[2][1] - M[0][2]*M[1][0]) / det_M
    inv_M[2][0] =  (M[1][0]*M[2][1] - M[1][1]*M[2][0]) / det_M
    inv_M[2][1] = -(M[0][0]*M[2][1] - M[0][1]*M[2][0]) / det_M
    inv_M[2][2] =  (M[0][0]*M[1][1] - M[0][1]*M[1][0]) / det_M
    
    # Compute temp = inv_M * b (vector of size 3)
    temp = [0.0]*3
    for r in range(3):
        temp[r] = inv_M[r][0]*b[0] + inv_M[r][1]*b[1] + inv_M[r][2]*b[2]
        
    # Compute T_0 = A^T * temp (vector of size 4)
    T0 = [0.0]*4
    for i in range(4):
        # A^T's row is A's column vector
        T0[i] = A[i][0]*temp[0] + A[i][1]*temp[1] + A[i][2]*temp[2]
        
    return T0


def solve_tension_allocation(pos):
    """
    Computes tension distribution T = T_0 + lambda * n within [T_MIN, T_MAX].
    Returns (tensions, is_feasible).
    """
    # 1. Kinematics & Structure Matrix
    try:
        lengths, A = solve_inverse_kinematics(pos)
    except ValueError as e:
        print(f"Kinematic Error: {e}")
        return [0.0]*4, False
        
    # 2. Particular solution
    try:
        T0 = compute_pseudo_inverse_particular(A, WRENCH_EXT)
    except ValueError:
        return [0.0]*4, False

    # 3. Analytical Null Space Vector n
    # n_i = (-1)^(i-1) * det(A without column i)
    n = [0.0]*4
    n[0] =  compute_determinant_3x3(A[1], A[2], A[3])
    n[1] = -compute_determinant_3x3(A[0], A[2], A[3])
    n[2] =  compute_determinant_3x3(A[0], A[1], A[3])
    n[3] = -compute_determinant_3x3(A[0], A[1], A[2])
    
    # Normalize null space vector
    n_length = math.sqrt(sum(val**2 for val in n))
    if n_length < 1e-7:
        n = [0.0]*4
    else:
        n = [val/n_length for val in n]

    # 4. Find valid range for lambda: T_min <= T_0 + lambda * n <= T_max
    lambda_min = -float('inf')
    lambda_max = float('inf')
    
    for i in range(4):
        if n[i] > 1e-7:
            l_min = (T_MIN - T0[i]) / n[i]
            l_max = (T_MAX - T0[i]) / n[i]
            if l_min > lambda_min:
                lambda_min = l_min
            if l_max < lambda_max:
                lambda_max = l_max
        elif n[i] < -1e-7:
            l_min = (T_MAX - T0[i]) / n[i]
            l_max = (T_MIN - T0[i]) / n[i]
            if l_min > lambda_min:
                lambda_min = l_min
            if l_max < lambda_max:
                lambda_max = l_max
        else:
            # If n_i is 0, T0[i] must be in bounds
            if not (T_MIN <= T0[i] <= T_MAX):
                return T0, False

    # Check if a valid overlap exists
    if lambda_min > lambda_max:
        return T0, False

    # Select lambda (choose midpoint to stay centered in the safe range)
    opt_lambda = (lambda_min + lambda_max) / 2.0
    
    # Calculate final tensions
    tensions = [T0[i] + opt_lambda * n[i] for i in range(4)]
    return tensions, True

# ==============================================================================
# 3. SocketCAN INTERFACE
# ==============================================================================

class SocketCANBridge:
    def __init__(self, interface=CAN_INTERFACE):
        self.interface = interface
        self.sock = None
        if socket is not None:
            try:
                # Open SocketCAN raw socket
                self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                self.sock.bind((self.interface,))
                print(f"Connected to SocketCAN interface: {self.interface}")
            except Exception as e:
                print(f"Warning: Could not open SocketCAN ({e}). Running in simulation mode.")
        else:
            print("Socket module unavailable. Running in simulation mode.")

    def send_winch_command(self, node_id, length, tension):
        """
        Transmits coordinate command to a winch node over CAN.
        Frame Format:
          - ID: node_id (e.g. 0x11 to 0x14)
          - Payload (8 bytes):
            [0:4] -> Cable length (float, 32-bit, little-endian)
            [4:8] -> Target Tension (float, 32-bit, little-endian)
        """
        # Pack floats into 8 bytes (f = float)
        data = struct.pack("<ff", float(length), float(tension))
        
        if self.sock:
            # CAN frame header struct: CobID (4 bytes), DataLength (1 byte), padding (3 bytes)
            # SocketCAN framing uses 16 bytes: uint32_t can_id, uint8_t can_dlc, pad, res0, res1, uint8_t data[8]
            can_frame = struct.pack("=IB3x8s", node_id, len(data), data)
            try:
                self.sock.send(can_frame)
                return True
            except OSError as e:
                print(f"CAN Send Error on node {hex(node_id)}: {e}")
                return False
        else:
            # Output command values if running offline
            # print(f"[MOCK CAN 0x{node_id:X}] Len: {length:6.2f}m, Tens: {tension:6.1f}N")
            return True

    def close(self):
        if self.sock:
            self.sock.close()

# ==============================================================================
# 4. EXECUTION LOOP (TEST TRAJECTORY)
# ==============================================================================

def main():
    print("=====================================================")
    print("CDPR Raspberry Pi Controller Core Init")
    print("=====================================================")
    
    can_bridge = SocketCANBridge(CAN_INTERFACE)
    
    # Define a test trajectory (Lissajous figure in horizontal plane)
    # Flying at z = 2.0 meters inside the 300x300m field
    trajectory_duration = 30.0  # seconds
    time_step = 0.05            # 20 Hz loop rate
    steps = int(trajectory_duration / time_step)
    
    center_x = FIELD_WIDTH_X / 2.0
    center_y = FIELD_LENGTH_Y / 2.0
    amplitude = 120.0           # Stay within boundary limit
    
    print(f"Running trajectory simulation (duration: {trajectory_duration}s at {1/time_step}Hz)...")
    
    try:
        for step in range(steps):
            t = step * time_step
            
            # Parametric position coordinates
            # x(t) = cx + amp * sin(t * freq_x)
            # y(t) = cy + amp * cos(t * freq_y)
            # z(t) = constant 2.0m height
            x = center_x + amplitude * math.sin(t * 0.4)
            y = center_y + amplitude * math.sin(t * 0.2)
            z = 2.0
            
            target_pos = [x, y, z]
            
            # 1. Resolve Cable Lengths
            lengths, _ = solve_inverse_kinematics(target_pos)
            
            # 2. Resolve Wrench-Feasible Tensions
            tensions, feasible = solve_tension_allocation(target_pos)
            
            # 3. If workspace is safe, transmit commands
            if feasible:
                for i in range(4):
                    node_id = CAN_NODE_IDS[i]
                    can_bridge.send_winch_command(node_id, lengths[i], tensions[i])
                
                # Output coordinates and tension metrics occasionally
                if step % 20 == 0:
                    t_str = ", ".join([f"T{i+1}: {tensions[i]:5.0f}N" for i in range(4)])
                    l_str = ", ".join([f"L{i+1}: {lengths[i]:5.1f}m" for i in range(4)])
                    print(f"[t={t:5.1f}s] Pos:({x:5.1f}, {y:5.1f}, {z:3.1f}) | {l_str} | {t_str}")
            else:
                print(f"[t={t:5.1f}s] WARNING: Target Pos ({x:.1f}, {y:.1f}, {z:.1f}) is UNFEASIBLE (Outside WFW)!")
                
            time.sleep(time_step)
            
    except KeyboardInterrupt:
        print("\nTrajectory interrupted by operator.")
    finally:
        can_bridge.close()
        print("Controller stopped. SocketCAN socket closed.")

if __name__ == "__main__":
    # If a position is provided as command-line arguments, solve it directly
    if len(sys.argv) == 4:
        try:
            test_pos = [float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])]
            print(f"Solving single position: {test_pos}")
            lens, _ = solve_inverse_kinematics(test_pos)
            tens, feas = solve_tension_allocation(test_pos)
            print(f"Feasible: {feas}")
            for j in range(4):
                print(f"Cable P{j+1} -> Length: {lens[j]:.3f} m, Tension: {tens[j]:.1f} N")
        except ValueError as err:
            print(f"Error: {err}")
    else:
        main()
