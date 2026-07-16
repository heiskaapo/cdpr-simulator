import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

// --- Global Application State ---
const state = {
  // Workspace dimensions (meters)
  width: 10.0,
  
  // Height configurations (meters)
  mountHeight: 6.0,
  robotHeight: 1.0,
  
  // Physical properties
  mass: 50.0, // kg
  pretension: 20.0, // Newtons (used as visual threshold line)
  
  // Robot position (meters)
  posX: 5.0,
  rowIndex: 3,
  
  // Solver results
  tensions: [0, 0],
  lengths: [0, 0],
  feasible: true,
  maxTension: 0,
  pickedCount: 0,
  lastPickTime: 0
};

// --- DOM Elements ---
const DOM = {
  // Inputs
  paramWidth: document.getElementById('param-width'),
  paramMountHeight: document.getElementById('param-mount-height'),
  paramRobotHeight: document.getElementById('param-robot-height'),
  paramMass: document.getElementById('param-mass'),
  paramPretension: document.getElementById('param-pretension'),
  paramPosX: document.getElementById('param-pos-x'),
  paramRowIndex: document.getElementById('param-row-index'),
  
  // Value Displays
  valWidth: document.getElementById('val-width'),
  valMountHeight: document.getElementById('val-mount-height'),
  valRobotHeight: document.getElementById('val-robot-height'),
  valMass: document.getElementById('val-mass'),
  valPretension: document.getElementById('val-pretension'),
  valPosX: document.getElementById('val-pos-x'),
  valRowIndex: document.getElementById('val-row-index'),
  
  // Telemetry Displays
  valMaxTension: document.getElementById('val-max-tension'),
  valMaxTensionKg: document.getElementById('val-max-tension-kg'),
  valTotalLift: document.getElementById('val-total-lift'),
  valTotalWeight: document.getElementById('val-total-weight'),
  valPickedCount: document.getElementById('val-picked-count'),
  valHarvestStatus: document.getElementById('val-harvest-status'),
  
  // Tension Bars
  barC1: document.getElementById('bar-c1'),
  barC2: document.getElementById('bar-c2'),
  valC1: document.getElementById('val-c1'),
  valC2: document.getElementById('val-c2'),
  
  // Canvas/Containers
  threeContainer: document.getElementById('three-canvas-container'),
  wristCameraContainer: document.getElementById('wrist-camera-container'),
  armTargetReadout: document.getElementById('arm-target-readout'),
  btnResetCam: document.getElementById('btn-reset-cam'),
  heatmapCanvas: document.getElementById('heatmap-canvas'),
  
  // Sensitivity canvases
  chartMountHeightCanvas: document.getElementById('chart-mount-height'),
  chartRobotHeightCanvas: document.getElementById('chart-robot-height')
};

// --- Physics Solver ---
/**
 * Analytical static equilibrium solver for a 2-cable CDPR (2D vertical plane)
 * Solves: A * T = [0, m*g]^T  with  T_i >= 0
 */
function solveCDPR(x, z, W, H_mount, mass) {
  const g = 9.81;
  const Fg = mass * g;
  
  // Mounting points of the 2 columns (y is assumed 0)
  const P = [
    [0, 0, H_mount],    // Left
    [W, 0, H_mount]     // Right
  ];
  
  const R = [x, 0, z]; // Robot position
  
  // Compute unit vectors u_i along each cable pointing from robot to anchor
  const u = [];
  const lengths = [];
  for (let i = 0; i < 2; i++) {
    const dx = P[i][0] - R[0];
    const dy = P[i][1] - R[1];
    const dz = P[i][2] - R[2];
    const len = Math.sqrt(dx*dx + dy*dy + dz*dz);
    lengths.push(len);
    
    if (len < 1e-4) {
      return { feasible: false, tensions: [0, 0], lengths };
    }
    u.push([dx / len, dy / len, dz / len]);
  }
  
  // We solve the 2x2 system analytically in the X-Z plane:
  // [ u_1x  u_2x ] [ T_1 ]   [  0 ]
  // [ u_1z  u_2z ] [ T_2 ] = [ Fg ]
  const u1x = u[0][0];
  const u1z = u[0][2];
  const u2x = u[1][0];
  const u2z = u[1][2];
  
  const det = u1x * u2z - u2x * u1z;
  
  if (Math.abs(det) < 1e-6) {
    return { feasible: false, tensions: [Infinity, Infinity], lengths };
  }
  
  const T1 = -u2x * Fg / det;
  const T2 = u1x * Fg / det;
  
  const tensions = [T1, T2];
  
  // Feasibility: robot is suspended only (cannot push, tensions must be non-negative)
  // Also, we clamp height below mount height to prevent passing above it
  const feasible = T1 >= 0 && T2 >= 0 && z < H_mount;
  
  return { feasible, tensions, lengths };
}

// --- Three.js 3D Graphics Setup ---
let scene, camera, renderer, controls, wristCamera, wristRenderer;
let robotMesh, robotArms = [], activeArm, pillars = [], cables = [], groundHelper, boundaryOutline;
let altitudeLine, strawberryPlants = [], strawberries = [];
let dirLight, dirLight2, ground;
let needsRender = true;
let sceneStructureDirty = true;
let chartUpdateTimer;
let heatmapFrame;
const scratch = {
  robot: new THREE.Vector3(),
  anchor: new THREE.Vector3(),
  direction: new THREE.Vector3(),
  cableColors: [new THREE.Color(), new THREE.Color()]
};
const pressedKeys = new Set();
const armControl = { reach: 0.82, drop: 0.5, gripperClosed: false };
const ARM_LENGTHS = { upper: 0.58, forearm: 0.5 };

function init3D() {
  const width = DOM.threeContainer.clientWidth;
  const height = DOM.threeContainer.clientHeight || 450;
  
  scene = new THREE.Scene();
  scene.background = new THREE.Color(0x040815);
  
  // Set far clipping plane to 2000m to prevent clipping in large workspaces
  camera = new THREE.PerspectiveCamera(45, width / height, 0.1, 2000);
  
  renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5));
  renderer.setSize(width, height);
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  DOM.threeContainer.appendChild(renderer.domElement);

  wristCamera = new THREE.PerspectiveCamera(58, 4 / 3, 0.03, 30);
  wristRenderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  wristRenderer.setPixelRatio(1);
  wristRenderer.setClearColor(0x07110b);
  DOM.wristCameraContainer.appendChild(wristRenderer.domElement);
  
  controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.05;
  controls.maxPolarAngle = Math.PI / 2 - 0.02; // Don't go below ground
  controls.addEventListener('change', requestRender);
  
  // Lights
  const ambientLight = new THREE.AmbientLight(0xffffff, 0.4);
  scene.add(ambientLight);
  
  dirLight = new THREE.DirectionalLight(0xffffff, 0.8);
  dirLight.castShadow = true;
  dirLight.shadow.mapSize.width = 1024;
  dirLight.shadow.mapSize.height = 1024;
  dirLight.shadow.camera.near = 0.5;
  scene.add(dirLight);

  dirLight2 = new THREE.DirectionalLight(0x3b82f6, 0.3); // Accent blue light
  scene.add(dirLight2);
  
  // Ground (Huge 2000m plane)
  const groundGeo = new THREE.PlaneGeometry(2000, 2000);
  const groundMat = new THREE.MeshStandardMaterial({ 
    color: 0x070f2b, 
    roughness: 0.8,
    metalness: 0.2
  });
  ground = new THREE.Mesh(groundGeo, groundMat);
  ground.rotation.x = -Math.PI / 2;
  ground.receiveShadow = true;
  scene.add(ground);
  
  // Cube chassis with a top-mounted collection basket and opposing picking arms.
  robotMesh = new THREE.Group();
  const chassisMat = new THREE.MeshStandardMaterial({ color: 0x2563eb, roughness: 0.28, metalness: 0.7 });
  const chassis = new THREE.Mesh(new THREE.BoxGeometry(1.2, 0.72, 0.88), chassisMat);
  chassis.castShadow = true;
  chassis.receiveShadow = true;
  robotMesh.add(chassis);

  const basket = new THREE.Mesh(
    new THREE.BoxGeometry(0.82, 0.35, 0.62),
    new THREE.MeshStandardMaterial({ color: 0xd97706, roughness: 0.8, metalness: 0.1, wireframe: true })
  );
  basket.position.y = 0.54;
  basket.name = 'basket';
  robotMesh.add(basket);

  [-1, 1].forEach((side) => {
    const arm = new THREE.Group();
    arm.position.set(0, -0.08, side * 0.52);
    arm.scale.z = side;
    const armMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.8, roughness: 0.28 });
    const shoulder = new THREE.Group();
    const upper = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.16, ARM_LENGTHS.upper), armMat);
    upper.position.z = ARM_LENGTHS.upper / 2;
    shoulder.add(upper);
    const elbow = new THREE.Group();
    elbow.position.z = ARM_LENGTHS.upper;
    const forearm = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.14, ARM_LENGTHS.forearm), armMat);
    forearm.position.z = ARM_LENGTHS.forearm / 2;
    elbow.add(forearm);
    const gripper = new THREE.Group();
    gripper.position.z = ARM_LENGTHS.forearm;
    const palm = new THREE.Mesh(new THREE.BoxGeometry(0.26, 0.13, 0.18), new THREE.MeshStandardMaterial({ color: 0x22c55e, roughness: 0.42, metalness: 0.25 }));
    const fingerA = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.22, 0.1), new THREE.MeshStandardMaterial({ color: 0xa7f3d0, roughness: 0.35 }));
    const fingerB = fingerA.clone();
    fingerA.position.x = -0.14;
    fingerB.position.x = 0.14;
    gripper.add(palm, fingerA, fingerB);
    elbow.add(gripper);
    shoulder.add(elbow);
    arm.add(shoulder);
    arm.userData = { shoulder, elbow, gripper, fingerA, fingerB, side };
    robotMesh.add(arm);
    robotArms.push(arm);
  });
  activeArm = robotArms[0];

  // Altitude line (dashed line from the chassis to the plant bed)
  const altitudeGeo = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(0, 0, 0),
    new THREE.Vector3(0, -1, 0)
  ]);
  const altitudeMat = new THREE.LineDashedMaterial({
    color: 0x64748b,
    dashSize: 0.2,
    gapSize: 0.1
  });
  altitudeLine = new THREE.Line(altitudeGeo, altitudeMat);
  altitudeLine.computeLineDistances();
  robotMesh.add(altitudeLine);
  scene.add(robotMesh);
  
  // Setup Cables meshes as unit cylinders so we scale radius directly
  for (let i = 0; i < 2; i++) {
    const cableGeo = new THREE.CylinderGeometry(1, 1, 1, 8);
    cableGeo.translate(0, 0.5, 0); // Align bottom to origin
    cableGeo.rotateX(Math.PI / 2); // Rotate to lay along Z-axis
    const cableMat = new THREE.MeshBasicMaterial({ color: 0x10b981 });
    const cableMesh = new THREE.Mesh(cableGeo, cableMat);
    scene.add(cableMesh);
    cables.push(cableMesh);
  }
  
  // Setup Pillars
  for (let i = 0; i < 2; i++) {
    const pillarGroup = new THREE.Group();
    
    // Main column
    const colGeo = new THREE.CylinderGeometry(0.12, 0.15, 1, 12);
    colGeo.translate(0, 0.5, 0); // Bottom is at 0
    const colMat = new THREE.MeshStandardMaterial({ 
      color: 0x1e293b, 
      roughness: 0.6,
      metalness: 0.7 
    });
    const colMesh = new THREE.Mesh(colGeo, colMat);
    colMesh.castShadow = true;
    colMesh.receiveShadow = true;
    pillarGroup.add(colMesh);
    
    // Upper pulley guides the support cable.
    const ringGeo = new THREE.TorusGeometry(0.2, 0.05, 8, 24);
    ringGeo.rotateX(Math.PI / 2);
    const ringMat = new THREE.MeshStandardMaterial({ color: 0x8b5cf6, metalness: 0.9, roughness: 0.1 });
    const ringMesh = new THREE.Mesh(ringGeo, ringMat);
    ringMesh.name = "ring";
    pillarGroup.add(ringMesh);

    // A motorized winch sits at the bottom of each pole.
    const winch = new THREE.Group();
    winch.name = 'winch';
    const drum = new THREE.Mesh(new THREE.CylinderGeometry(0.22, 0.22, 0.42, 16), new THREE.MeshStandardMaterial({ color: 0xf59e0b, metalness: 0.75, roughness: 0.25 }));
    drum.rotation.z = Math.PI / 2;
    const motor = new THREE.Mesh(new THREE.BoxGeometry(0.22, 0.28, 0.52), new THREE.MeshStandardMaterial({ color: 0x334155, metalness: 0.7, roughness: 0.35 }));
    motor.position.y = -0.06;
    winch.add(drum, motor);
    pillarGroup.add(winch);
    
    scene.add(pillarGroup);
    pillars.push(pillarGroup);
  }
  
  resetCamera();
  onWindowResize();
  
  // Handle window resizing
  new ResizeObserver(onWindowResize).observe(DOM.threeContainer);
}

function requestRender() {
  needsRender = true;
}

function disposeMaterial(material) {
  if (Array.isArray(material)) material.forEach((item) => item.dispose());
  else material.dispose();
}

function resetCamera() {
  camera.position.set(0, state.mountHeight * 0.8, state.width * 1.2);
  controls.target.set(0, state.mountHeight / 2, 0);
  controls.update();
  requestRender();
}

function onWindowResize() {
  const width = DOM.threeContainer.clientWidth;
  const height = DOM.threeContainer.clientHeight || 450;
  camera.aspect = width / height;
  camera.updateProjectionMatrix();
  renderer.setSize(width, height);
  const wristWidth = DOM.wristCameraContainer.clientWidth || 240;
  const wristHeight = DOM.wristCameraContainer.clientHeight || 180;
  wristCamera.aspect = wristWidth / wristHeight;
  wristCamera.updateProjectionMatrix();
  wristRenderer.setSize(wristWidth, wristHeight, false);
  requestRender();
  
  // Resize Heatmap Canvas dynamically
  const canvas = DOM.heatmapCanvas;
  let size = canvas.parentElement.clientWidth;
  if (size && size > 100) {
    canvas.width = size;
    canvas.height = size;
    drawHeatmap();
  }
}

function createPlantationRow(W) {
  strawberryPlants.forEach((plant) => scene.remove(plant));
  strawberryPlants = [];
  strawberries = [];

  const plantCount = Math.max(8, Math.min(70, Math.floor(W * 2.5)));
  const rowSpacing = 1.45;
  const leafMat = new THREE.MeshStandardMaterial({ color: 0x15803d, roughness: 0.85 });
  const berryMat = new THREE.MeshStandardMaterial({ color: 0xdc2626, roughness: 0.55, emissive: 0x3f0707, emissiveIntensity: 0.25 });
  for (let rowIndex = 1; rowIndex <= 5; rowIndex++) {
    const rowZ = (rowIndex - 3) * rowSpacing;
    for (let i = 0; i < plantCount; i++) {
      const group = new THREE.Group();
      const x = -W / 2 + ((i + 0.5) / plantCount) * W;
      group.position.set(x, 0.1, rowZ);
      for (let leafIndex = 0; leafIndex < 4; leafIndex++) {
        const leaf = new THREE.Mesh(new THREE.SphereGeometry(0.19, 7, 5), leafMat);
        const angle = leafIndex * Math.PI / 2;
        leaf.scale.set(1.6, 0.22, 0.8);
        leaf.position.set(Math.cos(angle) * 0.16, 0.1, Math.sin(angle) * 0.24);
        leaf.rotation.y = angle;
        group.add(leaf);
      }
      for (const side of [-1, 1]) {
        const berry = new THREE.Mesh(new THREE.SphereGeometry(0.075, 8, 7), berryMat);
        berry.scale.y = 1.22;
        berry.position.set((Math.random() - 0.5) * 0.16, 0.16, side * 0.26);
        group.add(berry);
        strawberries.push({ mesh: berry, x, rowIndex, picked: false });
      }
      scene.add(group);
      strawberryPlants.push(group);
    }
  }
}

function solveArmIK() {
  if (!activeArm) return;
  const l1 = ARM_LENGTHS.upper;
  const l2 = ARM_LENGTHS.forearm;
  const reach = Math.max(0.12, armControl.reach);
  const drop = Math.max(0.05, armControl.drop);
  const distance = Math.min(l1 + l2 - 0.015, Math.max(Math.abs(l1 - l2) + 0.015, Math.hypot(reach, drop)));
  const elbowAngle = Math.acos(THREE.MathUtils.clamp((distance * distance - l1 * l1 - l2 * l2) / (2 * l1 * l2), -1, 1));
  const shoulderAngle = Math.atan2(drop, reach) - Math.atan2(l2 * Math.sin(elbowAngle), l1 + l2 * Math.cos(elbowAngle));
  const { shoulder, elbow, fingerA, fingerB } = activeArm.userData;
  shoulder.rotation.x = shoulderAngle;
  elbow.rotation.x = elbowAngle;
  const fingerGap = armControl.gripperClosed ? 0.065 : 0.14;
  fingerA.position.x = -fingerGap;
  fingerB.position.x = fingerGap;
  DOM.armTargetReadout.textContent = `R ${reach.toFixed(2)} · D ${drop.toFixed(2)}`;
}

function updateWristCamera() {
  if (!activeArm || !wristCamera) return;
  robotMesh.updateMatrixWorld(true);
  const gripper = activeArm.userData.gripper;
  const cameraPosition = gripper.localToWorld(new THREE.Vector3(0, 0.2, -0.3));
  const lookAt = gripper.localToWorld(new THREE.Vector3(0, -0.09, 0.25));
  wristCamera.position.copy(cameraPosition);
  wristCamera.lookAt(lookAt);
}

function tryPickWithGripper() {
  if (!activeArm || !armControl.gripperClosed) return;
  robotMesh.updateMatrixWorld(true);
  const gripperPosition = activeArm.userData.gripper.getWorldPosition(new THREE.Vector3());
  const berry = strawberries.find((item) => {
    if (item.picked || item.rowIndex !== state.rowIndex) return false;
    const berryPosition = item.mesh.getWorldPosition(new THREE.Vector3());
    return gripperPosition.distanceTo(berryPosition) < 0.42;
  });
  if (!berry) return;
  berry.picked = true;
  berry.mesh.visible = false;
  state.pickedCount += 1;
  DOM.valPickedCount.textContent = state.pickedCount;
  DOM.valHarvestStatus.textContent = 'Berry collected';
  const basket = robotMesh.getObjectByName('basket');
  basket.scale.y = 1 + Math.min(0.8, state.pickedCount / 100);
}

function updateHarvesting(now) {
  DOM.valHarvestStatus.textContent = state.robotHeight > 1.25 ? 'Lower chassis to reach plants' : 'Align gripper, then press Space';
  solveArmIK();
  updateWristCamera();
  requestRender();
}

function update3DScene() {
  const W = state.width;
  const H = state.mountHeight;
  const rowOffset = (state.rowIndex - 3) * 1.45;
  
  // Calculate dynamic scaling factors based on workspace size to keep elements visible
  const robotScale = Math.max(0.7, W * 0.015);
  const pillarScale = Math.max(0.12, W * 0.008);
  const cableRadius = Math.max(0.03, W * 0.002);
  
  // Static helpers are rebuilt only when workspace geometry changes. Recreating
  // them during every pointer move caused GPU allocations and visible stutter.
  if (sceneStructureDirty) {
    if (groundHelper) {
      scene.remove(groundHelper);
      groundHelper.geometry.dispose();
      disposeMaterial(groundHelper.material);
    }
    const divisions = Math.max(10, Math.min(100, Math.ceil(W)));
    groundHelper = new THREE.GridHelper(W * 1.5, divisions, 0x3b82f6, 0x1e293b);
    groundHelper.position.y = 0.005;
    scene.add(groundHelper);

    if (boundaryOutline) {
      scene.remove(boundaryOutline);
      boundaryOutline.geometry.dispose();
      disposeMaterial(boundaryOutline.material);
    }
    const boundaryGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(-W/2, 0, 0), new THREE.Vector3(W/2, 0, 0),
      new THREE.Vector3(W/2, H, 0), new THREE.Vector3(-W/2, H, 0),
      new THREE.Vector3(-W/2, 0, 0)
    ]);
    boundaryOutline = new THREE.Line(boundaryGeo, new THREE.LineBasicMaterial({ color: 0x3b82f6 }));
    scene.add(boundaryOutline);
    createPlantationRow(W);
    sceneStructureDirty = false;
  }
  
  // Update lighting position and shadows dynamically
  const maxDim = W;
  dirLight.position.set(maxDim * 0.8, H * 3, maxDim * 0.8);
  dirLight.shadow.camera.left = -maxDim;
  dirLight.shadow.camera.right = maxDim;
  dirLight.shadow.camera.top = maxDim;
  dirLight.shadow.camera.bottom = -maxDim;
  dirLight.shadow.camera.far = maxDim * 5;
  dirLight.shadow.camera.updateProjectionMatrix();
  
  dirLight2.position.set(-maxDim * 0.8, H * 1.5, -maxDim * 0.8);
  
  // 2. Position Pillars at the corners (-W/2, 0) and (W/2, 0)
  const coords = [
    [-W/2, rowOffset],
    [W/2, rowOffset]
  ];
  
  pillars.forEach((p, idx) => {
    p.position.set(coords[idx][0], 0, coords[idx][1]);
    
    // Scale column height to H and thickness to pillarScale
    const colMesh = p.children[0];
    colMesh.scale.set(pillarScale / 0.12, H, pillarScale / 0.12);
    
    // Move pulley ring to the connection height and scale it
    const ringMesh = p.getObjectByName("ring");
    ringMesh.position.y = H;
    ringMesh.scale.set(pillarScale / 0.12, pillarScale / 0.12, pillarScale / 0.12);
    const winch = p.getObjectByName('winch');
    // Keep the motor assembly at the bottom of the pole, independent of row length.
    winch.position.y = Math.max(0.32, Math.min(1.1, H * 0.12));
    winch.scale.setScalar(pillarScale / 0.12);
    winch.rotation.x += 0.025;
  });
  
  // 3. Move Robot (centered coordinates) and scale it
  const rx = state.posX - W/2;
  const ry = rowOffset;
  const rz = state.robotHeight;
  robotMesh.position.set(rx, rz, ry);
  robotMesh.scale.set(robotScale, robotScale, robotScale);
  
  // Update altitude line scale
  altitudeLine.scale.set(1 / robotScale, rz / robotScale, 1 / robotScale);
  altitudeLine.position.y = -rz / 2 / robotScale;
  altitudeLine.computeLineDistances();

  const basket = robotMesh.getObjectByName('basket');
  basket.scale.y = 1 + Math.min(0.8, state.pickedCount / 100);
  
  // 4. Update Cables
  const robotPos = scratch.robot.set(rx, rz, ry);
  const maxAllowableTension = state.mass * 9.81 * 3; // Normalize color scaling
  
  for (let i = 0; i < 2; i++) {
    const anchorPos = scratch.anchor.set(coords[i][0], H, coords[i][1]);
    const cableMesh = cables[i];
    
    // Direction & Distance
    const dir = scratch.direction.subVectors(anchorPos, robotPos);
    const len = dir.length();
    
    // Scale thickness (radius) and length
    cableMesh.scale.set(cableRadius, cableRadius, len);
    cableMesh.position.copy(robotPos);
    cableMesh.lookAt(anchorPos);
    
    // Set color based on tension
    const color = scratch.cableColors[i].setHex(0x64748b);
    if (state.feasible) {
      const t = state.tensions[i];
      // Interpolate from green to yellow to red
      const ratio = Math.min(1, Math.max(0, t / maxAllowableTension));
      if (ratio < 0.5) {
        color.lerpColors(new THREE.Color(0x10b981), new THREE.Color(0xf59e0b), ratio * 2);
      } else {
        color.lerpColors(new THREE.Color(0xf59e0b), new THREE.Color(0xef4444), (ratio - 0.5) * 2);
      }
    } else {
      color.setHex(0xef4444); // If fully unfeasible, make cables red warning
    }
    
    cableMesh.material.color.copy(color);
  }
  requestRender();
}

function animate(now) {
  requestAnimationFrame(animate);
  updateKeyboardMotion(now);
  updateHarvesting(now);
  if (controls.update() || needsRender) {
    renderer.render(scene, camera);
    wristRenderer.render(scene, wristCamera);
    needsRender = false;
  }
}

// --- Heatmap Visualization ---
let heatmapHovering = false;

function initHeatmap() {
  const canvas = DOM.heatmapCanvas;
  
  // Make canvas square with robust layout fallback
  let size = canvas.parentElement.clientWidth;
  if (!size || size < 100) {
    size = 300;
  }
  canvas.width = size;
  canvas.height = size;
  
  // Events for dragging/clicking to reposition robot
  const handleInteraction = (e) => {
    const rect = canvas.getBoundingClientRect();
    const clientX = e.touches ? e.touches[0].clientX : e.clientX;
    const clientY = e.touches ? e.touches[0].clientY : e.clientY;
    
    const px = Math.min(Math.max(0, clientX - rect.left), rect.width);
    const py = Math.min(Math.max(0, clientY - rect.top), rect.height);
    
    // Map to state coordinates: Horizontal=posX (0 to W), Vertical=robotHeight (0 to H_mount)
    // Note: Canvas Y goes down, while robot height goes up in the vertical workspace
    const x = (px / rect.width) * state.width;
    const z = (1.0 - py / rect.height) * state.mountHeight;
    
    // Clamp to valid range (avoid exact boundaries for math stability)
    state.posX = Math.min(Math.max(0.1, x), state.width - 0.1);
    state.robotHeight = Math.min(Math.max(0.1, z), state.mountHeight - 0.1);
    
    // Update inputs
    DOM.paramPosX.value = state.posX.toFixed(1);
    DOM.paramRobotHeight.value = state.robotHeight.toFixed(1);
    DOM.valPosX.textContent = state.posX.toFixed(1);
    DOM.valRobotHeight.textContent = state.robotHeight.toFixed(1);
    
    updateSimulation(false); // Update without redrawing heatmap during drag for smoother performance
  };
  
  canvas.addEventListener('mousedown', (e) => {
    heatmapHovering = true;
    handleInteraction(e);
  });
  
  window.addEventListener('mousemove', (e) => {
    if (heatmapHovering) handleInteraction(e);
  });
  
  window.addEventListener('mouseup', () => {
    if (heatmapHovering) {
      heatmapHovering = false;
      drawHeatmap(); // Redraw once high-quality heatmap when drag finishes
    }
  });
  
  // Touch support
  canvas.addEventListener('touchstart', (e) => {
    heatmapHovering = true;
    handleInteraction(e);
  });
  canvas.addEventListener('touchmove', (e) => {
    if (heatmapHovering) {
      e.preventDefault();
      handleInteraction(e);
    }
  });
  canvas.addEventListener('touchend', () => {
    heatmapHovering = false;
    drawHeatmap();
  });
}

function drawHeatmap() {
  const canvas = DOM.heatmapCanvas;
  const ctx = canvas.getContext('2d');
  const W = canvas.width;
  const H = canvas.height;
  
  // Use a lower resolution grid for calculation speed, then upscale
  const res = 50; // 50x50 calculation grid
  const cellW = W / res;
  const cellH = H / res;
  
  const g = 9.81;
  const maxTensionVal = state.mass * g * 2.5; // Threshold for "High Tension" red
  
  for (let cX = 0; cX < res; cX++) {
    for (let cY = 0; cY < res; cY++) {
      // Map grid cell center to workspace coordinates (x, z)
      // Mirror Y axis to match physical layout (z height goes up)
      const x = ((cX + 0.5) / res) * state.width;
      const z = (1.0 - (cY + 0.5) / res) * state.mountHeight;
      
      const resMath = solveCDPR(
        x, z, 
        state.width, state.mountHeight, 
        state.mass
      );
      
      let colorStr = '';
      if (!resMath.feasible) {
        // Unfeasible (cables would go slack/push) -> Dark slate
        colorStr = '#0d1527';
      } else {
        const maxT = Math.max(...resMath.tensions);
        const ratio = Math.min(1, Math.max(0, maxT / maxTensionVal));
        
        // Custom HSL interpolation: Green (140) -> Orange (30) -> Red (0)
        let hue = 140 - ratio * 140;
        
        // If tension is extremely high (exceeds our normal limits), deepen red to purple/black
        let lightness = 50;
        if (maxT > maxTensionVal * 1.5) {
          hue = 0;
          lightness = Math.max(15, 50 - (maxT - maxTensionVal * 1.5) / 100);
        }
        
        colorStr = `hsl(${hue}, 80%, ${lightness}%)`;
      }
      
      ctx.fillStyle = colorStr;
      ctx.fillRect(cX * cellW - 0.5, cY * cellH - 0.5, cellW + 1, cellH + 1);
    }
  }
  
  // Draw current robot position crosshair
  const rx = (state.posX / state.width) * W;
  const ry = (1.0 - state.robotHeight / state.mountHeight) * H;
  
  // Glowing outer indicator
  ctx.strokeStyle = 'rgba(255,255,255,0.7)';
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.arc(rx, ry, 6, 0, Math.PI * 2);
  ctx.stroke();

  ctx.fillStyle = '#3b82f6';
  ctx.beginPath();
  ctx.arc(rx, ry, 3, 0, Math.PI * 2);
  ctx.fill();
  
  // Fine border around canvas
  ctx.strokeStyle = 'rgba(255, 255, 255, 0.1)';
  ctx.lineWidth = 1;
  ctx.strokeRect(0, 0, W, H);
}

// --- Chart.js Sensitivity Graphs ---
let chartMountHeight, chartRobotHeight;

function initCharts() {
  // Charts are an enhancement, not a prerequisite for the simulator. A CDN or
  // content blocker must never stop the 3D scene and controls from starting.
  if (typeof window.Chart === 'undefined') {
    document.querySelectorAll('.chart-wrapper').forEach((wrapper) => {
      wrapper.innerHTML = '<p class="chart-unavailable">Charts could not load. The simulator remains fully usable.</p>';
    });
    return;
  }
  const chartOptions = {
    responsive: true,
    maintainAspectRatio: false,
    plugins: {
      legend: {
        display: false
      },
      tooltip: {
        mode: 'index',
        intersect: false,
        backgroundColor: '#0f172a',
        titleFont: { family: 'Outfit' },
        bodyFont: { family: 'Inter' },
        borderColor: 'rgba(255,255,255,0.1)',
        borderWidth: 1
      }
    },
    scales: {
      x: {
        grid: { color: 'rgba(255,255,255,0.05)' },
        ticks: { color: '#94a3b8', font: { family: 'Inter', size: 10 } },
        title: { display: true, text: 'Height (m)', color: '#94a3b8', font: { family: 'Outfit', size: 11 } }
      },
      y: {
        grid: { color: 'rgba(255,255,255,0.05)' },
        ticks: { color: '#94a3b8', font: { family: 'Inter', size: 10 } },
        title: { display: true, text: 'Max Tension (N)', color: '#94a3b8', font: { family: 'Outfit', size: 11 } }
      }
    }
  };

  // 1. Chart vs Mounting Height
  chartMountHeight = new Chart(DOM.chartMountHeightCanvas, {
    type: 'line',
    data: {
      labels: [],
      datasets: [{
        label: 'Peak Cable Tension',
        data: [],
        borderColor: '#8b5cf6',
        backgroundColor: 'rgba(139, 92, 246, 0.1)',
        borderWidth: 2.5,
        fill: true,
        tension: 0.3,
        pointRadius: 0,
        pointHoverRadius: 4
      }]
    },
    options: chartOptions
  });

  // 2. Chart vs Robot Height
  chartRobotHeight = new Chart(DOM.chartRobotHeightCanvas, {
    type: 'line',
    data: {
      labels: [],
      datasets: [{
        label: 'Peak Cable Tension',
        data: [],
        borderColor: '#3b82f6',
        backgroundColor: 'rgba(59, 130, 246, 0.1)',
        borderWidth: 2.5,
        fill: true,
        tension: 0.3,
        pointRadius: 0,
        pointHoverRadius: 4
      }]
    },
    options: chartOptions
  });
}

function updateCharts() {
  if (!chartMountHeight || !chartRobotHeight) return;
  // Chart 1: Vary Cable Mounting Height from robotHeight + 0.5m up to 15m
  const startMount = state.robotHeight + 0.3;
  const endMount = 15.0;
  const steps = 25;
  
  const mountLabels = [];
  const mountData = [];
  
  for (let i = 0; i <= steps; i++) {
    const H_test = startMount + (endMount - startMount) * (i / steps);
    const res = solveCDPR(
      state.posX, state.robotHeight,
      state.width, H_test,
      state.mass
    );
    
    mountLabels.push(H_test.toFixed(1));
    if (res.feasible) {
      mountData.push(Math.max(...res.tensions));
    } else {
      mountData.push(null); // Graph break for unfeasible regions
    }
  }
  
  chartMountHeight.data.labels = mountLabels;
  chartMountHeight.data.datasets[0].data = mountData;
  chartMountHeight.update('none'); // silent update without animation transitions

  // Chart 2: Vary Robot Height from 0.1m up to mountHeight - 0.3m
  const startRobot = 0.1;
  const endRobot = state.mountHeight - 0.3;
  
  const robotLabels = [];
  const robotData = [];
  
  for (let i = 0; i <= steps; i++) {
    const z_test = startRobot + (endRobot - startRobot) * (i / steps);
    const res = solveCDPR(
      state.posX, z_test,
      state.width, state.mountHeight,
      state.mass
    );
    
    robotLabels.push(z_test.toFixed(1));
    if (res.feasible) {
      robotData.push(Math.max(...res.tensions));
    } else {
      robotData.push(null);
    }
  }
  
  chartRobotHeight.data.labels = robotLabels;
  chartRobotHeight.data.datasets[0].data = robotData;
  chartRobotHeight.update('none');
}

function scheduleCharts() {
  clearTimeout(chartUpdateTimer);
  chartUpdateTimer = window.setTimeout(updateCharts, 100);
}

function scheduleHeatmap() {
  if (heatmapFrame) return;
  heatmapFrame = requestAnimationFrame(() => {
    heatmapFrame = undefined;
    drawHeatmap();
  });
}

// --- Simulator Update Engine ---
function updateSimulation(redrawHeatmap = true) {
  // 1. Solve math
  const mathRes = solveCDPR(
    state.posX, state.robotHeight,
    state.width, state.mountHeight,
    state.mass
  );
  
  state.feasible = mathRes.feasible;
  state.tensions = mathRes.tensions;
  state.lengths = mathRes.lengths;
  
  const g = 9.81;
  const weightN = state.mass * g;
  
  // 2. Update Live Telemetry Cards
  if (state.feasible) {
    state.maxTension = Math.max(...state.tensions);
    
    DOM.valMaxTension.textContent = `${state.maxTension.toFixed(1)} N`;
    DOM.valMaxTensionKg.textContent = `${(state.maxTension / g).toFixed(1)} kgf`;
    DOM.valMaxTension.style.color = ''; // Reset warning colors
    
    // Total vertical force components should equal robot weight
    // Sum T_i * u_iz = weight
    let verticalForceSum = 0;
    const P = [
      [-state.width/2, 0, state.mountHeight],
      [state.width/2, 0, state.mountHeight]
    ];
    for (let i = 0; i < 2; i++) {
      const dz = P[i][2] - state.robotHeight;
      const len = state.lengths[i];
      const u_z = dz / len;
      verticalForceSum += state.tensions[i] * u_z;
    }
    
    DOM.valTotalLift.textContent = `${verticalForceSum.toFixed(1)} N`;
    DOM.valTotalWeight.textContent = `Weight: ${weightN.toFixed(1)} N`;
  } else {
    DOM.valMaxTension.textContent = 'UNFEASIBLE';
    DOM.valMaxTension.style.color = '#ef4444';
    DOM.valMaxTensionKg.textContent = 'Slack/Push';
    DOM.valTotalLift.textContent = '-- N';
    DOM.valTotalWeight.textContent = `Weight: ${weightN.toFixed(1)} N`;
  }
  
  // 3. Update Tension Bars & Individual values
  const barElements = [DOM.barC1, DOM.barC2];
  const valElements = [DOM.valC1, DOM.valC2];
  
  // We normalize visual bars relative to twice the gravity force for color indicator scaling
  const visualMax = weightN * 1.5;
  
  for (let i = 0; i < 2; i++) {
    const tVal = state.tensions[i];
    const bar = barElements[i];
    const valText = valElements[i];
    
    if (state.feasible) {
      valText.textContent = `${tVal.toFixed(1)} N`;
      
      const pct = Math.min(100, Math.max(0, (tVal / visualMax) * 100));
      bar.style.width = `${pct}%`;
      
      // Dynamic bar colors
      if (tVal < weightN * 0.4) {
        bar.style.backgroundColor = 'var(--color-low)'; // Low green
      } else if (tVal < weightN * 0.9) {
        bar.style.backgroundColor = 'var(--color-med)'; // Med orange
      } else {
        bar.style.backgroundColor = 'var(--color-high)'; // High red
      }
    } else {
      valText.textContent = tVal < 0 ? 'Slack' : `${tVal.toFixed(1)} N`;
      bar.style.width = '0%';
      bar.style.backgroundColor = 'var(--color-slack)';
    }
  }
  
  // 4. Update graphics and plots
  if (scene) update3DScene();
  if (redrawHeatmap) {
    scheduleHeatmap();
    scheduleCharts();
  }
}

// --- Parameter Input Listeners ---
function bindEvents() {
  // Helper to sync range slider with numeric values
  const setupSlider = (slider, display, key, isFloat = false) => {
    if (!slider) return;
    slider.addEventListener('input', (e) => {
      const val = isFloat ? parseFloat(e.target.value) : parseInt(e.target.value, 10);
      state[key] = val;
      display.textContent = isFloat ? val.toFixed(1) : val;
      
      // Dynamic boundary checks to ensure mathematical validity
      if (key === 'mountHeight') {
        if (state.robotHeight >= val - 0.2) {
          state.robotHeight = Math.max(0.1, val - 0.5);
          DOM.paramRobotHeight.value = state.robotHeight.toFixed(1);
          DOM.valRobotHeight.textContent = state.robotHeight.toFixed(1);
        }
      }
      if (key === 'robotHeight') {
        if (state.mountHeight <= val + 0.2) {
          state.mountHeight = Math.min(150, val + 0.5);
          DOM.paramMountHeight.value = state.mountHeight.toFixed(1);
          DOM.valMountHeight.textContent = state.mountHeight.toFixed(1);
        }
      }
      if (key === 'width') {
        sceneStructureDirty = true;
        if (state.posX >= val) {
          state.posX = Math.max(0.1, val - 0.5);
          DOM.paramPosX.value = state.posX.toFixed(1);
          DOM.valPosX.textContent = state.posX.toFixed(1);
        }
      }
      if (key === 'mountHeight') sceneStructureDirty = true;
      if (key === 'posX') {
        if (val >= state.width) {
          state.posX = Math.max(0.1, state.width - 0.5);
          DOM.paramPosX.value = state.posX.toFixed(1);
          DOM.valPosX.textContent = state.posX.toFixed(1);
        }
      }
      
      // Perform solver calculations and redraw heatmap
      updateSimulation(true);
    });
  };

  setupSlider(DOM.paramWidth, DOM.valWidth, 'width', true);
  setupSlider(DOM.paramMountHeight, DOM.valMountHeight, 'mountHeight', true);
  setupSlider(DOM.paramRobotHeight, DOM.valRobotHeight, 'robotHeight', true);
  setupSlider(DOM.paramMass, DOM.valMass, 'mass');
  setupSlider(DOM.paramPretension, DOM.valPretension, 'pretension');
  setupSlider(DOM.paramPosX, DOM.valPosX, 'posX', true);
  setupSlider(DOM.paramRowIndex, DOM.valRowIndex, 'rowIndex');
  
  DOM.btnResetCam.addEventListener('click', resetCamera);

  window.addEventListener('keydown', (event) => {
    if (['ArrowLeft', 'ArrowRight', 'ArrowUp', 'ArrowDown', 'KeyW', 'KeyA', 'KeyS', 'KeyD', 'KeyQ', 'KeyE', 'KeyI', 'KeyJ', 'KeyK', 'KeyL', 'Space'].includes(event.code)) {
      event.preventDefault();
      if (event.code === 'Space') {
        armControl.gripperClosed = true;
        tryPickWithGripper();
      }
      if ((event.code === 'KeyQ' || event.code === 'KeyE') && !event.repeat) {
        state.rowIndex = Math.min(5, Math.max(1, state.rowIndex + (event.code === 'KeyE' ? 1 : -1)));
        DOM.paramRowIndex.value = state.rowIndex;
        DOM.valRowIndex.textContent = state.rowIndex;
        updateSimulation(false);
      }
      pressedKeys.add(event.code);
    }
  });
  window.addEventListener('keyup', (event) => {
    pressedKeys.delete(event.code);
    if (event.code === 'Space') armControl.gripperClosed = false;
  });
  window.addEventListener('blur', () => pressedKeys.clear());
}

let lastAnimationTime = performance.now();
let lastKeyboardHeatmap = 0;
function updateKeyboardMotion(now) {
  const dt = Math.min(0.05, (now - lastAnimationTime) / 1000);
  lastAnimationTime = now;
  if (!pressedKeys.size) return;

  const horizontal = (pressedKeys.has('ArrowRight') || pressedKeys.has('KeyD') ? 1 : 0) - (pressedKeys.has('ArrowLeft') || pressedKeys.has('KeyA') ? 1 : 0);
  const vertical = (pressedKeys.has('ArrowUp') || pressedKeys.has('KeyW') ? 1 : 0) - (pressedKeys.has('ArrowDown') || pressedKeys.has('KeyS') ? 1 : 0);
  const armReach = (pressedKeys.has('KeyL') ? 1 : 0) - (pressedKeys.has('KeyJ') ? 1 : 0);
  const armDrop = (pressedKeys.has('KeyK') ? 1 : 0) - (pressedKeys.has('KeyI') ? 1 : 0);
  if (!horizontal && !vertical && !armReach && !armDrop) return;

  if (armReach || armDrop) {
    armControl.reach = THREE.MathUtils.clamp(armControl.reach + armReach * 0.7 * dt, 0.16, 1.0);
    armControl.drop = THREE.MathUtils.clamp(armControl.drop + armDrop * 0.7 * dt, 0.08, 0.92);
  }

  state.posX = Math.min(state.width - 0.1, Math.max(0.1, state.posX + horizontal * 3.2 * dt));
  state.robotHeight = Math.min(state.mountHeight - 0.2, Math.max(0.25, state.robotHeight + vertical * 2.1 * dt));
  DOM.paramPosX.value = state.posX.toFixed(1);
  DOM.paramRobotHeight.value = state.robotHeight.toFixed(1);
  DOM.valPosX.textContent = state.posX.toFixed(1);
  DOM.valRobotHeight.textContent = state.robotHeight.toFixed(1);
  if (horizontal || vertical) updateSimulation(false);
  if (now - lastKeyboardHeatmap > 120) {
    lastKeyboardHeatmap = now;
    scheduleHeatmap();
  }
}

// --- Initialization ---
function init() {
  try {
    init3D();
  } catch (error) {
    console.error('3D renderer failed to initialize', error);
    DOM.threeContainer.innerHTML = '<div class="render-fallback">3D rendering is unavailable in this browser. The live calculations and heatmap are still available.</div>';
  }
  initHeatmap();
  initCharts();
  bindEvents();
  
  // Limits are handled dynamically via value-clamping on change rather than shifting track scales
  
  // Start simulation loops
  updateSimulation(true);
  if (renderer) animate();
}

// Run app
window.addEventListener('DOMContentLoaded', init);
