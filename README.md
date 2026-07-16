# Cable-Driven Parallel Robot (CDPR) Tension Dynamics Simulator

An interactive, premium web application built with modern vanilla web technology (HTML5, CSS3, ES Modules, Three.js, and Chart.js) to simulate the static equilibrium and cable tensions of a 4-cable-driven parallel robot (CDPR).

This simulator calculates how cable tensions change based on robot weight, physical dimensions of the operating rectangle, cable mounting connection height to trees/columns, and the robot's current height from the flat ground.

## Features

- **Interactive 3D Viewport (Three.js)**: A complete physical representation of the robot payload, structural corner columns, and 4 cables. Includes orbital camera movement, zooming, panning, and dynamic cable color-coding representing cable tensions (emerald green for low tension, orange for medium tension, red for high tension).
- **2D Static Heatmap (WFW Canvas)**: Renders a real-time contour map showing the maximum cable tension across all $X-Y$ coordinates of the operating workspace. Highlights the **Wrench Feasible Workspace** (WFW) limits, showing in dark grey the regions where cables would go slack (unfeasible configurations). Clicking or dragging on the heatmap relocates the robot.
- **Physical Control Panel**: Real-time sliders adjusting:
  - Workspace width ($X$-axis) and length ($Y$-axis).
  - Cable mounting height (representing anchor points on trees).
  - Robot height above flat ground.
  - Robot payload weight.
  - Minimum pretension (to prevent cable sagging).
  - Manual robot $x, y$ coordinates.
- **Live Telemetry & Tension Bars**: Visualizes individual cable tensions in Newtons ($N$) and kilogram-force ($kgf$), displaying warnings when tensions climb excessively or enter unfeasible slack states.
- **Sensitivity Charts (Chart.js)**:
  - **Tension vs. Mounting Height**: Displays the exponential decrease in peak cable tension as mounting height increases (rendering cables more vertical).
  - **Tension vs. Robot Height**: Displays how cable tension approaches infinity as the robot approaches the plane of the pulleys (making cables horizontal).

## Mathematical Framework

The static force balance of a translating 3-DOF robot suspended by 4 cables is given by:

$$\mathbf{A} \mathbf{T} = \begin{bmatrix} 0 \\ 0 \\ mg \end{bmatrix}$$

where:
- $\mathbf{A} = [\mathbf{u}_1, \mathbf{u}_2, \mathbf{u}_3, \mathbf{u}_4] \in \mathbb{R}^{3 \times 4}$ is the structure matrix.
- $\mathbf{u}_i = \frac{\mathbf{P}_i - \mathbf{R}}{\|\mathbf{P}_i - \mathbf{R}\|}$ is the unit vector along cable $i$.
- $\mathbf{T} = [T_1, T_2, T_3, T_4]^T$ is the tension vector ($T_i \ge T_{\text{min}}$).
- $mg$ is the gravitational force acting downwards.

Since the system is redundantly actuated (4 cables for 3 translation degrees of freedom), we solve the underdetermined system using the Moore-Penrose pseudo-inverse and adding the 1D null space vector representing internal tension (pretension):

$$\mathbf{T} = \mathbf{A}^T(\mathbf{A}\mathbf{A}^T)^{-1}\mathbf{b} + k \mathbf{n}$$

We analytically search for the minimum $k \ge 0$ that satisfies $T_i \ge T_{\text{min}}$ for all cables. If no such positive tension distribution exists (e.g. some null space coordinates $n_i \le 0$), the configuration is flagged as unfeasible (cables would collapse/go slack).

## How to Run Locally

Since the application uses modern JavaScript ES Modules and import maps, some browsers require it to be served via a local web server (to avoid CORS policies related to local `file://` files). 

You can launch a local web server easily using one of the following methods:

### Method 1: Node.js (npx)
If you have Node.js installed, run this command in this directory:
```bash
npx serve
```
Then open the provided local URL (typically `http://localhost:3000` or `http://localhost:5000`) in your browser.

### Method 2: Python
If you have Python installed, run:
```bash
python -m http.server 8000
```
Then visit `http://localhost:8000` in your web browser.
