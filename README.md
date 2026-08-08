# Dual-Arm Robotic Manipulation & Coordinated Object Transport

[![MATLAB](https://img.shields.io/badge/MATLAB-R2021b%2B-orange.svg)](https://www.mathworks.com/products/matlab.html)
[![Control Systems](https://img.shields.io/badge/Control-Adaptive%20SMC%20%7C%20Impedance%20%7C%20Hybrid%20Force%2FPosition-blue.svg)](#control-architecture)
[![License](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

An advanced MATLAB simulation framework for the **cooperative transport and manipulation of a rigid body using two 3-DOF planar robotic manipulators**. The system features real-time contact point optimization, adaptive parameter estimation for uncertain payload dynamics, non-linear friction modeling (Limit Surface), and hybrid force/position control with contact constraint stabilization.

---

## 📌 Key Features

- **Dual 3-DOF Planar Manipulators**: Complete forward and differential kinematics modeling for two planar robotic arms operating in a shared workspace.
- **Adaptive Sliding Mode Control (Adaptive SMC)**: Online estimation of unknown object dynamics (mass $m$, center-of-mass offsets $dx, dy$, and moment of inertia $I_z$) with projection operator safety bounds.
- **Dynamic Contact Relocation (Gradient Descent Optimization)**: Real-time optimization of contact point positions ($s_1, s_2$) along the object's boundary to minimize internal stress and optimize force transmission.
- **Planar Limit Surface Friction Model**: Realistic non-linear ground friction modeling coupling translational and rotational slip dynamics.
- **Impedance & Hybrid Force/Position Control**: End-effector impedance shaping coupled with integral force control for stable grasp maintenance without object crushing or loss of contact.
- **Baumgarte Constraint Stabilization**: Ensures kinematic contact constraint preservation throughout high-speed circular and polynomial dynamic trajectories.
- **Comprehensive Visualization**: Live 2D multi-robot animation, end-effector position tracking, force error analysis, and quantitative performance reporting.

---

## 🏗 System Architecture & Dynamic Modeling

### 1. Object & Friction Dynamics
The object is modeled as a 2D rigid body of dimensions $l \times w$ with shifted mass parameters:
- **Mass Matrix $M(q)$ & Coriolis Matrix $C(q)$**: Incorporate offsets ($dx, dy$) between the geometric center and the actual Center of Mass (CoM).
- **Limit Surface Friction ($f_r$)**: Evaluates non-linear anisotropic friction force/torque interactions:
  $$\mathbf{\alpha}_{inv} = \text{diag}(f_{max}^2, f_{max}^2, \tau_{max}^2)$$
  $$\mathbf{f}_r = -\frac{\mathbf{\alpha}_{inv} \mathbf{v}}{\sqrt{\mathbf{v}^T \mathbf{\alpha}_{inv} \mathbf{v}} + \epsilon}$$

### 2. Dual-Arm Kinematics
Each arm consists of a 3-DOF planar manipulator governed by:
- **Mass/Inertia Matrices ($M_1, M_2$)** & **Coriolis/Centripetal Matrices ($C_1, C_2$)** computed via joint space parameters.
- **Analytic End-Effector Jacobians ($J_1, J_2$)** and time derivatives ($\dot{J}_1, \dot{J}_2$).
- **Damped Damped Pseudo-Inverse Kinematics**:
  $$J^{\dagger} = (J^T J + \lambda I)^{-1} J^T$$

---

## 🕹 Control Architecture

The high-level control scheme is organized into a hierarchical multi-loop control system:

```
                  +----------------------------------------------+
                  |           Desired Trajectory Generator       |
                  |     [x_d(t), y_d(t), theta_d(t)] & derivatives|
                  +----------------------+-----------------------+
                                         |
                                         v
+-----------------------+     +--------------------+     +------------------------+
|  Adaptive Parameter   |<--->|  Adaptive Sliding  |---->| Force Allocation &     |
| Estimation (m,dx,dy,I)|     | Mode Controller    |     | Contact Point (s1, s2) |
+-----------------------+     +--------------------+     | Optimization (GD)      |
                                                         +-----------+------------+
                                                                     | u_d (Desired Forces)
                                                                     v
+---------------------------------------------------------------------------------+
|                         Hybrid Force/Position Controller                        |
|                                                                                 |
|  +-----------------------------+               +-----------------------------+  |
|  |   Robot 1 Impedance Loop    |               |   Robot 2 Impedance Loop    |  |
|  |     + Force Integrator      |               |     + Force Integrator      |  |
|  +--------------+--------------+               +--------------+--------------+  |
+-----------------|---------------------------------------------|-----------------+
                  | u1 (Torque)                                 | u2 (Torque)
                  v                                             v
        +-------------------+                         +-------------------+
        |  Robot 1 System   |                         |  Robot 2 System   |
        +---------+---------+                         +---------+---------+
                  |                                             |
                  +---------------------+-----------------------+
                                        |  Contact Forces (n1, n2)
                                        v
                            +-----------------------+
                            |     Rigid Payload     |
                            |   Algebraic System    |
                            |       (A x = b)       |
                            +-----------------------+
```

### High-Level Controller (Object Layer)
1. **Adaptive Sliding Surface**:
   $$s = \dot{e} + \Lambda e, \quad e = [x - x_d, y - y_d, \theta - \theta_d]^T$$
2. **Regressor Matrix & Parameter Adaptation**:
   $$\dot{\hat{\Theta}} = -\Gamma Y^T s \quad \text{with Parameter Projection (Min/Max Bounds)}$$
3. **Control Law**:
   $$u_{obj} = R(\theta)^T \left( Y \hat{\Theta} - K_{smc} s - \eta \cdot \text{sat}(s, \epsilon) \right)$$

### Mid-Level Allocation (Contact Relocation)
- Optimizes contact offsets $s_1, s_2$ dynamically using Gradient Descent to distribute required wrench $u_{obj}$:
  $$u_3 = s_1 u_1 + s_2 u_2$$

### Low-Level Controller (Robot Layer)
1. **End-Effector Impedance Model**:
   $$\ddot{p}_{des} = \ddot{p}_d + M_{ee}^{-1} (-D_{ee} e_v - K_{ee} e_p)$$
2. **Computed Torque & Force Integrator**:
   $$u_i = M_i \ddot{q}_{i,d} + C_i \dot{q}_i + (n_i^T J_i)^T \left( u_{d,i} + \int K_i e_{force} \, dt \right)$$
3. **Descriptor System Formulation ($A x = b$)**: Solves joint accelerations $\ddot{q}_1, \ddot{q}_2, \ddot{q}_{obj}$ and contact force scalars $\lambda_1, \lambda_2$ simultaneously while enforcing Baumgarte constraint stabilization.

---

## 📁 Repository Structure

```
.
├── main.m               # Main execution script (Simulation setup, trajectory generation, plot generation)
├── odefun.m             # System differential equations and descriptor solver for ode15s
├── getcontrolinput.m    # Standalone evaluation function for control inputs & contact forces
├── computeM.m           # Manipulator Mass/Inertia matrix evaluation
├── computeCoriolis.m    # Manipulator Coriolis/Centripetal matrix evaluation
├── Jacobian.m           # Analytic Jacobian calculation for 3-DOF arm
├── Jacobian_dot.m       # Time derivative of Analytic Jacobian
├── getfriction.m        # Limit Surface friction torque/force model
├── getInstance.m        # Desired path and trajectory profile dynamics
└── README.md            # Project documentation
```

---

## 🚀 Getting Started

### Prerequisites
- **MATLAB R2021b** or newer
- **Control System Toolbox** (recommended)

### Running the Simulation
1. Clone the repository:
   ```bash
   git clone https://github.com/your-username/dual-arm-object-transport.git
   cd dual-arm-object-transport
   ```
2. Open MATLAB and run the main entry point:
   ```matlab
   main
   ```

---

## 📊 Outputs & Plots

The simulation automatically outputs rich graphical metrics:
1. **Position & Velocity Tracking**: Time-series comparison of desired vs actual state $[x, y, \theta, \dot{x}, \dot{y}, \dot{\theta}]$.
2. **2D Dynamic Motion Visualizer**: Motion snapshots of the rigid body and shifting CoM.
3. **Contact Force Profile & Errors**: Desired vs contact forces and force tracking errors.
4. **Contact Point Variables ($s_1, s_2$)**: Trajectory of adaptive contact positions on the body boundaries.
5. **Multi-Robot Animation**: Dual 3-DOF robot joint movements during execution.
6. **Error Analysis Dashboard & Metrics**: RMS and Max error reports printed to the MATLAB console.

---

## 📜 License

This project is released under the [MIT License](LICENSE).
