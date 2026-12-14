# 3-DOF Anthropomorphic Manipulator: Kinematics, Planning & Nonlinear Control

MATLAB modeling, kinematic analysis, trajectory planning, and discrete-time dynamic control of a 3-DOF anthropomorphic robotic arm. 

*Developed for the **Foundations of Robotics** course (Prof. Bruno Siciliano, A.Y. 2025/2026) — Master's Degree in Automation Engineering and Robotics.*

---

## Robot Model & Physical Parameters

The system consists of a 3-DOF anthropomorphic manipulator modeled using the Denavit-Hartenberg (DH) convention with the following physical and actuator specifications:

* **Link Geometry:** Cylindrical links with lengths $a_2 = a_3 = 0.5\text{ m}$ and radius $r = 0.1\text{ m}$
* **Inertial Properties:** Uniformly distributed mass $m = 5\text{ kg}$ per link
* **Actuators:** Motor inertia $I_m = 0.0004\text{ kg}\cdot\text{m}^2$, viscous friction $B_m = 0.0001\text{ N}\cdot\text{m}\cdot\text{s/rad}$, and gear ratio $n_r = 100$
* **Payload:** Concentrated end-effector load of $5\text{ kg}$ (included in the dynamic control simulations)

---

## Project Modules & Algorithms

### 1. Manipulability Analysis
* Computation and visualization of **velocity and force manipulability ellipsoids** across multiple end-effector configurations within the workspace to evaluate dexterity and kinematic singularities.

### 2. Operational Space Trajectory Planning
* Multi-segment trajectory generation passing through **at least 11 points** within the workspace.
* Combination of **linear segments**, **circular arcs**, and smooth transitions through **2+ via points**.

### 3. Closed-Loop Inverse Kinematics (CLIK)
* Discrete-time implementation ($T_s = 1\text{ ms}$, Forward Euler integration) of first-order CLIK algorithms using:
  * **Jacobian Inverse**
  * **Jacobian Transpose**
* **Redundancy Resolution / Task Relaxation:** Relaxation of one operational space component to implement a **Jacobian Pseudo-Inverse CLIK** with null-space optimization of a dexterity index.

### 4. Discrete-Time Dynamic Control ($T_s = 1\text{ ms}$)
Design and simulation of three nonlinear controllers handling a $5\text{ kg}$ end-effector payload:
1. **Adaptive Control:** Online parameter estimation to compensate for uncertain dynamic parameters and payload variations (joint references generated via 2nd-order CLIK).
2. **Robust Control:** Lyapunov-based robust control law ensuring bounded tracking error under model uncertainties (joint references generated via 2nd-order CLIK).
3. **Operational Space Inverse Dynamics Control:** Task-space feedback linearization augmented with an **integral action** to eliminate steady-state errors caused by the uncompensated payload.

---

## Tech Stack
* **MATLAB** (Robotics, Control System, and Symbolic Math Toolboxes)
```[cite: 1]