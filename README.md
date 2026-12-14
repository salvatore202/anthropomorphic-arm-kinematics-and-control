<div align="center">

# 3-DOF Anthropomorphic Arm — Kinematics, Planning & Nonlinear Control

**MATLAB / Simulink** modelling, trajectory planning, closed-loop inverse kinematics and dynamic control of an anthropomorphic manipulator.

*Foundations of Robotics — Prof. Bruno Siciliano · M.Sc. Automation Engineering and Robotics · Università degli Studi di Napoli Federico II · A.Y. 2025/2026*

[![Live demo](https://img.shields.io/badge/▶_Live_3D_demo-GitHub_Pages-e8251a?style=for-the-badge)](https://salvatore202.github.io/anthropomorphic-arm-kinematics-and-control/)
[![Report](https://img.shields.io/badge/Technical_report-PDF-0b0d0f?style=for-the-badge)](docs/report/Raiola_FoRProject.pdf)

![MATLAB](https://img.shields.io/badge/MATLAB-R2024+-0076A8?logo=mathworks&logoColor=white)
![Simulink](https://img.shields.io/badge/Simulink-ode1_·_Ts=1ms-0076A8)
![Python](https://img.shields.io/badge/Python-reproduction_scripts-3776AB?logo=python&logoColor=white)
![three.js](https://img.shields.io/badge/three.js-r128-000000?logo=threedotjs)
![License](https://img.shields.io/badge/license-academic-lightgrey)

<img src="docs/media/controllers_comparison.gif" width="900" alt="Adaptive, robust and task-space inverse dynamics controllers tracking the N-shaped trajectory">

</div>

---

## Overview

The project develops the full chain **model → plan → invert → control** for a 3-DOF anthropomorphic arm (yaw base + two pitch joints):

| Module | What is done | Folder |
|---|---|---|
| Kinematics | DH model, symbolic DK and Jacobian, workspace & singularities | `0 - Workspace_Setup` |
| Manipulability | Velocity / force ellipsoids on 12 configurations (SVD) | `1 - Velocity_and_Force_mainpulability` |
| Planning | 12-waypoint $C^2$ path: line + "N"-shaped spline with virtual knots + 3D arc, quintic / trapezoidal timing | `2 - Trajectory_Planning` |
| CLIK | Jacobian inverse and Jacobian transpose along the trajectory, 2nd-order (acceleration) CLIK | `3 - CLIK` |
| Redundancy | $z$ relaxed, pseudo-inverse CLIK with null-space dexterity maximisation | `4 - CLIK_Pseudoinverse` |
| Dynamic control | 5 kg end-effector payload; adaptive (Slotine–Li), robust (boundary layer), task-space inverse dynamics + integral action against the uncompensated load | `5 - Dynamic_and_Control` |

### Robot data

| $a_2=a_3$ | $r$ | $m_i$ | $I_m$ | $B_m$ | $n_r$ | payload | $\mathbf q_0$ |
|:-:|:-:|:-:|:-:|:-:|:-:|:-:|:-:|
| 0.5 m | 0.1 m | 5 kg | 4·10⁻⁴ kg m² | 10⁻⁴ N m s/rad | 100 | 5 kg | [−2.3562, 0.7330, −2.0544] rad (IK of P₁) |

All Simulink models run with the fixed-step **`ode1` (forward Euler)** solver, $T_s = 1$ ms, stop time 20 s (trajectory duration $T = 18$ s). Every run starts on the path ($\mathbf q_0$ = inverse kinematics of $P_1$). Torques are saturated at ±200 N m (never reached).

---

## Architecture

```mermaid
flowchart LR
    P[robot_params.m] --> K["get_kinematics.m<br/>DK · J · det J"]
    K --> E["ManEllipsoids.m<br/>velocity / force ellipsoids"]
    P --> T["Trajectory_planning.m<br/>line + C² spline + arc<br/>quintic s(t)"]
    T -->|yd, ẏd, ÿd<br/>From Workspace| C1[CLIK_inv.slx]
    T --> C2[CLIK_accScheme.slx]
    T --> C3[CLIK_pinv.slx]
    T --> C4[CLIK_transpose.slx]
    T --> D1[adaptiveControl.slx]
    T --> D2[robustControl.slx]
    T --> D3[taskSpace_dynamics.slx]
    C1 & C2 & C3 & C4 & D1 & D2 & D3 -->|To Workspace| G[plotGraphics_*.m]
```

Dynamic controllers in joint space (adaptive / robust) share the same structure: a second-order CLIK turns the Cartesian reference into $\mathbf q_d,\dot{\mathbf q}_d,\ddot{\mathbf q}_d$, then a passivity-based law acts on the sliding variable $\boldsymbol\sigma$.

```mermaid
flowchart LR
    Y["yd, ẏd, ÿd"] --> CL["2nd-order CLIK<br/>KP=50 I · KD=10 I"]
    CL -->|"qd, q̇d, q̈d"| R["q̇r = q̇d + Λ q̃<br/>q̈r = q̈d + Λ q̃̇<br/>σ = q̇r − q̇"]
    R --> L["τ = Y(q,q̇,q̇r,q̈r)·(π̂ [+u]) + KD σ"]
    L --> S["sat ±200 N m"] --> RB[("Robot + 5 kg payload<br/>B q̈ + C q̇ + F q̇ + g = τ")]
    RB -->|"q, q̇"| R
    RB -->|"q, q̇"| U["adaptive: π̂̇ = Kπ Yᵀσ, π̂(0)=π₀<br/>robust: u(Yᵀσ), ρ̄=42, ε=0.1"]
    U --> L
```

---

## Dynamic model

Lagrangian model with cylindrical links, reflected motor inertia $n_r^2 I_m = 4$ kg m², viscous friction $n_r^2 B_m = 1$ N m s/rad and a point payload $m_p$ at the end-effector. It is linear in 10 parameters, which are in turn linear in the payload: $\boldsymbol\pi(m_p)=\boldsymbol\pi_0+m_p\,\Delta\boldsymbol\pi$.

$$
B(\mathbf q)=\begin{bmatrix}b_{11} & 0 & 0\\ 0 & \pi_5+2\pi_4c_3 & \pi_6+\pi_4c_3\\ 0 & \pi_6+\pi_4c_3 & \pi_7\end{bmatrix},\qquad
b_{11}=\pi_1+\pi_2\cos 2q_2+\pi_3\cos(2q_2+2q_3)+\pi_4\big(c_3+\cos(2q_2+q_3)\big)
$$

$$
\mathbf g(\mathbf q)=\begin{bmatrix}0\\ \pi_8c_2+\pi_9c_{23}\\ \pi_9c_{23}\end{bmatrix},\qquad F=\pi_{10}I,\qquad C \text{ from the Christoffel symbols of } B
$$

| | π₁ | π₂ | π₃ | π₄ | π₅ | π₆ | π₇ | π₈ | π₉ | π₁₀ |
|---|---|---|---|---|---|---|---|---|---|---|
| **π₀** — model without payload (controllers) | 5.104 | 0.827 | 0.202 | 0.625 | 6.108 | 0.429 | 4.429 | 36.79 | 12.26 | 1 |
| **π(5)** — robot with 5 kg payload (plant) | 6.354 | 1.452 | 0.827 | 1.875 | 8.608 | 1.679 | 5.679 | 61.31 | 36.79 | 1 |

The plant block `ROBOT/dirDyn` uses **π(5)**, while the controllers only know **π₀**: the payload is the uncertainty that the adaptive, robust and integral actions have to handle. The regressor $Y(\mathbf q,\dot{\mathbf q},\dot{\mathbf q}_r,\ddot{\mathbf q}_r)\in\mathbb R^{3\times10}$ satisfies $B\ddot{\mathbf q}_r+C\dot{\mathbf q}_r+F\dot{\mathbf q}_r+\mathbf g=Y\boldsymbol\pi$ and is used without normalisation.

---

## Control laws and gains (extracted from the `.slx` models)

| Scheme | Law | Gains |
|---|---|---|
| CLIK $J^{-1}$ | $\dot{\mathbf q}=J^{-1}(\dot{\mathbf y}_d+K\mathbf e)$ | $K=10I$ |
| CLIK $J^{T}$ | $\dot{\mathbf q}=J^{T}K_t\mathbf e$ (along the trajectory) | $K_t=100I$ |
| CLIK 2nd order | $\ddot{\mathbf q}=J^{-1}(\ddot{\mathbf y}_d+K_D\dot{\mathbf e}+K_P\mathbf e-\dot J\dot{\mathbf q})$ | $K_P=50I,\ K_D=10I$ |
| CLIK $J^{\dagger}$ ($xy$) | $\dot{\mathbf q}=J^\dagger(\dot{\mathbf y}_d+K\mathbf e)+(I-J^\dagger J)\,\alpha\nabla G,\ G=\sqrt{\det JJ^T}$ | $K=5I,\ \alpha=100$ |
| Adaptive | $\boldsymbol\tau=Y\hat{\boldsymbol\pi}+K_D\boldsymbol\sigma,\ \dot{\hat{\boldsymbol\pi}}=K_\pi Y^T\boldsymbol\sigma$ | $\Lambda=10I,\ K_D=15I,\ K_\pi=200I_{10},\ \hat{\boldsymbol\pi}(0)=\boldsymbol\pi_0$ |
| Robust | $\boldsymbol\tau=Y(\hat{\boldsymbol\pi}+\mathbf u)+K_D\boldsymbol\sigma$, boundary-layer $\mathbf u$ | $\Lambda=10I,\ K_D=20I,\ \bar\rho=42,\ \epsilon=0.1,\ \hat{\boldsymbol\pi}=\boldsymbol\pi_0$ |
| Task-space ID + I | $\boldsymbol\tau=\hat B\,J^{-1}_{\rm DLS}(\ddot{\mathbf y}_d+K_D\dot{\mathbf e}+K_P\mathbf e+K_I\!\int\!\mathbf e-\dot J\dot{\mathbf q})+\hat{\mathbf n}$ (model without payload) | $K_P=50I,\ K_D=12I,\ K_I=60I,\ k_{\rm DLS}=0.05$ |

---

## Results

> [!NOTE]
> All runs start on the path ($\mathbf q_0$ = inverse kinematics of $P_1$; the residual $\|\mathbf e(0)\| = 3\cdot10^{-5}$ m comes from the 4-decimal rounding), so the metrics describe tracking over $t\in[0,20]$ s. For the dynamic controllers the Cartesian error is computed w.r.t. the original reference $\mathbf y_d(t)$.

### Kinematic inversion

| Scheme | max $\|\mathbf e\|$ | RMS $\|\mathbf e\|$ | final $\|\mathbf e\|$ | peak $\lvert\dot q\rvert$ |
|---|:-:|:-:|:-:|:-:|
| CLIK $J^{-1}$ | **5.4·10⁻⁵ m** | **1.5·10⁻⁵ m** | 1.4·10⁻¹⁴ m | 0.70 rad/s |
| CLIK $J^{T}$ ($K_t = 100$) | 2.0·10⁻² m | 8.8·10⁻³ m | 6.8·10⁻¹⁵ m | 0.71 rad/s |
| CLIK 2nd order | 1.3·10⁻⁴ m | 3.4·10⁻⁵ m | 1.4·10⁻¹¹ m | 0.70 rad/s |
| CLIK $J^{\dagger}$ ($xy$) | 1.6·10⁻³ m | 1.7·10⁻⁴ m | 3.4·10⁻¹³ m | 9.78 rad/s |

- **$J^{-1}$** and the **2nd-order CLIK** track to a few hundredths of a millimetre; the residual is the Euler discretisation error.
- **$J^{T}$** has no feed-forward term, so its error scales with the path speed and with $K_t^{-1}$: max 2 cm at $t \approx 10.4$ s with $K_t = 100$ (≈ 8.5 cm with $K_t = 20$). It vanishes when the motion stops.
- **$J^\dagger$** first straightens the elbow in ≈ 0.5 s (null-space self-motion up to 9.8 rad/s, $xy$ error peak 1.6 mm), then tracks $x,y$ like the inverse scheme. The dexterity index goes from 0.251 to a peak of 0.515. The extended forearm is the optimum of $G=\sqrt{\det J_{xy}J_{xy}^T}$ for the radial distance imposed by the task.

### Dynamic control (robot with 5 kg payload, controllers without it)

| Controller | max $\|\mathbf e\|$ | RMS $\|\mathbf e\|$ | final $\|\mathbf e\|$ | peak $\lvert\tau\rvert$ | $\int\|\boldsymbol\tau\|^2dt$ |
|---|:-:|:-:|:-:|:-:|:-:|
| Adaptive | 1.8 cm | 4.8 mm | **2.6·10⁻⁵ m** | 72.1 N m | 4.80·10⁴ |
| Robust | **7.2 mm** | **4.3 mm** | 5.3 mm | 72.6 N m | 4.79·10⁴ |
| Task-space ID + I | 4.3 cm | 14 mm | 5.4·10⁻⁵ m | 71.6 N m | 4.82·10⁴ |
| Task-space ID, $K_I = 0$ | 8.7 cm | 58 mm | 6.1 cm | 71.8 N m | 4.64·10⁴ |

> [!TIP]
> - **Adaptive:** starts from the model without payload and learns it online. The gravity parameters converge to the true values (π̂₈ = 61.28 vs 61.31, π̂₉ = 36.78 vs 36.79) and the final error is the lowest.
> - **Robust:** smallest error during the motion, but a bounded ≈ 5 mm residual remains because of the boundary layer (ε = 0.1).
> - **Task-space ID:** without integral action the uncompensated payload leaves a constant **6.1 cm** error, mainly along $z$. With $K_I = 60I$ it is driven to **0.05 mm**.

---

## 3D visualisation

| Option | How |
|---|---|
| **Interactive (recommended)** | [**Open the live demo →**](https://salvatore202.github.io/anthropomorphic-arm-kinematics-and-control/) three.js viewer: pick a controller, overlay others as ghost arms (e.g. task-space control with and without integral action), scrub time, synchronized telemetry ($\mathbf q$, $\dot{\mathbf q}$, $\|\mathbf e\|$, $\boldsymbol\tau$ / dexterity) and metrics table. Space = play/pause. |
| Animated GIF | `python tools/make_comparison_gif.py docs/data.json docs/media/controllers_comparison.gif` |
| Re-generate data | `python tools/sim.py data/` → `python tools/metrics.py data` → `python tools/export_web.py data docs/data.json` |

The Python scripts in `tools/` are a line-by-line re-implementation of the Simulink block diagrams (same MATLAB Function code, gains, initial conditions and Euler integration) and reproduce the MATLAB scope outputs.

---

## Repository structure

```
.
├── main_1.mlx / main_1.md          # live script: parameters, references, sim() calls
├── 0 - Workspace_Setup/            # robot_params, get_kinematics, workspace, singularities
├── 1 - Velocity_and_Force_mainpulability/
├── 2 - Trajectory_Planning/
├── 3 - CLIK/                       # CLIK_inv, CLIK_transpose, CLIK_accScheme (.slx)
├── 4 - CLIK_Pseudoinverse/         # CLIK_pinv.slx
├── 5 - Dynamic_and_Control/        # adaptiveControl, robustControl, taskSpace_dynamics (.slx)
├── docs/                           # GitHub Pages root
│   ├── index.html  data.json       # interactive 3D web app
│   ├── media/controllers_comparison.gif
│   └── report/Raiola_FoRProject.pdf
├── report/                         # LaTeX source of the technical report
└── tools/                          # Python reproduction, figures, metrics, GIF
```

## Getting started

**MATLAB** (R2023b or newer; Symbolic Math Toolbox for `get_kinematics`)

1. Open the repository folder in MATLAB.
2. Run `main_1.mlx` section by section — it adds the folders to the path, generates the trajectory (`choice = "qtl"` quintic, `"ttl"` trapezoidal) sets $\mathbf q_0$ and the gains ($K_t = 100I$) and calls `sim()` on every model followed by its `plotGraphics_*` script (`plotGraphics_transpose` for the Jacobian transpose).
3. To run a single model, execute the sections up to *Initial conditions* and then e.g. `out = sim('adaptiveControl'); plotGraphics_adaptiveControl`.

**Python reproduction** (optional)

```bash
pip install numpy matplotlib pillow
python tools/sim.py data/ && python tools/metrics.py && python tools/figs.py
```

**Report**: `cd report && latexmk -pdf Raiola_FoRProject.tex`

## Deploy the web app on GitHub Pages

1. Commit the `docs/` folder (it already contains `index.html` and `data.json`).
2. *Settings → Pages → Build and deployment → Source: Deploy from a branch*, branch `main`, folder **`/docs`**.
3. After the first build the app is served at `https://<user>.github.io/<repo>/`; update the badge links above if the repository name differs.

> [!IMPORTANT]
> `index.html` loads `data.json` with `fetch()`, so open it through a web server (GitHub Pages, or `python -m http.server` inside `docs/`), not by double-clicking the file.

---

<div align="center">
<sub>Salvatore Raiola · Università degli Studi di Napoli Federico II · Reference text: B. Siciliano, L. Sciavicco, L. Villani, G. Oriolo, <i>Robotics: Modelling, Planning and Control</i>, Springer.</sub>
</div>
