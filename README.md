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
| CLIK | Jacobian inverse, Jacobian transpose, 2nd-order (acceleration) CLIK | `3 - CLIK` |
| Redundancy | $z$ relaxed, pseudo-inverse CLIK with null-space dexterity maximisation | `4 - CLIK_Pseudoinverse` |
| Dynamic control | Adaptive (Slotine–Li), robust (boundary layer), task-space inverse dynamics + integral action | `5 - Dynamic_and_Control` |

### Robot data

| $a_2=a_3$ | $r$ | $m_i$ | $I_m$ | $B_m$ | $n_r$ | payload | $\mathbf q_0$ |
|:-:|:-:|:-:|:-:|:-:|:-:|:-:|:-:|
| 0.5 m | 0.1 m | 5 kg | 4·10⁻⁴ kg m² | 10⁻⁴ N m s/rad | 100 | 1 kg | [1, 1, −1] rad |

All Simulink models run with the fixed-step **`ode1` (forward Euler)** solver, $T_s = 1$ ms, stop time 20 s (trajectory duration $T = 18$ s; the Jacobian-transpose model runs 5 s). Torques are saturated at ±200 N m.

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
    P -->|P12| C4[CLIK_transpose.slx]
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
    L --> S["sat ±200 N m"] --> RB[("Robot<br/>B q̈ + C q̇ + F q̇ + g = τ")]
    RB -->|"q, q̇"| R
    RB -->|"q, q̇"| U["adaptive: π̂̇ = Kπ Yᵀσ<br/>robust: u(Yᵀσ), ρ̄=2, ε=0.1"]
    U --> L
```

---

## Control laws and gains (extracted from the `.slx` models)

| Scheme | Law | Gains |
|---|---|---|
| CLIK $J^{-1}$ | $\dot{\mathbf q}=J^{-1}(\dot{\mathbf y}_d+K\mathbf e)$ | $K=10I$ |
| CLIK $J^{T}$ | $\dot{\mathbf q}=J^{T}K_t\mathbf e$ (regulation to $P_{12}$) | $K_t=20I$ |
| CLIK 2nd order | $\ddot{\mathbf q}=J^{-1}(\ddot{\mathbf y}_d+K_D\dot{\mathbf e}+K_P\mathbf e-\dot J\dot{\mathbf q})$ | $K_P=50I,\ K_D=10I$ |
| CLIK $J^{\dagger}$ ($xy$) | $\dot{\mathbf q}=J^\dagger(\dot{\mathbf y}_d+K\mathbf e)+(I-J^\dagger J)\,\alpha\nabla G,\ G=\sqrt{\det JJ^T}$ | $K=5I,\ \alpha=100$ |
| Adaptive | $\boldsymbol\tau=Y\hat{\boldsymbol\pi}+K_D\boldsymbol\sigma,\ \dot{\hat{\boldsymbol\pi}}=K_\pi Y^T\boldsymbol\sigma$ | $\Lambda=10I,\ K_D=15I,\ K_\pi=200I,\ \hat{\boldsymbol\pi}_0=[0,0,0,18,5]$ |
| Robust | $\boldsymbol\tau=Y(\hat{\boldsymbol\pi}+\mathbf u)+K_D\boldsymbol\sigma$, boundary-layer $\mathbf u$ | $\Lambda=10I,\ K_D=20I,\ \bar\rho=2,\ \epsilon=0.1,\ \hat{\boldsymbol\pi}=0$ |
| Task-space ID + I | $\boldsymbol\tau=B\,J^{-1}_{\rm DLS}(\ddot{\mathbf y}_d+K_D\dot{\mathbf e}+K_P\mathbf e+K_I\!\int\!\mathbf e-\dot J\dot{\mathbf q})+\mathbf n$ | $K_P=25I,\ K_D=8I,\ K_I=10I,\ k_{\rm DLS}=0.05$ |

---

## Results

> [!NOTE]
> All runs start from $\mathbf q_0=[1,1,-1]$ rad, i.e. **1.38 m** away from the first waypoint, so every scheme must first recover a large initial error. Settling time $t_s$ = instant after which $\|\mathbf e\|$ stays below the threshold; steady-state statistics on $t\in[2,20]$ s.

### Kinematic inversion

| Scheme | $t_s$ (1 cm) | $t_s$ (1 mm) | max $\|\mathbf e\|$ ($t\ge2$) | final $\|\mathbf e\|$ | peak $\lvert\dot q\rvert$ |
|---|:-:|:-:|:-:|:-:|:-:|
| CLIK $J^{-1}$ | **0.49 s** | **0.72 s** | 5.4·10⁻⁵ m | 1.9·10⁻¹⁴ m | 83.0 rad/s |
| CLIK $J^{T}$ (regulation) | 1.74 s | 2.69 s | — | 3.9·10⁻⁶ m | **2.0 rad/s** |
| CLIK 2nd order | 0.96 s | 1.50 s | 1.3·10⁻⁴ m | 1.4·10⁻¹¹ m | 61.2 rad/s |
| CLIK $J^{\dagger}$ ($xy$) | 0.96 s | 1.42 s | 5.3·10⁻⁵ m | 3.4·10⁻¹³ m | 40.0 rad/s |

- **$J^{-1}$** is the fastest but asks for an 83 rad/s joint-velocity peak; the residual tracking error is pure Euler discretisation error.
- **2nd-order CLIK** gives the prescribed damping ($\omega_n = 7.07$ rad/s, $\zeta = 0.71$): slower, smoother — the reference generator used by the dynamic controllers.
- **$J^\dagger$** reaches the same accuracy on the relaxed $xy$ task and raises the dexterity index from 0.324 to a peak of 0.515.
- **$J^T$** is the gentlest (no inversion, no overshoot) and is used for regulation only.

### Dynamic control

| Controller | $t_s$ (1 cm) | RMS $\|\mathbf e\|$ ($t\ge2$) | final $\|\mathbf e\|$ | saturated samples | $\int\|\boldsymbol\tau\|^2dt$ | RMS $\|\boldsymbol\tau\|$ ($t\ge2$) |
|---|:-:|:-:|:-:|:-:|:-:|:-:|
| Adaptive | 11.3 s | **2.6 cm** | 2.0 mm | **3.2 %** | **7.38·10⁴** | 13.9 N m |
| Robust | 17.6 s | 2.9 cm | 9.8 mm | 3.8 % | 7.85·10⁴ | **11.8 N m** |
| Task-space ID + I | **10.4 s** | 12.3 cm | **0.11 mm** | 5.7 % | 1.07·10⁵ | 12.9 N m |

> [!TIP]
> **Adaptive** = best compromise between transient and steady-state accuracy · **Robust** = bounded ~1 cm residual (boundary layer) with the lowest steady torques · **Task-space ID + I** = longest transient (joint 2 winds up by $4\pi$ under saturation) but the integral action drives the Cartesian error to sub-millimetre.

---

## 3D visualisation

| Option | How |
|---|---|
| **Interactive (recommended)** | [**Open the live demo →**](https://salvatore202.github.io/anthropomorphic-arm-kinematics-and-control/) three.js viewer: pick a controller, overlay others as ghost arms, scrub time, synchronized telemetry ($\mathbf q$, $\dot{\mathbf q}$, $\|\mathbf e\|$, $\boldsymbol\tau$ / dexterity) and metrics table. Space = play/pause. |
| Animated GIF | `python tools/make_comparison_gif.py docs/data.json docs/media/controllers_comparison.gif` |
| Re-generate data | `python tools/sim.py data/` → `python tools/metrics.py` → `python tools/export_web.py` (writes `docs/data.json`) |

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
2. Run `main_1.mlx` section by section — it adds the folders to the path, generates the trajectory (`choice = "qtl"` quintic, `"ttl"` trapezoidal) and calls `sim()` on every model followed by its `plotGraphics_*` script.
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
