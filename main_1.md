
# FOUNDATIONS OF ROBOTICS \- TECHNICAL PROJECT

\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_

# 0 \- Workspace setup 

```matlab
clear; clc; close all; 
```

## Adding the utility functions
```matlab
addpath('0 - Workspace_Setup/');
```

## Robot Parameters
```matlab
p = robot_params()
```

```matlabTextOutput
p = struct with fields:
          a2: 0.5000
          a3: 0.5000
           r: 0.1000
          m1: 5
          m2: 5
          m3: 5
          g0: 9.8100
          Im: 4.0000e-04
          Bm: 1.0000e-04
          nr: 100
    mpayload: 1

```

## Denavit–Hartenberg
### Symbolic variables
```matlab
syms q1 q2 q3 real  
q = [q1; q2; q3];
```

### Kinematics
```matlab
[T_03, pe, J_p, det_J] = get_kinematics(q, p)
```
T_03 = 
 $\displaystyle \begin{array}{l} \left(\begin{array}{cccc} \cos \left(q_2 +q_3 \right)\,\cos \left(q_1 \right) & -\sin \left(q_2 +q_3 \right)\,\cos \left(q_1 \right) & \sin \left(q_1 \right) & \frac{\cos \left(q_1 \right)\,\sigma_1 }{2}\newline \cos \left(q_2 +q_3 \right)\,\sin \left(q_1 \right) & -\sin \left(q_2 +q_3 \right)\,\sin \left(q_1 \right) & -\cos \left(q_1 \right) & \frac{\sin \left(q_1 \right)\,\sigma_1 }{2}\newline \sin \left(q_2 +q_3 \right) & \cos \left(q_2 +q_3 \right) & 0 & \frac{\sin \left(q_2 +q_3 \right)}{2}+\frac{\sin \left(q_2 \right)}{2}\newline 0 & 0 & 0 & 1 \end{array}\right)\\\mathrm{}\\\textrm{where}\\\mathrm{}\\\;\;\sigma_1 =\cos \left(q_2 +q_3 \right)+\cos \left(q_2 \right)\end{array}$
 
pe = 
 $\displaystyle \left(\begin{array}{c} \frac{\cos \left(q_1 \right)\,{\left(\cos \left(q_2 +q_3 \right)+\cos \left(q_2 \right)\right)}}{2}\newline \frac{\sin \left(q_1 \right)\,{\left(\cos \left(q_2 +q_3 \right)+\cos \left(q_2 \right)\right)}}{2}\newline \frac{\sin \left(q_2 +q_3 \right)}{2}+\frac{\sin \left(q_2 \right)}{2} \end{array}\right)$
 
J_p = 
 $\displaystyle \begin{array}{l} \left(\begin{array}{ccc} -\frac{\sin \left(q_1 \right)\,\sigma_2 }{2} & -\frac{\cos \left(q_1 \right)\,\sigma_1 }{2} & -\frac{\sin \left(q_2 +q_3 \right)\,\cos \left(q_1 \right)}{2}\newline \frac{\cos \left(q_1 \right)\,\sigma_2 }{2} & -\frac{\sin \left(q_1 \right)\,\sigma_1 }{2} & -\frac{\sin \left(q_2 +q_3 \right)\,\sin \left(q_1 \right)}{2}\newline 0 & \sigma_3 +\frac{\cos \left(q_2 \right)}{2} & \sigma_3  \end{array}\right)\\\mathrm{}\\\textrm{where}\\\mathrm{}\\\;\;\sigma_1 =\sin \left(q_2 +q_3 \right)+\sin \left(q_2 \right)\\\mathrm{}\\\;\;\sigma_2 =\cos \left(q_2 +q_3 \right)+\cos \left(q_2 \right)\\\mathrm{}\\\;\;\sigma_3 =\frac{\cos \left(q_2 +q_3 \right)}{2}\end{array}$
 
det_J = 
 $\displaystyle -\frac{{\left(\cos \left(q_3 \right)+1\right)}\,{\left(\sin \left(q_2 +q_3 \right)-\sin \left(q_2 \right)\right)}}{8}$
 

###     Workspace
```matlab
 workspace()
```

```matlabTextOutput
Warning: Duplicate data points have been detected and removed.
Warning: Duplicate data points have been detected and removed.
```

![figure_0.png](./main_1_media/figure_0.png)

### Singularities representation
```matlab
singularities(p)
```

![figure_1.png](./main_1_media/figure_1.png)


# \_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_
# 1 \- Velocity and Force manipulability
## Adding the utility functions
```matlab
addpath('1 - Velocity_and_Force_mainpulability/');
```

## Ellipsoids plot
```matlab
ManEllipsoids()
```

![figure_2.png](./main_1_media/figure_2.png)

![figure_3.png](./main_1_media/figure_3.png)

![figure_4.png](./main_1_media/figure_4.png)

![figure_5.png](./main_1_media/figure_5.png)


# \_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_
# 2 \- Trajectory Planning
## Adding the utility functions
```matlab
addpath('2 - Trajectory_Planning/');
```

## Time Profile Parameters
```matlab
T  = 18.0;       % Total motion duration [s] 
dt = 0.001;      % Time sampling step [s] 
```

## Definition of the 12 points in Task Space in meters
### Straight approach segment (parallel to the X\-axis)
```matlab
P1  = [-0.35; -0.35; -0.15];    % Start of straight segment (back-left quadrant)
P2  = [ 0.25; -0.35; -0.15];    % Line-to-Spline junction (Via-Point 1, tangent [1; 0; 0])
```

### Letter 'N' in the frontal plane x = 0.48 m (traced by the C2 cubic spline)
```matlab
P3  = [ 0.48; -0.24; -0.15];    % Bottom-left vertex of the "N" (Via-Point 2)
P4  = [ 0.48; -0.24;  0.075];   % Left leg midpoint (stabilizes the vertical segment)
P5  = [ 0.48; -0.24;  0.30];    % Top-left vertex of the "N" (Via-Point 3)
P6  = [ 0.48; -0.08;  0.15];    % First intermediate point on the "N" diagonal
P7  = [ 0.48;  0.08;  0.00];    % Second intermediate point on the "N" diagonal (prevents S-shaped inflections)
P8  = [ 0.48;  0.24; -0.15];    % Bottom-right vertex of the "N" (Via-Point 4)
P9  = [ 0.48;  0.24;  0.075];   % Right leg midpoint (aligns vertical +Z tangent)
P10 = [ 0.48;  0.24;  0.30];    % Top-right vertex of the "N" / Spline-to-Circle junction
```

### Final 3D semicircle tangent to the right leg of the 'N' (R = 0.14 m)   
```matlab
P11 = [ 0.34;  0.24;  0.44]; % Circular arc apex (X-Z plane, center [0.34; 0.24; 0.30])
P12 = [ 0.20;  0.24;  0.30]; % End of circular arc / trajectory

TaskPoints   = [P1 P2 P3 P4 P5 P6 P7 P8 P9 P10 P11 P12];
SplinePoints = [P2 P3 P4 P5 P6 P7 P8 P9 P10];

choice = "qtl"; % select timing law

Trajectory_planning
```

```matlabTextOutput
====================================================================
         C0 - C1 - C2 CONTINUITY VERIFICATION AT JUNCTIONS          
====================================================================
JUNCTION P2 (Line -> Spline):
  Position Err     (C0) = 0.000e+00 m
  Tangent Err      (C1) = 2.626e-16
  Curvature Err    (C2) = 1.194e-16 1/m
--------------------------------------------------------------------
JUNCTION P10 (Spline -> Circle):
  Position Err     (C0) = 2.776e-17 m
  Tangent Err      (C1) = 3.469e-18
  Curvature Err    (C2) = 5.551e-17 1/m
====================================================================
```

![figure_6.png](./main_1_media/figure_6.png)

![figure_7.png](./main_1_media/figure_7.png)

![figure_8.png](./main_1_media/figure_8.png)

![figure_9.png](./main_1_media/figure_9.png)


# \_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_
# 3 \- CLIK
## Adding the utility functions
```matlab
addpath('3 - CLIK/');
```

## DH geometric parameters used for the Jacobian computation
```matlab
a = [0; p.a2; p.a3];
```

## Time as a column vector from a row vector
```matlab
t_sim = t(:);
```

## Desired Cartesian position
```matlab
x = P_time(1,:).';
y = P_time(2,:).';
z = P_time(3,:).';
```

## Desired Cartesian velocity
```matlab
vx = V_time(1,:).';
vy = V_time(2,:).';
vz = V_time(3,:).';
```

## Desired Cartesian acceleration
```matlab
ax = A_time(1,:).';
ay = A_time(2,:).';
az = A_time(3,:).';
```

## Matrices in the format required by Simulink's From Workspace blocks

### first column = time, subsequent columns = Cartesian signals
```matlab
yd = [t_sim, x,  y,  z ];       % desired position
yd_dot = [t_sim, vx, vy, vz];       % desired velocity
yd_dotdot  = [t_sim, ax, ay, az];       % desired acceleration
```

## gains
```matlab
Kinv = diag([10,10,10]);
Kt   = diag([20,20,20]);
KD   = diag([20,20,20])/2;
KP   = diag([50,50,50]);
```

## Initial conditions
```matlab
% q0 = [1.1903; 1.6353; -2.5593];   % zero initial error (WARNING: CHANGE, x0 was 0.10)
% q0 = [0.0; 0.0; 0.0];             % singularity
q0 = [1; 1; -1];
```

## Results plot
```matlab
out = sim('CLIK_inv');
plotGraphics()
```

![figure_10.png](./main_1_media/figure_10.png)

![figure_11.png](./main_1_media/figure_11.png)

![figure_12.png](./main_1_media/figure_12.png)

## Acceleration\-level Schemes
### Results plot
```matlab
out = sim('CLIK_accScheme');
plotGraphics_acc()
```

![figure_13.png](./main_1_media/figure_13.png)

![figure_14.png](./main_1_media/figure_14.png)

![figure_15.png](./main_1_media/figure_15.png)

![figure_16.png](./main_1_media/figure_16.png)

# \_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_
# 4 \- CLIK\_Pseudoinverse   

In this implementation, the Cartesian component associated with the end\-effector position along the z direction is relaxed.

## Adding the utility functions
```matlab
addpath('4 - CLIK_Pseudoinverse/');
```

## DH geometric parameters used for the Jacobian computation
```matlab
a2 = p.a2;
a3 = p.a3;
```

## Matrices in the format required by Simulink's From Workspace blocks

### first column = time, subsequent columns = Cartesian signals
```matlab
yd_xy     = [t_sim, x,  y ];
yd_xy_dot = [t_sim, vx, vy];
```

## gains
```matlab
Kpinv = diag([1 1])*5;
```

## Results plot
```matlab
out = sim('CLIK_pinv');
plotGraphics_pinv()
```

![figure_17.png](./main_1_media/figure_17.png)

![figure_18.png](./main_1_media/figure_18.png)

![figure_19.png](./main_1_media/figure_19.png)

# \_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_\_
# 5 \- Dynamic\_and\_Control
## Adding the utility functions
```matlab
addpath('5 - Dynamic_and_Control/');
```

## Test vectors for a 3\-DOF manipulator
```matlab
q  = [pi/6;  pi/4; -pi/3];  % Joint positions [rad] (~ 30°, 45°, -60°)
dq = [0.1;  -0.5;   0.2];   % Joint velocities [rad/s]
```

### Function call
```matlab
[M, C, g] = robot_dynamics(q, dq, p);
```

### Quick dimension check in Workspace
```matlab
disp('M dimensions:'); disp(size(M)); % Should return 3x3
```

```matlabTextOutput
M dimensions:
     3     3
```

```matlab
disp('C dimensions:'); disp(size(C)); % Should return 3x3
```

```matlabTextOutput
C dimensions:
     3     3
```

```matlab
disp('g dimensions:'); disp(size(g)); % Should return 3x1
```

```matlabTextOutput
g dimensions:
     3     1
```

## Adaptive Control
### Results plot
```matlab
out = sim('adaptiveControl');
plotGraphics_adaptiveControl()
```

![figure_20.png](./main_1_media/figure_20.png)

![figure_21.png](./main_1_media/figure_21.png)

![figure_22.png](./main_1_media/figure_22.png)

![figure_23.png](./main_1_media/figure_23.png)

## Robust Control
### Results plot
```matlab
out = sim('robustControl');
plotGraphics_robustControl()
```

![figure_24.png](./main_1_media/figure_24.png)

![figure_25.png](./main_1_media/figure_25.png)

![figure_26.png](./main_1_media/figure_26.png)

![figure_27.png](./main_1_media/figure_27.png)

## Inverse dynamics control

a task space inverse dynamics control with the adoption of an integral action to recover the steady\-state error due to the uncompensated load

### Results plot
```matlab
out = sim('taskSpace_dynamics');
plotGraphics_dynamicsControl()
```

![figure_28.png](./main_1_media/figure_28.png)

![figure_29.png](./main_1_media/figure_29.png)

![figure_30.png](./main_1_media/figure_30.png)

![figure_31.png](./main_1_media/figure_31.png)
