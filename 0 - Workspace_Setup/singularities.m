function  singularities(p)
%% PARAMETERS SETUP
a2 = p.a2;
a3 = p.a3;

%% 1. SINGULARITY 1: SHOULDER SINGULARITY (Vertical Axis x = 0, y = 0)
% Occurs when the end-effector passes through the first joint axis (z0)
z_shoulder = linspace(-(a2+a3), (a2+a3), 100);
x_shoulder = zeros(size(z_shoulder));
y_shoulder = zeros(size(z_shoulder));

%% 2. SINGULARITY 2: ELBOW SINGULARITY (Outer & Inner Boundary Spheres)
% Occurs when q3 = 0 (max extension) or q3 = pi (max flexion)
[theta, phi] = meshgrid(linspace(-pi, pi, 60), linspace(-pi/2, pi/2, 60));

% Outer Boundary (q3 = 0 -> R_max = a2 + a3)
R_outer = a2 + a3;
X_outer = R_outer * cos(phi) .* cos(theta);
Y_outer = R_outer * cos(phi) .* sin(theta);
Z_outer = R_outer * sin(phi);

% Inner Boundary (q3 = pi or max flexion angle)
R_inner = abs(a2 - a3); % For a2=a3=0.5, R_inner = 0 (degenerated to origin point)
X_inner = R_inner * cos(phi) .* cos(theta);
Y_inner = R_inner * cos(phi) .* sin(theta);
Z_inner = R_inner * sin(phi);

%% 3. PLOT 3D SINGULARITIES IN WORKSPACE
figure('Name', '3D Manipulator Singularities', 'Color', 'w');
hold on; grid on; axis equal;

% Plot Shoulder Singularity Axis (Green Line)
h1 = plot3(x_shoulder, y_shoulder, z_shoulder, 'g-', 'LineWidth', 4, 'DisplayName', 'Shoulder Singularity (Axis Z0)');

% Plot Elbow Singularity Surface Outer (Red Mesh)
h2 = mesh(X_outer, Y_outer, Z_outer, 'FaceColor', 'none', 'EdgeColor', 'r', 'EdgeAlpha', 0.4, 'DisplayName', 'Elbow Singularity (Outer Boundary)');

% Plot Elbow Singularity Inner Point/Sphere (if R_inner > 0)
if R_inner > 0
    mesh(X_inner, Y_inner, Z_inner, 'FaceColor', 'none', 'EdgeColor', 'm', 'EdgeAlpha', 0.6, 'DisplayName', 'Elbow Singularity (Inner Boundary)');
else
    h3 = plot3(0, 0, 0, 'mo', 'MarkerSize', 10, 'MarkerFaceColor', 'm', 'DisplayName', 'Elbow Singularity (Origin)');
end

% Labels and View Settings
xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
title('3D Kinematic Singularities in Task Space');
legend([h1, h2], 'Location', 'northeast');
view(45, 25);
end