function workspace
%% GEOMETRIC PARAMETERS
a2 = 0.5; % Link 2 length [m]
a3 = 0.5; % Link 3 length [m]

% Joint rotation limits 
q1_range = linspace(-pi, pi, 45);
q2_range = linspace(-pi, pi, 45);
q3_range = linspace(-pi,  pi, 45);

% Pre-allocate memory for end-effector position coordinates
num_points = length(q1_range) * length(q2_range) * length(q3_range);
X = zeros(num_points, 1);
Y = zeros(num_points, 1);
Z = zeros(num_points, 1);

idx = 1;

%% WORKSPACE SAMPLING VIA DIRECT KINEMATICS
for i = 1:length(q1_range)
    q1 = q1_range(i);
    for j = 1:length(q2_range)
        q2 = q2_range(j);
        for k = 1:length(q3_range)
            q3 = q3_range(k);
            
            % Forward kinematics (End-effector position)
            X(idx) = cos(q1) * (a2*cos(q2) + a3*cos(q2 + q3));
            Y(idx) = sin(q1) * (a2*cos(q2) + a3*cos(q2 + q3));
            Z(idx) = a2*sin(q2) + a3*sin(q2 + q3);
            
            idx = idx + 1;
        end
    end
end

%% CONTINUOUS WORKSPACE ENVELOPE (3D BOUNDARY SURFACE)
% Create a 3D boundary alpha shape enclosing the set of reachable points
shp = alphaShape(X, Y, Z);

% Adjust the alpha parameter for better surface fitting (smaller = tighter wrap)
shp.Alpha = 0.2; 

%% PLOT THE REACHABLE WORKSPACE VOLUME
figure('Name', 'Reachable Workspace Envelope', 'Color', 'w');
h = plot(shp);

% Surface styling for better visualization
h.FaceColor = [0.2, 0.6, 0.8]; % Soft light blue color
h.FaceAlpha = 0.45;            % Transparency level (0 = fully transparent, 1 = opaque)
h.EdgeColor = [0.1, 0.3, 0.5]; % Dark blue edge outlines
h.EdgeAlpha = 0.3;

grid on;
axis equal;
xlabel('X [m]');
ylabel('Y [m]');
zlabel('Z [m]');
title('Reachable 3D Workspace Boundary');

% Set lighting for enhanced 3D rendering
camlight headlight;
lighting gouraud;
view(45, 30);

end