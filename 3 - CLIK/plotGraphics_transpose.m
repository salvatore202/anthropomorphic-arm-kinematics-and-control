%% --- 1. Data Extraction from Workspace ---
% Simulink saves variables inside the 'out' object in Timeseries format
t_out = out.clikT_q.Time;

% Use squeeze to remove 3D singleton dimensions added by Simulink
% and transpose if needed to obtain [Time x Components] matrices
q      = squeeze(out.clikT_q.Data)';
qdot   = squeeze(out.clikT_qdot.Data)';
e      = squeeze(out.clikT_e.Data)';
e_norm = squeeze(out.clikT_e_norm.Data);

% Ensure time runs along the rows (checked against t_out)
N_t = length(t_out);
if size(q, 1) ~= N_t,    q    = q';    end
if size(qdot, 1) ~= N_t, qdot = qdot'; end
if size(e, 1) ~= N_t,    e    = e';    end
e_norm = e_norm(:);

% Dynamic joint legends (works for any DOF count)
n_joints = size(q, 2);
leg_q    = arrayfun(@(i) sprintf('$q_%d$', i), 1:n_joints, 'UniformOutput', false);
leg_qdot = arrayfun(@(i) sprintf('$\\dot{q}_%d$', i), 1:n_joints, 'UniformOutput', false);

%% --- 2. Figure 1: Joint Positions and Velocities (q and qdot) ---
figure('Name', 'Transpose CLIK - Joint Positions and Velocities', 'NumberTitle', 'off');

% Subplot: Joint Positions (q)
subplot(2, 1, 1);
plot(t_out, q, 'LineWidth', 1.5);
grid on;
title('Joint Positions $q(t)$', 'Interpreter', 'latex');
xlabel('Time [s]');
ylabel('Angle [rad]');
legend(leg_q, 'Interpreter', 'latex', 'Location', 'best');

% Subplot: Joint Velocities (qdot)
subplot(2, 1, 2);
plot(t_out, qdot, 'LineWidth', 1.5);
grid on;
title('Joint Velocities $\dot{q}(t)$', 'Interpreter', 'latex');
xlabel('Time [s]');
ylabel('Velocity [rad/s]');
legend(leg_qdot, 'Interpreter', 'latex', 'Location', 'best');

%% --- 3. Figure 2: Cartesian Tracking Error (Components Left, Norm Right) ---
figure('Name', 'Transpose CLIK - Cartesian Tracking Error (e)', 'NumberTitle', 'off');

% Left: Error components e(t)
subplot(1, 2, 1);
plot(t_out, e, 'LineWidth', 1.5);
grid on;
title('Error Components $e(t)$', 'Interpreter', 'latex');
xlabel('Time [s]');
ylabel('Error [m]');
if size(e, 2) == 2
    legend({'$e_x$', '$e_y$'}, 'Interpreter', 'latex', 'Location', 'best');
else
    legend({'$e_x$', '$e_y$', '$e_z$'}, 'Interpreter', 'latex', 'Location', 'best');
end

% Right: Error Norm ||e(t)||
subplot(1, 2, 2);
plot(t_out, e_norm, 'r', 'LineWidth', 1.5);
grid on;
title('Error Norm $\|e(t)\|$', 'Interpreter', 'latex');
xlabel('Time [s]');
ylabel('Norm [m]');
legend({'$\|e\|$'}, 'Interpreter', 'latex', 'Location', 'best');