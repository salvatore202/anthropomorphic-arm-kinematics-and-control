%% --- 1. Data Extraction from Workspace ---
% Simulink saves variables inside the 'out' object in Timeseries format
t_out = out.taskSpaceCtrl_q.Time;

% Use squeeze to remove 3D singleton dimensions added by Simulink
% and transpose if needed to obtain [Time x Components] matrices
q    = squeeze(out.taskSpaceCtrl_q.Data)';
qdot = squeeze(out.taskSpaceCtrl_qdot.Data)';
tau  = squeeze(out.taskSpaceCtrl_tau.Data)';
e    = squeeze(out.taskSpaceCtrl_e.Data)';
edot = squeeze(out.taskSpaceCtrl_edot.Data)';

% Ensure time runs along the rows (checked against t_out)
N_t = length(t_out);
if size(q, 1) ~= N_t,    q    = q';    end
if size(qdot, 1) ~= N_t, qdot = qdot'; end
if size(tau, 1) ~= N_t,  tau  = tau';  end
if size(e, 1) ~= N_t,    e    = e';    end
if size(edot, 1) ~= N_t, edot = edot'; end

% Compute error and error derivative norms row-wise
e_norm    = vecnorm(e, 2, 2);
edot_norm = vecnorm(edot, 2, 2);

% Dynamic joint legends (works for any DOF count)
n_joints = size(q, 2);
leg_q    = arrayfun(@(i) sprintf('$q_%d$', i), 1:n_joints, 'UniformOutput', false);
leg_qdot = arrayfun(@(i) sprintf('$\\dot{q}_%d$', i), 1:n_joints, 'UniformOutput', false);
leg_tau  = arrayfun(@(i) sprintf('$\\tau_%d$', i), 1:size(tau, 2), 'UniformOutput', false);

%% --- 2. Figure 1: Joint Positions and Velocities (q and qdot) ---
figure('Name', 'Task Space Control - Joint Positions and Velocities', 'NumberTitle', 'off');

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

%% --- 3. Figure 2: Control Torques (tau) ---
figure('Name', 'Task Space Control - Joint Torques', 'NumberTitle', 'off');

plot(t_out, tau, 'LineWidth', 1.5);
grid on;
title('Control Torques $\tau(t)$', 'Interpreter', 'latex');
xlabel('Time [s]');
ylabel('Torque [Nm]');
legend(leg_tau, 'Interpreter', 'latex', 'Location', 'best');

%% --- 4. Figure 3: Cartesian Tracking Error (Components Left, Norm Right) ---
figure('Name', 'Task Space Control - Cartesian Tracking Error (e)', 'NumberTitle', 'off');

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

%% --- 5. Figure 4: Cartesian Error Derivative (Components Left, Norm Right) ---
figure('Name', 'Task Space Control - Cartesian Error Derivative (edot)', 'NumberTitle', 'off');

% Left: Error derivative components edot(t)
subplot(1, 2, 1);
plot(t_out, edot, 'LineWidth', 1.5);
grid on;
title('Error Derivative Components $\dot{e}(t)$', 'Interpreter', 'latex');
xlabel('Time [s]');
ylabel('Error velocity [m/s]');
if size(edot, 2) == 2
    legend({'$\dot{e}_x$', '$\dot{e}_y$'}, 'Interpreter', 'latex', 'Location', 'best');
else
    legend({'$\dot{e}_x$', '$\dot{e}_y$', '$\dot{e}_z$'}, 'Interpreter', 'latex', 'Location', 'best');
end

% Right: Error Derivative Norm ||edot(t)||
subplot(1, 2, 2);
plot(t_out, edot_norm, 'm', 'LineWidth', 1.5);
grid on;
title('Error Derivative Norm $\|\dot{e}(t)\|$', 'Interpreter', 'latex');
xlabel('Time [s]');
ylabel('Norm [m/s]');
legend({'$\|\dot{e}\|$'}, 'Interpreter', 'latex', 'Location', 'best');