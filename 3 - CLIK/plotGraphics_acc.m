%% --- 1. Data Extraction from Workspace ---
% Simulink saves variables inside the 'out' object in Timeseries format
t_out = out.clik_II_q.Time;

% Use squeeze to remove 3D singleton dimensions added by Simulink
% and transpose if needed to obtain [Time x Components] matrices
q          = squeeze(out.clik_II_q.Data)';
qdot       = squeeze(out.clik_II_qdot.Data)';
qddot      = squeeze(out.clik_II_qddot.Data)';
e          = squeeze(out.clik_II_e.Data)';
edot       = squeeze(out.clik_II_edot.Data)';
eddot      = squeeze(out.clik_II_eddot.Data)';
e_norm     = squeeze(out.clik_II_e_norm.Data);
edot_norm  = squeeze(out.clik_II_edot_norm.Data);
eddot_norm = squeeze(out.clik_II_eddot_norm.Data);

% Ensure time runs along the rows (checked against t_out)
N_t = length(t_out);
if size(q, 1) ~= N_t,     q     = q';     end
if size(qdot, 1) ~= N_t,  qdot  = qdot';  end
if size(qddot, 1) ~= N_t, qddot = qddot'; end
if size(e, 1) ~= N_t,     e     = e';     end
if size(edot, 1) ~= N_t,  edot  = edot';  end
if size(eddot, 1) ~= N_t, eddot = eddot'; end
e_norm     = e_norm(:);
edot_norm  = edot_norm(:);
eddot_norm = eddot_norm(:);

% Dynamic joint legends (works for any DOF count)
n_joints  = size(q, 2);
leg_q     = arrayfun(@(i) sprintf('$q_%d$', i), 1:n_joints, 'UniformOutput', false);
leg_qdot  = arrayfun(@(i) sprintf('$\\dot{q}_%d$', i), 1:n_joints, 'UniformOutput', false);
leg_qddot = arrayfun(@(i) sprintf('$\\ddot{q}_%d$', i), 1:size(qddot, 2), 'UniformOutput', false);

%% --- 2. Figure 1: Joint Positions, Velocities, and Accelerations (q, qdot, qddot) ---
figure('Name', 'Second-Order CLIK - Joint Kinematics', 'NumberTitle', 'off');

% Subplot: Joint Positions (q)
subplot(3, 1, 1);
plot(t_out, q, 'LineWidth', 1.5);
grid on;
title('Joint Positions $q(t)$', 'Interpreter', 'latex');
xlabel('Time [s]');
ylabel('Angle [rad]');
legend(leg_q, 'Interpreter', 'latex', 'Location', 'best');

% Subplot: Joint Velocities (qdot)
subplot(3, 1, 2);
plot(t_out, qdot, 'LineWidth', 1.5);
grid on;
title('Joint Velocities $\dot{q}(t)$', 'Interpreter', 'latex');
xlabel('Time [s]');
ylabel('Velocity [rad/s]');
legend(leg_qdot, 'Interpreter', 'latex', 'Location', 'best');

% Subplot: Joint Accelerations (qddot)
subplot(3, 1, 3);
plot(t_out, qddot, 'LineWidth', 1.5);
grid on;
title('Joint Accelerations $\ddot{q}(t)$', 'Interpreter', 'latex');
xlabel('Time [s]');
ylabel('Acceleration [rad/s$^2$]', 'Interpreter', 'latex');
legend(leg_qddot, 'Interpreter', 'latex', 'Location', 'best');

%% --- 3. Figure 2: Cartesian Tracking Error (Components Left, Norm Right) ---
figure('Name', 'Second-Order CLIK - Cartesian Tracking Error (e)', 'NumberTitle', 'off');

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

%% --- 4. Figure 3: Cartesian Error Derivative (Components Left, Norm Right) ---
figure('Name', 'Second-Order CLIK - Cartesian Error Derivative (edot)', 'NumberTitle', 'off');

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

%% --- 5. Figure 4: Cartesian Error Second Derivative (Components Left, Norm Right) ---
figure('Name', 'Second-Order CLIK - Cartesian Error Second Derivative (eddot)', 'NumberTitle', 'off');

% Left: Error second derivative components eddot(t)
subplot(1, 2, 1);
plot(t_out, eddot, 'LineWidth', 1.5);
grid on;
title('Error Second Derivative Components $\ddot{e}(t)$', 'Interpreter', 'latex');
xlabel('Time [s]');
ylabel('Error acceleration [m/s$^2$]', 'Interpreter', 'latex');
if size(eddot, 2) == 2
    legend({'$\ddot{e}_x$', '$\ddot{e}_y$'}, 'Interpreter', 'latex', 'Location', 'best');
else
    legend({'$\ddot{e}_x$', '$\ddot{e}_y$', '$\ddot{e}_z$'}, 'Interpreter', 'latex', 'Location', 'best');
end

% Right: Error Second Derivative Norm ||eddot(t)||
subplot(1, 2, 2);
plot(t_out, eddot_norm, 'k', 'LineWidth', 1.5);
grid on;
title('Error Second Derivative Norm $\|\ddot{e}(t)\|$', 'Interpreter', 'latex');
xlabel('Time [s]');
ylabel('Norm [m/s$^2$]', 'Interpreter', 'latex');
legend({'$\|\ddot{e}\|$'}, 'Interpreter', 'latex', 'Location', 'best');