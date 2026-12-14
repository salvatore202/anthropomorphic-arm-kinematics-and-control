%% --- 1. Data Extraction from Workspace ---
% Simulink saves variables inside the 'out' object in Timeseries format
t_out = out.clik_pinv_q.Time;

% Use squeeze to remove 3D singleton dimensions added by Simulink
% and transpose if needed to obtain [Time x Components] matrices
q            = squeeze(out.clik_pinv_q.Data)';
qdot         = squeeze(out.clik_pinv_qdot.Data)';
selfmovement = squeeze(out.clik_pinv_selfmovement.Data)';
qndot        = squeeze(out.clik_pinv_qndot.Data)';
e            = squeeze(out.clik_pinv_e.Data)';
e_norm       = squeeze(out.clik_pinv_enorm.Data);

% Ensure time runs along the rows (checked against t_out)
N_t = length(t_out);
if size(q, 1) ~= N_t,            q            = q';            end
if size(qdot, 1) ~= N_t,         qdot         = qdot';         end
if size(selfmovement, 1) ~= N_t, selfmovement = selfmovement'; end
if size(qndot, 1) ~= N_t,        qndot        = qndot';        end
if size(e, 1) ~= N_t,            e            = e';            end
e_norm = e_norm(:);

% Dynamic joint legends (works for both 3-DOF and redundant robots)
n_joints      = size(q, 2);
leg_q         = arrayfun(@(i) sprintf('$q_%d$', i), 1:n_joints, 'UniformOutput', false);
leg_qdot      = arrayfun(@(i) sprintf('$\\dot{q}_%d$', i), 1:n_joints, 'UniformOutput', false);
leg_self      = arrayfun(@(i) sprintf('$(I - J^\\dagger J)\\dot{q}_{0,%d}$', i), 1:size(selfmovement, 2), 'UniformOutput', false);
leg_qndot     = arrayfun(@(i) sprintf('$\\dot{q}_{0,%d}$', i), 1:size(qndot, 2), 'UniformOutput', false);

%% --- 2. Figure 1: Joint Positions and Velocities (q and qdot) ---
figure('Name', 'Pseudoinverse CLIK - Joint Positions and Velocities', 'NumberTitle', 'off');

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

%% --- 3. Figure 2: Null-Space Self-Motion and Secondary Task Velocity ---
figure('Name', 'Pseudoinverse CLIK - Null-Space Motion', 'NumberTitle', 'off');

% Top: Projected null-space velocity (self-motion)
subplot(2, 1, 1);
plot(t_out, selfmovement, 'LineWidth', 1.5);
grid on;
title('Null-Space Self-Motion $(I - J^\dagger J)\dot{q}_0(t)$', 'Interpreter', 'latex');
xlabel('Time [s]');
ylabel('Velocity [rad/s]');
legend(leg_self, 'Interpreter', 'latex', 'Location', 'best');

% Bottom: Secondary task joint velocity (qndot)
subplot(2, 1, 2);
plot(t_out, qndot, 'LineWidth', 1.5);
grid on;
title('Secondary Task Velocity $\dot{q}_0(t)$', 'Interpreter', 'latex');
xlabel('Time [s]');
ylabel('Velocity [rad/s]');
legend(leg_qndot, 'Interpreter', 'latex', 'Location', 'best');

%% --- 4. Figure 3: Cartesian Tracking Error (Components Left, Norm Right) ---
figure('Name', 'Pseudoinverse CLIK - Task Tracking Error (e)', 'NumberTitle', 'off');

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