% --- 1. Data Extraction from Workspace ---
% Simulink saves variables inside the 'out' object in Timeseries format
t_out = out.CLIKinv_q.Time;

% Use squeeze to remove 3D singleton dimensions added by Simulink
% and transpose if needed to obtain [Time x Components] matrices
q          = squeeze(out.CLIKinv_q.Data)';           
qdot       = squeeze(out.CLIKinv_qdot.Data)';        
e          = squeeze(out.CLIKinv_e.Data)';           
e_norm     = squeeze(out.CLIKinv_e_norm_y.Data);    
edot       = squeeze(out.CLIKinv_edot.Data)';        
edot_norm  = squeeze(out.CLIKinv_edot_norm.Data);   

% Ensure time runs along the rows
if size(q, 1) ~= length(t)
    q = q';
    qdot = qdot';
    e = e';
    edot = edot';
end

%% --- 2. Figure 1: Joint Positions and Velocities (q and qdot) ---
figure('Name', 'Joint Positions and Velocities', 'NumberTitle', 'off');

% Subplot: Joint Positions (q)
subplot(2, 1, 1);
plot(t_out, q, 'LineWidth', 1.5);
grid on;
title('Joint Positions $q(t)$', 'Interpreter', 'latex');
xlabel('Time [s]');
ylabel('Angle [rad]');
legend({'$q_1$', '$q_2$', '$q_3$'}, 'Interpreter', 'latex', 'Location', 'best');

% Subplot: Joint Velocities (qdot)
subplot(2, 1, 2);
plot(t_out, qdot, 'LineWidth', 1.5);
grid on;
title('Joint Velocities $\dot{q}(t)$', 'Interpreter', 'latex');
xlabel('Time [s]');
ylabel('Velocity [rad/s]');
legend({'$\dot{q}_1$', '$\dot{q}_2$', '$\dot{q}_3$'}, 'Interpreter', 'latex', 'Location', 'best');

%% --- 3. Figure 2: Cartesian Tracking Error (Components Left, Norm Right) ---
figure('Name', 'Task Tracking Error (e)', 'NumberTitle', 'off');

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

%% --- 4. Figure 3: Cartesian Error Derivative (edot Left, Norm Right) ---
figure('Name', 'Cartesian Error Derivative (edot)', 'NumberTitle', 'off');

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