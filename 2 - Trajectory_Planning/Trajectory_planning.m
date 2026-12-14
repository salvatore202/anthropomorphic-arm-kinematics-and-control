

%% ______________________ 1. IMPOSTAZIONI _________________________________

% Posizione relativa dei due virtual knots nel primo e ultimo intervallo della spline
END_VIRTUAL_RATIO = 0.35; 

% Campioni per la discretizzazione e la diagnostica geometrica
N_LINE_PLOT      = 30;
N_SPLINE_SEGMENT = 30;
N_CIRCLE_PLOT    = 100;



%% ______________ 3. PRIMITIVA 1: RETTA (P1 -> P2) ________________________

L_line = norm(P2 - P1);
t_line = (P2 - P1) / L_line; % Vettore tangente unitario
a_line = zeros(3,1);        % Vettore curvatura retta (nullo)

sigma_line = linspace(0, L_line, N_LINE_PLOT);
P_line     = P1 + t_line * sigma_line;
dP_line    = repmat(t_line, 1, N_LINE_PLOT);
ddP_line   = zeros(3, N_LINE_PLOT);



%% ________ 4. PRIMITIVA 3: CERCHIO 3D (P10 -> P11 -> P12) ________________

[circleCenter, R_circle, R_plane, theta0, circleDirection, deltaTheta] = ...
    circleThroughThreePoints(P10, P11, P12);

L_circle = R_circle * deltaTheta; % Lunghezza d'arco dell'arco circolare

% Condizioni geometriche del cerchio nel punto d'ingresso P10 (rispetto a sigma_circle)
t_circle_P10 = R_plane * [circleDirection * (-sin(theta0)); ...
                          circleDirection * cos(theta0); ...
                          0];

a_circle_P10 = R_plane * [-cos(theta0) / R_circle; ...
                          -sin(theta0) / R_circle; ...
                           0];

sigma_circle = linspace(0, L_circle, N_CIRCLE_PLOT);
theta_circle = theta0 + circleDirection * sigma_circle / R_circle;

P_circle = circleCenter + R_plane * [R_circle * cos(theta_circle); ...
                                     R_circle * sin(theta_circle); ...
                                     zeros(1, N_CIRCLE_PLOT)];

dP_circle = R_plane * [circleDirection * (-sin(theta_circle)); ...
                       circleDirection * cos(theta_circle); ...
                       zeros(1, N_CIRCLE_PLOT)];

ddP_circle = R_plane * [-cos(theta_circle) / R_circle; ...
                        -sin(theta_circle) / R_circle; ...
                         zeros(1, N_CIRCLE_PLOT)];



%% ________ 5. PRIMITIVA 2: CUBIC SPLINE C2 CON VIRTUAL KNOTS _____________

% Risoluzione del sistema spline imponendo il raccordo C2 con retta e cerchio
[s_knots, Coeff, EndpointVirtualPoints, rcondA] = ...
    solveCubicSplineTwoVirtualKnots( ...
        SplinePoints, ...
        t_line, a_line, ...
        t_circle_P10, a_circle_P10, ...
        END_VIRTUAL_RATIO);

S_spline = s_knots(end);

[P_spline, dP_spline, ddP_spline, s_spline] = ...
    sampleCubicSpline(s_knots, Coeff, N_SPLINE_SEGMENT);



%% _____________ 6. CONCATENAZIONE PARAMETRICA GEOMETRICA _________________

S_join_P2  = L_line;
S_join_P10 = L_line + S_spline;
S_final    = L_line + S_spline + L_circle;

s_geom = [sigma_line, ...
          L_line + s_spline(2:end), ...
          L_line + S_spline + sigma_circle(2:end)];

P_geom   = [P_line,   P_spline(:,2:end),   P_circle(:,2:end)];
dP_geom  = [dP_line,  dP_spline(:,2:end),  dP_circle(:,2:end)];
ddP_geom = [ddP_line, ddP_spline(:,2:end), ddP_circle(:,2:end)];

% Calcolo della curvatura analitica kappa(s) = ||p' x p''|| / ||p'||^3
speed_param = vecnorm(dP_geom, 2, 1);
kappa_geom  = vecnorm(cross(dP_geom.', ddP_geom.', 2), 2, 2).' ./ max(speed_param.^3, eps);



%% _________ 7. VERIFICHE DI CONTINUITÀ ANALITICA C0-C1-C2 ________________

[pS0, dpS0, ddpS0] = evalCubicSpline(0, s_knots, Coeff);
[pSf, dpSf, ddpSf] = evalCubicSpline(S_spline, s_knots, Coeff);

% Giunzione P2 (Retta -> Spline)
errP2_C0 = norm(P2 - pS0);
errP2_C1 = norm(t_line - dpS0);
errP2_C2 = norm(a_line - ddpS0);

% Giunzione P10 (Spline -> Cerchio)
errP10_C0 = norm(pSf - P10);
errP10_C1 = norm(dpSf - t_circle_P10);
errP10_C2 = norm(ddpSf - a_circle_P10);

fprintf('====================================================================\n');
fprintf('         C0 - C1 - C2 CONTINUITY VERIFICATION AT JUNCTIONS          \n');
fprintf('====================================================================\n');
fprintf('JUNCTION P2 (Line -> Spline):\n');
fprintf('  Position Err     (C0) = %.3e m\n', errP2_C0);
fprintf('  Tangent Err      (C1) = %.3e\n', errP2_C1);
fprintf('  Curvature Err    (C2) = %.3e 1/m\n', errP2_C2);
fprintf('--------------------------------------------------------------------\n');
fprintf('JUNCTION P10 (Spline -> Circle):\n');
fprintf('  Position Err     (C0) = %.3e m\n', errP10_C0);
fprintf('  Tangent Err      (C1) = %.3e\n', errP10_C1);
fprintf('  Curvature Err    (C2) = %.3e 1/m\n', errP10_C2);
fprintf('====================================================================\n\n');



%% ______________ 8. TIMING LAW QUINTICA GLOBAL s(t) ______________________

if strcmp(choice, 'qtl')
    t   = 0:dt:T;
    tau = t / T;
    
    % Legge oraria quintica con s(0)=0, s(T)=S_final, v(0)=v(T)=0, a(0)=a(T)=0
    s_t   = S_final * (10*tau.^3 - 15*tau.^4 + 6*tau.^5);
    ds_t  = (S_final / T) * (30*tau.^2 - 60*tau.^3 + 30*tau.^4);
    dds_t = (S_final / T^2) * (60*tau - 180*tau.^2 + 120*tau.^3);
    
    % GRAPHICAL VISUALIZATION
    figure('Name', 'Quintic Polynomial Profile', 'Color', 'w');
    
    % 1. Posizione s(t)
    subplot(3,1,1);
    plot(t, s_t, 'b', 'LineWidth', 2); grid on;
    ylabel('s(t) [m]', 'FontWeight', 'bold');
    title('5th-Order Polynomial Trajectory Profile');
    
    % 2. Velocità ds(t)
    subplot(3,1,2);
    plot(t, ds_t, 'g', 'LineWidth', 2); grid on;
    ylabel('ds/dt [m/s]', 'FontWeight', 'bold');
    
    % 3. Accelerazione dds(t)
    subplot(3,1,3);
    plot(t, dds_t, 'r', 'LineWidth', 2); grid on;
    xlabel('Time [s]', 'FontWeight', 'bold');
    ylabel('d^2s/dt^2 [m/s^2]', 'FontWeight', 'bold');
end

if strcmp(choice, 'ttl')
    % LEGGE ORARIA TRAPEZOIDALE
    % Parametri della legge oraria
    tc = 0.5;       % Tempo di accelerazione/decelerazione [s] (deve essere <= T/2)
    
    % Calcolo dei picchi cinematici
    v_max = S_final / (T - tc); % Velocità massima di crociera
    a_max = v_max / tc;         % Accelerazione massima
    
    % Vettore tempo
    t = 0:dt:T;
    N = length(t);
    
    s_t   = zeros(1, N);
    ds_t  = zeros(1, N);
    dds_t = zeros(1, N);
    
    % Generazione del profilo a tratti
    for k = 1:N
        tk = t(k);
        if tk <= tc
            % Tratto 1: Accelerazione costante
            s_t(k)   = 0.5 * a_max * tk^2;
            ds_t(k)  = a_max * tk;
            dds_t(k) = a_max;
        elseif tk <= T - tc
            % Tratto 2: Velocità costante (Crociera)
            s_t(k)   = 0.5 * a_max * tc^2 + v_max * (tk - tc);
            ds_t(k)  = v_max;
            dds_t(k) = 0;
        else
            % Tratto 3: Decelerazione costante
            s_t(k)   = S_final - 0.5 * a_max * (T - tk)^2;
            ds_t(k)  = a_max * (T - tk);
            dds_t(k) = -a_max;
        end
    end
    
    % GRAPHICAL VISUALIZATION
    figure('Name', 'Trapezoidal Speed Profile', 'Color', 'w');
    
    % 1. Posizione s(t)
    subplot(3,1,1);
    plot(t, s_t, 'b', 'LineWidth', 2); grid on;
    ylabel('s(t) [m]', 'FontWeight', 'bold');
    title(['Trapezoidal Profile (T = ' num2str(T) 's, t_c = ' num2str(tc) 's)']);
    
    % 2. Velocità ds(t)
    subplot(3,1,2);
    plot(t, ds_t, 'g', 'LineWidth', 2); grid on;
    ylabel('ds/dt [m/s]', 'FontWeight', 'bold');
    
    % 3. Accelerazione dds(t)
    subplot(3,1,3);
    plot(t, dds_t, 'r', 'LineWidth', 2); grid on;
    xlabel('Time [s]', 'FontWeight', 'bold');
    ylabel('d^2s/dt^2 [m/s^2]', 'FontWeight', 'bold');
end



%% ____________ 9. EVALUAZIONE TRAIETTORIA NEL TEMPO ______________________

[P_time, dPds_time, ddPds2_time] = evaluateCompletePath( ...
    s_t, P1, L_line, t_line, s_knots, Coeff, ...
    circleCenter, R_circle, R_plane, theta0, circleDirection, S_spline);

% Applicazione della Regola della Catena (Chain Rule):
% p_dot(t)  = p'(s) * s_dot(t)
% p_ddot(t) = p'(s) * s_ddot(t) + p''(s) * (s_dot(t))^2
V_time = dPds_time .* ds_t;
A_time = dPds_time .* dds_t + ddPds2_time .* (ds_t.^2);



%% _______________________ 10. PLOT E GRAFICI _____________________________

% --- FIGURA 1: PERCORSO GEOMETRICO 3D ---
% figure('Name', 'Traiettoria 3D C2 Task Space', 'Color', 'w');
% plot3(P_line(1,:), P_line(2,:), P_line(3,:), 'b-', 'LineWidth', 2.5, 'DisplayName', 'Retta (P1-P2)'); hold on;
% plot3(P_spline(1,:), P_spline(2,:), P_spline(3,:), 'r-', 'LineWidth', 2.5, 'DisplayName', 'Cubic Spline C^2 (P2-P10)');
% plot3(P_circle(1,:), P_circle(2,:), P_circle(3,:), 'g-', 'LineWidth', 2.5, 'DisplayName', 'Arco Circolare (P10-P12)');
% 
% scatter3(TaskPoints(1,:), TaskPoints(2,:), TaskPoints(3,:), 60, 'k', 'filled', 'DisplayName', 'Waypoints (P1-P12)');
% scatter3(EndpointVirtualPoints(1,:), EndpointVirtualPoints(2,:), EndpointVirtualPoints(3,:), 70, 'm', 's', 'filled', 'DisplayName', 'Virtual Knots');
% 
% grid on; axis equal; box on; view(-35, 25);
% xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
% title('Percorso Geometrico Continuo C^2 nel Task Space 3D');
% legend('Location', 'northeast');
% 
% % --- FIGURA 2: CURVATURA ANALITICA GEOMETRICA ---
% figure('Name', 'Analitic Curvature Profile', 'Color', 'w');
% plot(s_geom, kappa_geom, 'k-', 'LineWidth', 2); hold on;
% xline(S_join_P2, '--b', 'P2 (Giunzione Retta-Spline)', 'LineWidth', 1.2);
% xline(S_join_P10, '--g', 'P10 (Giunzione Spline-Cerchio)', 'LineWidth', 1.2);
% grid on; xlabel('Parametro d''Arco s [m]'); ylabel('Curvatura \kappa(s) [1/m]');
% title('Continuità della Curvatura \kappa(s) lungo il percorso');
% 
% % --- FIGURA 3: ANALISI CINEMATICA TEMPORALE (POSIZIONE, VELOCITÀ, ACCELERAZIONE) ---
% figure('Name', 'Profiles for the complete trajectory.', 'Color', 'w');
% 
% % Posizione
% subplot(3, 1, 1);
% plot(t, P_time(1,:), 'r-', 'LineWidth', 1.8); hold on;
% plot(t, P_time(2,:), 'g-', 'LineWidth', 1.8);
% plot(t, P_time(3,:), 'b-', 'LineWidth', 1.8);
% grid on; ylabel('Posizione [m]');
% title('Cartesian Kinematic over time');
% legend('P_x', 'P_y', 'P_z', 'Location', 'best');
% 
% % Velocità
% subplot(3, 1, 2);
% plot(t, V_time(1,:), 'r-', 'LineWidth', 1.8); hold on;
% plot(t, V_time(2,:), 'g-', 'LineWidth', 1.8);
% plot(t, V_time(3,:), 'b-', 'LineWidth', 1.8);
% grid on; ylabel('Velocità [m/s]');
% legend('V_x', 'V_y', 'V_z', 'Location', 'best');
% 
% % Accelerazione
% subplot(3, 1, 3);
% plot(t, A_time(1,:), 'r-', 'LineWidth', 1.8); hold on;
% plot(t, A_time(2,:), 'g-', 'LineWidth', 1.8);
% plot(t, A_time(3,:), 'b-', 'LineWidth', 1.8);
% grid on; xlabel('Tempo [s]'); ylabel('Accelerazione [m/s^2]');
% legend('A_x', 'A_y', 'A_z', 'Location', 'best');

figure('Name', '3D C2 Task Space Trajectory', 'Color', 'w');
plot3(P_line(1,:), P_line(2,:), P_line(3,:), 'b-', 'LineWidth', 2.5, 'DisplayName', 'Straight Line (P1-P2)'); hold on;
plot3(P_spline(1,:), P_spline(2,:), P_spline(3,:), 'r-', 'LineWidth', 2.5, 'DisplayName', 'C^2 Cubic Spline (P2-P10)');
plot3(P_circle(1,:), P_circle(2,:), P_circle(3,:), 'g-', 'LineWidth', 2.5, 'DisplayName', 'Circular Arc (P10-P12)');
scatter3(TaskPoints(1,:), TaskPoints(2,:), TaskPoints(3,:), 60, 'k', 'filled', 'DisplayName', 'Waypoints (P1-P12)');
scatter3(EndpointVirtualPoints(1,:), EndpointVirtualPoints(2,:), EndpointVirtualPoints(3,:), 70, 'm', 's', 'filled', 'DisplayName', 'Virtual Knots');
grid on; axis equal; box on; view(-35, 25);
xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
title('3D Continuous C^2 Geometric Path in Task Space');
legend('Location', 'northeast');

% FIGURE 2: ANALYTICAL GEOMETRIC CURVATURE ---
figure('Name', 'Analytical Curvature Profile', 'Color', 'w');
plot(s_geom, kappa_geom, 'k-', 'LineWidth', 2); hold on;
xline(S_join_P2, '--b', 'P2 (Line-Spline Junction)', 'LineWidth', 1.2);
xline(S_join_P10, '--g', 'P10 (Spline-Circle Junction)', 'LineWidth', 1.2);
grid on; xlabel('Arc Parameter s [m]'); ylabel('Curvature \kappa(s) [1/m]');
title('Curvature Continuity \kappa(s) Along the Path');

% FIGURE 3: TIME KINEMATIC ANALYSIS (POSITION, VELOCITY, ACCELERATION) ---
figure('Name', 'Complete Trajectory Profiles', 'Color', 'w');

% Position
subplot(3, 1, 1);
plot(t, P_time(1,:), 'r-', 'LineWidth', 1.8); hold on;
plot(t, P_time(2,:), 'g-', 'LineWidth', 1.8);
plot(t, P_time(3,:), 'b-', 'LineWidth', 1.8);
grid on; ylabel('Position [m]');
title('Cartesian Kinematics Over Time');
legend('P_x', 'P_y', 'P_z', 'Location', 'best');

% Velocity
subplot(3, 1, 2);
plot(t, V_time(1,:), 'r-', 'LineWidth', 1.8); hold on;
plot(t, V_time(2,:), 'g-', 'LineWidth', 1.8);
plot(t, V_time(3,:), 'b-', 'LineWidth', 1.8);
grid on; ylabel('Velocity [m/s]');
legend('V_x', 'V_y', 'V_z', 'Location', 'best');

% Acceleration
subplot(3, 1, 3);
plot(t, A_time(1,:), 'r-', 'LineWidth', 1.8); hold on;
plot(t, A_time(2,:), 'g-', 'LineWidth', 1.8);
plot(t, A_time(3,:), 'b-', 'LineWidth', 1.8);
grid on; xlabel('Time [s]'); ylabel('Acceleration [m/s^2]');
legend('A_x', 'A_y', 'A_z', 'Location', 'best');



%% _______________________ FUNZIONI AUSILIARIE ___________________________

function [sK, C, virtualPoints, reciprocalCondition] = ...
    solveCubicSplineTwoVirtualKnots(KnownKnots, d0, dd0, dN, ddN, eta)

    if eta <= 0 || eta >= 1
        error('END_VIRTUAL_RATIO deve appartenere all''intervallo (0,1).');
    end

    nKnown = size(KnownKnots, 2);
    dsKnown = vecnorm(diff(KnownKnots, 1, 2), 2, 1);
    sKnown  = [0 cumsum(dsKnown)];
    
    % Inserimento dei due Virtual Knots nell'intervallo iniziale e finale
    sA = sKnown(1) + eta * (sKnown(2) - sKnown(1));
    sB = sKnown(end-1) + (1 - eta) * (sKnown(end) - sKnown(end-1));

    sK = [sKnown(1), sA, sKnown(2:end-1), sB, sKnown(end)];

    nK        = numel(sK);
    nSegments = nK - 1;
    nUnknown  = 4 * nSegments;

    knownPosition = nan(3, nK);
    knownPosition(:, 1)       = KnownKnots(:, 1);
    knownPosition(:, 3:nK-2) = KnownKnots(:, 2:end-1);
    knownPosition(:, end)     = KnownKnots(:, end);

    A = zeros(nUnknown, nUnknown);
    B = zeros(nUnknown, 3);
    row = 0;

    % Posizione iniziale
    row = row + 1;
    A(row, 1) = 1;
    B(row, :) = KnownKnots(:, 1).';

    % Posizione finale
    h = sK(end) - sK(end-1);
    idx = 4*(nSegments-1) + (1:4);
    row = row + 1;
    A(row, idx) = [1 h h^2 h^3];
    B(row, :) = KnownKnots(:, end).';

    % Continuità e Posizione ai nodi interni
    for j = 2:nK-1
        hLeft = sK(j) - sK(j-1);
        idxLeft  = 4*(j-2) + (1:4);
        idxRight = 4*(j-1) + (1:4);

        if any(isnan(knownPosition(:, j)))
            % Virtual Knot: Posizione incognita, vincolo di continuità C0
            row = row + 1;
            A(row, idxLeft) = [1 hLeft hLeft^2 hLeft^3];
            A(row, idxRight(1)) = -1;
        else
            % Via-Point reale
            row = row + 1;
            A(row, idxLeft) = [1 hLeft hLeft^2 hLeft^3];
            B(row, :) = knownPosition(:, j).';

            row = row + 1;
            A(row, idxRight(1)) = 1;
            B(row, :) = knownPosition(:, j).';
        end
    end

    % Continuità C1 ai nodi interni
    for j = 2:nK-1
        hLeft = sK(j) - sK(j-1);
        idxLeft  = 4*(j-2) + (1:4);
        idxRight = 4*(j-1) + (1:4);

        row = row + 1;
        A(row, idxLeft) = [0 1 2*hLeft 3*hLeft^2];
        A(row, idxRight(2)) = -1;
    end

    % Continuità C2 ai nodi interni
    for j = 2:nK-1
        hLeft = sK(j) - sK(j-1);
        idxLeft  = 4*(j-2) + (1:4);
        idxRight = 4*(j-1) + (1:4);

        row = row + 1;
        A(row, idxLeft) = [0 0 2 6*hLeft];
        A(row, idxRight(3)) = -2;
    end

    % Condizioni al contorno al primo estremo (Derivata 1a e 2a)
    row = row + 1; A(row, 2) = 1; B(row, :) = d0.';
    row = row + 1; A(row, 3) = 2; B(row, :) = dd0.';

    % Condizioni al contorno all'ultimo estremo (Derivata 1a e 2a)
    h = sK(end) - sK(end-1);
    idx = 4*(nSegments-1) + (1:4);
    row = row + 1; A(row, idx) = [0 1 2*h 3*h^2]; B(row, :) = dN.';
    row = row + 1; A(row, idx) = [0 0 2 6*h];     B(row, :) = ddN.';

    reciprocalCondition = rcond(A);
    C = A \ B;

    [pA, ~, ~] = evalSplineSegment(C, 1, sK(2) - sK(1));
    [pB, ~, ~] = evalSplineSegment(C, nSegments-1, sK(end-1) - sK(end-2));
    virtualPoints = [pA pB];
end

function [P, dP, ddP, sSamples] = sampleCubicSpline(sK, C, nPerSegment)
    nSegments = numel(sK) - 1;
    P = []; dP = []; ddP = []; sSamples = [];

    for k = 1:nSegments
        h = sK(k+1) - sK(k);
        u = linspace(0, h, nPerSegment);
        if k > 1, u = u(2:end); end

        idx = 4*(k-1) + (1:4);
        c = C(idx, :).';

        Pk   = c(:,1) + c(:,2)*u + c(:,3)*(u.^2) + c(:,4)*(u.^3);
        dPk  = c(:,2) + 2*c(:,3)*u + 3*c(:,4)*(u.^2);
        ddPk = 2*c(:,3) + 6*c(:,4)*u;

        P        = [P Pk];
        dP       = [dP dPk];
        ddP      = [ddP ddPk];
        sSamples = [sSamples sK(k)+u];
    end
end

function [P, dP, ddP] = evalCubicSpline(sQuery, sK, C)
    sQuery = sQuery(:).';
    nQuery = numel(sQuery);
    nSegments = numel(sK) - 1;

    P = zeros(3, nQuery); dP = zeros(3, nQuery); ddP = zeros(3, nQuery);
    tolerance = 100 * eps(max(1, sK(end)));

    for i = 1:nQuery
        sq = min(max(sQuery(i), sK(1)), sK(end));
        k = find(sq <= sK(2:end) + tolerance, 1, 'first');
        if isempty(k), k = nSegments; end
        u = sq - sK(k);
        [P(:,i), dP(:,i), ddP(:,i)] = evalSplineSegment(C, k, u);
    end
end

function [p, dp, ddp] = evalSplineSegment(C, k, u)
    idx = 4*(k-1) + (1:4);
    c = C(idx, :).';
    p   = c(:,1) + c(:,2)*u + c(:,3)*u.^2 + c(:,4)*u.^3;
    dp  = c(:,2) + 2*c(:,3)*u + 3*c(:,4)*u.^2;
    ddp = 2*c(:,3) + 6*c(:,4)*u;
end

function [center, R, Rt, thetaA, direction, deltaTheta] = circleThroughThreePoints(A, B, C)
    AB = B - A; AC = C - A;
    normal = cross(AB, AC);

    if norm(normal) < 1e-12
        error('I tre punti del cerchio risultano allineati.');
    end

    ex = AB / norm(AB);
    ez = normal / norm(normal);
    ey = cross(ez, ex);
    Rt = [ex ey ez];

    bLocal = Rt.' * AB;
    cLocal = Rt.' * AC;

    M = [bLocal(1) bLocal(2); cLocal(1) cLocal(2)];
    rhs = 0.5 * [bLocal(1)^2 + bLocal(2)^2; cLocal(1)^2 + cLocal(2)^2];
    centerLocal = M \ rhs;

    center = A + Rt * [centerLocal; 0];
    R = norm(A - center);

    qA = Rt.' * (A - center); qB = Rt.' * (B - center); qC = Rt.' * (C - center);
    thetaA = atan2(qA(2), qA(1)); thetaB = atan2(qB(2), qB(1)); thetaC = atan2(qC(2), qC(1));

    deltaACccw = mod(thetaC - thetaA, 2*pi);
    deltaABccw = mod(thetaB - thetaA, 2*pi);

    if deltaABccw <= deltaACccw + 1e-12
        direction = 1; deltaTheta = deltaACccw;
    else
        direction = -1; deltaTheta = mod(thetaA - thetaC, 2*pi);
    end
end

function [P, dP, ddP] = evaluateCompletePath(s, P1, Lline, tLine, sK, C, center, R, Rt, theta0, direction, Sspline)
    s = s(:).';
    P = zeros(3, numel(s)); dP = zeros(3, numel(s)); ddP = zeros(3, numel(s));

    joinP10 = Lline + Sspline;

    idxLine   = s <= Lline;
    idxSpline = s > Lline & s <= joinP10;
    idxCircle = s > joinP10;

    % Retta
    sigma = s(idxLine);
    P(:, idxLine)  = P1 + tLine * sigma;
    dP(:, idxLine) = repmat(tLine, 1, numel(sigma));

    % Spline C2
    if any(idxSpline)
        sLocal = s(idxSpline) - Lline;
        [P(:, idxSpline), dP(:, idxSpline), ddP(:, idxSpline)] = evalCubicSpline(sLocal, sK, C);
    end

    % Cerchio 3D
    if any(idxCircle)
        sigma = s(idxCircle) - joinP10;
        theta = theta0 + direction * sigma / R;

        P(:, idxCircle)   = center + Rt * [R*cos(theta); R*sin(theta); zeros(1, numel(theta))];
        dP(:, idxCircle)  = Rt * [direction*(-sin(theta)); direction*cos(theta); zeros(1, numel(theta))];
        ddP(:, idxCircle) = Rt * [-cos(theta)/R; -sin(theta)/R; zeros(1, numel(theta))];
    end
end