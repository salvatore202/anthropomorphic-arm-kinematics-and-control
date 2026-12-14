%% 1. INITIALIZATION & PARAMETERS SETUP
clearvars -except p; close all; clc;

p = robot_params();
a2 = p.a2;
a3 = p.a3;
a1 = 0;
if isfield(p, 'a1')
    a1 = p.a1;
end

% 12 configurazioni rappresentative nello spazio di lavoro 3D [q1, q2, q3] (rad)
q_samples = [
    % 1-4: Zone ad alta destrezza / manipolabilità isotropa
     0,       pi/4,   -pi/2;       % Gomito alto standard
     0,      -pi/6,    pi/2;       % Gomito basso
     pi/3,    pi/6,   -pi/2;       % Rotazione base q1 (invarianza volume)
    -pi/4,    pi/3,   -pi/2;       % Quadrante negativo, quota elevata

    % 5-8: Distribuzione intermedia nel workspace
     pi/6,    pi/4,   -pi/3;       % Estensione medio-alta
    -pi/3,    0,      -pi/3;       % Braccio orizzontale
     2*pi/3,  pi/6,   -2*pi/3;     % Posa raccolta verso z0
    -2*pi/3, -pi/6,    2*pi/3;     % Semispazio inferiore, posa raccolta

    % 9-12: Intorni delle singolarità
     0,       pi/6,    0.15;       % Quasi singolarità gomito esteso
     pi/2,   -pi/6,   -0.15;       % Quasi singolarità gomito esteso (laterale)
     0,       pi/4,    pi/2 - 0.15;% Quasi singolarità di spalla (polso vicino a z0)
    -pi/2,    pi/3,   -pi + 0.20   % Quasi singolarità gomito ripiegato
];

nConfig = size(q_samples, 1);

%% 2. PRE-CALCOLO CINEMATICA, SVD E SCALING CALIBRATO
results(nConfig) = struct();
max_sv_per_cfg = zeros(nConfig, 1);
max_sf_per_cfg = zeros(nConfig, 1);

for i = 1:nConfig
    q = q_samples(i, :);
    [p0, p1, p2, p3] = forward_kinematics(q, a1, a2, a3);
    J = jacobian_matrix(q, a1, a2, a3);
    
    [U, S, ~] = svd(J);
    sigma_v = diag(S);
    sigma_f = 1 ./ sigma_v;
    
    results(i).q       = q;
    results(i).pts     = [p0, p1, p2, p3];
    results(i).U       = U;
    results(i).sigma_v = sigma_v;
    results(i).sigma_f = sigma_f;
    results(i).w       = prod(sigma_v);
    results(i).cond    = sigma_v(1) / sigma_v(end);
    
    max_sv_per_cfg(i) = max(sigma_v);
    max_sf_per_cfg(i) = max(sigma_f);
end

% Velocità: scala sul massimo globale (i valori singolari di J sono limitati)
scaleVel = 0.45 / max(max_sv_per_cfg);

% Forza: scala sulla mediana per non schiacciare le configurazioni destre;
% gli assi > max_cap nelle quasi-singolarità vengono saturati solo graficamente
scaleFor = 0.40 / median(max_sf_per_cfg);
max_cap  = 0.75; % [m] raggio massimo disegnato a schermo

ws_lim = [-1.15, 1.15];
z_lim  = [a1 - 1.15, a1 + 1.15];

%% 3. GENERAZIONE FIGURE (2 PAGINE DA 6 CONFIGURAZIONI)
groups = {1:6, 7:12};
group_names = {'Dexterity & Workspace', 'Intermediate & Near-Singularity'};

for g = 1:numel(groups)
    idx_list = groups{g};
    
    % --- FIGURA VELOCITA' ---
    figV = figure('Name', sprintf('Velocity Ellipsoids - %s', group_names{g}), ...
                  'Color', 'w', 'WindowState', 'maximized');
    tV = tiledlayout(figV, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tV, sprintf('Velocity Manipulability Ellipsoids (%s) | Scale: %.2f m/(m/s)', ...
          group_names{g}, scaleVel), 'FontSize', 13, 'FontWeight', 'bold');
    
    % --- FIGURA FORZA ---
    figF = figure('Name', sprintf('Force Ellipsoids - %s', group_names{g}), ...
                  'Color', 'w', 'WindowState', 'maximized');
    tF = tiledlayout(figF, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tF, sprintf('Force Manipulability Ellipsoids (%s) | Scale: %.3f m/N (Visual cap: %.2f m)', ...
          group_names{g}, scaleFor, max_cap), 'FontSize', 13, 'FontWeight', 'bold');
    
    for idx = idx_list
        res = results(idx);
        
        axV = nexttile(tV);
        render_ellipsoid_tile(axV, idx, res, res.sigma_v, scaleVel, max_cap, ...
                              [0.15, 0.45, 0.85], ws_lim, z_lim);
        
        axF = nexttile(tF);
        render_ellipsoid_tile(axF, idx, res, res.sigma_f, scaleFor, max_cap, ...
                              [0.85, 0.25, 0.15], ws_lim, z_lim);
    end
end

%% ======================= FUNZIONI LOCALI =======================
function render_ellipsoid_tile(ax, idx, res, semi_axes, scale, max_cap, color_rgb, ws_lim, z_lim)
    hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
    
    pts = res.pts;
    p3  = pts(:, end);
    U   = res.U;
    
    % Applica saturazione visiva preservando esatte direzioni principali U
    raw_radii  = semi_axes * scale;
    plot_radii = min(raw_radii, max_cap);
    is_capped  = any(raw_radii > max_cap);
    
    % 1. Struttura cinematico-geometrica del manipolatore
    plot3(ax, [0 0], [0 0], [z_lim(1) pts(3,2)], '--', 'Color', [0.6 0.6 0.6], 'LineWidth', 1);
    plot3(ax, pts(1,:), pts(2,:), pts(3,:), '-o', 'Color', [0.15 0.15 0.15], ...
          'LineWidth', 2.5, 'MarkerSize', 6, 'MarkerFaceColor', [0.2 0.2 0.2]);
    plot3(ax, pts(1,1), pts(2,1), pts(3,1), 's', 'MarkerSize', 9, ...
          'MarkerFaceColor', 'k', 'MarkerEdgeColor', 'k');
    plot3(ax, p3(1), p3(2), p3(3), 'p', 'MarkerSize', 11, ...
          'MarkerFaceColor', [0.1 0.75 0.2], 'MarkerEdgeColor', 'k');
    
    % 2. Superficie ellissoide
    [xs, ys, zs] = sphere(36);
    unitPts = [xs(:)'; ys(:)'; zs(:)'];
    ellip = U * diag(plot_radii) * unitPts;
    
    X = p3(1) + reshape(ellip(1,:), size(xs));
    Y = p3(2) + reshape(ellip(2,:), size(ys));
    Z = p3(3) + reshape(ellip(3,:), size(zs));
    
    surf(ax, X, Y, Z, 'FaceColor', color_rgb, 'FaceAlpha', 0.35, ...
         'EdgeColor', 'none', 'FaceLighting', 'gouraud');
     
    % 3. Semiassi principali (direzioni u_i)
    for k = 1:3
        vec = U(:, k) * plot_radii(k);
        plot3(ax, [p3(1)-vec(1), p3(1)+vec(1)], ...
                  [p3(2)-vec(2), p3(2)+vec(2)], ...
                  [p3(3)-vec(3), p3(3)+vec(3)], ...
                  '-', 'Color', color_rgb * 0.6, 'LineWidth', 1.6);
    end
    
    % 4. Illuminazione, limiti e annotazioni
    camlight(ax, 'headlight');
    material(ax, 'dull');
    axis(ax, 'equal');
    xlim(ax, ws_lim); ylim(ax, ws_lim); zlim(ax, z_lim);
    view(ax, 135, 25);
    
    q = res.q;
    cap_tag = '';
    if is_capped
        cap_tag = ' [CAPPED]';
    end
    
    title(ax, {sprintf('\\bfConfig %d\\rm: q = [%.2f, %.2f, %.2f] rad%s', idx, q(1), q(2), q(3), cap_tag), ...
               sprintf('w = %.3f | \\kappa(J) = %.2f | \\sigma = [%.2f, %.2f, %.2f]', ...
               res.w, res.cond, semi_axes(1), semi_axes(2), semi_axes(3))}, ...
          'FontSize', 9.5);
    xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
end

function [p0, p1, p2, p3] = forward_kinematics(q, a1, a2, a3)
    q1 = q(1); q2 = q(2); q3 = q(3);
    c1 = cos(q1); s1 = sin(q1);
    c2 = cos(q2); s2 = sin(q2);
    c23 = cos(q2 + q3); s23 = sin(q2 + q3);
    
    p0 = [0; 0; 0];
    p1 = [0; 0; a1];
    p2 = p1 + a2 * [c1*c2; s1*c2; s2];
    p3 = p1 + [c1*(a2*c2 + a3*c23); s1*(a2*c2 + a3*c23); a2*s2 + a3*s23];
end

function J = jacobian_matrix(q, ~, a2, a3)
    q1 = q(1); q2 = q(2); q3 = q(3);
    c1 = cos(q1); s1 = sin(q1);
    c2 = cos(q2); s2 = sin(q2);
    c23 = cos(q2 + q3); s23 = sin(q2 + q3);
    
    r = a2*c2 + a3*c23;
    J = [-s1*r,  c1*(-a2*s2 - a3*s23),  c1*(-a3*s23);
          c1*r,  s1*(-a2*s2 - a3*s23),  s1*(-a3*s23);
             0,      a2*c2 + a3*c23,        a3*c23];
end