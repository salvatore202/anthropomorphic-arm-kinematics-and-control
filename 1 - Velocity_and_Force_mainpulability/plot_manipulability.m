function plot_manipulability(q, p, type, opts)
    arguments
        q double
        p struct
        type {mustBeMember(type, {'velocity', 'force'})}
        opts.Scale (1,1) double {mustBePositive} = 0.25
        opts.MaxRadius (1,1) double {mustBePositive} = 0.55
        opts.Theme {mustBeMember(opts.Theme, {'dark', 'light'})} = 'dark'
        opts.FloorZ (1,1) double = NaN
        opts.ShowShadow (1,1) logical = true
        opts.ShowCage (1,1) logical = true
    end

    [~, pe, J_p, ~] = get_kinematics(q, p);
    pe = pe(:);

    % SVD del Jacobiano di posizione
    [U, S, ~] = svd(J_p);
    sigma = diag(S);

    is_dark = strcmp(opts.Theme, 'dark');

    if strcmp(type, 'velocity')
        semi_axes = sigma;
        stops = [0.12 0.14 0.45;   % Deep Indigo
                 0.00 0.72 0.95;   % Electric Cyan
                 0.45 1.00 0.85];  % Neon Mint
        accent_col = [0.15, 0.85, 1.00];
        if ~is_dark, accent_col = [0.00, 0.48, 0.80]; end
        label_str  = 'Velocity Ellipsoid';
    else
        semi_axes = 1 ./ max(sigma, 1e-6);
        stops = [0.50 0.05 0.22;   % Deep Crimson
                 0.96 0.32 0.26;   % Vibrant Coral
                 1.00 0.82 0.28];  % Warm Amber
        accent_col = [1.00, 0.42, 0.32];
        if ~is_dark, accent_col = [0.85, 0.20, 0.15]; end
        label_str  = 'Force Ellipsoid';
    end

    cmap  = interp1([0, 0.5, 1], stops, linspace(0, 1, 256));
    radii = min(semi_axes * opts.Scale, opts.MaxRadius);

    % Mesh ad alta risoluzione per il guscio vetroso
    [X, Y, Z] = sphere(52);
    unit_pts  = [X(:), Y(:), Z(:)]';
    ellip_pts = U * diag(radii) * unit_pts;

    X_e = reshape(ellip_pts(1,:), size(X)) + pe(1);
    Y_e = reshape(ellip_pts(2,:), size(Y)) + pe(2);
    Z_e = reshape(ellip_pts(3,:), size(Z)) + pe(3);

    % Colore TrueColor mappato sull'estensione radiale locale
    mag      = vecnorm(ellip_pts, 2, 1);
    mag_norm = (mag - min(mag)) / max(max(mag) - min(mag), eps);
    idx_c    = max(1, min(256, round(mag_norm * 255) + 1));
    C_rgb    = reshape(cmap(idx_c, :), [size(X), 3]);

    ax  = gca;
    fig = ancestor(ax, 'figure');
    hold(ax, 'on');

    % 1. Configurazione Studio Theme (Dark / Light)
    if is_dark
        fig.Color       = [0.06, 0.08, 0.11];
        ax.Color        = [0.09, 0.11, 0.16];
        ax.XColor       = [0.72, 0.78, 0.86];
        ax.YColor       = [0.72, 0.78, 0.86];
        ax.ZColor       = [0.72, 0.78, 0.86];
        ax.GridColor    = [0.35, 0.42, 0.55];
        ax.GridAlpha    = 0.22;
        shadow_col      = [0.02, 0.03, 0.05];
        shadow_alpha    = 0.45;
        cage_alpha      = 0.22;
    else
        fig.Color       = [1.00, 1.00, 1.00];
        ax.Color        = [0.97, 0.98, 0.99];
        ax.XColor       = [0.18, 0.22, 0.28];
        ax.YColor       = [0.18, 0.22, 0.28];
        ax.ZColor       = [0.18, 0.22, 0.28];
        ax.GridColor    = [0.55, 0.60, 0.68];
        ax.GridAlpha    = 0.20;
        shadow_col      = [0.20, 0.25, 0.32];
        shadow_alpha    = 0.12;
        cage_alpha      = 0.18;
    end

    % 2. Superficie Glass traslucida
    surf(ax, X_e, Y_e, Z_e, C_rgb, ...
        'EdgeColor', 'none', ...
        'FaceAlpha', 0.20, ...
        'FaceLighting', 'gouraud', ...
        'AmbientStrength', 0.40, ...
        'DiffuseStrength', 0.65, ...
        'SpecularStrength', 0.90, ...
        'SpecularExponent', 25, ...
        'DisplayName', label_str);

    % 3. Gabbia geodetica architettonica (bassa densità per effetto CAD)
    if opts.ShowCage
        [Xc, Yc, Zc] = sphere(16);
        cage_pts = U * diag(radii) * [Xc(:), Yc(:), Zc(:)]';
        mesh(ax, reshape(cage_pts(1,:), size(Xc)) + pe(1), ...
                 reshape(cage_pts(2,:), size(Yc)) + pe(2), ...
                 reshape(cage_pts(3,:), size(Zc)) + pe(3), ...
            'FaceColor', 'none', ...
            'EdgeColor', accent_col, ...
            'EdgeAlpha', cage_alpha, ...
            'LineWidth', 0.6, ...
            'HandleVisibility', 'off');
    end

    % 4. Frecce 3D lungo gli autovettori principali (emergenti dal guscio)
    for k = 1:3
        v_pos = U(:, k) * (radii(k) * 1.18);
        v_neg = -U(:, k) * radii(k);
        % Semiasse negativo interno tratteggiato
        plot3(ax, [pe(1), pe(1)+v_neg(1)], ...
                  [pe(2), pe(2)+v_neg(2)], ...
                  [pe(3), pe(3)+v_neg(3)], ':', ...
            'Color', [accent_col, 0.55], 'LineWidth', 1.1, ...
            'HandleVisibility', 'off');
        % Semiasse positivo con punta 3D
        quiver3(ax, pe(1), pe(2), pe(3), v_pos(1), v_pos(2), v_pos(3), 0, ...
            'Color', accent_col, 'LineWidth', 1.8, 'MaxHeadSize', 0.35, ...
            'HandleVisibility', 'off');
    end

    % 5. Ombra proiettata sul piano di base (grounding spaziale)
    if opts.ShowShadow
        if ~isnan(opts.FloorZ)
            z_floor = opts.FloorZ;
        elseif strcmp(ax.ZLimMode, 'manual')
            z_floor = ax.ZLim(1) + 0.002;
        else
            z_floor = min(Z_e(:)) - 0.18;
        end
        k_hull = convhull(X_e(:), Y_e(:));
        patch(ax, X_e(k_hull), Y_e(k_hull), repmat(z_floor, size(k_hull)), shadow_col, ...
            'EdgeColor', 'none', 'FaceAlpha', shadow_alpha, 'HandleVisibility', 'off');
    end

    % 6. Nodo end-effector con effetto halo
    plot3(ax, pe(1), pe(2), pe(3), 'o', 'MarkerSize', 12, ...
        'MarkerFaceColor', accent_col, 'MarkerEdgeColor', 'none', ...
        'HandleVisibility', 'off');
    plot3(ax, pe(1), pe(2), pe(3), 'o', 'MarkerSize', 5, ...
        'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'none', ...
        'HandleVisibility', 'off');

    % 7. Illuminazione studio (singola istanza)
    if isempty(findall(ax, 'Type', 'light'))
        light(ax, 'Position', [1.5, -1.5, 2.5], 'Style', 'infinite', 'Color', [1 1 1]);
        light(ax, 'Position', [-1.5, 1.5, -1.0], 'Style', 'infinite', 'Color', [0.5 0.6 0.8]);
        lighting(ax, 'gouraud');
    end

    set(ax, 'Box', 'on', 'LineWidth', 0.8, 'FontSize', 10, 'TickDir', 'out');
    grid(ax, 'on');
    axis(ax, 'equal');
end