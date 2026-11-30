function draw_YMD(app)
    cla(app.axes4, 'reset');
    hold(app.axes4, 'on');

    % Ensure longitudinal CG rear distance b and minimum Vx are always synchronized
    app.userdata.b = app.userdata.L - app.userdata.a;
    if app.userdata.Vx < 1
        app.userdata.Vx = 1;
        if isprop(app, 'edit8')
            app.edit8.Value = '1';
        end
    end

    betas = deg2rad(-8:0.5:8);
    deltas = deg2rad(-12:0.5:12);

    % 1. Pre-allocation of 2D Matrices (Rows = Beta, Columns = Delta)
    N_matrix = zeros(length(betas), length(deltas));
    ay_matrix = zeros(length(betas), length(deltas));

    % 2. Single Calculation Loop
    for idx2 = 1:length(betas)
        beta = betas(idx2);
        
        for idx1 = 1:length(deltas)
            delta = deltas(idx1);
            
            % Calculate physics once per point
            [ay_val, N_val] = YM2(beta, delta, app);
            
            % Save result in 2D Matrix
            ay_matrix(idx2, idx1) = ay_val;
            N_matrix(idx2, idx1) = N_val;
            
            % Place text labels in the center of the plot
            % if abs(rad2deg(beta)) < 3 && abs(rad2deg(delta)) < 5     
            %     text(app.axes4, ay_val, N_val, strcat('d',num2str(rad2deg(delta)),'b',num2str(rad2deg(beta))), 'VerticalAlignment','bottom', 'HorizontalAlignment','left', 'FontSize',7);
            % end      
        end
    end

    %% 3. Drawing the Colored Isolines
    num_betas  = length(betas);
    num_deltas = length(deltas);

    % Use a unified angle scale so the colorbar matches both Beta and Delta
    angle_limits = rad2deg([min([betas, deltas]), max([betas, deltas])]);
    cmap_grid = linspace(angle_limits(1), angle_limits(2), 256);

    if exist('turbo', 'file')
        cmap_full = turbo(256);
    else
        cmap_full = jet(256);
    end
    colormap(app.axes4, cmap_full);

    cmap_beta  = interp1(cmap_grid, cmap_full, rad2deg(betas),  'linear', 'extrap');
    cmap_delta = interp1(cmap_grid, cmap_full, rad2deg(deltas), 'linear', 'extrap');

    % Drawing Beta lines (Solid)
    for idx2 = 1:num_betas
        lw = 1.2;
        if abs(betas(idx2)) < 1e-6
            lw = 2.2; % Highlight Beta = 0
        end
        plot(app.axes4, ay_matrix(idx2, :), N_matrix(idx2, :), '-', ...
            'Color', [cmap_beta(idx2, :), 0.85], 'LineWidth', lw, 'HandleVisibility', 'off');
    end

    % Drawing Delta lines (Dashed)
    for idx1 = 1:num_deltas
        lw = 1.0;
        if abs(deltas(idx1)) < 1e-6
            lw = 2.0; % Highlight Delta = 0
        end
        plot(app.axes4, ay_matrix(:, idx1), N_matrix(:, idx1), '--', ...
            'Color', [cmap_delta(idx1, :), 0.75], 'LineWidth', lw, 'HandleVisibility', 'off');
    end

    % Dummy lines for clean legend
    plot(app.axes4, NaN, NaN, 'k-',  'LineWidth', 1.5, 'DisplayName', '\beta ');
    plot(app.axes4, NaN, NaN, 'k--', 'LineWidth', 1.2, 'DisplayName', '\delta ');
    legend(app.axes4, 'Location', 'best');

    % Colorbar configuration (in degrees)
    clim(app.axes4, angle_limits);
    cb = colorbar(app.axes4);
    cb.Label.String = '\beta / \delta [°]';
    cb.Label.FontWeight = 'bold';

    %% 4. Plot Formatting
    xlabel(app.axes4, 'Lateral Acceleration [m/s^2]', 'FontWeight', 'bold');
    ylabel(app.axes4, 'Yaw Moment [Nm]', 'FontWeight', 'bold');
    grid(app.axes4, 'on');
    app.axes4.GridAlpha = 0.2;

    xline(app.axes4, 0, 'k-', 'HandleVisibility', 'off');
    yline(app.axes4, 0, 'k-', 'HandleVisibility', 'off');

    %% 5. Calculating Control and Stability
    % Calculate step distance between tested points in radians
    beta_step = betas(2) - betas(1);
    delta_step = deltas(2) - deltas(1);

    % Extract partial derivatives from the surface using gradient
    % Since columns are delta and rows are beta, output is extracted in this order:
    [dN_ddelta, dN_dbeta] = gradient(N_matrix, delta_step, beta_step);

    % 6. Save everything in app state
    app.userdata.YMD_N_matrix = N_matrix;
    app.userdata.YMD_ay_matrix = ay_matrix;
    app.userdata.N_beta_matrix = dN_dbeta .* (pi/180);
    app.userdata.N_delta_matrix = dN_ddelta .* (pi/180);
    app.userdata.grid_beta = betas;
    app.userdata.grid_delta = deltas;

    % Automatically update results panel and highlight point (also initializes Nbeta_val / Ndelta_val on startup)
    update_results_panel(app);

end
