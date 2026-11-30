function update_results_panel(app)

delta_rad = app.userdata.DeltaInput;
beta_rad = app.userdata.BetaInput;

[ay_point, N_point] = YM2(beta_rad, delta_rad, app);

% Interpolate Control and Stability from the YMD matrix
N_beta_matrix = app.userdata.N_beta_matrix;
N_delta_matrix = app.userdata.N_delta_matrix;
beta_vector = app.userdata.grid_beta;
delta_vector = app.userdata.grid_delta;

% Clamp query angles to grid bounds so interp2 never returns NaN
delta_q = min(max(delta_rad, min(delta_vector)), max(delta_vector));
beta_q  = min(max(beta_rad,  min(beta_vector)),  max(beta_vector));

Nbeta_val  = interp2(delta_vector, beta_vector, N_beta_matrix, delta_q, beta_q, 'linear');
Ndelta_val = interp2(delta_vector, beta_vector, N_delta_matrix, delta_q, beta_q, 'linear');

% Update text fields in the UI
app.Nbeta.Text = sprintf('Stability: %.2f Nm/°', Nbeta_val);
app.Ndelta.Text = sprintf('Control: %.2f Nm/°', Ndelta_val);

app.userdata.Nbeta_val = Nbeta_val;
app.userdata.Ndelta_val = Ndelta_val;

% Plot the highlight point on the graph
hold(app.axes4, 'on');

% Delete previous point (if a valid one is already drawn)
if isfield(app.userdata, 'highlight_point') && all(isvalid(app.userdata.highlight_point))
    delete(app.userdata.highlight_point);
end

% Draw the new marker and store its handle
h_point = plot(app.axes4, ay_point, N_point, 'o', ...
    'MarkerSize', 8, ...
    'MarkerFaceColor', 'r', ...
    'MarkerEdgeColor', 'k', ...
    'LineWidth', 1.5, ...
    'DisplayName', 'Point of interest');

app.userdata.highlight_point = h_point;

end
