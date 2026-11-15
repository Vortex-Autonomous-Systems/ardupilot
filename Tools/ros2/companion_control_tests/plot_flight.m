function summary = plot_flight(csv_path, out_dir)
% PLOT_FLIGHT  Plot a flight recorded by the companion control tests.
%
%   summary = plot_flight(csv_path, out_dir) reads the flight.csv written
%   by run.py, saves a ground track and a time history as PNG files in
%   out_dir, and returns a table with one row per scenario.
%
%   Only base MATLAB is needed.

    if nargin < 2
        out_dir = fileparts(csv_path);
    end
    if ~exist(out_dir, 'dir')
        mkdir(out_dir);
    end

    opts = detectImportOptions(csv_path, 'TextType', 'string');
    opts = setvartype(opts, 'scenario', 'string');
    data = readtable(csv_path, opts);
    data.t = data.t - data.t(1);
    data.height = -data.down;
    data.speed = sqrt(data.vn.^2 + data.ve.^2 + data.vd.^2);

    [~, name] = fileparts(fileparts(csv_path));
    scenarios = unique(data.scenario, 'stable');
    scenarios = scenarios(strlength(scenarios) > 0);

    % ---- summary per scenario -------------------------------------------
    n = numel(scenarios);
    start_s = zeros(n, 1);
    duration_s = zeros(n, 1);
    max_speed = zeros(n, 1);
    min_height = zeros(n, 1);
    max_height = zeros(n, 1);
    max_tilt_deg = zeros(n, 1);
    modes = strings(n, 1);
    for i = 1:n
        rows = data(data.scenario == scenarios(i), :);
        start_s(i) = rows.t(1);
        duration_s(i) = rows.t(end) - rows.t(1);
        max_speed(i) = max(rows.speed);
        min_height(i) = min(rows.height);
        max_height(i) = max(rows.height);
        tilt = acosd(cos(rows.roll) .* cos(rows.pitch));
        max_tilt_deg(i) = max(tilt, [], 'omitnan');
        modes(i) = strjoin(string(unique(rows.mode, 'stable'))', ' > ');
    end
    summary = table(scenarios, start_s, duration_s, max_speed, min_height, max_height, max_tilt_deg, modes, ...
        'VariableNames', {'scenario', 'start_s', 'duration_s', 'max_speed_ms', 'min_height_m', 'max_height_m', 'max_tilt_deg', 'modes'});
    writetable(summary, fullfile(out_dir, name + "_summary.csv"));

    % ---- ground track ----------------------------------------------------
    fig = figure('Visible', 'off', 'Position', [100 100 900 800]);
    use_light_theme(fig);
    hold on
    colours = lines(max(n, 1));
    for i = 1:n
        rows = data(data.scenario == scenarios(i), :);
        plot(rows.east, rows.north, 'LineWidth', 1.5, 'Color', colours(i, :));
    end
    plot(data.east(1), data.north(1), 'k^', 'MarkerFaceColor', 'k', 'MarkerSize', 8);
    hold off
    axis equal
    grid on
    xlabel('East [m]');
    ylabel('North [m]');
    title(sprintf('%s: ground track', name), 'Interpreter', 'none');
    legend([scenarios; "start"], 'Interpreter', 'none', 'Location', 'eastoutside', 'FontSize', 7);
    exportgraphics(fig, fullfile(out_dir, name + "_track.png"), 'Resolution', 130);
    close(fig);

    % ---- time history ----------------------------------------------------
    fig = figure('Visible', 'off', 'Position', [100 100 1300 950]);
    use_light_theme(fig);
    layout = tiledlayout(5, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    ax1 = nexttile;
    plot(data.t, data.height, 'LineWidth', 1.2);
    ylabel('Height [m]');
    grid on
    mark_scenarios(ax1, start_s, scenarios, true);

    ax2 = nexttile;
    plot(data.t, data.vn, data.t, data.ve, data.t, -data.vd, 'LineWidth', 1.0);
    ylabel('Velocity [m/s]');
    legend('north', 'east', 'up', 'Location', 'eastoutside');
    grid on
    mark_scenarios(ax2, start_s, scenarios, false);

    ax3 = nexttile;
    plot(data.t, rad2deg(data.roll), data.t, rad2deg(data.pitch), 'LineWidth', 1.0);
    ylabel('Attitude [deg]');
    legend('roll', 'pitch', 'Location', 'eastoutside');
    grid on
    mark_scenarios(ax3, start_s, scenarios, false);

    ax4 = nexttile;
    plot(data.t, rad2deg(data.yaw), 'LineWidth', 1.0);
    ylabel('Heading [deg]');
    grid on
    mark_scenarios(ax4, start_s, scenarios, false);

    ax5 = nexttile;
    stairs(data.t, data.mode, 'LineWidth', 1.2);
    hold on
    stairs(data.t, data.armed, 'LineWidth', 1.0);
    hold off
    ylabel('Mode / armed');
    legend('flight mode number', 'armed', 'Location', 'eastoutside');
    xlabel('Time [s]');
    grid on
    mark_scenarios(ax5, start_s, scenarios, false);

    linkaxes([ax1 ax2 ax3 ax4 ax5], 'x');
    title(layout, sprintf('%s: flight under companion control', name), 'Interpreter', 'none');
    exportgraphics(fig, fullfile(out_dir, name + "_history.png"), 'Resolution', 130);
    close(fig);
end

function mark_scenarios(ax, start_s, scenarios, with_labels)
% draw a line where each scenario starts
    limits = ylim(ax);
    hold(ax, 'on');
    for i = 1:numel(start_s)
        line(ax, [start_s(i) start_s(i)], limits, 'Color', [0.6 0.6 0.6], 'LineStyle', ':', 'HandleVisibility', 'off');
        if with_labels
            text(ax, start_s(i), limits(2), " " + scenarios(i), 'Rotation', 90, 'FontSize', 6, ...
                'Interpreter', 'none', 'VerticalAlignment', 'top', 'HorizontalAlignment', 'right', ...
                'Clipping', 'on');
        end
    end
    hold(ax, 'off');
    ylim(ax, limits);
end

function use_light_theme(fig)
% the figures are saved for reports, so they are light whatever the desktop theme is
    try
        theme(fig, 'light');
    catch
        set(fig, 'Color', 'w');
    end
end
