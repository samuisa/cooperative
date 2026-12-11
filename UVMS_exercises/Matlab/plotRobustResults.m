function plotRobustResults(simLog)
    if nargin < 1
        load('simLog.mat', 'simLog');
    end

    t = simLog.time;

    % Istanti di cambio azione
    idx_landing  = find(simLog.action == "landing",  1, 'first');
    idx_grasping = find(simLog.action == "grasping", 1, 'first');

    t_landing  = NaN; if ~isempty(idx_landing),  t_landing  = t(idx_landing);  end
    t_grasping = NaN; if ~isempty(idx_grasping), t_grasping = t(idx_grasping); end

    % =====================================================================
    % 1. TUTTE LE FUNZIONI DI ATTIVAZIONE + LINEE VERTICALI CAMBIO AZIONE
    % =====================================================================
    figure('Name', '1 - Task Activation Functions', 'Color', 'w', 'Position', [80, 80, 1200, 620]);

    ax = subplot(2, 1, 1); hold on; grid on;
    plot(t, simLog.act_alt_min,     'r-',  'LineWidth', 1.8, 'DisplayName', 'Altitude Min (Safe Nav)');
    plot(t, simLog.act_orientation, 'b-',  'LineWidth', 1.6, 'DisplayName', 'Vehicle Orientation (Safe Nav)');
    plot(t, simLog.act_position,    'g-',  'LineWidth', 1.6, 'DisplayName', 'Vehicle Position (Safe Nav)');
    addActionMarkers(t_landing, t_grasping, true);
    ylim([-0.08, 1.15]);
    ylabel('Activation [0, 1]', 'FontWeight', 'bold');
    title('All Task Activation Functions — Safe Navigation Tasks');
    styleLegend(legend('Location', 'northoutside', 'Orientation', 'horizontal', 'FontSize', 8.5));
    styleAxes(ax);

    ax = subplot(2, 1, 2); hold on; grid on;
    plot(t, simLog.act_alignment, 'm-',  'LineWidth', 1.8, 'DisplayName', 'Alignment to Target (Landing)');
    plot(t, simLog.act_alt_ctrl,  'c-',  'LineWidth', 1.8, 'DisplayName', 'Altitude Control (Landing & Grasping)');
    plot(t, simLog.act_stop,      'k--', 'LineWidth', 1.6, 'DisplayName', 'Vehicle Stop (Grasping)');
    plot(t, simLog.act_tool,      'Color', [0.85 0.45 0], 'LineWidth', 1.6, 'DisplayName', 'Arm Tool (Grasping)');
    addActionMarkers(t_landing, t_grasping, false);
    ylim([-0.08, 1.15]);
    ylabel('Activation [0, 1]', 'FontWeight', 'bold');
    xlabel('Time [s]', 'FontWeight', 'bold');
    title('All Task Activation Functions — Landing & Grasping Tasks');
    styleLegend(legend('Location', 'northoutside', 'Orientation', 'horizontal', 'FontSize', 8.5));
    styleAxes(ax);

    % =====================================================================
    % 2A. ALTITUDINE + LIMITI DELLA FUNZIONE DI ATTIVAZIONE
    % =====================================================================
    % Ricava automaticamente le soglie [h_lower, h_upper] dalla curva di attivazione
    navMask = (simLog.action == "safe_navigation");
    alt_nav = simLog.altitude(navMask);
    act_nav = simLog.act_alt_min(navMask);
    inBand  = (act_nav > 0.05 & act_nav < 0.95);

    if nnz(inBand) >= 2
        u = acos(2 * act_nav(inBand) - 1) / pi;
        p = polyfit(u, alt_nav(inBand), 1);
        h_lower = round(p(2), 2);
        h_upper = round(p(1) + p(2), 2);
    else
        h_lower = 1.0;
        h_upper = 1.5;
    end

    figure('Name', '2A - Altitude & Activation Boundaries', 'Color', 'w', 'Position', [110, 110, 1150, 520]);
    ax = axes; hold on; grid on;
    plot(t, simLog.altitude, 'b-', 'LineWidth', 2.0, 'DisplayName', 'Vehicle Altitude h(t) [m]');
    yline(h_upper, '--', 'Color', [0.85 0.45 0], 'LineWidth', 1.6, ...
          'DisplayName', sprintf('Activation Start Threshold (h_{upper} = %.2f m)', h_upper));
    yline(h_lower, 'r--', 'LineWidth', 1.8, ...
          'DisplayName', sprintf('Minimum Safety Bound (h_{lower} = %.2f m)', h_lower));
    yline(0, 'k:', 'LineWidth', 1.3, 'DisplayName', 'Seafloor Contact (h = 0 m)');
    addActionMarkers(t_landing, t_grasping, true);
    ylabel('Altitude [m]', 'FontWeight', 'bold');
    xlabel('Time [s]', 'FontWeight', 'bold');
    title('Vehicle Altitude & Minimum Altitude Activation Boundaries');
    styleLegend(legend('Location', 'northoutside', 'NumColumns', 2, 'FontSize', 8.5));
    styleAxes(ax);

    % =====================================================================
    % 2B. PROFONDITÀ (DEPTH) vs PROFONDITÀ DESIDERATA (DESIRED DEPTH)
    % =====================================================================
    figure('Name', '2B - Depth vs Desired Depth', 'Color', 'w', 'Position', [140, 140, 1150, 520]);
    ax = axes; hold on; grid on;
    plot(t, simLog.depth,         'b-',  'LineWidth', 2.0, 'DisplayName', 'Actual Vehicle Depth z(t) [m]');
    plot(t, simLog.desired_depth, 'r--', 'LineWidth', 1.8, 'DisplayName', 'Desired Navigation Depth z_{des} = -38.0 m');
    yline(-39.8, 'k:', 'LineWidth', 1.4, 'DisplayName', 'Target Seafloor Depth z_{target} = -39.8 m');
    addActionMarkers(t_landing, t_grasping, true);
    ylabel('Depth z [m]', 'FontWeight', 'bold');
    xlabel('Time [s]', 'FontWeight', 'bold');
    title('Vehicle Depth vs Desired Depth (Upward Deviation to Satisfy Altitude Bound)');
    styleLegend(legend('Location', 'northoutside', 'Orientation', 'horizontal', 'FontSize', 8.5));
    styleAxes(ax);

    % =====================================================================
    % 3. ALLINEAMENTO AL TARGET PRIMA DELL'ATTERRAGGIO SUL FONDALE
    % =====================================================================
    figure('Name', '3 - Alignment Before Landing', 'Color', 'w', 'Position', [170, 170, 1150, 680]);

    ax = subplot(2, 1, 1); hold on; grid on;
    plot(t, simLog.align_angle_deg, 'm-', 'LineWidth', 2.0, 'DisplayName', 'Heading Misalignment Angle \theta_{align} [deg]');
    yline(0, 'k:', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    addActionMarkers(t_landing, t_grasping, true);
    ylabel('Misalignment [deg]', 'FontWeight', 'bold');
    title('Alignment to Target vs Seafloor Landing Sequence');
    styleLegend(legend('Location', 'northoutside', 'Orientation', 'horizontal', 'FontSize', 8.5));
    styleAxes(ax);

    ax = subplot(2, 1, 2); hold on; grid on;
    plot(t, simLog.altitude, 'b-', 'LineWidth', 2.0, 'DisplayName', 'Vehicle Altitude h(t) [m]');
    yline(0, 'k:', 'LineWidth', 1.2, 'DisplayName', 'Seafloor (h = 0 m)');
    addActionMarkers(t_landing, t_grasping, false);
    ylabel('Altitude [m]', 'FontWeight', 'bold');
    xlabel('Time [s]', 'FontWeight', 'bold');
    title('Vehicle Altitude (Descent Completes After Alignment Converges to 0 deg)');
    styleLegend(legend('Location', 'northoutside', 'Orientation', 'horizontal', 'FontSize', 8.5));
    styleAxes(ax);
end

function addActionMarkers(t_landing, t_grasping, showLabel)
    if ~isnan(t_landing)
        if showLabel
            xline(t_landing, '--k', 'Start Landing', 'Color', 'k', 'LineWidth', 1.5, ...
                  'LabelVerticalAlignment', 'bottom', 'HandleVisibility', 'off');
        else
            xline(t_landing, '--k', 'Color', 'k', 'LineWidth', 1.5, 'HandleVisibility', 'off');
        end
    end
    if ~isnan(t_grasping)
        if showLabel
            xline(t_grasping, '-.k', 'Start Grasping', 'Color', 'k', 'LineWidth', 1.5, ...
                  'LabelVerticalAlignment', 'bottom', 'HandleVisibility', 'off');
        else
            xline(t_grasping, '-.k', 'Color', 'k', 'LineWidth', 1.5, 'HandleVisibility', 'off');
        end
    end
end

function styleAxes(ax)
    set(ax, 'Color', 'w', 'XColor', 'k', 'YColor', 'k', ...
            'GridColor', [0.75 0.75 0.75], 'GridAlpha', 0.7, 'Box', 'on');
    ax.Title.Color  = 'k';
    ax.XLabel.Color = 'k';
    ax.YLabel.Color = 'k';
end

function styleLegend(lgd)
    set(lgd, 'Color', 'w', 'TextColor', 'k', 'EdgeColor', [0.7 0.7 0.7]);
end