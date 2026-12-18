function plotRobustResults(simLog)
    if nargin < 1
        load('simLog.mat', 'simLog');
    end

    t = simLog.time;

    % Soglie altitudine minima
    h_min   = 1.0; % altitudine minima di sicurezza [m]
    h_upper = 1.5; % inizio attivazione smooth [m]

    % Trova SOLO gli istanti di inizio di "landing" e "grasping"
    action_names = strtrim(string(simLog.action));
    idx_landing  = find(action_names == "landing",  1, 'first');
    idx_grasping = find(action_names == "grasping", 1, 'first');
    switchIdx = [idx_landing, idx_grasping];

    % =====================================================================
    % Figure 4: Altitude & Depth
    % =====================================================================
    figure(4); clf;
    subplot(2,1,1);
    plot(t, simLog.altitude, 'b-', 'LineWidth', 1.3);
    hold on; grid on;
    yline(h_upper, '--', 'Color', [0.85 0.45 0], 'LineWidth', 1.2);
    yline(h_min,   'r--', 'Min Altitude (1.0 m)', 'LineWidth', 1.5, ...
          'LabelVerticalAlignment', 'bottom', 'LabelHorizontalAlignment', 'left');
    yline(0,       'k:',  'LineWidth', 1.1);
    addSwitchLines(t, switchIdx, action_names, true);
    hold off;
    xlim([t(1), t(end) + 1.5]);
    legend('h(t)', sprintf('h_{upper} = %.1f m', h_upper), sprintf('h_{min} = %.1f m', h_min), 'Seafloor');
    ylabel('Altitude [m]');
    title('Vehicle Altitude');

    subplot(2,1,2);
    plot(t, simLog.depth, 'LineWidth', 1.2);
    hold on; grid on;
    plot(t, simLog.desired_depth, '--', 'LineWidth', 1.2);
    yline(-39.8, ':', 'LineWidth', 1.1);
    addSwitchLines(t, switchIdx, action_names, false);
    hold off;
    xlim([t(1), t(end) + 1.5]);
    legend('z(t)', 'z_{des}', 'z_{target}');
    ylabel('Depth [m]');
    title('Vehicle Depth vs Desired Depth');

    % =====================================================================
    % Figure 5: Alignment & Altitude Sequence
    % =====================================================================
    figure(5); clf;
    subplot(2,1,1);
    plot(t, simLog.align_angle_deg, 'LineWidth', 1.2);
    hold on; grid on;
    yline(0, ':', 'LineWidth', 1.1);
    addSwitchLines(t, switchIdx, action_names, true);
    hold off;
    xlim([t(1), t(end) + 1.5]);
    legend('\theta_{align} [deg]');
    ylabel('Angle [deg]');
    title('Alignment Misalignment Angle');

    subplot(2,1,2);
    plot(t, simLog.altitude, 'b-', 'LineWidth', 1.2);
    hold on; grid on;
    yline(h_min, 'r--', 'Min Altitude (1.0 m)', 'LineWidth', 1.5, ...
          'LabelVerticalAlignment', 'bottom', 'LabelHorizontalAlignment', 'left');
    yline(0, 'k:', 'LineWidth', 1.1);
    addSwitchLines(t, switchIdx, action_names, false);
    hold off;
    xlim([t(1), t(end) + 1.5]);
    legend('h(t) [m]', sprintf('h_{min} = %.1f m', h_min), 'Seafloor');
    ylabel('Altitude [m]');
    title('Vehicle Altitude');

    % =====================================================================
    % Figure 6: one subplot per task (identica nello stile a SimulationLogger)
    % =====================================================================
    tasks = { ...
        'Vehicle Stop (Grasping)',               simLog.act_stop; ...
        'Altitude Min (Safe Navigation)',        simLog.act_alt_min; ...
        'Alignment to Target (Landing)',         simLog.act_alignment; ...
        'Vehicle Orientation (Safe Navigation)', simLog.act_orientation; ...
        'Altitude Control (Landing & Grasping)', simLog.act_alt_ctrl; ...
        'Vehicle Position (Safe Navigation)',    simLog.act_position; ...
        'Arm Tool (Grasping)',                   simLog.act_tool ...
    };

    figure(6); clf;
    numTasks = size(tasks, 1);
    for i = 1:numTasks
        subplot(numTasks, 1, i);
        plot(t, tasks{i, 2}, 'LineWidth', 1);
        hold on; grid on;
        ylim([-0.05, 1.1]);
        xlim([t(1), t(end) + 1.5]);
        addSwitchLines(t, switchIdx, action_names, i == 1);
        hold off;

        title(sprintf('Task %d (%s) Activations (diagonal)', i, tasks{i, 1}), 'Interpreter', 'none');
    end
end

function addSwitchLines(t, switchIdx, action_names, showLabel)
    for k = 1:length(switchIdx)
        idx = switchIdx(k);
        if showLabel
            xline(t(idx), '--y', action_names(idx), ...
                  'Interpreter', 'none', 'LineWidth', 1.4, ...
                  'LabelVerticalAlignment', 'bottom', ...
                  'LabelHorizontalAlignment', 'left', ...
                  'HandleVisibility', 'off');
        else
            xline(t(idx), '--y', 'LineWidth', 1.4, ...
                  'HandleVisibility', 'off');
        end
    end
end