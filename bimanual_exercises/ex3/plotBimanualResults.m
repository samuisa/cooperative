function plotBimanualResults(simLog)
    if nargin < 1
        load('simLog.mat', 'simLog');
    end

    t = simLog.time;
    N = length(t);

    idx_grasp = find(simLog.phase == 2, 1, 'first');
    t_grasp = NaN;
    if ~isempty(idx_grasp), t_grasp = t(idx_grasp); end

    idx_stop = find(simLog.phase == 3, 1, 'first');
    t_stop = NaN;
    if ~isempty(idx_stop), t_stop = t(idx_stop); end

    % --- 3.2 VELOCITÀ LINEARI E NORME ---
    v_obj_des  = simLog.xdot_obj_des(4:6, :);
    v_left_nc  = simLog.xdot_left_nc(4:6, :);
    v_right_nc = simLog.xdot_right_nc(4:6, :);
    v_coop     = simLog.xdot_coop(4:6, :);
    v_tool_L   = simLog.xdot_tool_L_act(4:6, :);
    v_tool_R   = simLog.xdot_tool_R_act(4:6, :);

    figure('Name', '3.2 - Linear Velocities', 'Color', 'w', 'Position', [80, 60, 1200, 850]);
    axisLabels = {'v_x [m/s]', 'v_y [m/s]', 'v_z [m/s]'};
    for i = 1:3
        ax = subplot(4, 1, i); hold on; grid on;
        plot(t, v_obj_des(i, :),  'k--', 'LineWidth', 1.8, 'DisplayName', 'Desired Object (\dot{x}_{bar})');
        plot(t, v_left_nc(i, :),  'b:',  'LineWidth', 1.6, 'DisplayName', 'Left Non-Coop (\dot{x}_{L,nc})');
        plot(t, v_right_nc(i, :), 'r:',  'LineWidth', 1.6, 'DisplayName', 'Right Non-Coop (\dot{x}_{R,nc})');
        plot(t, v_coop(i, :),     'g-',  'LineWidth', 2.2, 'DisplayName', 'Coop Frame (\tilde{\dot{x}})');
        plot(t, v_tool_L(i, :),   'c-.', 'LineWidth', 1.2, 'DisplayName', 'Actual Left Tool (\dot{x}_{t,L})');
        plot(t, v_tool_R(i, :),   'm-.', 'LineWidth', 1.2, 'DisplayName', 'Actual Right Tool (\dot{x}_{t,R})');
        addPhaseMarkers(t_grasp, t_stop, i == 1);
        ylabel(axisLabels{i}, 'FontWeight', 'bold');
        if i == 1
            title('3.2 - Object, Non-Cooperative, Cooperative & Actual Tool Linear Velocities');
            lgd = legend('Location', 'northoutside', 'NumColumns', 3, 'FontSize', 8.5);
            styleLegend(lgd);
        end
        styleAxes(ax);
    end

    ax = subplot(4, 1, 4); hold on; grid on;
    plot(t, vecnorm(v_obj_des),  'k--', 'LineWidth', 1.8, 'DisplayName', '||\dot{x}_{bar}||');
    plot(t, vecnorm(v_left_nc),  'b:',  'LineWidth', 1.6, 'DisplayName', '||\dot{x}_{L,nc}||');
    plot(t, vecnorm(v_right_nc), 'r:',  'LineWidth', 1.6, 'DisplayName', '||\dot{x}_{R,nc}||');
    plot(t, vecnorm(v_coop),     'g-',  'LineWidth', 2.2, 'DisplayName', '||\tilde{\dot{x}}||');
    plot(t, vecnorm(v_tool_L),   'c-.', 'LineWidth', 1.2, 'DisplayName', '||\dot{x}_{t,L}||');
    plot(t, vecnorm(v_tool_R),   'm-.', 'LineWidth', 1.2, 'DisplayName', '||\dot{x}_{t,R}||');
    addPhaseMarkers(t_grasp, t_stop, false);
    ylabel('||v|| [m/s]', 'FontWeight', 'bold');
    xlabel('Time [s]', 'FontWeight', 'bold');
    title('Linear Velocity Norms');
    styleAxes(ax);

    % --- 3.2 VELOCITÀ ANGOLARI ---
    w_obj_des  = simLog.xdot_obj_des(1:3, :);
    w_left_nc  = simLog.xdot_left_nc(1:3, :);
    w_right_nc = simLog.xdot_right_nc(1:3, :);
    w_coop     = simLog.xdot_coop(1:3, :);
    w_tool_L   = simLog.xdot_tool_L_act(1:3, :);
    w_tool_R   = simLog.xdot_tool_R_act(1:3, :);

    figure('Name', '3.2 - Angular Velocities', 'Color', 'w', 'Position', [110, 90, 1150, 740]);
    angLabels = {'\omega_x [rad/s]', '\omega_y [rad/s]', '\omega_z [rad/s]'};
    for i = 1:3
        ax = subplot(3, 1, i); hold on; grid on;
        plot(t, w_obj_des(i, :),  'k--', 'LineWidth', 1.8, 'DisplayName', 'Desired Object \omega_{bar}');
        plot(t, w_left_nc(i, :),  'b:',  'LineWidth', 1.6, 'DisplayName', 'Left Non-Coop \omega_{L,nc}');
        plot(t, w_right_nc(i, :), 'r:',  'LineWidth', 1.6, 'DisplayName', 'Right Non-Coop \omega_{R,nc}');
        plot(t, w_coop(i, :),     'g-',  'LineWidth', 2.2, 'DisplayName', 'Coop Frame \tilde{\omega}');
        plot(t, w_tool_L(i, :),   'c-.', 'LineWidth', 1.2, 'DisplayName', 'Actual Left Tool \omega_{t,L}');
        plot(t, w_tool_R(i, :),   'm-.', 'LineWidth', 1.2, 'DisplayName', 'Actual Right Tool \omega_{t,R}');
        addPhaseMarkers(t_grasp, t_stop, i == 1);
        ylabel(angLabels{i}, 'FontWeight', 'bold');
        if i == 1
            title('3.2 - Angular Velocities Comparison');
            lgd = legend('Location', 'northoutside', 'NumColumns', 3, 'FontSize', 8.5);
            styleLegend(lgd);
        end
        if i == 3
            xlabel('Time [s]', 'FontWeight', 'bold');
        end
        styleAxes(ax);
    end

    % --- 3.2 FUNZIONI DI ATTIVAZIONE (LEFT vs RIGHT) ---
    figure('Name', '3.2 - Task Activation Functions', 'Color', 'w', 'Position', [140, 110, 1250, 780]);

    ax = subplot(2, 2, 1); hold on; grid on;
    plot(t, simLog.act_L_alt,   'LineWidth', 1.8, 'DisplayName', 'Min Altitude (L)');
    plot(t, simLog.act_L_manip, 'LineWidth', 1.8, 'DisplayName', 'Manipulability (L)');
    plot(t, simLog.act_L_task,  '--', 'LineWidth', 1.5, 'DisplayName', 'Motion/Coop Task (L)');
    addPhaseMarkers(t_grasp, t_stop, true);
    ylim([-0.05, 1.1]); ylabel('Activation [0, 1]', 'FontWeight', 'bold');
    title('LEFT Manipulator — Inequality & Motion Activations');
    styleLegend(legend('Location', 'northoutside', 'Orientation', 'horizontal', 'FontSize', 8));
    styleAxes(ax);

    ax = subplot(2, 2, 3); hold on; grid on;
    for j = 1:7
        plot(t, simLog.act_L_jl(j, :), 'LineWidth', 1.3, 'DisplayName', sprintf('q_%d (L)', j));
    end
    addPhaseMarkers(t_grasp, t_stop, false);
    ylim([-0.05, 1.1]); ylabel('Activation [0, 1]', 'FontWeight', 'bold'); xlabel('Time [s]', 'FontWeight', 'bold');
    title('LEFT Manipulator — Joint Limits Activations (q_1 ... q_7)');
    styleLegend(legend('Location', 'northoutside', 'NumColumns', 4, 'FontSize', 8));
    styleAxes(ax);

    ax = subplot(2, 2, 2); hold on; grid on;
    plot(t, simLog.act_R_alt,   'LineWidth', 1.8, 'DisplayName', 'Min Altitude (R)');
    plot(t, simLog.act_R_manip, 'LineWidth', 1.8, 'DisplayName', 'Manipulability (R)');
    plot(t, simLog.act_R_task,  '--', 'LineWidth', 1.5, 'DisplayName', 'Motion/Coop Task (R)');
    addPhaseMarkers(t_grasp, t_stop, true);
    ylim([-0.05, 1.1]); ylabel('Activation [0, 1]', 'FontWeight', 'bold');
    title('RIGHT Manipulator — Inequality & Motion Activations');
    styleLegend(legend('Location', 'northoutside', 'Orientation', 'horizontal', 'FontSize', 8));
    styleAxes(ax);

    ax = subplot(2, 2, 4); hold on; grid on;
    for j = 1:7
        plot(t, simLog.act_R_jl(j, :), 'LineWidth', 1.3, 'DisplayName', sprintf('q_%d (R)', j));
    end
    addPhaseMarkers(t_grasp, t_stop, false);
    ylim([-0.05, 1.1]); ylabel('Activation [0, 1]', 'FontWeight', 'bold'); xlabel('Time [s]', 'FontWeight', 'bold');
    title('RIGHT Manipulator — Joint Limits Activations (q_1 ... q_7)');
    styleLegend(legend('Location', 'northoutside', 'NumColumns', 4, 'FontSize', 8));
    styleAxes(ax);

    % --- 3.3 VERIFICA DEL RIGID GRASP ---
    p_rel_local = zeros(3, N);
    dist_ee     = zeros(1, N);
    rot_vec_LR  = zeros(3, N);

    for k = 1:N
        wTt_L = simLog.wTt_L(:, :, k);
        wTt_R = simLog.wTt_R(:, :, k);
        dp_w  = wTt_R(1:3, 4) - wTt_L(1:3, 4);
        dist_ee(k)        = norm(dp_w);
        p_rel_local(:, k) = wTt_L(1:3, 1:3)' * dp_w;
        rot_vec_LR(:, k)  = rotmToRotVec(wTt_L(1:3, 1:3)' * wTt_R(1:3, 1:3));
    end

    figure('Name', '3.3 - Rigid Grasp Verification', 'Color', 'w', 'Position', [170, 130, 1150, 800]);

    ax = subplot(3, 1, 1); hold on; grid on;
    plot(t, dist_ee, 'b-', 'LineWidth', 2.0, 'DisplayName', '||p_R - p_L|| [m]');
    yline(0.12, 'k:', 'LineWidth', 1.4, 'DisplayName', 'Nominal l_{obj} = 0.12 m');
    addPhaseMarkers(t_grasp, t_stop, true);
    ylabel('Distance [m]', 'FontWeight', 'bold');
    title('3.3 - End-Effectors Distance & Rotation Vector (Rigid Grasp Verification)');
    styleLegend(legend('Location', 'northoutside', 'Orientation', 'horizontal', 'FontSize', 8.5));
    styleAxes(ax);

    ax = subplot(3, 1, 2); hold on; grid on;
    plot(t, p_rel_local(1, :), 'r-', 'LineWidth', 1.7, 'DisplayName', '^L\Delta x [m]');
    plot(t, p_rel_local(2, :), 'g-', 'LineWidth', 1.7, 'DisplayName', '^L\Delta y [m]');
    plot(t, p_rel_local(3, :), 'b-', 'LineWidth', 1.7, 'DisplayName', '^L\Delta z [m]');
    addPhaseMarkers(t_grasp, t_stop, false);
    ylabel('Relative Pos [m]', 'FontWeight', 'bold');
    title('Relative Position in Left Tool Frame (^L p_R)');
    styleLegend(legend('Location', 'northoutside', 'Orientation', 'horizontal', 'FontSize', 8.5));
    styleAxes(ax);

    ax = subplot(3, 1, 3); hold on; grid on;
    plot(t, rot_vec_LR(1, :), 'r-', 'LineWidth', 1.7, 'DisplayName', 'r_x [rad]');
    plot(t, rot_vec_LR(2, :), 'g-', 'LineWidth', 1.7, 'DisplayName', 'r_y [rad]');
    plot(t, rot_vec_LR(3, :), 'b-', 'LineWidth', 1.7, 'DisplayName', 'r_z [rad]');
    addPhaseMarkers(t_grasp, t_stop, false);
    ylabel('Rotation Vector [rad]', 'FontWeight', 'bold');
    xlabel('Time [s]', 'FontWeight', 'bold');
    title('Relative Rotation Vector r_{LR} = \theta u between End-Effectors');
    styleLegend(legend('Location', 'northoutside', 'Orientation', 'horizontal', 'FontSize', 8.5));
    styleAxes(ax);
end

function r = rotmToRotVec(R)
    skew_vec  = 0.5 * [R(3,2) - R(2,3); R(1,3) - R(3,1); R(2,1) - R(1,2)];
    sin_theta = norm(skew_vec);
    cos_theta = max(-1, min(1, 0.5 * (trace(R) - 1)));
    theta     = atan2(sin_theta, cos_theta);
    if sin_theta > 1e-6
        r = (theta / sin_theta) * skew_vec;
    elseif theta < 1e-6
        r = skew_vec;
    else
        B = 0.5 * (R + eye(3));
        [~, idx] = max(diag(B));
        u = B(:, idx) / norm(B(:, idx));
        r = theta * u;
    end
end

function addPhaseMarkers(t_grasp, t_stop, showLabel)
    if ~isnan(t_grasp)
        if showLabel
            xline(t_grasp, '--k', 'Grasp Start', 'Color', 'k', 'LineWidth', 1.4, ...
                  'LabelVerticalAlignment', 'bottom', 'HandleVisibility', 'off');
        else
            xline(t_grasp, '--k', 'Color', 'k', 'LineWidth', 1.4, 'HandleVisibility', 'off');
        end
    end
    if ~isnan(t_stop)
        if showLabel
            xline(t_stop, ':k', 'Goal Reached', 'Color', 'k', 'LineWidth', 1.3, ...
                  'LabelVerticalAlignment', 'bottom', 'HandleVisibility', 'off');
        else
            xline(t_stop, ':k', 'Color', 'k', 'LineWidth', 1.3, 'HandleVisibility', 'off');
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