classdef SimulationLogger < handle
    %SIMULATIONLOGGER Preallocate, store and plot UVMS simulation signals.

    properties
        t            % [1 x N] simulation time samples [s].
        q            % [7 x N] arm joint positions [rad].
        q_dot        % [7 x N] arm joint velocities [rad/s].
        eta          % [6 x N] vehicle pose [x y z roll pitch yaw]'.
        v_nu         % [6 x N] vehicle body-frame twists [vx vy vz p q r]'.
        a            % [M x N x T] diagonals of task activation matrices.
        xdotbar_task % [T x N] cell array of task reference-rate vectors.
        action_names % [1 x N] active action name at each sample.
        robot        % UvmsModel handle read during logging.
        task_set     % Cell array of Task handles, in priority order.
    end

    methods
        function obj = SimulationLogger(maxLoops, robotModel, task_set)
            obj.robot = robotModel;
            obj.task_set = task_set;

            obj.t = zeros(1, maxLoops);
            obj.q = zeros(7, maxLoops);
            obj.q_dot = zeros(7, maxLoops);
            obj.eta = zeros(6, maxLoops);
            obj.v_nu = zeros(6, maxLoops);
            obj.action_names = strings(1, maxLoops);

            maxDiagSize = max(cellfun(@(t) size(t.A,1), task_set));
            obj.a = zeros(maxDiagSize, maxLoops, length(task_set));
            obj.xdotbar_task = cell(length(task_set), maxLoops);
        end

        function update(obj, t, loop, actionName)
            obj.t(loop) = t;
            obj.q(:, loop) = obj.robot.q;
            obj.q_dot(:, loop) = obj.robot.q_dot;
            obj.eta(:, loop) = obj.robot.eta;
            obj.v_nu(:, loop) = obj.robot.v_nu;

            if nargin >= 4
                obj.action_names(loop) = string(actionName);
            end

            for i = 1:length(obj.task_set)
                diagA = diag(obj.task_set{i}.A);
                obj.a(1:length(diagA), loop, i) = diagA;
                obj.xdotbar_task{i, loop} = obj.task_set{i}.xdotbar;
            end
        end

        function plotAll(obj)
            nSamples = min([length(obj.t), size(obj.q, 2), size(obj.eta, 2), size(obj.a, 2)]);
            tPlot = obj.t(1:nSamples);
            actsAll = strtrim(string(obj.action_names(1:nSamples)));

            % Trova SOLO gli istanti di inizio di "landing" e "grasping"
            idx_landing  = find(actsAll == "landing",  1, 'first');
            idx_grasping = find(actsAll == "grasping", 1, 'first');
            switchIdx = [idx_landing, idx_grasping];

            % Figure 1: manipulator generalized coordinates and velocities.
            figure(1); clf;
            subplot(2,1,1);
            plot(tPlot, obj.q(:, 1:nSamples), 'LineWidth', 1);
            hold on; grid on;
            obj.addSwitchLines(tPlot, switchIdx, actsAll, true);
            hold off;
            xlim([tPlot(1), tPlot(end) + 1.5]);
            legend('q_1','q_2','q_3','q_4','q_5','q_6','q_7');

            subplot(2,1,2);
            plot(tPlot, obj.q_dot(:, 1:nSamples), 'LineWidth', 1);
            hold on; grid on;
            obj.addSwitchLines(tPlot, switchIdx, actsAll, false);
            hold off;
            xlim([tPlot(1), tPlot(end) + 1.5]);
            legend('qd_1','qd_2','qd_3','qd_4','qd_5','qd_6','qd_7');

            % Figure 2: vehicle world pose and body-frame twist.
            figure(2); clf;
            subplot(2,1,1);
            plot(tPlot, obj.eta(:, 1:nSamples), 'LineWidth', 1);
            hold on; grid on;
            obj.addSwitchLines(tPlot, switchIdx, actsAll, true);
            hold off;
            xlim([tPlot(1), tPlot(end) + 1.5]);
            legend('x','y','z','roll','pitch','yaw');

            subplot(2,1,2);
            plot(tPlot, obj.v_nu(:, 1:nSamples), 'LineWidth', 1);
            hold on; grid on;
            obj.addSwitchLines(tPlot, switchIdx, actsAll, false);
            hold off;
            xlim([tPlot(1), tPlot(end) + 1.5]);
            legend('xdot','ydot','zdot','omega_x','omega_y','omega_z');

            % Figure 3: one subplot per task con il nome della task.
            figure(3); clf;
            numTasks = size(obj.a, 3);
            for i = 1:numTasks
                subplot(numTasks, 1, i);
                actData = reshape(obj.a(:, 1:nSamples, i), size(obj.a, 1), nSamples);

                nonZeroRows = any(actData ~= 0, 2);
                if any(nonZeroRows)
                    lastRow = find(nonZeroRows, 1, 'last');
                    actData = actData(1:lastRow, :);
                else
                    actData = actData(1, :);
                end

                plot(tPlot, actData, 'LineWidth', 1);
                hold on; grid on;
                ylim([-0.05, 1.1]);
                xlim([tPlot(1), tPlot(end) + 1.5]);
                obj.addSwitchLines(tPlot, switchIdx, actsAll, i == 1);
                hold off;

                taskLabel = obj.getTaskLabel(i);
                title(sprintf('Task %d (%s) Activations (diagonal)', i, taskLabel), 'Interpreter', 'none');
            end
        end
    end

    methods (Access = private)
        function addSwitchLines(~, tPlot, switchIdx, actsAll, showLabel)
            for k = 1:length(switchIdx)
                idx = switchIdx(k);
                if showLabel
                    xline(tPlot(idx), '--y', actsAll(idx), ...
                          'Interpreter', 'none', 'LineWidth', 1.4, ...
                          'LabelVerticalAlignment', 'bottom', ...
                          'LabelHorizontalAlignment', 'left', ...
                          'HandleVisibility', 'off');
                else
                    xline(tPlot(idx), '--y', 'LineWidth', 1.4, ...
                          'HandleVisibility', 'off');
                end
            end
        end

        function label = getTaskLabel(obj, idx)
            taskObj = obj.task_set{idx};
            candidateProps = {'name', 'Name', 'taskName', 'task_name', 'label', 'Label', 'description', 'Description'};
            for p = 1:length(candidateProps)
                prop = candidateProps{p};
                if (isobject(taskObj) && isprop(taskObj, prop)) || (isstruct(taskObj) && isfield(taskObj, prop))
                    val = taskObj.(prop);
                    if ~isempty(val)
                        label = char(string(val));
                        return;
                    end
                end
            end
            label = class(taskObj);
        end
    end
end