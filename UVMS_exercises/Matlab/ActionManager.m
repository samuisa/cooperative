classdef ActionManager < handle
    properties
        dt (1,1) double = 0.005;
        currentActionName (1,1) string = "";
    end

    properties (Access = private)
        actions
        dofArm
        dofVehicle
        dof
        satMin
        satMax
    end

    properties (Constant, Access = private)
        residualLambda = 1e-4
        residualThreshold = 0.01
        residualGain = 10
    end

    methods
        function obj = ActionManager(robot)
            obj.actions = configureDictionary("string", "cell");
            obj.dofArm = numel(robot.q);
            obj.dofVehicle = numel(robot.v_nu);
            obj.dof = obj.dofArm + obj.dofVehicle;

            armMax = robot.q_dot_max(:);
            vehicleMax = robot.v_nu_max(:);
            obj.satMax = [armMax; vehicleMax];
            obj.satMin = -obj.satMax;
        end

        function addAction(obj, actionName, taskStack)
            actionName = string(actionName);
            obj.actions(actionName) = {taskStack};
        end

        function setCurrentAction(obj, actionName)
            actionName = string(actionName);
            if ~isKey(obj.actions, actionName)
                error('ActionManager:UnknownAction', 'Action sconosciuta.');
            end
            obj.currentActionName = actionName;
        end

        function [v_nu, q_dot] = computeICAT(obj, robot)
            if obj.currentActionName == ""
                error('ActionManager:NoActiveAction', 'Nessuna azione attiva.');
            end

            tasks = obj.actions{obj.currentActionName};

            for i = 1:length(tasks)
                tasks{i}.updateReference(robot);
                tasks{i}.updateJacobian(robot);
                tasks{i}.updateActivation(robot);
            end

            ydotbar = zeros(obj.dof, 1);
            Qp = eye(obj.dof);
            satMinRemaining = obj.satMin;
            satMaxRemaining = obj.satMax;
            K = eye(obj.dof);

            for i = 1:length(tasks)
                t = tasks{i};
                [Qp, ydotbar, ~, ~, ~, satMinRemaining, satMaxRemaining] = iCAT_task( ...
                    t.A, t.J, Qp, ydotbar, t.xdotbar, t.lambda, t.threshold, t.gain, ...
                    satMinRemaining, satMaxRemaining, obj.satMin, obj.satMax, K);
            end

            [~, ydotbar] = iCAT_task( ...
                eye(obj.dof), eye(obj.dof), Qp, ydotbar, zeros(obj.dof, 1), ...
                obj.residualLambda, obj.residualThreshold, obj.residualGain, ...
                satMinRemaining, satMaxRemaining, obj.satMin, obj.satMax, K);

            q_dot = ydotbar(1:obj.dofArm);
            v_nu = ydotbar(obj.dofArm+1:obj.dof);
        end
    end
end