classdef ActionManagerRight < handle
    %ACTIONMANAGERRIGHT Store named actions and solve the active 7-DOF hierarchy of the right Panda arm.

    properties (Access = private)
        actions
        currentActionName (1,1) string = ""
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
        function obj = ActionManagerRight(bimanualSystem)
            obj.actions = configureDictionary("string", "cell");
            arm = bimanualSystem.rightArm;
            obj.dof = numel(arm.q);
            satMax = arm.q_dot_max(:);
            if numel(satMax) ~= obj.dof || any(~isfinite(satMax)) || any(satMax < 0)
                error('ActionManager:InvalidVelocityLimits', 'The right PandaArm must provide one finite, non-negative q_dot_max value for every joint.');
            end
            obj.satMax = satMax;
            obj.satMin = -obj.satMax;
        end

        function addAction(obj, actionName, taskStack)
            actionName = string(actionName);
            if ~isscalar(actionName) || ismissing(actionName) || strlength(strtrim(actionName)) == 0
                error('ActionManager:InvalidActionName', 'Action name must be a non-empty string scalar.');
            end
            actionName = strtrim(actionName);
            if ~iscell(taskStack) || isempty(taskStack) || ~all(cellfun(@(task) isa(task, 'Task'), taskStack))
                error('ActionManager:InvalidTaskStack', 'Task stack must be a non-empty cell array of Task objects.');
            end
            if isKey(obj.actions, actionName)
                error('ActionManager:DuplicateAction', 'An action named "%s" is already registered.', actionName);
            end
            obj.actions(actionName) = {taskStack};
        end

        function q_dot = computeICAT(obj)
            if obj.currentActionName == ""
                error('ActionManager:NoActiveAction', 'Select an action before calling computeICAT.');
            end
            tasks = obj.actions{obj.currentActionName};
            for i = 1:length(tasks)
                tasks{i}.updateReference();
                tasks{i}.updateJacobian();
                tasks{i}.updateActivation();
            end

            q_dot = zeros(obj.dof,1);
            Qp = eye(obj.dof);
            satMinRemaining = obj.satMin;
            satMaxRemaining = obj.satMax;
            K = eye(obj.dof);
            for i = 1:length(tasks)
                [Qp, q_dot, ~, ~, ~, satMinRemaining, satMaxRemaining] = iCAT_task(tasks{i}.A, tasks{i}.J, Qp, q_dot, tasks{i}.xdotbar, tasks{i}.lambda, tasks{i}.threshold, tasks{i}.gain, satMinRemaining, satMaxRemaining, obj.satMin, obj.satMax, K);
            end
            [~, q_dot] = iCAT_task(eye(obj.dof), eye(obj.dof), Qp, q_dot, zeros(obj.dof,1), obj.residualLambda, obj.residualThreshold, obj.residualGain, satMinRemaining, satMaxRemaining, obj.satMin, obj.satMax, K);
        end

        function setCurrentAction(obj, actionName)
            actionName = string(actionName);
            if ~isscalar(actionName) || ismissing(actionName) || strlength(strtrim(actionName)) == 0
                error('ActionManager:InvalidActionName', 'Action name must be a non-empty string scalar.');
            end
            actionName = strtrim(actionName);
            if ~isKey(obj.actions, actionName)
                error('ActionManager:UnknownAction', 'No action named "%s" is registered.', actionName);
            end
            obj.currentActionName = actionName;
        end
    end
end