classdef TaskStop < Task

    methods
        function obj = TaskStop(taskName)
            obj.taskName = string(taskName);
        end

        function updateReference(obj)
            obj.xdotbar = zeros(7, 1);
        end

        function updateJacobian(obj)
            obj.J = eye(7);
        end

        function updateActivation(obj)
            obj.A = eye(7);
        end
    end
end