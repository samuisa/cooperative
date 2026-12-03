classdef TaskVehicleStop < Task
    methods
        function updateReference(obj, ~)
            obj.xdotbar = zeros(6, 1);
        end

        function updateJacobian(obj, ~)
            obj.J = [zeros(6, 7), eye(6)];
        end

        function updateActivation(obj, ~)
            obj.A = eye(6);
        end
    end
end