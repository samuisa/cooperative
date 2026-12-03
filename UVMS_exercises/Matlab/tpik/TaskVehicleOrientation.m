classdef TaskVehicleOrientation < Task
    properties
        feedGain = 1.5;
    end
    
    methods
        function updateReference(obj, robot)
            wRv = robot.wTv(1:3, 1:3);
            wRg = robot.wRgv;
            
            err = 0.5 * (cross(wRv(:, 1), wRg(:, 1)) + ...
                         cross(wRv(:, 2), wRg(:, 2)) + ...
                         cross(wRv(:, 3), wRg(:, 3)));
            
            obj.xdotbar = obj.feedGain * err;
        end
        
        function updateJacobian(obj, robot)
            wRv = robot.wTv(1:3, 1:3);
            obj.J = [zeros(3, 7), zeros(3, 3), wRv];
        end
        
        function updateActivation(obj, ~)
            obj.A = eye(3);
        end
    end
end