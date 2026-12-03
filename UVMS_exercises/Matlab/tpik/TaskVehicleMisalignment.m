classdef TaskVehicleMisalignment< Task
    properties
        feedGain = 1.5;
        min_err = 0.01;
        max_err = 0.05;
    end
    methods
        function updateReference(obj, robot)
                        
            x_v = robot.wTv(1:3, 1);

            dx  = robot.goalPosition(1) - robot.eta(1);
            dy  = robot.goalPosition(2) - robot.eta(2);
            yaw = atan2(dy, dx);
            
            u_w = [cos(yaw); sin(yaw); 0];
            err = cross(x_v, u_w);
            
            obj.xdotbar = obj.feedGain * err;
        end
        
        function updateJacobian(obj, robot)
            wRv = robot.wTv(1:3, 1:3);
            
            % Jacobian 3x13 (7 arm joints + 3 vehicle translations + 3 vehicle rotation)
            obj.J = [zeros(3, 7), zeros(3, 3), wRv];
        end
        
        function updateActivation(obj, robot)
            x_v = robot.wTv(1:3, 1);
        
            dx  = robot.goalPosition(1) - robot.eta(1);
            dy  = robot.goalPosition(2) - robot.eta(2);
            yaw = atan2(dy, dx);
        
            u_w = [cos(yaw); sin(yaw); 0];
            misalignment_norm = norm(cross(x_v, u_w)); % scalare 1x1
        
            a = IncreasingBellShapedFunction(obj.min_err, obj.max_err, 0, 1, misalignment_norm);
            obj.A = a * eye(3);
        end
    end
end