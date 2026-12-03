classdef TaskVehicleAltitudeMin < Task
    properties
        feedGain = 0.5;
        altMin = 10.0;
        buffer = 4.0;
    end
    
    methods
        function updateReference(obj, robot)
            if isnan(robot.altitude) || robot.altitude > 50
                obj.xdotbar = 0;
            else
                err_w = obj.altMin - robot.altitude; 
                obj.xdotbar = obj.feedGain * err_w;
            end
        end
        
        function updateJacobian(obj, robot)
            wRv = robot.wTv(1:3, 1:3); 
            obj.J = [zeros(1, 7), [0, 0, 1] * wRv, zeros(1, 3)];
        end
        
        function updateActivation(obj, robot)
            if isnan(robot.altitude) || robot.altitude > 50
                obj.A = 0;
            else
                obj.A = DecreasingBellShapedFunction(...
                    obj.altMin, ...
                    obj.altMin + obj.buffer, ...
                    0, 1, robot.altitude);
            end
        end
    end
end