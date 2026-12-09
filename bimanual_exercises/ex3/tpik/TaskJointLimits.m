classdef TaskJointLimits < Task
    properties
        arm         % Riferimento al singolo PandaArm (leftArm o rightArm)
        armID        % "left" o "right"
        q_min       % Limiti inferiori di giunto [rad] (7x1)
        q_max       % Limiti superiori di giunto [rad] (7x1)
        delta       % Ampiezza della zona cuscinetto [rad]
        feedgain    % Guadagno proporzionale lambda [1/s]
    end

    methods
        function obj = TaskJointLimits(arm, armID, delta, feedgain)
            if nargin < 3 || isempty(delta)
                delta = deg2rad(5); % Buffer di 5 gradi (~0.0873 rad)
            end
            if nargin < 4 || isempty(feedgain)
                feedgain = 1.0;
            end

            obj.arm      = arm;
            obj.armID     = lower(string(armID));
            obj.delta    = delta;
            obj.feedgain = feedgain;

            % Limiti dal datasheet Franka Emika Panda (convertiti da deg a rad)
            obj.q_min = deg2rad([-166; -101; -166; -176; -166;  -1; -166]);
            obj.q_max = deg2rad([ 166;  101;  166;   -4;  166; 215;  166]);

            obj.J       = zeros(7, 14);
            obj.xdotbar = zeros(7, 1);
            obj.A       = zeros(7, 7);
        end

        function updateReference(obj, ~)
            q = obj.arm.q(:);
            obj.xdotbar = zeros(7, 1);

            for i = 1:7
                if q(i) < (obj.q_min(i) + obj.delta)
                    obj.xdotbar(i) = obj.feedgain * ((obj.q_min(i) + obj.delta) - q(i));
                elseif q(i) > (obj.q_max(i) - obj.delta)
                    obj.xdotbar(i) = obj.feedgain * ((obj.q_max(i) - obj.delta) - q(i));
                else
                    obj.xdotbar(i) = 0;
                end
            end
        end

        function updateJacobian(obj, ~)
            switch obj.armID
                case "left"
                    obj.J = [eye(7), zeros(7, 7)];
                case "right"
                    obj.J = [zeros(7, 7), eye(7)];
                otherwise
                    error('Lato non valido: usare "left" o "right".');
            end
        end

        function updateActivation(obj, ~)
            q = obj.arm.q(:);
            a_diag = zeros(7, 1);

            for i = 1:7
                a_low = DecreasingBellShapedFunction( ...
                    obj.q_min(i), obj.q_min(i) + obj.delta, 0, 1, q(i));
                a_high = IncreasingBellShapedFunction( ...
                    obj.q_max(i) - obj.delta, obj.q_max(i), 0, 1, q(i));
                a_diag(i) = max(a_low, a_high);
            end

            obj.A = diag(a_diag);
        end
    end
end