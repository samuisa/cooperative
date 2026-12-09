classdef TaskMoveObject < Task
    %TASKMOVEOBJECT Six-dimensional single-agent object-frame control task (Ex. 3).

    properties
        leftArm                  % Left PandaArm handle.
        rightArm                 % Right PandaArm handle.
        armName                  % "left" or "right".
        isReactive = true        % true: tracks wTog (TPIK1); false: tracks xdot_coop (TPIK2).
        xdot_coop = zeros(6, 1)  % Cooperative reference velocity set externally in TPIK2.
        tLo = eye(4)             % [4x4] constant object pose in the left tool frame.
        tRo = eye(4)             % [4x4] constant object pose in the right tool frame.
        feedgain = 1.0           % Proportional gain for Cartesian velocity reference.
    end

    methods
        function obj = TaskMoveObject(leftArm, rightArm, armName, taskName, isReactive, feedgain)
            obj.leftArm = leftArm;
            obj.rightArm = rightArm;
            obj.armName = string(armName);
            obj.taskName = string(taskName);
            if nargin >= 5
                obj.isReactive = isReactive;
            end
            if nargin >= 6
                obj.feedgain = feedgain;
            end
        end

        function computeGraspTransforms(obj)
            %COMPUTEGRASPTRANSFORMS Store constant tool-to-object transforms at grasp time.
            obj.tLo = obj.leftArm.wTt \ obj.leftArm.wTo;
            obj.tRo = obj.rightArm.wTt \ obj.rightArm.wTo;
        end

        function updateReference(obj)
            if obj.isReactive
                % TPIK 1: autonomous tracking toward wTog
                if obj.armName == "left"
                    wTo = obj.leftArm.wTt * obj.tLo;
                    [angErr, linErr] = CartesianError(obj.leftArm.wTog, wTo);
                else
                    wTo = obj.rightArm.wTt * obj.tRo;
                    [angErr, linErr] = CartesianError(obj.rightArm.wTog, wTo);
                end
                obj.xdotbar = obj.feedgain * [angErr; linErr];
            else
                % TPIK 2: non-reactive tracking of the feasible cooperative velocity
                obj.xdotbar = obj.xdot_coop;
            end
        end

        function updateJacobian(obj)
            if obj.armName == "left"
                wRtL = obj.leftArm.wTt(1:3, 1:3);
                tLpo = obj.tLo(1:3, 4);
                StoL = [eye(3), zeros(3); -skew(wRtL * tLpo), eye(3)];
                wJoL = StoL * obj.leftArm.wJt;
                obj.J = [wJoL, zeros(6, 7)];
            else
                wRtR = obj.rightArm.wTt(1:3, 1:3);
                tRpo = obj.tRo(1:3, 4);
                StoR = [eye(3), zeros(3); -skew(wRtR * tRpo), eye(3)];
                wJoR = StoR * obj.rightArm.wJt;
                obj.J = [zeros(6, 7), wJoR];
            end
        end

        function updateActivation(obj)
            obj.A = eye(6);
        end
    end
end