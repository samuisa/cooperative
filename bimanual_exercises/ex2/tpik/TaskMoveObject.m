classdef TaskMoveObject < Task
    %TASKMOVEOBJECT Six-dimensional cooperative object-frame pose control task.

    properties
        leftArm                  % Left PandaArm handle.
        rightArm                 % Right PandaArm handle.
        tLo = eye(4)             % [4x4] constant object pose in the left tool frame.
        tRo = eye(4)             % [4x4] constant object pose in the right tool frame.
        feedgain = 1.0               % Proportional gain for Cartesian velocity reference.
    end

    methods
        function obj = TaskMoveObject(leftArm, rightArm, taskName, feedgain)
            obj.leftArm = leftArm;
            obj.rightArm = rightArm;
            obj.taskName = string(taskName);
            if nargin >= 4
                obj.feedgain = feedgain;
            end
        end

        function computeGraspTransforms(obj)
            %COMPUTEGRASPTRANSFORMS Store constant tool-to-object transforms at grasp time.
            obj.tLo = obj.leftArm.wTt \ obj.leftArm.wTo;
            obj.tRo = obj.rightArm.wTt \ obj.rightArm.wTo;
        end

        function updateReference(obj)
            % Reconstruct current object pose from the left grasp transform
            wTo = obj.leftArm.wTt * obj.tLo;

            % Compute 6D Cartesian error [angular; linear] toward wTog
            [angErr, linErr] = CartesianError(obj.leftArm.wTog, wTo);
            obj.xdotbar = obj.feedgain * [angErr; linErr];
        end

        function updateJacobian(obj)
            % Shift left tool Jacobian to the object origin
            wRtL = obj.leftArm.wTt(1:3, 1:3);
            tLpo = obj.tLo(1:3, 4);
            StoL = [eye(3), zeros(3); -skew(wRtL * tLpo), eye(3)];
            wJoL = StoL * obj.leftArm.wJt;

            % Shift right tool Jacobian to the object origin
            wRtR = obj.rightArm.wTt(1:3, 1:3);
            tRpo = obj.tRo(1:3, 4);
            StoR = [eye(3), zeros(3); -skew(wRtR * tRpo), eye(3)];
            wJoR = StoR * obj.rightArm.wJt;

            % Cooperative object Jacobian mapping q_dot = [q_dot_left; q_dot_right]
            obj.J = 0.5 * [wJoL, wJoR];
        end

        function updateActivation(obj)
            % Equality task active on all 6 DOFs
            obj.A = eye(6);
        end
    end
end