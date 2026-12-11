classdef TaskMoveObject < Task
    %TASKMOVEOBJECT Six-dimensional single-agent object-frame control task (Ex. 3).

    properties
        robot                    % PandaArm controlled by this task.
        isTPIK1 = true           % true: tracks wTog (TPIK1); false: tracks xdot_coop (TPIK2).
        xdot_coop = zeros(6, 1)  % Cooperative reference velocity set externally in TPIK2.
        tTo = eye(4)             % [4x4] constant object pose in the controlled tool frame.
        feedgain = 1.5           % Proportional gain for Cartesian velocity reference.
    end

    methods
        function obj = TaskMoveObject(robot, taskName, isTPIK1, feedgain)
            if ~isa(robot, 'PandaArm')
                error('TaskMoveObject:InvalidRobot', 'robot must be a PandaArm handle.');
            end
            obj.robot = robot;
            obj.taskName = string(taskName);
            if nargin >= 3
                obj.isTPIK1 = isTPIK1;
            end
            if nargin >= 4
                obj.feedgain = feedgain;
            end
        end

        function computeGraspTransforms(obj)
            %COMPUTEGRASPTRANSFORMS Store constant tool-to-object transforms at grasp time.
            obj.tTo = obj.robot.wTt \ obj.robot.wTo;
        end

        function updateReference(obj)
            if obj.isTPIK1
                % TPIK 1: autonomous tracking toward wTog
                wTo = obj.robot.wTt * obj.tTo;
                [angErr, linErr] = CartesianError(obj.robot.wTog, wTo);
                obj.xdotbar = obj.feedgain * [angErr; linErr];
            else
                % TPIK 2: non-reactive tracking of the feasible cooperative velocity
                obj.xdotbar = obj.xdot_coop;
            end
        end

        function updateJacobian(obj)
            wRt = obj.robot.wTt(1:3, 1:3);
            tpo = obj.tTo(1:3, 4);
            Sto = [eye(3), zeros(3); -skew(wRt * tpo), eye(3)];
            obj.J = Sto * obj.robot.wJt;
        end

        function updateActivation(obj)
            obj.A = eye(6);
        end
    end
end