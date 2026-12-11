classdef TaskTool < Task
    %TASKTOOL Six-dimensional Cartesian pose task for one Panda tool.
    %
    % The task is bound to one PandaArm and uses a local [6x7] Jacobian.

    properties
        robot                     % PandaArm whose tool pose and Jacobian define this task.
        armID = ""                % "left" or "right"; selects the Jacobian columns in the bimanual control vector.
        feedbackGain = 1           % Proportional gain converting Cartesian error into a velocity reference [1/s].
        maxAngularVelocity = 0.3   % Maximum absolute angular-velocity component [rad/s].
        maxLinearVelocity = 0.3    % Maximum absolute linear-velocity component [m/s].
        positionOnly = false
    end

    methods
        function obj = TaskTool(robot, armID, taskName)
            %TASKTOOL Construct a tool task for one side of the bimanual system.
            %
            % Inputs:
            %   robot    - PandaArm controlled by this task.
            %   armID    - String scalar equal to "left" or "right"; identifies the controlled arm.
            %   taskName - Descriptive string used in plots and diagnostics.
            if ~isa(robot, 'PandaArm')
                error('TaskTool:InvalidRobot', 'robot must be a PandaArm handle.');
            end
            armID = string(armID);
            if ~isscalar(armID) || ~any(armID == ["left", "right"])
                error('TaskTool:InvalidArmID', 'armID must be either "left" or "right".');
            end
            obj.robot = robot;
            obj.armID = armID;
            obj.taskName = string(taskName);
        end

        function updateReference(obj)
            %UPDATEREFERENCE Compute a bounded Cartesian feedback velocity.
            %
            % Output:
            %   None. Updates obj.xdotbar in [angular; linear] order, expressed in the world frame.
            % CartesianError returns geometric errors. The feedback gain converts them into velocity references before angular and linear parts are bounded independently.
            [angularError, linearError] = CartesianError(obj.robot.wTg, obj.robot.wTt);
            obj.robot.orientationError = angularError;
            obj.robot.positionError = linearError;
            obj.xdotbar = obj.feedbackGain*[angularError; linearError];
            obj.xdotbar(1:3) = Saturate(obj.xdotbar(1:3), obj.maxAngularVelocity);
            obj.xdotbar(4:6) = Saturate(obj.xdotbar(4:6), obj.maxLinearVelocity);
        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Return the selected arm Jacobian in the seven-dimensional control space.
            obj.J = obj.robot.wJt;
        end

        function updateActivation(obj)
            %UPDATEACTIVATION Keep all six Cartesian components fully active.
            if obj.positionOnly
                obj.A = diag([0 0 0 1 1 1]);
            else
                obj.A = eye(6);
            end
        end
    end
end
