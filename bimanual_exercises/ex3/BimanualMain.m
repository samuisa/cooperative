function BimanualMain()
%BIMANUALMAIN Assemble and run the two-Panda task-priority simulation.
%
% Each TPIK controls seven joints of one Panda arm. The two 7-element results are concatenated as q_dot = [q_dot_left; q_dot_right] only for BimanualSim integration and UDP commands.
%% Make exercise dependencies visible to MATLAB
% if you have issues, clear the paths from Home -> Set Path to avoid
% ambiguities with other scripts
addpath('./tools');
addpath('./icat');
addpath('./tpik');

%% Configure the simulation
dt = 0.005;
endTime = 20;
realRobot = false;

% Each PandaArm loads the common mechanical model from panda.mat. The two instances differ only through their fixed world-to-base transforms.
wTbLeft = eye(4);
theta = pi;
wTbRight = ...
[cos(theta) -sin(theta) 0  1.06;
 sin(theta) cos(theta)  0 -0.01;
     0          0       1   0;
     0          0       0   1];
leftArm = PandaArm(wTbLeft);
rightArm = PandaArm(wTbRight);
bimanualSystem = BimanualSim(dt, leftArm, rightArm, endTime);

%% Define the object and individual tool goals
objectPosition = [0.5; 0; 0.59];
objectOrientation = RPYToRotationMatrix(0, 0, 0);

% TODO: derive distinct left and right tool goals from the object pose and the desired grasp transforms.
l_obj = 0.12;
psi = deg2rad(30);

% Posizioni dei punti di presa rispetto al centro dell'oggetto
toolGoalPositionLeftArm  = objectPosition - [l_obj/2; 0; 0]; % [0.44; 0; 0.59]
toolGoalPositionRightArm = objectPosition + [l_obj/2; 0; 0]; % [0.56; 0; 0.59]

% Orientamento goal: rotazione di +30° attorno all'asse y locale del tool frame iniziale
wRt_left_init  = leftArm.wTt(1:3, 1:3);
wRt_right_init = rightArm.wTt(1:3, 1:3);

toolGoalOrientationLeftArm  = wRt_left_init  * RPYToRotationMatrix(0, psi, 0);
toolGoalOrientationRightArm = wRt_right_init * RPYToRotationMatrix(0, psi, 0);

leftArm.setGoal(objectPosition, objectOrientation, toolGoalPositionLeftArm, toolGoalOrientationLeftArm);
rightArm.setGoal(objectPosition, objectOrientation, toolGoalPositionRightArm, toolGoalOrientationRightArm);

% The cooperative-motion object goal is stored now for tasks introduced in the following exercise phases.
wTog = [RPYToRotationMatrix(0, 0, 0) [0.60; 0.40; 0.48]; 0 0 0 1];
leftArm.setObjectGoal(wTog);
rightArm.setObjectGoal(wTog);

%% Define named actions as strict-priority task stacks

minimumManipulability = 0.06;
manipulabilityActivationThreshold = 0.07;

% =========================================================================
% LEFT ARM
% =========================================================================
% 1. Task instantiation (ordered by unified priority)
jointLimitsLeft         = TaskJointLimits(leftArm, "left");
minAltLeft              = TaskMinAltitude(leftArm, "left");
leftManipulabilityTask  = TaskManipulability(leftArm, "left", "left manipulability", minimumManipulability, manipulabilityActivationThreshold);
leftToolTask            = TaskTool(leftArm, "left", "left tool");
moveObjectTaskLeft_1    = TaskMoveObject(leftArm, "move object left", true);
moveObjectTaskLeft_2    = TaskMoveObject(leftArm, "coop move object left", false);
stopTaskLeft            = TaskStop("stop");

% 2. Action hierarchies
% TPIK 1 actions (autonomous / non-cooperative)
goToObjectTasksLeft     = {jointLimitsLeft, minAltLeft, leftManipulabilityTask, leftToolTask};
moveObjectTasksLeft     = {jointLimitsLeft, minAltLeft, leftManipulabilityTask, moveObjectTaskLeft_1};
stopTasksLeft           = {minAltLeft, stopTaskLeft};

% TPIK 2 action (cooperative: constrained velocity at priority 1)
coopMoveTasksLeft       = {moveObjectTaskLeft_2, jointLimitsLeft, minAltLeft, leftManipulabilityTask};

% 3. Register actions (TPIK 1 & TPIK 2 - Left)
actionManagerL_1 = ActionManagerLeft(bimanualSystem);
actionManagerL_1.addAction("go to object", goToObjectTasksLeft);
actionManagerL_1.addAction("move object",  moveObjectTasksLeft);
actionManagerL_1.addAction("stop",         stopTasksLeft);
actionManagerL_1.setCurrentAction("go to object");

actionManagerL_2 = ActionManagerLeft(bimanualSystem);
actionManagerL_2.addAction("coop move", coopMoveTasksLeft);
actionManagerL_2.setCurrentAction("coop move");


% =========================================================================
% RIGHT ARM
% =========================================================================
% 1. Task instantiation (ordered by unified priority)
jointLimitsRight        = TaskJointLimits(rightArm, "right");
minAltRight             = TaskMinAltitude(rightArm, "right");
rightManipulabilityTask = TaskManipulability(rightArm, "right", "right manipulability", minimumManipulability, manipulabilityActivationThreshold);
rightToolTask           = TaskTool(rightArm, "right", "right tool");
moveObjectTaskRight_1   = TaskMoveObject(rightArm, "move object right", true);
moveObjectTaskRight_2   = TaskMoveObject(rightArm, "coop move object right", false);
stopTaskRight           = TaskStop("stop");

% 2. Action hierarchies
% TPIK 1 actions (autonomous / non-cooperative)
goToObjectTasksRight    = {jointLimitsRight, minAltRight, rightManipulabilityTask, rightToolTask};
moveObjectTasksRight    = {jointLimitsRight, minAltRight, rightManipulabilityTask, moveObjectTaskRight_1};
stopTasksRight          = {minAltRight, stopTaskRight};

% TPIK 2 action (cooperative: constrained velocity at priority 1)
coopMoveTasksRight      = {moveObjectTaskRight_2, jointLimitsRight, minAltRight, rightManipulabilityTask};

% 3. Register actions (TPIK 1 & TPIK 2 - Right)
actionManagerR_1 = ActionManagerRight(bimanualSystem);
actionManagerR_1.addAction("go to object", goToObjectTasksRight);
actionManagerR_1.addAction("move object",  moveObjectTasksRight);
actionManagerR_1.addAction("stop",         stopTasksRight);
actionManagerR_1.setCurrentAction("go to object");

actionManagerR_2 = ActionManagerRight(bimanualSystem);
actionManagerR_2.addAction("coop move", coopMoveTasksRight);
actionManagerR_2.setCurrentAction("coop move");


%% Initialize communication and logging
robotUDP = UDPInterface(realRobot);
allLoggedTasks = [goToObjectTasksLeft, goToObjectTasksRight, ...
                  {moveObjectTaskLeft_1, moveObjectTaskLeft_2, ...
                   moveObjectTaskRight_1, moveObjectTaskRight_2}];
logger = SimulationLogger(bimanualSystem, allLoggedTasks);

N = bimanualSystem.maxSteps;
simLog.time             = zeros(1, N);
simLog.phase            = zeros(1, N);
simLog.xdot_obj_des     = nan(6, N);
simLog.xdot_left_nc     = nan(6, N);
simLog.xdot_right_nc    = nan(6, N);
simLog.xdot_coop        = nan(6, N);
simLog.xdot_tool_L_act  = nan(6, N);
simLog.xdot_tool_R_act  = nan(6, N);
simLog.act_L_jl         = zeros(7, N);
simLog.act_L_alt        = zeros(1, N);
simLog.act_L_manip      = zeros(1, N);
simLog.act_L_task       = zeros(1, N);
simLog.act_R_jl         = zeros(7, N);
simLog.act_R_alt        = zeros(1, N);
simLog.act_R_manip      = zeros(1, N);
simLog.act_R_task       = zeros(1, N);
simLog.wTt_L            = zeros(4, 4, N);
simLog.wTt_R            = zeros(4, 4, N);
%% Run the closed-loop kinematic simulation
phase = 1; % 1: go to object, 2: move object, 3: stop
posTol = 1e-3; % 1 mm
oriTol = 1e-2; % ~0.57 deg

tic
for step = 1:bimanualSystem.maxSteps
    % In real-robot mode, replace the simulated configuration with the latest measurements before computing the new reference.
    [q_left, q_right] = robotUDP.receive(bimanualSystem.time);
    if realRobot
        bimanualSystem.leftArm.q = q_left;
        bimanualSystem.rightArm.q = q_right;
        bimanualSystem.updateKinematics();
    end

    % Update the active tasks and solve their strict-priority hierarchy.

    if phase == 1
        q_dot_left  = actionManagerL_1.computeICAT();
        q_dot_right = actionManagerR_1.computeICAT();
        q_dot       = [q_dot_left; q_dot_right];

        leftReached  = norm(leftArm.positionError)  < posTol && norm(leftArm.orientationError)  < oriTol;
        rightReached = norm(rightArm.positionError) < posTol && norm(rightArm.orientationError) < oriTol;

        if leftReached && rightReached
            moveObjectTaskLeft_1.computeGraspTransforms();
            moveObjectTaskLeft_2.computeGraspTransforms();
            moveObjectTaskRight_1.computeGraspTransforms();
            moveObjectTaskRight_2.computeGraspTransforms();

            actionManagerL_1.setCurrentAction("move object");
            actionManagerR_1.setCurrentAction("move object");
            phase = 2;
        end

    elseif phase == 2
        % STEP 1: TPIK 1 non cooperativo
        q_dot_left  = actionManagerL_1.computeICAT();
        q_dot_right = actionManagerR_1.computeICAT();

        wJol = moveObjectTaskLeft_1.J;
        wJor = moveObjectTaskRight_1.J;

        x_dot_bar      = moveObjectTaskLeft_1.xdotbar; 
        % Both tasks are expressed in the common object frame and track the same object
        % goal, so their desired object velocity x_dot_bar is identical.
        x_dot_left_nc  = wJol * q_dot_left;
        x_dot_right_nc = wJor * q_dot_right;

        % STEP 2
        H_left  = wJol * pinv(wJol);
        H_right = wJor * pinv(wJor);

        mu_0     = 1e-3;
        mu_left  = mu_0 + norm(x_dot_bar - x_dot_left_nc)^2;
        mu_right = mu_0 + norm(x_dot_bar - x_dot_right_nc)^2;

        x_hat = (1 / (mu_left + mu_right)) * (mu_left * x_dot_left_nc + mu_right * x_dot_right_nc);

        % STEP 3: Proiezione nel sottospazio compatibile
        C    = [H_left, -H_right];
        H_ab = blkdiag(H_left, H_right);

        x_dot_tilde_lr = H_ab * (eye(12) - pinv(C) * C) * [x_hat; x_hat];
        x_dot_tilde    = x_dot_tilde_lr(1:6);

        simLog.xdot_obj_des(:, step)  = x_dot_bar;
        simLog.xdot_left_nc(:, step)  = x_dot_left_nc;
        simLog.xdot_right_nc(:, step) = x_dot_right_nc;
        simLog.xdot_coop(:, step)     = x_dot_tilde;

        % STEP 4: TPIK 2 cooperativo
        moveObjectTaskLeft_2.xdot_coop  = x_dot_tilde;
        moveObjectTaskRight_2.xdot_coop = x_dot_tilde;

        q_dot_L = actionManagerL_2.computeICAT();
        q_dot_R = actionManagerR_2.computeICAT();
        q_dot   = [q_dot_L; q_dot_R];

        wTo_current = leftArm.wTt * moveObjectTaskLeft_1.tTo;
        [objOriErr, objPosErr] = CartesianError(leftArm.wTog, wTo_current);

        if mod(step, round(1/dt)) == 0
            fprintf('object position: x %.2f, y %.2f, z %.2f\n', wTo_current(1, 4), wTo_current(2, 4), wTo_current(3, 4));
            fprintf('left tool position: x %.2f, y %.2f, z %.2f\n', leftArm.wTt(1, 4), leftArm.wTt(2, 4), leftArm.wTt(3, 4));
            fprintf('right tool position: x %.2f, y %.2f, z %.2f\n', rightArm.wTt(1, 4), rightArm.wTt(2, 4), rightArm.wTt(3, 4));
        end

        if norm(objPosErr) < posTol && norm(objOriErr) < oriTol
            actionManagerL_1.setCurrentAction("stop");
            actionManagerR_1.setCurrentAction("stop");
            phase = 3;
        end

    elseif phase == 3
        q_dot_L = actionManagerL_1.computeICAT();
        q_dot_R = actionManagerR_1.computeICAT();
        q_dot   = [q_dot_L; q_dot_R];
    end

    simLog.time(step)         = bimanualSystem.time;
    simLog.phase(step)        = phase;
    simLog.wTt_L(:, :, step)  = leftArm.wTt;
    simLog.wTt_R(:, :, step)  = rightArm.wTt;

    if isprop(leftArm, 'wJt')
        simLog.xdot_tool_L_act(:, step) = leftArm.wJt  * q_dot(1:7);
        simLog.xdot_tool_R_act(:, step) = rightArm.wJt * q_dot(8:14);
    else
        leftToolTask.update();
        rightToolTask.update();
        simLog.xdot_tool_L_act(:, step) = leftToolTask.J * q_dot(1:7);
        simLog.xdot_tool_R_act(:, step) = rightToolTask.J * q_dot(8:14);
    end

    if phase == 1 || phase == 2
        simLog.act_L_jl(:, step)    = diag(jointLimitsLeft.A);
        simLog.act_L_alt(step)      = diag(minAltLeft.A);
        simLog.act_L_manip(step)    = diag(leftManipulabilityTask.A);
        simLog.act_R_jl(:, step)    = diag(jointLimitsRight.A);
        simLog.act_R_alt(step)      = diag(minAltRight.A);
        simLog.act_R_manip(step)    = diag(rightManipulabilityTask.A);
    elseif phase == 3
        simLog.act_L_alt(step)      = diag(minAltLeft.A);
        simLog.act_R_alt(step)      = diag(minAltRight.A);
    end

    if phase == 1
        simLog.act_L_task(step) = mean(diag(leftToolTask.A));
        simLog.act_R_task(step) = mean(diag(rightToolTask.A));
    elseif phase == 2
        simLog.act_L_task(step) = mean(diag(moveObjectTaskLeft_2.A));
        simLog.act_R_task(step) = mean(diag(moveObjectTaskRight_2.A));
    elseif phase == 3
        simLog.act_L_task(step) = mean(diag(stopTaskLeft.A));
        simLog.act_R_task(step) = mean(diag(stopTaskRight.A));
    end

    % Integrate both arms and refresh their transforms and Jacobians.
    bimanualSystem.step(q_dot);

    % Send either velocity commands to the physical robots or joint positions to PyBullet, then store the completed sample.
    robotUDP.send(bimanualSystem.time, bimanualSystem);
    logger.update(bimanualSystem.time, bimanualSystem.loopCounter);

    if mod(step, round(1/dt)) == 0
        fprintf('t = %.2f s | phase: %d\n', bimanualSystem.time, phase);
        % fprintf('left tool orientation: (%.2f, %.2f, %.2f) \n', leftarm.wTt())
        % disp(leftArm.wTt(1:3,1:3));
        % disp(rightArm.wTt(1:3,1:3));
    end
    SlowdownToRealtime(dt);
end


%% Review results and release communication resources

save('simLog.mat', 'simLog');
plotBimanualResults(simLog);
% logger.plotAll();
delete(robotUDP);
end
