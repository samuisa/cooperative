addpath('./tools');
addpath('./icat');
addpath('./robust_robot');
addpath('./tpik');
clc; clear; close all;

dt       = 0.005;
endTime  = 80;

robotModel = UvmsModel();
robotModel.eta = [10.5; -10.5; -25.511; deg2rad(0); deg2rad(0); deg2rad(0)];
robotModel.updateTransformations();

sim = UvmsSim(dt, robotModel, endTime);
unity = UnityInterface("127.0.0.1");

% Tasks initialization
task_position         = TaskVehiclePosition();
task_alignment        = TaskVehicleAlignmentToTarget();
task_altitude_control = TaskVehicleAltitudeControl();
task_altitude_min     = TaskVehicleAltitudeMin();
task_orientation      = TaskVehicleOrientation();
task_tool             = TaskTool();
task_stop             = TaskVehicleStop();

% Tasks and actions
safe_navigation_tasks = {task_altitude_min, task_orientation, task_position};
landing_tasks         = {task_altitude_control, task_alignment};
grasping_tasks        = {task_stop, task_altitude_control, task_tool};
unified_list          = {task_stop, task_altitude_min, task_alignment, task_orientation, task_altitude_control, task_position, task_tool};

actionManager = ActionManager(robotModel);
actionManager.dt = dt;
actionManager.addAction("safe_navigation", safe_navigation_tasks);
actionManager.addAction("landing", landing_tasks);
actionManager.addAction("grasping", grasping_tasks);

actionManager.setCurrentAction("safe_navigation");

w_arm_goal_position        = [12.2025, 37.3748, -39.8860]';
w_arm_goal_orientation     = [0, pi, pi/2];
w_vehicle_goal_position    = [10.5; 37.5; -38];
w_vehicle_goal_orientation = [0, -0.06, 0.5];

robotModel.setGoal(w_arm_goal_position, w_arm_goal_orientation, ...
                   w_vehicle_goal_position, w_vehicle_goal_orientation);

logger = SimulationLogger(ceil(endTime/dt)+1, robotModel, unified_list);

N = sim.maxSteps;
simLog.time             = zeros(1, N);
simLog.action           = strings(1, N);
simLog.altitude         = zeros(1, N);
simLog.depth            = zeros(1, N);
simLog.desired_depth    = zeros(1, N);
simLog.align_angle_deg  = zeros(1, N);
simLog.align_task_err   = nan(1, N);

% Attivazioni di tutti i 7 task
simLog.act_alt_min      = zeros(1, N);
simLog.act_orientation  = zeros(1, N);
simLog.act_position     = zeros(1, N);
simLog.act_alignment    = zeros(1, N);
simLog.act_alt_ctrl     = zeros(1, N);
simLog.act_stop         = zeros(1, N);
simLog.act_tool         = zeros(1, N);

for step = 1:sim.maxSteps
    robotModel.altitude = unity.receiveAltitude(robotModel);

    xy_error = norm(robotModel.vehicleGoalPosition(1:2) - robotModel.eta(1:2));
    if xy_error < 0.05 && actionManager.currentActionName == "safe_navigation"
        disp('--- Waypoint Reached: Start landing ---');
        actionManager.setCurrentAction("landing");
    end

    [v_nu, q_dot] = actionManager.computeICAT(robotModel);
    sim.step(v_nu, q_dot);
    unity.send(robotModel);
    logger.update(sim.time, sim.loopCounter, actionManager.currentActionName);

    actName = string(actionManager.currentActionName);
    simLog.time(step)          = sim.time;
    simLog.action(step)        = actName;
    simLog.altitude(step)      = robotModel.altitude;
    simLog.depth(step)         = robotModel.eta(3);
    simLog.desired_depth(step) = w_vehicle_goal_position(3); % -38 m

    % Angolo di disallineamento orizzontale tra asse x del veicolo e vettore verso il target
    d_xy    = w_arm_goal_position(1:2) - robotModel.eta(1:2);
    x_v_xy  = robotModel.wTv(1:2, 1);
    simLog.align_angle_deg(step) = rad2deg(abs(atan2(x_v_xy(1)*d_xy(2) - x_v_xy(2)*d_xy(1), ...
                                                     x_v_xy(1)*d_xy(1) + x_v_xy(2)*d_xy(2))));

    % Attivazioni dei task (0 quando il task non fa parte dell'azione attiva)
    isNav   = (actName == "safe_navigation");
    isLand  = (actName == "landing");
    isGrasp = (actName == "grasping");

    simLog.act_alt_min(step)     = getTaskAct(task_altitude_min,     isNav);
    simLog.act_orientation(step) = getTaskAct(task_orientation,      isNav);
    simLog.act_position(step)    = getTaskAct(task_position,         isNav);
    simLog.act_alignment(step)   = getTaskAct(task_alignment,        isLand);
    simLog.act_alt_ctrl(step)    = getTaskAct(task_altitude_control, isLand || isGrasp);
    simLog.act_stop(step)        = getTaskAct(task_stop,             isGrasp);
    simLog.act_tool(step)        = getTaskAct(task_tool,             isGrasp);

    if isLand && isprop(task_alignment, 'error') && ~isempty(task_alignment.error)
        simLog.align_task_err(step) = norm(task_alignment.error);
    end

    if robotModel.altitude < 0.06 && norm(v_nu) < 1e-3 && actionManager.currentActionName == "landing"
        disp('--- Waypoint Reached: Start grasping ---');
        actionManager.setCurrentAction("grasping");
    end

    if mod(sim.loopCounter, round(1 / sim.dt)) == 0
        [roll, pitch, yaw] = RotationMatrixToRPY(robotModel.wTv(1:3, 1:3));
        fprintf('t = %.2f s | Action: %s | alt = %.2f m\n', sim.time, actionManager.currentActionName, robotModel.altitude);
        fprintf('Position x = %.2f, y = %.2f, z = %.2f \n', robotModel.eta(1), robotModel.eta(2), robotModel.eta(3));
        fprintf('Orientation roll %.2f, pitch %.2f, yaw %.2f \n\n', roll, pitch, yaw);
    end

    % SlowdownToRealtime(dt);
end

logger.plotAll();
delete(unity);

save('simLog.mat', 'simLog');
plotRobustResults(simLog);

function a = getTaskAct(taskObj, isActive)
    if ~isActive || isempty(taskObj.A)
        a = 0;
    else
        a = mean(diag(taskObj.A));
    end
end