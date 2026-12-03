addpath('./tools');
addpath('./icat');
addpath('./robust_robot');
addpath('./tpik');
clc; clear; close all;

dt       = 0.005;
endTime  = 65;

robotModel = UvmsModel();
robotModel.eta = [25.5; 11.5; -20; deg2rad(0); deg2rad(0); deg2rad(0)];
robotModel.updateTransformations();

sim = UvmsSim(dt, robotModel, endTime);
unity = UnityInterface("127.0.0.1");

% Tasks initialization
task_position         = TaskVehiclePosition();
task_misalignment     = TaskVehicleMisalignment();
task_altitude_control = TaskVehicleAltitudeControl();
task_altitude_min     = TaskVehicleAltitudeMin();
task_orientation      = TaskVehicleOrientation();
task_tool             = TaskTool();
task_stop             = TaskVehicleStop();

% Tasks and actions
safe_navigation_tasks = {task_altitude_min, task_orientation, task_position};
landing_tasks         = {task_misalignment, task_altitude_control, task_position};
grasping_tasks        = {task_stop, task_altitude_control, task_misalignment, task_tool};
unified_list          = {task_stop, task_altitude_min, task_misalignment, task_orientation, task_altitude_control, task_position, task_tool};

actionManager = ActionManager(robotModel);
actionManager.dt = dt;
actionManager.addAction("safe_navigation", safe_navigation_tasks);
actionManager.addAction("landing", landing_tasks);
actionManager.addAction("grasping", grasping_tasks);
actionManager.setUnifyingTaskList(unified_list);

actionManager.setCurrentAction("safe_navigation");

% w_arm_goal_position        = [12.2025, 37.3748, -39.8860]';
w_arm_goal_position        = [12.2025, 37.3748, -39.8]';
w_arm_goal_orientation     = [0, pi, pi/2];
% w_vehicle_goal_position    = [10.5; 37.5; -38];
w_vehicle_goal_position    = [11.0; 37.5; -38];
w_vehicle_goal_orientation = [0, -0.06, 0.5];



robotModel.setGoal(w_arm_goal_position, w_arm_goal_orientation, ...
                   w_vehicle_goal_position, w_vehicle_goal_orientation);

% Passa unified_list al logger per registrare tutti i task
logger = SimulationLogger(ceil(endTime/dt)+1, robotModel, unified_list);

for step = 1:sim.maxSteps
    robotModel.altitude = unity.receiveAltitude(robotModel);

    xy_error = norm(robotModel.vehicleGoalPosition(1:2) - robotModel.eta(1:2));
    if xy_error < 0.05 && actionManager.currentActionName == "safe_navigation"
        disp('--- Waypoint Reached: Start landing ---\r');
        actionManager.setCurrentAction("landing");
        t_switch = sim.time;
    end

    [v_nu, q_dot] = actionManager.computeICAT(robotModel);
    sim.step(v_nu, q_dot);
    unity.send(robotModel);
    logger.update(sim.time, sim.loopCounter);

    if robotModel.altitude < 0.06 && norm(v_nu) < 1e-3 && actionManager.currentActionName == "landing"
        disp('--- Waypoint Reached: Start grasping --- \n\r');
        actionManager.setCurrentAction("grasping");
    end

    if mod(sim.loopCounter, round(1 / sim.dt)) == 0
        [roll, pitch, yaw] = RotationMatrixToRPY(robotModel.wTv(1:3, 1:3));
        fprintf('t = %.2f s | Action: %s | alt = %.2f m\n', sim.time, actionManager.currentActionName, robotModel.altitude);
        fprintf('Position x = %.2f, y = %.2f, z = %.2f \n', robotModel.eta(1), robotModel.eta(2), robotModel.eta(3));
        fprintf('Orientation roll %.2f, pitch %.2f, yaw %.2f \n\r', roll, pitch, yaw);
    end

    % SlowdownToRealtime(dt);
end

logger.plotAll();
delete(unity);
