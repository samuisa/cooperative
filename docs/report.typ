#set page(
  paper: "a4",
  margin: (x: 2cm, y: 2cm),
)
#set text(font: "New Computer Modern", size: 10pt)
#set par(justify: true)
#set heading(numbering: "1.1")
#set enum(numbering: "1.a.")
#set math.equation(numbering: "(1)")

// Macro equivalences from LaTeX preamble
#let red(body) = text(fill: rgb("#ff0000"), body)
#let vec(body) = $bold(body)$
#let mat(body) = $bold(body)$
#let cframe(body) = $angle.l #body angle.r$
#let prescript(tl, bl, base) = $attach(base, tl: #tl, bl: #bl)$
#let argmin = math.op("arg min", limits: true)

// Frontmatter
#set page(numbering: "i")
#counter(page).update(1)

#align(center)[
  #v(1cm)
  #text(size: 20pt)[#smallcaps[Cooperative Robotics]]
  #v(6.5cm)
  Authors: "names" \
  Email: "email" \
  Date: "date"
]

#pagebreak()

// Mainmatter
#set page(numbering: "1")
#counter(page).update(1)

#heading(numbering: none)[General notes]

- Exercise 1 is done with the ROBUST matlab main and unity visualization tools. Exercises 2-3 are done with the Franka simulation tools.
- Provide only the figures, tables and formulas requested. In case of formulas, shortly define all symbols.
- Graphs should always report the units of measure in both axes, and legends whenever relevant.
- Add vertical bars to plots to highlight periods of time (e.g. when one action is active), or horizontal ones to highlight thresholds (e.g. the minimum altitude value).
- Report the thresholds whenever relevant.
- Report the mathematical formula employed to derive the task Jacobians and the control laws when asked, including where they are projected.
- Provide your answers in the subsection where the question is made.

Use the following template when you need to discuss the hierarchy of tasks of a given action or set of actions. Please report the tasks in the same order as in the unified hierarchy implemented in your code.

#figure(
  table(
    columns: 5,
    align: center + horizon,
    stroke: none,
    table.hline(stroke: 0.8pt),
    table.header(
      [Task], [Type], [$cal(A)_1$], [$cal(A)_2$], [$cal(A)_3$]
    ),
    table.hline(stroke: 0.5pt),
    [Task name A], [I], [1], [], [1],
    table.hline(stroke: (dash: (array: (0.5pt, 1.5pt)), thickness: 0.3pt)),
    [Task name B], [I], [2], [1], [],
    table.hline(stroke: (dash: (array: (0.5pt, 1.5pt)), thickness: 0.3pt)),
    [Task name C], [E], [], [2], [2],
    table.hline(stroke: 0.8pt),
  ),
  caption: [Example of actions/hierarchy table: a number in a given cell represents the priority of the control task (row) in the hierarchy of the control action (column). The type column indicates whether the objective is an equality (E) or inequality (I) one.],
) <tbl:actions_table>

#pagebreak()

= Exercise 1: Implement a Complete Mission

Implement several actions to reach a point, land, and then perform the manipulation of a target object.

Initialize the vehicle in a position that allows you to test all the tasks. Then, use a "safe waypoint navigation action" to reach the following position:
#math.equation(block: true, numbering: none)[
  $ bold((10.5, 37.5, -38, 0, -0.06, 0.5)^top) $
]
Then land, aligning to the nodule. In particular, the $x$ axis of the vehicle should align to the projection, on the inertial horizontal plane, of the unit vector joining the vehicle frame to the nodule frame.
Once landed, implement a "fixed-based manipulation action" to reach the target nodule. During this manipulation phase, the vehicle should not move for any reason.

Considering that the goal position for the vehicle could be not so precise with respect to the position of the nodule, implement a solution that guarantees that, once landed, the nodule is certainly within the manipulator's workspace. Also, remember that disturbances could act on the system at all times.

The requirement is that the landing is accomplished after a correct alignment and distance to the nodule are achieved. Once landed, the vehicle cannot move so the nodule must be in front at a correct distance. Every prerequisite tasks must thus be guaranteed before touching the seabed. The implemented solution should be as much as possible robust to change of the tasks' gains.

If needed, you can change also the vehicle's goal position if you need to stress the system and force certain tasks to activate (e.g., the distance to the nodule one).

== Report the unified hierarchy of tasks used, the actions and their tasks, specifying their priorities in each action.

#v(1cm)

```matlab

safe_navigation_tasks = {task_altitude_min, task_misalignment, task_position, task_orientation};
landing_tasks         = {task_altitude_control, task_misalignment, task_position};

unified_list          = {task_altitude_min, task_altitude_control, task_misalignment, task_position, task_orientation};

actionManager = ActionManager(robotModel);
actionManager.addAction("safe_navigation", safe_navigation_tasks);
actionManager.addAction("landing", landing_tasks);
actionManager.setUnifyingTaskList(unified_list);

actionManager.setCurrentAction("safe_navigation");
task_set = safe_navigation_tasks;
```

== Provide a plot of all activation functions. Clearly separate the change of action with vertical lines

== Provide a plot of the altitude, including the boundaries of the activation functions. The plot should clearly show that the altitude stays within bounds. Provide a separate plot with the depth and desired depth. The combination of plots should show that the robot deviates from the desired depth to accomplish the altitude task.

== Provide a plot that shows the alignment to the target. Show that the vehicle completes the alignment before landing on the seafloor and not vice-versa.

== Provide the calculation for the Jacobian relationship for the Alignment to Target control task.

#pagebreak()

= Exercise 2: Bimanual manipulation

// #figure(
//   image("dh-diagram.png", width: 100%),
//   caption: [Robot Specifications],
// ) <fig:robot_spec>

// #figure(
//   image("initial_position.png", width: 60%),
//   caption: [Initial position of the robots],
// ) <fig:1>

// // #figure(
// //   image("Diapositiva2.JPG", width: 100%),
// //   caption: [E-E frame and Tool frame of Left Arm],
// // ) <fig:2>

// #figure(
//   image("grasping_position.png", width: 60%),
//   caption: [Relative orientation at the grasping position],
// ) <fig:3>

In this exercise it is required to perform a bimanual manipulation by implementing the task priority algorithm considering two manipulators as a single robot. The manipulator adopted for this assignment is the Franka Panda by Emika. A simulation in python is provided, in order to visualize the two robots and test your Matlab implementation.

+ The transformations between the world and the base of each robot must be computed knowing that:
  + The left arm base coincides with the world frame.
  + The right arm base is rotated of $pi$ w.r.t. z-axis and is positioned 1.06 m along the x-axis and -0.01 m along the y-axis.

+ The transformation from each base to the respective end-effector is given in the code and is retrieved from the URDF model thanks to the _Robotic System Toolbox_ of Matlab.

+ Then, define the tool frame for both manipulators; the tool frames must be placed at 21.04 cm along the z-axis of the end-effector frame and rotated with an angle of -44.9949 deg around the z-axis of the end-effector.

+ Implement a "move to" action that includes the joint limits task.

+ The first phase foresees to move the tool frame of both manipulators to the grasping points, by implementing a "move to" action and its corresponding tasks. Define the goal frames for each manipulator such that their origin corresponds to the grasping points. *HINT*: the position of the grasping points can be computed by knowing the origin of the object frame $attach(upright(O), tl: w, br: o)$ and the object length $l_"obj"$. The goal orientation of the tool frames is obtained by rotating the tool frames 30 deg around their y-axis.

  $ attach(upright(O), tl: w, br: o) = [0.5, 0, 0.59]; $
  $ l_"obj" = 12 #text[(cm)]. $

+ During this phase of the mission, the following safety tasks must be implemented: _end-effector minimum altitude_, _minimum manipulability_ and _joint limits_. The joint limits specifications can be found in the datasheet of the robot. The minimum altitude from the table should be 15 cm.

Once the manipulators reach the grasping points, the second phase of the mission should start. Now, implement the Bimanual Rigid Grasping Constraint task to carry the object as a rigid body.

+ Define the object frame as a rigid body attached to the tool frame of each manipulator. *HINT:* Compute this quantity after reaching the grasping point.
+ Define the rigid grasp task.
+ Then, move the object to another position while both manipulators hold it firmly, e.g. $attach(upright(O), tl: w, br: g) = [0.65, -0.35, 0.28]^top (m)$
+ Note that the transition for the _Bimanual Rigid Constraint_ should be a binary one, i.e., without smoothness. This is the nature of the constraint, i.e., either it exists or not. Modify the _ActionManager_ accordingly.

Once the object has been moved to the required position you have to implement a final phase of the mission in which the joint velocities are set to zero, and every task is deactivated except for the minimum altitude task. This is mainly useful to deploy the code on the real robots.

Repeat the simulation, using a different goal position or by changing the grasping in such a way that one of the two manipulators activates multiple safety tasks, to stress the constraint task.

== Report the unified hierarchy of tasks used and their priorities in each action.

== Provide the Bimanual Rigid Grasping Constraint Jacobian, and report how was the task reference computed.

== Provide the following plots: The object velocity, the difference between the object velocity and the left manipulator tool velocity, the difference between the object velocity and the right manipulator tool velocity, the difference between the left and right manipulators actual tool velocity, a plot of all activation functions differentiating clearly left and right manipulators. The plots should convey the idea that, despite multiple activation, the two manipulators deviate from the original desired object velocity but they do it in the same way.

== As a confirmation, provide a plot of the distance and rotation vector between the two end-effectors. Clearly delineate the instant when the grasping starts. The plot should clearly demonstrate that the rigid grasp is satisfied.

#pagebreak()

= Exercise 3: Cooperative manipulation

In this exercise, it is required to perform cooperative manipulation by implementing the task priority algorithm considering the two Franka Panda manipulators as two distinct robots.

+ The first phase foresees to move the tool frames to the grasping points, by implementing the "move to" action for both manipulators. *Please note: each manipulator has his own Task Priority Inverse Kinematic Algorithm*. Define the goal frames for each manipulator such that their origin corresponds to the grasping points. *HINT*: the position of the grasping points can be computed by knowing the origin of the object frame $attach(upright(O), tl: w, br: o)$ and the object length $l_"obj"$. The goal orientation of the tool frames is obtained by rotating the tool frames 30 deg around their y-axis.

  $ attach(upright(O), tl: w, br: o) = [0.5, 0, 0.59]^top (m); $
  $ l_"obj" = 12 #text[(cm)]. $

  During this phase of the mission, the following safety tasks must be implemented: _end-effector minimum altitude_, _minimum manipulability_ and _joint limits_. The joint limits specifications can be found in the datasheet of the robot. The minimum altitude from the table should be 15 cm.

+ Once the manipulators reach the grasping points the second phase of the mission should start. In this phase, the cooperation policy ensures that the two agents carry out the manipulation task together.
  + Define the object frame as a rigid body attached to the tool frame of each manipulator.
  + You have to move the object to another position while both manipulators hold it firmly. The desired object goal position is
    $ attach(upright(O), tl: w, br: g) = [0.60, 0.40, 0.48]^top (m) $
  + Compute the _non-cooperative_ object frame velocities. *HINT:* Suppose manipulators communicate ideally and can exchange the respective end-effector velocities
  + Apply the coordination policy to the _non-cooperative_ object frame velocities.
  + Compute the _cooperative_ object frame velocities.

+ Once the object has been moved to the required position you have to implement a final phase of the mission in which the joint velocities are set to zero, and every action is deactivated except for the minimum altitude task.

Again, test it twice, once with the provided (reachable) goal, and then with a goal or with a different grasp configuration that triggers the activation of multiple safety tasks. The idea is that this second position should trigger the cooperation policy (i.e., the cooperative velocity of one manipulator should be different than the original desired object velocity, and that the cooperative velocity is very similar to its non cooperative one, showing that the other robot adapts).

== Report the two unified hierarchies of tasks used, for TPIK1 and TPIK2, and each action that was defined. Report clearly which action is used by TPIK1 and TPIK2 in the cooperative algorithm.

```matlab
% 2. Left Arm Action hierarchies
% TPIK 1 actions (autonomous / non-cooperative)
goToObjectTasksLeft     = {jointLimitsLeft, minAltLeft, leftManipulabilityTask, leftToolTask};
moveObjectTasksLeft     = {jointLimitsLeft, minAltLeft, leftManipulabilityTask, moveObjectTaskLeft_1};
stopTasksLeft           = {minAltLeft, stopTaskLeft};

unified_task_list = {jointLimitsLeft, minAltLeft, leftManipulabilityTask, leftToolTask, moveObjectTaskLeft_1, stopTaskLeft};

% TPIK 2 action (cooperative: constrained velocity at priority 1)
coopMoveTasksLeft       = {moveObjectTaskLeft_2, jointLimitsLeft, minAltLeft, leftManipulabilityTask};
```

== Provide the following plots: The object velocity, the left manipulator non-cooperative tool velocity, the right manipulator non-cooperative tool velocity, the cooperative tool frame velocity; the actual left and right tool velocities. A plot of all activation functions differentiating clearly left and right manipulators. The plots should convey the idea that even if one of the two agents cannot track the desired object velocity while the other agent can, the other agent adapts to its velocity.

== As a confirmation of the correctness of the approach, provide a plot of the distance and rotation vector between the two end-effectors. Clearly delineate the instant when the grasping starts. The plot should clearly demonstrate that the rigid grasp is satisfied.
