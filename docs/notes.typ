#set document(
  title: "Cooperative Robotics",
  author: "Enrico Simetti",
)

#set page(
  paper: "a4",
  margin: (x: 2.5cm, y: 2.5cm),
  numbering: "1",
)

#set text(
  font: "New Computer Modern",
  size: 11pt,
  lang: "en",
)

#set heading(numbering: "1.1.1")
#set math.equation(numbering: "(1)")

// Helper functions for clean Typst math formatting (zero LaTeX commands)
#let t(x) = math.upright(x)
#let transp = math.top
#let pinv = math.hash
#let dotp = math.bullet
#let crossp = math.and
#let defeq = $stretch(=)^Delta$
#let frame(x) = $⟨#x⟩$
#let pre(sup, sub, base) = $attach(#base, tl: #sup, bl: #sub)$
#let preone(sup, base) = $attach(#base, tl: #sup)$
#let preb(sub, base) = $attach(#base, bl: #sub)$

// Title Page
#align(center)[
  #v(3cm)
  #text(size: 24pt, weight: "bold")[COOPERATIVE ROBOTICS]
  #v(0.5cm)
  #text(size: 14pt)[v4.4 17-03-2023]
  #v(2cm)
  #text(size: 16pt, weight: "semibold")[Enrico Simetti]
  #v(0.5cm)
  #text(size: 12pt)[
    DIBRIS - University of Genova \
    ISME Interuniversity Research Center on Integrated Systems for Marine Environment \
    Via Opera Pia 13, Genova, Italy \
    `enrico.simetti@unige.it`
  ]
]

#pagebreak()

#outline(depth: 3, indent: auto)

#pagebreak()

= Introduction

The employment of cooperating robots (or collaborative or coordinating) for executing complex activities is receiving a great interest by the scientific and industrial communities. Robots can cooperate to map an area, to execute underwater surveys, to assemble a piece, or to transport an object in a new location just to name but a few examples.

In a dual-arm work cell, the two arms need to be coordinated to assemble a piece. In a mapping scenario, two vehicles might coordinate themselves to achieve the mapping in a more efficient way, rather than proceeding without coordination. Arms and vehicles constitute the basic robotic structures, or basic units, which could be employed either as individual agents or as coordinated operating parts within more complex organizations, characterized by enhanced overall operational capabilities. Therefore, a mobile manipulator, i.e., a vehicle endowed with an arm, is a more powerful robotic agent, as it benefits from the capabilities of each of its composing subsystems. Two or more mobile manipulators can then cooperate to transport a big object toward a new location.

While each basic robotic unit is accomplishing its main goal, it also has to take care of many other objectives. While mapping an area, a vehicle needs to avoid possible obstacles, whereas a robotic arm doing manipulation on some object needs to comply with the constraints dictated by its joint limits.

Therefore, to simplify the cooperation of multiple robotic units, each basic unit (arm or vehicle) should be supported by a unified functional and algorithmic architecture, satisfying the following requirements:
+ automatically guaranteeing all safety and operational-enabling unit-specific conditions;
+ best-accomplishing to externally provided commands;
+ operating without structural changes also when assembled with other ones.

For the aforementioned reasons, these notes will first focus on the development of a task priority based approach to the control of each basic unit.

== Centralized versus Decentralized Control Architectures

An *Individual Robotic Agent* (for short an *agent*) is any robotic structure having its motion governed by an associated, suitably designed, centralized agent control system (*agent-controller*). The agent-controller exploits, without any restriction:
+ all information relevant to the whole geometric and kinematic model of the underlying robotic structure;
+ the real-time measurements of any needed variable from the inside of the robotic structure;
+ the real-time acquisition of any additional environmental information provided by endowed sensors; and the operational commands to which the agent has to obey at best.

A *Multi Robotic Agent* (*multi-agent*) is instead intended as the aggregation, or collection, of different agents, which results when multiple agents are employed for executing cooperative activities, via the aid of a suitably implemented coordination policy, established among their individual agent-controllers, supported by real-time information exchanges with them.

In the multi-agent case, the information exchange should be a proper subset of the complete one that would correspond to a full-exchange of the individual information of each agent. If this were not the case, we would re-enter in the centralized case, as the coordination policy would have access to all information.

Let us consider a paradigmatic case, depicted in @fig:ctrl_arch. A mobile manipulator has its own agent-controller. A second arm has a standalone single-agent controller. If the mobile manipulator is upgraded to become a dual-arm mobile manipulator, should the two original single-agent controllers be coordinated? Or should a new single-agent controller be devised? Clearly, the multi-agent controller cannot have the same performances as the centralized one.

#figure(
  rect(width: 90%, height: 4cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      *(a)* Single-agent controller $A_C$ governing dual-arm mobile manipulator \
      *(b)* Multi-agent controller $C$ coordinating $A_C - 2$ (second arm) and $A_C - 1$ (mobile manipulator)
    ]
  ],
  caption: [(a) single-agent controller (b) multi-agent controller]
) <fig:ctrl_arch>

#figure(
  rect(width: 90%, height: 3.5cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      *(a)* arm #h(1cm) *(b)* vehicle #h(1cm) *(c)* mobile manipulator #h(1cm) *(d)* dual-arm mobile manipulator with $A_C$
    ]
  ],
  caption: [(a) arm (b) vehicle (c) mobile manipulator (d) dual-arm mobile manipulator]
) <fig:robot_types>

Looking at @fig:robot_types it is clear how the dual-arm mobile manipulator can be seen as a general case, from which all the others can descend. In these notes we will develop a control framework, based on a task-priority approach, which is suited to handle the general case and all its downscaled ones. To this aim, Chapter 2 will first recall the fundamentals of geometry and kinematics of robots. Then, Chapter 3 will introduce the task priority approach applied to a single agent. Finally, Chapter 4 will extend the approach to cooperative agents.

#pagebreak()

= Fundamentals

== Geometric Fundamentals

The present chapter will review all basic geometric concepts and related algorithmic tools needed for later managing geometric problems regarding any type of robotic structure.

For sure, many of the concepts and formalisms presented in the initial sections are well known to the reader, possibly from previous courses. Even in this case, the reading of the chapter is recommended, at least for getting acquainted with the used notations.

=== World Coordinate System and Related Objects

A so-called *world coordinate system*, otherwise termed as the *world frame* $frame(0)$, is represented by the ordered triple of orthogonal and oriented axes $x - y - z$, corresponding to a so-called right frame (i.e., with the orientation of the $z$ axis obtained via the application of the "right-hand-rule" from $x$ to $y$) that ideal observers have agreed to use for parameterizing the surrounding space.

The concept of "ideal observer" corresponds to an ideal entity capable of monitoring the evolution of the involved geometric or physical phenomena in whatever needed details, and capable of recording them with no storage limits, as well as capable of instantaneously communicating with other ideal observers via infinite capacity and speed channels. In practice, instead, "non-ideal (real) observers" typically correspond to hardware/software subsystem organizations that, possibly distributed within the environment, perform measurements, data acquisition, data processing, data logging, data transmission, etc., but with obvious practical limitations with respect to the ideal ones.

With that in mind, the position of a point $P$ (we shall always use capital letters for indicating points in space) with respect to the agreed frame $frame(0)$ is termed as *point $P$ projected on frame $frame(0)$* and is denoted as $preone(0, P)$, and is represented by the algebraic-vector of its ordered components, respectively on the $x - y - z$ axes of $frame(0)$, that is:
$ preone(0, P) defeq mat(x_(P, 0); y_(P, 0); z_(P, 0)) $ <eq:point_proj>
where the indexes indicating the point $P$ and the frame $frame(0)$, in correspondence of each component of $preone(0, P)$ itself, only serve for recalling how such components are defined, and will be omitted in the rest of the notes, whenever the context is clearly understood. Moreover, let us trivially note that the position $preone(0, O_0)$ of the origin of frame $frame(0)$, with respect to frame $frame(0)$ itself, corresponds to the null position (i.e., the null algebraic vector).

Within such a parameterized space, other than points, we also have the so-called *applied projected vectors on frame $frame(0)$*, simply defined and denoted as
$ preone(0, [P - Q]) defeq [preone(0, P) - preone(0, Q)], $ <eq:applied_vec>
corresponding to the algebraic vector of the components on $frame(0)$ of the oriented segment that starting from point $Q$ reaches point $P$.

Accordingly with its definition, an applied projected vector cannot be parallel shifted. Indeed, if we were instead parallel shifting it into another $preone(0, [P' - Q'])$, then we should consider it as a different vector. Finally, let us note how a projected point $preone(0, P)$ can be seen as an applied projected vector on frame $frame(0)$, with starting point the origin of frame $frame(0)$:
$ preone(0, P) = preone(0, [P - O_0]). $ <eq:point_as_applied>

An important extension is the concept of *projected vector on frame $frame(0)$* denoted as
$ preone(0, (P - Q)) defeq (preone(0, P) - preone(0, Q)), $ <eq:proj_vec>
which now includes the entire class of applied projected vectors on frame $frame(0)$, which are each one a parallel shift of a given seminal one $preone(0, [P - Q])$. The use of round brackets, in lieu of square ones, underlines this difference. Moreover, let us introduce a more compact vector notation:
$ preone(0, v_(P, Q)) defeq (preone(0, P) - preone(0, Q)), $ <eq:compact_vec>
where the indication of the seminal points is maintained. Whenever the context is clear, the projected vector will be indicated simply as $preone(0, v)$. Moreover, accordingly with the so-called Grassman rule, note that a position point $preone(0, P)$ can also be represented as
$ preone(0, P) = preone(0, Q) + preone(0, v), $ <eq:grassman>
i.e., as a position point translated toward the desired position, accordingly with the translation provided by a given projected vector.

Finally, within the space parameterized by $frame(0)$, a special ordered triple of projected vectors can be further introduced as
$ preone(0, i_0) defeq mat(1; 0; 0) = mat(1, 0, 0)^transp, quad preone(0, j_0) defeq mat(0; 1; 0) = mat(0, 1, 0)^transp, quad preone(0, k_0) defeq mat(0; 0; 1) = mat(0, 0, 1)^transp, $ <eq:unit_vecs>
corresponding to the well-known so-called projected unit vectors of the $x - y - z$ axes of frame $frame(0)$, projected on frame $frame(0)$ itself.

=== Other Coordinate Systems

Once the ideal observers have agreed about the world coordinate system $frame(0)$, they can also agree on the use of other coordinate systems, of which at least one of them is positioned with respect to the originally agreed frame $frame(0)$; and each one of the others still positioned with respect to $frame(0)$ (directly or indirectly through other frames).

We can represent how a possible positioning of different frames $frame(1), frame(2), frame(3)$ has been progressively performed by starting from the seminal one $frame(0)$ via a directed graph. Within such a graph, the tips of the arrows joining one frame with another are used for indicating a corresponding positioned frame, otherwise termed as a *referring frame*, while the tails indicate the corresponding *referred frame*, i.e., the one with respect to which the frame at the tip has been positioned. By proceeding in this way a so-called *tree of frames* (a connected graph) can consequently be constructed, as agreed by all the observers, termed as the *agreed universe of frames*. Let us note how, when positioning a referring frame $frame(b)$ with respect to a referred one $frame(a)$, then the point of view of an observer fixed with the referred frame $frame(a)$ (i.e., just looking to where $frame(b)$ actually is located with respect to him) is de-facto implicitly adopted.

To describe the positioning of a generic frame $frame(b)$ with respect to another one $frame(a)$, the following set of information data is needed:
$ { preone(a, O_b) ; (preone(a, i_b), preone(a, j_b), preone(a, k_b)) }, $ <eq:frame_info>
composed by where the origin $O_b$ of frame $frame(b)$ is located w.r.t. $frame(a)$, i.e., the projection of $O_b$ on the referred frame $frame(a)$, indicated as $preone(a, O_b)$; and the ordered triple of unit vectors of $frame(b)$, each one represented with components on frame $frame(a)$. The second set of information serves for establishing which is the orientation of frame $frame(b)$ with respect to frame $frame(a)$.

==== Orientation Matrices

Let us represent the orientation information described above in a $3 times 3$ matrix, termed *orientation matrix* $pre(a, b, R)$, where the above defined vectors are orderly inserted as:
$ pre(a, b, R) defeq mat(preone(a, i_b), preone(a, j_b), preone(a, k_b)). $ <eq:rot_mat>

Such a matrix turns out to be of orthonormal type, since its columns are orthogonal unitary algebraic vectors, hence it satisfies
$ det(pre(a, b, R)) = 1. $ <eq:det_r>
Furthermore, still due to the orthonormal property, the following equations hold:
$ pre(a, b, R) pre(a, b, R)^transp = I_(3 times 3) $ <eq:r_rt>
$ pre(a, b, R)^transp pre(a, b, R) = I_(3 times 3) $ <eq:rt_r>
implying that
$ pre(a, b, R)^transp = pre(a, b, R)^(-1). $ <eq:r_inv>

Let us now consider two frames $frame(a), frame(b)$, for which it is known the orientation matrix $pre(a, b, R)$ of the second one with respect to the first one. Further consider a generic geometric vector $v$, whose projection $preone(b, v)$ is also known. Let us now perform a change of projection coordinate for vector $v$, i.e., let us devise a formula for deducing its projection $preone(a, v)$ on frame $frame(a)$. To this aim, let us formally express the geometric vector $v$ as the linear combination of the unit vectors of frame $frame(b)$:
$ v = i_b x_b + j_b y_b + k_b z_b. $ <eq:vec_lin_comb>
After projecting on frame $frame(a)$ one obtains
$ preone(a, v) = preone(a, i_b) x_b + preone(a, j_b) y_b + preone(a, k_b) z_b, $ <eq:vec_proj_a>
which rearranged in matrix form becomes
$ preone(a, v) = mat(preone(a, i_b), preone(a, j_b), preone(a, k_b)) mat(x_b; y_b; z_b) = pre(a, b, R) preone(b, v), $ <eq:change_coord_vec>
which represents the formula for the change of coordinates of a projected vector.

Now, by inverting the above we get
$ preone(b, v) = pre(a, b, R)^(-1) preone(a, v) = pre(a, b, R)^transp preone(a, v). $ <eq:change_coord_vec_inv>
However, if the change of coordinate problem had been cast with the roles of frames $frame(a)$ and $frame(b)$ swapped, we would have obtained
$ preone(b, v) = pre(b, a, R) preone(a, v), $ <eq:change_coord_vec_swap>
then, due to the arbitrariness of $v$, it follows that we must necessarily have that
$ pre(a, b, R)^transp = pre(b, a, R), $ <eq:rt_swap>
which represents the simple formula for knowing the orientation of a first frame with respect to a second one, once the orientation of the second one is known with respect to the first. In particular, the above equation implies the following inner structure of $pre(a, b, R)$:
$ pre(a, b, R) = mat(preone(a, i_b), preone(a, j_b), preone(a, k_b)) = mat(preone(b, i_a)^transp; preone(b, j_a)^transp; preone(b, k_a)^transp) $ <eq:r_inner>
which provides a very easy means for immediately looking at the mutual orientations between two given frames.

==== Evaluation of Orientation Matrices within Trees of Frames

Let us consider a chain of $n + 1$ frames, for which we only evidence their cascaded orientation matrices $pre(i-1, i, R), i = 1, ..., n$. We want to deduce the orientation matrix $pre(0, n, R)$ from the last frame with respect to the first one. To this aim, let us extend the problem considered in the previous section, and let us assume to know the projection $preone(n, v)$ of a generic vector $v$ on the last frame, and then let us evaluate its projection $preone(0, v)$ on the first one. Repeating backwardly the change of coordinate formula developed in the previous section, one obtains:
$ preone(0, v) = (pre(0, 1, R) pre(1, 2, R) dots.c pre(i-1, i, R) dots.c pre(n-1, n, R)) preone(n, v), $ <eq:chain_vec>
that, accordingly with the arbitrariness of $v$, allows stating that
$ pre(0, n, R) = pre(0, 1, R) pre(1, 2, R) dots.c pre(i-1, i, R) dots.c pre(n-1, n, R). $ <eq:chain_r>

=== Transformation Matrices

In the previous sections we have focused on the representation of the mutual orientation between two frames, neglecting the position information represented by $preone(a, O_b)$. Let us now introduce a compact notation that takes into account both the positioning information and the orientation one in a $4 times 4$ matrix
$ pre(a, b, T) defeq mat(pre(a, b, R), preone(a, O_b); 0_(1 times 3), 1), $ <eq:trans_mat>
which is termed *Transformation Matrix* of frame $frame(b)$ with respect to frame $frame(a)$. The reasons why the above matrix is constructed to be $4 times 4$, with the first three elements of the fourth row always zero, and the last one always unitary, will be clarified in the sequel.

Let us consider a frame $frame(b)$, positioned with respect to $frame(a)$ within an agreed universe, via its transformation matrix $pre(a, b, T)$. Let us further assume to know the position $preone(b, P)$ of a generic point $P$ with respect to frame $frame(b)$ and let us compute its position $preone(a, P)$ with respect to frame $frame(a)$.

The above stated problem can be trivially solved, by observing that it will necessarily be
$ preone(a, P) = preone(a, O_b) + pre(a, b, R) preone(b, P) $ <eq:point_trans>
as changing the coordinates of a projected point from one frame to another one always requires its reference origin to be changed accordingly.

Let us now represent projected points via the so-called *homogeneous coordinates*, i.e., via the following $4 times 1$ algebraic vector
$ preone(b, overline(P)) = mat(preone(b, P); 1) $ <eq:hom_point>
where the scalar value $1$ is always added as the fourth component. Then, exploiting this representation, the change of coordinates formula for a point can be more compactly rewritten as
$ preone(a, overline(P)) = pre(a, b, T) preone(b, overline(P)). $ <eq:hom_trans>
Following similar steps as done for orientation matrices, it is possible to show that
$ pre(a, b, T)^(-1) = pre(b, a, T). $ <eq:t_inv_swap>
Moreover, the inversion of a transformation matrix can be found as:
$ pre(a, b, T)^(-1) = mat(pre(a, b, R)^transp, -pre(a, b, R)^transp preone(a, O_b); 0_(1 times 3), 1). $ <eq:t_inv_explicit>

==== Evaluation of Transformation Matrices within Trees of Frames

Let us again consider a chain of $n + 1$ frames. Following the same idea exploited for orientation matrices, consider as known the position of a point $P$ with respect to the last frame, i.e., $preone(n, P)$. Then, its position w.r.t. the first frame $frame(0)$ can be found by repeatedly using the change of coordinates formula
$ preone(0, overline(P)) = (pre(0, 1, T) pre(1, 2, T) dots.c pre(i-1, i, T) dots.c pre(n-1, n, T)) preone(n, overline(P)) $ <eq:chain_hom_point>
that, accordingly with the arbitrariness of $P$, allows stating that
$ pre(0, n, T) = pre(0, 1, T) pre(1, 2, T) dots.c pre(i-1, i, T) dots.c pre(n-1, n, T). $ <eq:chain_t>

=== Free from Coordinate Notation

In the previous sections, we have shown how to change the projection of points, vectors and applied vectors to a different frame within an agreed universe of frames. It was shown how a frame can be described via different equivalent positioning with respect to the other frames. This makes the original agreed world frame $frame(0)$ actually lose its character of privilege, which was only apparently assigned to it.

Therefore, let us introduce the so-called *free from coordinate notation*, for indicating points, vectors and applied vectors without mentioning any projection frame since, in force of existing transformation equivalence, it can be any one among the agreed ones.

More precisely, in terms of free from coordinate notation, points, vectors, and applied vectors, will be more simply denoted as:
- $P$ -- Capital letters for points;
- $v = (P - Q)$ -- lower case letters, or round parentheses difference of points, for vectors;
- $[P - Q]$ -- square bracketed difference of points, or a vector-point couple $(v, Q)$ for applied vectors;

where the introduced notation identifies, for each item, the entire class of the associated projections, which transform each other via coordinate changes.

It must be explicitly noted how, with the use of such a notation, the corresponding items result into symbolic items, each one of them generally termed as a *geometric-vector*, or a *geometric-point*. Instead, their projected equivalent forms are *algebraic-vectors* (i.e., $3 times 1$ matrices, or $4 times 1$ in case of homogeneous coordinates).

Finally note how even the notation for denoting frames, say for instance a generic frame $frame(a)$, can be itself also interpreted as a free-from-coordinates notation, where the explicit indication of its referring frame is avoided, since it could actually be any one of the other frames within the agreed universe.

=== Universes of Frames and Reference Systems

The present subsection is more of conceptual nature than technical. It will fix some further concepts (mainly the concept of Reference System) that will permeate the contents of all the successive chapters.

We can start the discussion by noticing how the agreed universe of frames (i.e., coordinate systems) as well as the Euclidean space (i.e., the whole set of points parameterized by each frame of the agreed universe) has been de-facto presented as if they were "static entities" not subjected to any change after their establishment. Of course, this is definitely not true, since if we now explicitly consider time, and also assume the frames of a universe maintaining their "individuality along time", then we certainly have situations where at least some of the universe frames are changing their transformation matrices along time, with respect to at least one of the other frames of the universe itself.

So, if we have a frame $frame(a)$ of the universe exhibiting such a behavior, at a first glance we might consequently say that $frame(a)$ is therefore "moving" inside the universe, with respect to each one of the frames with respect to which it is changing its transformation matrices.

However, if we conversely consider one or more of such other frames (i.e., those with respect to which $frame(a)$ has been at a first glance considered "moving") we could say that each one of them is moving with respect to $frame(a)$. This is in total accordance with the trivial well-known fact that the concept of motion is a relative one.

As the consequence of motion relativity, when at least one frame of a universe changes in time its transformation matrix with respect to other frames, we can only say that it is the configuration of the entire universe which is actually changing. The interpretation for such changes is left to the "adopted point of view", i.e., the frame from which such changes are observed.

For a given frame $frame(a)$, we can consequently adopt the free-from-coordinates notation $frame(a)(t)$ for representing it within the time-varying context induced by its supporting entire class of now time-varying transformation matrices $pre(i, a, T)(t), i = 1, ..., n$, with respect to all other frames of the universe. If we also consider points characterized by their own "individuality" along time, we can use the free-from-coordinate notation $P(t)$ to denote them. A point that does not change its position with respect to a frame $frame(a)(t)$ is a point "attached" to $frame(a)(t)$; nevertheless, it can still be a point moving within the universe, if and only if $frame(a)(t)$ is moving in the previously specified relative sense.

Motions within the universe are also allowed for "individual vectors" (applied or not), as the result of the motion assigned to their identifying points.

At this point, let us consider the set of individual points which are not varying their position with respect to $frame(a)(t)$ itself, and let us term such a rigid space as the *Reference System* established by frame $frame(a)(t)$, to be for instance denoted as $Sigma_a (t)$.

Let us note that any other frame $frame(b)(t)$ exhibiting a constant position and orientation with respect to $frame(a)(t)$, shares with it the same rigid space. Hence, a reference system can also be intended as established by the entire class of additional frames that maintain constant position and orientation with respect to the given one.

Intrinsic to the definition of reference system (or rigid space) is the possibility of enlarging the original universe of frames with the infinite continuous sets of frames belonging, each one of them, to the reference systems of the original ones. This possibility makes the universe become continuous also with respect to frames, as it was already as regards points, vectors and applied vectors. Furthermore, the originally agreed discrete set of frames actually loses its character of privilege. Indeed, any collection of frames within the different reference systems could be used for constructing (or in a sense reconstructing) the same universe.

Finally, let us explicitly note how there exists a general tendency to consider the three distinct terms "frames" (i.e., "coordinate systems"), "reference systems/rigid spaces" and "ideal observers", as synonymous one of the other, notwithstanding the fact that they are slightly differently originated concepts. For instance, an observer should be more properly assigned to a reference system rather than to a specific frame, i.e., it should be delocalized within the assigned reference system. However, its attachment to a specific frame is in any case accepted, within the obvious understanding of considering it equivalent to any other attached to a frame of the same reference system (i.e., they all are de-facto the same observer).

=== Three-parameter Representation of Orientation Matrices

For the subsequent developments, it is now important to introduce other more compact ways of representing an orientation matrix $pre(a, b, R)$ between two generic frames $frame(a), frame(b)$.

To this aim, let us recall that orientation matrices are orthonormal, therefore their $9$ elements must satisfy the following $6$ constraints:
- *Unimodularity.* Its three columns (rows) are unit vectors, that is
  $ preone(a, i_b)^transp preone(a, i_b) = 1, quad preone(a, j_b)^transp preone(a, j_b) = 1, quad preone(a, k_b)^transp preone(a, k_b) = 1. $ <eq:unimod>
- *Orthogonality.* Its three columns (rows) are orthogonal to each other, that is
  $ preone(a, i_b)^transp preone(a, j_b) = 0, quad preone(a, j_b)^transp preone(a, k_b) = 0, quad preone(a, k_b)^transp preone(a, i_b) = 0. $ <eq:orthog>

Therefore, due to the existence of the $6$ constraints shown above, it is possible to represent $pre(a, b, R)$ with three parameters only, even if in a non-unique manner.

==== Euler angles

Any orientation can be achieved by composing three elementary rotations in sequence. These can occur either about the axes of a fixed coordinate system (*extrinsic rotations*), or about the axes of a rotating coordinate system (*intrinsic rotations*) initially aligned with the fixed one. Usually the rotating frame is assumed attached to a rigid body. We have the following distinction:
- *Proper Euler angles*: $z - x - z, x - y - x, y - z - y, z - y - z, x - z - x, y - x - y$
- *Tait-Bryan angles*: $x - y - z, y - z - x, z - x - y, x - z - y, z - y - x, y - x - z$

The notation $z - y' - x''$ denotes an intrinsic rotation, first around the axis $z$, then about the newly found axis $y'$ and finally about the axis $x''$. The sequence corresponds to the yaw-pitch-roll sequence, which is the most used:
$ pre(a, b, R) = R_z (psi) R_y (theta) R_x (phi). $ <eq:rpy>

==== Exponential (Angle-Axis) Representation

A particularly interesting minimal representation of 3D rotation matrices is the so-called *exponential* or *angle-axis representation*. To introduce such a parameterization, let us recall the definition of the exponential of a matrix operator. Given a real square matrix $M in bb(R)^(n times n)$ and $theta in bb(R)$, the exponential matrix of $theta M$ belongs to $bb(R)^(n times n)$ and is defined as
$ e^(theta M) = sum_(k=0)^infinity ((theta M)^k) / (k!). $ <eq:mat_exp>

Then, let us consider two frames $frame(alpha), frame(beta)$, initially coinciding. Let us further consider an applied geometric unit vector $(v, O_alpha) = (v, O_beta)$ passing through the common origin of the two frames, whose initial projection on $frame(alpha)$ is the same as that on $frame(beta)$. Then let us consider that frame $frame(beta)$ (and consequently its associated reference system) is purely rotated around $v$ by an angle $theta$, even negative, accordingly with the right-hand rule.

So doing, we note that the axis-line defined by $(v, O_alpha) = (v, O_beta)$ remains common to both the reference systems of the two frames $frame(alpha), frame(beta)$ (like the axis of the hinge of a door, which belongs to the door whatever is its rotation, as well as to the wall), so we have that
$ preone(alpha, v) = preone(beta, v) defeq preone(*, v), quad forall theta, $ <eq:common_axis>
where the introduced notation $preone(*, v)$ recalls that the geometric vector $v$ can be indifferently projected on frames $frame(alpha)$ or $frame(beta)$.

Then, the orientation matrix constructed in the above way is said to be represented by its equivalent angle-axis representation that admits the following equivalent analytical expressions (*Rodrigues' formula*):
$ R(preone(*, v), theta) = e^([preone(*, v) crossp] theta) = I_(3 times 3) + [preone(*, v) crossp] sin theta + [preone(*, v) crossp]^2 (1 - cos theta), $ <eq:rodrigues>
where the last expression is the direct consequence of the fact that the matrix exponent is actually a skew-symmetric one.

==== Unit Vector Lemma

The angle-axis vector can be computed using the following "unit vector lemma". Given two frames $frame(a), frame(b)$, the following equivalence holds:
$ cases(
  (i_a crossp i_b) + (j_a crossp j_b) + (k_a crossp k_b) = 2 v sin theta,
  (i_a dotp i_b) + (j_a dotp j_b) + (k_a dotp k_b) = 1 + 2 cos theta
) $ <eq:versor_lemma_geom>
These equations allow us to compute the angle-axis vector $v theta$, from the knowledge of the rotation matrix $pre(a, b, R)$.

Let us express @eq:versor_lemma_geom in a frame of our choice, say $frame(s)$, obtaining
$ cases(
  [preone(s, i_a) crossp] preone(s, i_b) + [preone(s, j_a) crossp] preone(s, j_b) + [preone(s, k_a) crossp] preone(s, k_b) = 2 preone(s, v) sin theta,
  (preone(s, i_a) dotp preone(s, i_b)) + (preone(s, j_a) dotp preone(s, j_b)) + (preone(s, k_a) dotp preone(s, k_b)) = 1 + 2 cos theta
) $ <eq:versor_lemma_proj>
where we have defined the skew matrix as
$ [preone(s, i_a) crossp] = mat(
  0, -preone(s, i_(a_z)), preone(s, i_(a_y));
  preone(s, i_(a_z)), 0, -preone(s, i_(a_x));
  -preone(s, i_(a_y)), preone(s, i_(a_x)), 0
). $ <eq:skew_mat>
Solving @eq:versor_lemma_proj gives us $preone(s, v), theta$. Note that:
$ pre(s, a, R) = mat(preone(s, i_a), |, dots.c) quad pre(s, b, R) = mat(preone(s, i_b), |, dots.c) $ <eq:r_cols>
This means that $pre(s, a, R)$ and $pre(s, b, R)$ contain all the vectors needed in the projected versor lemma equation. From their knowledge it is possible to compute the angle-axis representation, which will be projected on the common frame $frame(s)$.

== Kinematics Fundamentals

=== Time Derivative of Orientation and Transformation Matrices

Let us start by considering the rate of change of a generic transformation matrix between two frames, within a given universe. This analysis, and in particular the analysis regarding its orientation part, will allow us to introduce the important concept of angular velocity vector.

To these aims, let us start by considering two frames $frame(a), frame(b)$, extracted from a given universe, which are assumed to be moving inside it, and in general moving one with respect to the other. This is described by the time-varying transformation matrix $pre(a, b, T)(t)$. In particular, let us adopt the point of view of an observer at all times fixed with frame $frame(a)$ (i.e., an observer in the reference system of frame $frame(a)$).

Then, the time evolution of $pre(a, b, T)(t)$ is governed by its time derivative $pre(a, b, dot(T))(t)$ taking the form
$ pre(a, b, dot(T))(t) = mat(pre(a, b, dot(R))(t), preone(a, dot(O)_b)(t); 0_(1 times 3), 0), $ <eq:tdot>
from which $pre(a, b, T)(t)$ follows via time integration, from an initial condition $pre(a, b, T)(0)$, of the following separate time integrations:
$ pre(a, b, R)(t) = integral_0^t pre(a, b, dot(R))(t) d t + pre(a, b, R)(0) $ <eq:r_int>
$ preone(a, O_b)(t) = integral_0^t preone(a, dot(O)_b)(t) d t + preone(a, O_b)(0). $ <eq:o_int>
The above equations imply and are implied by the following expressions termed progressive-sums of infinitesimal contributions associated to the corresponding time integrals:
$ pre(a, b, R)(t + d t) = pre(a, b, R)(t) + pre(a, b, dot(R))(t) d t + O(d t) $ <eq:r_taylor>
$ preone(a, O_b)(t + d t) = preone(a, O_b)(t) + preone(a, dot(O)_b)(t) d t + O(d t), $ <eq:o_taylor>
in which the notation $O(d t)$ means "infinitesimal terms of order greater than $d t$".

Let us remark how in @eq:r_taylor the sum of infinitesimal contributions $pre(a, b, dot(R))(t) d t$ does not, in general, preserve the orthogonality of the resulting matrix. Indeed, let us consider the exact form of progressive products of infinitesimal-rotation matrices, for representing the evolution $pre(a, b, R)(t)$ via a sequence of infinitesimal rotations:
$ pre(a, b, R)(t + d t) = pre(a, b, R)(t) e^([preone(b, d theta_(b\/a)) crossp]) = e^([preone(a, d theta_(b\/a)) crossp]) pre(a, b, R)(t), $ <eq:r_inf_rot>
where the infinitesimal rotation vector $d theta_(b\/a)$ has been directly defined, without any relationship with any pre-existing finite one. Note that the lower-right index $b\/a$, appearing in both projected vectors and related free-from-coordinate abstraction, has to be read as "frame $frame(b)$ with respect to $frame(a)$". This serves for recalling which is the referred frame ($frame(a)$), with respect to which the referring one ($frame(b)$) is currently infinitesimally changing its orientation.

Let us now represent the geometric vector $d theta_(b\/a)$ via the following geometric differential form
$ d theta_(b\/a) defeq omega_(b\/a) d t, $ <eq:ang_vel_def>
where the introduced geometric vector $omega_(b\/a)$ has the following properties:
- its unit vector $u_(b\/a)$ identifies at time $t$ the instantaneous axis around which frame $frame(b)$ can be considered as instantaneously rotating with respect to $frame(a)$;
- its norm $dot(alpha) defeq u_(b\/a) dotp omega_(b\/a)$ identifies the instantaneous rotation rate at time instant $t$.

Such a geometric vector is termed the *angular velocity vector* of frame $frame(b)$ with respect to $frame(a)$. Again, let us remark how the term "velocity" does not mean, in general, that the vector corresponds to the time-derivative of a pre-existing vector.

By formally substituting the definition of angular velocity @eq:ang_vel_def in @eq:r_inf_rot and then in @eq:r_taylor one obtains
$ pre(a, b, R)(t) e^([preone(b, omega_(b\/a)) crossp] d t) = e^([preone(a, omega_(b\/a)) crossp] d t) pre(a, b, R)(t) = pre(a, b, R)(t) + pre(a, b, dot(R))(t) d t + O(d t). $ <eq:r_exp_taylor>
Rearranging some terms allows finding out
$ pre(a, b, dot(R))(t) = (pre(a, b, R)(t)(e^([preone(b, omega_(b\/a)) crossp] d t) - I_(3 times 3))) / (d t) - (O(d t)) / (d t) = ((e^([preone(a, omega_(b\/a)) crossp] d t) - I_(3 times 3)) pre(a, b, R)(t)) / (d t) - (O(d t)) / (d t) $ <eq:rdot_lim>
that for $d t -> 0$ finally leads to the following (hint: represent the matrix-exponential as its power-series and then note how the ratios with $d t$ of all terms of greater infinitesimal order necessarily go to zero):
$ pre(a, b, dot(R))(t) = pre(a, b, R)(t) [preone(b, omega_(b\/a)) crossp] = [preone(a, omega_(b\/a)) crossp] pre(a, b, R)(t), $ <eq:strapdown>
which are matrix differential equations termed (for historical reasons) *Strap-down equations* of the first and second type, respectively. Such equations establish the searched structural constraints to which $pre(a, b, dot(R))(t)$ obeys and highlight that the sole cause for the time change of a rotation matrix, of a frame with respect to another one, is just the angular velocity vector of the referring frame with respect to the referred one.

=== Composition of Angular Velocity Vectors

Let us consider three frames $frame(a), frame(b), frame(c)$ for which we assume to know $omega_(b\/a), omega_(c\/b)$. We wish to evaluate $omega_(c\/a)$. In this situation we have that
$ pre(a, c, R)(t + d t) = pre(a, b, R)(t + d t) pre(b, c, R)(t + d t) = pre(a, b, R)(t) e^([preone(b, omega_(b\/a)) crossp] d t) pre(b, c, R)(t) e^([preone(c, omega_(c\/b)) crossp] d t). $ <eq:comp_ang_1>
Now, using the r.h.s. equality in @eq:r_inf_rot, let us transfer the infinitesimal orientation matrices to the right, i.e.,
$ pre(a, c, R)(t + d t) = pre(a, b, R)(t) pre(b, c, R)(t) e^([preone(c, omega_(b\/a)) crossp] d t) e^([preone(c, omega_(c\/b)) crossp] d t) = pre(a, c, R)(t) e^([preone(c, omega_(b\/a)) crossp] d t) e^([preone(c, omega_(c\/b)) crossp] d t). $ <eq:comp_ang_2>
From the previous equation, let us compute the associated incremental ratio at time $t$ as
$ (pre(a, c, R)(t + d t) - pre(a, c, R)(t)) / (d t) = (pre(a, c, R)(t) (e^([preone(c, omega_(b\/a)) crossp] d t) e^([preone(c, omega_(c\/b)) crossp] d t) - I_(3 times 3))) / (d t) $ <eq:comp_ang_3>
whose limit for $d t -> 0$ provides the following result (hint: represent the matrix exponential as series expansions; then imagine executing the resulting countable products; and then, as usual, keep into account that all ratios by $d t$ of infinitesimals of order greater than $d t$ tend to zero for $d t -> 0$):
$ pre(a, c, dot(R))(t) = pre(a, c, R)(t) [preone(c, (omega_(b\/a) + omega_(c\/b))) crossp], $ <eq:comp_ang_4>
where we recognize the strap-down equation of the first type for frame $frame(c)$ with respect to frame $frame(a)$. Consequently, we have that
$ omega_(c\/a) = omega_(b\/a) + omega_(c\/b) $ <eq:ang_vel_add>
which is commonly known as the *law of composition (or addition) of angular velocity vectors*. Finally, if we consider $frame(c) equiv frame(a)$ we immediately get the well-known result
$ omega_(a\/b) = -omega_(b\/a). $ <eq:ang_vel_neg>

As a direct consequence of the law of addition for angular velocity vectors, let us remark how the angular velocity vector $omega_(b\/a)$ between two frames $frame(a), frame(b)$, in its geometric form is actually common to that of any other couples of frames $frame(overline(a)), frame(overline(b))$ respectively belonging to their reference systems. Therefore, the notation $omega_(b\/a)$ should be more properly read as the "angular velocity vector of the whole reference system associated to frame $frame(b)$, with respect to the one associated to frame $frame(a)$". This is because the observer is not only associated with frame $frame(a)$, but actually with the whole reference system established by $frame(a)$ itself.

=== Time Derivative of Vectors

Within a given, generally time-varying universe, consider a geometric vector $s(t)$. Let us recall how such a geometric vector represents the entire class of its projected vectors within the given universe considered at time $t$. Furthermore, remember that a vector is considered "moving" inside the universe if it changes projection coordinates with respect to at least one of its frames.

Accordingly with this consideration, the way $s(t)$ changes in time its coordinates depends on the projection frame. Therefore, let us start by considering the "time derivative of a projected-vector on a frame", i.e., the time derivative of the algebraic vector representing its projection on a given frame.

To this aim, let us consider a frame $frame(a)$, with an observer associated to it. From its point of view, the observer will see the time changes occurring on the projected vector $preone(a, s)(t)$ as
$ preone(a, dot(s))(t) defeq (d) / (d t) preone(a, s)(t) defeq D preone(a, s)(t), $ <eq:proj_vec_dot>
where the shorter notation $preone(a, dot(s))(t)$ has to be intended under the implicit understanding of always performing differentiation after projection. Furthermore, accordingly with the way it is constructed (i.e., by differentiating each component of $preone(a, s)(t)$), $preone(a, dot(s))(t)$ consequently results into an algebraic vector directly defined on frame $frame(a)$.

The previous equation @eq:proj_vec_dot implies that $preone(a, s)(t)$ can be reconstructed via the simple time-integration
$ preone(a, s)(t) = integral_0^t preone(a, dot(s))(t) d t + preone(a, s)(0) $ <eq:proj_vec_int>
$ preone(a, s)(t + d t) = preone(a, s)(t) + preone(a, dot(s))(t) d t + O(d t). $ <eq:proj_vec_taylor>

==== Change of Differentiation Frame

Another observer, located on frame $frame(b)$, will see the projected vector $preone(b, s)(t)$ vary accordingly with $preone(b, dot(s))(t)$. We are interested in establishing a link between these two points of view. In general:
$ preone(b, dot(s))(t) != pre(b, a, R) preone(a, dot(s))(t). $ <eq:diff_frame_ineq>
Indeed, applying the rotation matrix $pre(b, a, R)$ to the time derivative $preone(a, dot(s))(t)$ means only the projection of the time derivative $preone(a, dot(s))(t)$ on another frame, i.e.,
$ preone(b, (preone(a, dot(s))(t))) = pre(b, a, R) preone(a, dot(s))(t), $ <eq:proj_of_dot>
where the notation on the left-hand side must be preserved due to the fact that, in general, $preone(b, (preone(a, dot(s))(t))) != preone(b, dot(s))(t)$.

Let us now formally derive the correct relationship between the two time derivatives. Let us consider the time derivative of the projected vector $preone(a, s)(t)$, but this time let us express it as the result of the projection on frame $frame(a)$ of $preone(b, s)(t)$, that is:
$ preone(a, dot(s))(t) = D preone(a, s)(t) = D (pre(a, b, R) preone(b, s)(t)) = pre(a, b, R) (D preone(b, s)(t)) + pre(a, b, dot(R)) preone(b, s)(t) = pre(a, b, R) preone(b, dot(s))(t) + pre(a, b, dot(R)) preone(b, s)(t), $ <eq:diff_frame_deriv>
which, using the strap-down equation @eq:strapdown, leads to the following two equivalent expressions:
$ preone(a, dot(s))(t) = cases(
  pre(a, b, R) preone(b, dot(s))(t) + pre(a, b, R) [preone(b, omega_(b\/a)) crossp] preone(b, s)(t),
  pre(a, b, R) preone(b, dot(s))(t) + [preone(a, omega_(b\/a)) crossp] pre(a, b, R) preone(b, s)(t)
). $ <eq:diff_frame_cases>

These equations show how $preone(a, dot(s))(t)$ generally differs from the mere projection on $frame(a)$ of the time derivative $preone(b, dot(s))(t)$ evaluated by $frame(b)$ unless $omega_(b\/a) crossp s = 0$. This would be the case when frames $frame(a)$ and $frame(b)$ exhibit no rotational motion one with respect to the other at the current instant (i.e., $omega_(b\/a) = 0$) or when $omega_(b\/a)$ is completely aligned with $s$.

The above two equivalent relationships can be expressed in a more compact notational way, once a free-from-coordinate notation is used for representing the arguments of the above appearing projected cross-product:
$ preone(a, dot(s)) = preone(a, (preone(b, dot(s)))) + preone(a, (omega_(b\/a) crossp s)) = preone(a, (preone(b, dot(s)))) - preone(a, (s crossp omega_(b\/a))) $ <eq:change_diff_proj>
which is called *law of change of differentiation frame in projected form*.

Finally, the above law can be expressed using only free-from-coordinate notations, via the definition of the following geometric vector:
$ D_a s defeq (d_a) / (d t) s defeq i_a dot(x)_a + j_a dot(y)_a + k_a dot(z)_a, $ <eq:geom_deriv_def>
which is termed as *time-derivative of a geometric vector with respect to a frame*. By simple inspection, we have that
$ preone(a, D_a s) = D preone(a, s) = preone(a, dot(s)). $ <eq:geom_proj_deriv_eq>
Consequently, we can write the *law of change of differentiation frame in geometric form*:
$ D_a s = D_b s + omega_(b\/a) crossp s = D_b s - s crossp omega_(b\/a) $ <eq:change_diff_geom>
for which the same considerations previously made for its projected form can obviously be repeated, without any change.

As a concluding remark, the time derivative $D_a s$ of a geometric vector, with respect to a frame $frame(a)$, is the same one of those evaluated with respect to any frame of its reference system. Therefore, the notation $D_a s$ should be read as the "time derivative of geometric vector $s$ with respect to the reference system associated to frame $frame(a)$".

=== Time Derivative of Constant Module Vectors

Let us consider the particular case of a vector $s$ exhibiting a constant non-zero module, that is such that $norm(s) = sigma > 0$ and $dot(sigma) = 0$, to be then differentiated with respect to a given frame $frame(a)$. To this aim, let us instrumentally consider any frame $frame(h)$ constrained to admit $s$ as one of its fixed vectors, i.e., $preone(h, dot(s)) = 0$. From the law of change of differentiation frame we have:
$ D_a s = w_(h\/a) crossp s ; quad frame(h) t(" s.t. ") D_h s = 0 $ <eq:const_mod_1>
where with $w_(h\/a)$ we have denoted the angular velocity vector of any one of the frames obeying to the indicated condition. Let us note how the time derivative of a non-zero constant-module vector is necessarily orthogonal to the vector itself. From the equation above, we can immediately see that the class of angular velocity vectors $w_(h\/a)$ associated to a non-zero constant-module vector is represented by the following linear manifold:
$ w_(h\/a) defeq omega_(s\/a) + n z quad forall z in bb(R), $ <eq:ang_vel_manifold>
where $n defeq s / sigma$ is the unit vector of $s$ and where $omega_(s\/a)$ corresponds to the unique angular velocity vector that, within the class, exhibits the minimum module. Such a minimum-module vector denotes the angular-velocity-vector of a non-zero constant-module vector $s$ with respect to frame $frame(a)$. It is used to write the minimal representation of the time derivative of a non-zero constant-module vector with respect to frame $frame(a)$:
$ D_a s = omega_(s\/a) crossp s. $ <eq:const_mod_min>

=== Time Derivative of Generic Vectors

Let us now consider a geometric vector $s$, again assumed to be non-zero, but not necessarily with constant module:
$ s defeq n sigma ; quad norm(n) = 1 ; quad sigma > 0. $ <eq:gen_vec_decomp>
Then the differentiation of $s$ with respect to a generic frame $frame(a)$ yields:
$ D_a s = D_a (n sigma) = n dot(sigma) + sigma D_a n $ <eq:ao_1>
where the first term is proportional to $n$, hence is aligned to $s$, and the second term is proportional to the time-derivative of the non-zero constant module unit-vector $n$, hence is orthogonal to $s$. For these reasons, let us term @eq:ao_1 as the *aligned/orthogonal representation (AO) of the first type* of the time derivative of a vector.

A representation equivalent to the above can also be obtained by starting directly from $D_a (s)$ and by decomposing it in the following way:
$ D_a s = n (n dotp) D_a s + [I_(3 times 3) - n (n dotp)] D_a s, $ <eq:ao_2>
which is termed as *AO representation of the second type* of the time derivative of a vector. By direct comparison between @eq:ao_1 and @eq:ao_2 we get:
$ dot(sigma) = n dotp D_a (s), \
  sigma D_a n = [I_(3 times 3) - n (n dotp)] D_a s. $ <eq:ao_comp>

Recalling that $n$ is a unit vector (hence constant module) and the formula @eq:const_mod_min for the derivative of a constant module vector, its derivative is also equal to:
$ D_a n = omega_(n\/a) crossp n. $ <eq:unit_vec_deriv>
Therefore, expanding @eq:ao_1 with the latest result we have the so-called *AO representation of the third type*:
$ D_a s = n dot(sigma) + sigma (omega_(s\/a) crossp n) = n dot(sigma) + omega_(s\/a) crossp s ; $ <eq:ao_3>
where $omega_(s\/a) defeq omega_(n\/a)$ is the angular velocity vector exhibited by $s$ (and consequently by all vectors aligned with it, including $n$) whenever considered with invariant module equal to the one at current time.

=== Time Derivative of Rotation Vectors

Within this subsection, the expressions of the time derivative of rotation vectors between couples of frames and between couples of unit vectors will be discussed. The final results will be formally stated and commented, before providing their proof.

==== Time Derivative of Rotation Vectors for Couples of Frames

Consider two frames $frame(a), frame(b)$ exhibiting the rotation matrix $pre(a, b, R)$, and associated geometric (free from coordinate notation) rotation vector $rho defeq rho_(b\/a)$. Let us assume frame $frame(b)$ continuously changing its orientation with respect to $frame(a)$ under the action of the relative angular velocity vector $omega_(b\/a)$. We have already discussed the time derivative of $pre(a, b, R)$ (see the strap-down equations @eq:strapdown). We are now interested in the time derivative of $rho$.

First of all, let us consider:
$ rho = n theta ; quad rho != 0 ; quad theta defeq norm(rho) ; quad n defeq rho / theta. $ <eq:rot_vec_def>
Then, following @eq:ao_1 let us write:
$ D_a rho = n dot(theta) + theta D_a n. $ <eq:rot_vec_deriv_1>
Using the fact that
$ preone(a, D_a rho) = preone(b, D_b rho) $ <eq:rot_vec_obs_eq>
since by definition of rotation vector $preone(a, rho) = preone(b, rho)$ and hence it is consequently clear how two different observers respectively located in $frame(a)$ and $frame(b)$ will see such a projected common vector necessarily varying with the same modalities.

Then, it results:
$ D_a rho = n (n dotp) omega_(b\/a) + theta / 2 [ (I_(3 times 3)) / (tan(theta / 2)) - (n crossp) ] [I_(3 times 3) - n (n dotp)] omega_(b\/a). $ <eq:rot_vec_deriv_expanded>
If we group $omega_(b\/a)$ we have:
$ D_a rho = [n (n dotp) + N_a (theta)] omega_(b\/a) ; quad N_a (theta) defeq theta / 2 [ (I_(3 times 3)) / (tan(theta / 2)) - (n crossp) ] [I_(3 times 3) - n (n dotp)], $ <eq:rot_vec_deriv_compact>
where the linear operator $N_a (theta)$ transforms $omega_(b\/a)$ into the sum of the indicated two vectors, both of them orthogonal to $rho$.

==== Time Derivative of Rotation Vectors for Couples of Vectors

Let us consider two unit vectors $a, b$ and the rotation vector $rho = n theta$ between the two vectors. Our goal is to compute the time derivative of $rho$ with respect to an observer on a generic frame $frame(alpha)$, that is:
$ D_alpha rho = n dot(theta) + theta D_alpha n. $ <eq:vec_pair_rho_deriv>
To this aim, let us first compute $dot(theta)$ recalling that:
$ a crossp b = n sin theta $ <eq:vec_pair_cross>
$ a dotp b = cos theta. $ <eq:vec_pair_dot>
Then, by differentiating the second equality (observer-independent since it is a scalar quantity) one obtains:
$ a dotp (w_(b\/alpha) crossp b) + b dotp (w_(a\/alpha) crossp a) = -sin theta dot(theta) $ <eq:vec_pair_dot_deriv>
where we have maintained the point of view of an observer in $frame(alpha)$ and where $w_(a\/alpha), w_(b\/alpha)$ are each one an element of the class of angular velocity vectors associated to $a$ and $b$ respectively (see @eq:ang_vel_manifold). By applying the cyclic property of the mixed products among vectors, one obtains:
$ (a crossp b) dotp (w_(b\/alpha) - w_(a\/alpha)) defeq (a crossp b) dotp w_(b\/a) = sin theta dot(theta) $ <eq:vec_pair_mixed>
where the angular velocity difference $w_(b\/alpha) - w_(a\/alpha)$ results into the relative angular velocity $w_(b\/a)$. Substituting @eq:vec_pair_cross in the above equation, we get the searched relationship:
$ dot(theta) = n dotp w_(b\/a). $ <eq:vec_pair_thetadot>

Let us now focus on the evaluation of $D_alpha n$:
$ D_alpha n &= D_alpha ( 1 / (sin theta) a crossp b ) \
  &= D_alpha ( 1 / (sin theta) ) (a crossp b) + 1 / (sin theta) D_alpha (a crossp b) \
  &= -(cos theta dot(theta)) / (sin^2 theta) (a crossp b) + 1 / (sin theta) (D_alpha (a) crossp b + a crossp D_alpha (b)). $ <eq:vec_pair_ndot>

To evaluate the rightmost term in the above equation, let us consider the derivative of the unit vectors $a$ and $b$:
$ D_alpha a defeq w_(a\/alpha) crossp a = [(I_(3 times 3) - n (n dotp)) w_(a\/alpha)] crossp a + (n (n dotp) w_(a\/alpha)) crossp a $ <eq:da_decomp>
$ D_alpha b defeq w_(b\/alpha) crossp b = [(I_(3 times 3) - n (n dotp)) w_(b\/alpha)] crossp b + (n (n dotp) w_(b\/alpha)) crossp b $ <eq:db_decomp>
and let us substitute these expressions in the evaluation of $1 / (sin theta) (D_alpha (a) crossp b + a crossp D_alpha (b))$ obtaining:
$ 1 / (sin theta) (D_alpha (a) crossp b + a crossp D_alpha (b)) defeq t_1 + t_2 $ <eq:t1_t2_split>
where
$ t_1 &defeq 1 / (sin theta) ( { [(I_(3 times 3) - n (n dotp)) w_(a\/alpha)] crossp a } crossp b + a crossp { [(I_(3 times 3) - n (n dotp)) w_(b\/alpha)] crossp b } ) \
  &= 1 / (sin theta) ( b crossp { a crossp [(I_(3 times 3) - n (n dotp)) w_(a\/alpha)] } - a crossp { b crossp [(I_(3 times 3) - n (n dotp)) w_(b\/alpha)] } ) \
  &= -1 / (sin theta) ( a crossp { b crossp [(I_(3 times 3) - n (n dotp))] } w_(b\/alpha) - b crossp { a crossp [(I_(3 times 3) - n (n dotp))] } w_(a\/alpha) ) \
  &= N(theta) w_(b\/alpha) - M(theta) w_(a\/alpha) $ <eq:t1_eval>
with the obvious definitions of the operators $N(theta)$ and $M(theta)$. Concerning the second term we have:
$ t_2 &defeq 1 / (sin theta) { [(n (n dotp) w_(a\/alpha)) crossp a] crossp b + a crossp [(n (n dotp) w_(b\/alpha)) crossp b] } \
  &= 1 / (sin theta) { (n dotp) w_(a\/alpha) [(n crossp a) crossp b] + (n dotp) w_(b\/alpha) [a crossp (n crossp b)] } \
  &= 1 / (sin^2 theta) { (n dotp) w_(a\/alpha) [((a crossp b) crossp a) crossp b] + (n dotp) w_(b\/alpha) [a crossp ((a crossp b) crossp b)] } \
  &= 1 / (sin^2 theta) { -(n dotp) w_(a\/alpha) (a dotp b) [a crossp b] + (n dotp) w_(b\/alpha) (a dotp b) [a crossp b] } \
  &= (cos theta (n dotp (w_(b\/alpha) - w_(a\/alpha)))) / (sin^2 theta) (a crossp b). $ <eq:t2_eval>

Recalling the result of @eq:vec_pair_thetadot, it is evident that $t_2$ cancels out with the term $-(cos theta dot(theta)) / (sin^2 theta) (a crossp b)$ that was present in @eq:vec_pair_ndot. This could not be otherwise, as $n$ is a constant unit vector and its overall derivative cannot have terms directed along $n$ itself. Hence, we have:
$ D_alpha n = N(theta) w_(b\/alpha) - M(theta) w_(a\/alpha). $ <eq:ndot_final>
Hence:
$ D_alpha rho = n dot(theta) + theta D_alpha n = n n dotp w_(b\/a) + theta N(theta) w_(b\/alpha) - theta M(theta) w_(a\/alpha). $ <eq:rhodot_final_alpha>

Note that, if we consider our observer on one of the two frames $frame(a)$ or $frame(b)$ the equation simplifies. For example, considering the derivative with respect to frame $frame(a)$:
$ D_a rho = n n dotp w_(b\/a) + theta N(theta) w_(b\/a). $ <eq:rhodot_final_a>
In this particular case, we notice that the derivative of $rho$ is affected along $n$ only by the projection of $w_(b\/a)$ along it, while in the plane orthogonal to $n$ only by the orthogonal components of $w_(b\/a)$ to $n$.

=== Time Derivative of Points

Within a given, generally time-varying universe, now consider a geometric point $P(t)$. Let us remember how such a geometric point represents the entire class of its positions, or projections, on the frames of the given universe considered at time $t$ and it is considered as "moving" if it changes its projection coordinates at least with respect to one of its frames. Consequently, here it does not make sense to speak about the time-derivative of a geometric point in an absolute sense, but only after having specified the frame with respect to which the time derivative has to be intended.

The time derivative of a geometric point $P(t)$ with respect to a frame $frame(a)$ is defined as the following geometric vector:
$ v_(P\/a) defeq D_a P defeq (d_a) / (d t) P defeq D_a r_(P, a) ; quad r_(P, a) defeq (P - O_a) $ <eq:lin_vel_def>
traditionally termed as the *linear velocity vector* of the point with respect to a frame.

First of all note, by inspection, that, once projected on the same reference/differentiation frame, vector $preone(a, v_(P\/a))$ yields:
$ preone(a, v_(P\/a)) = preone(a, dot(P)) $ <eq:lin_vel_proj>
which is the time derivative of the projected point $preone(a, P)$ that can be used to reconstruct the evolution of $preone(a, P)(t)$ via time integration, i.e.,
$ preone(a, P)(t) = integral_0^t preone(a, dot(P)) d t + preone(a, P)(0) $ <eq:point_int>
$ preone(a, P)(t + d t) = preone(a, P)(t) + preone(a, dot(P)) d t + O(d t). $ <eq:point_taylor>

==== Composition of Linear Velocity Vectors

Consider again a geometric point $P(t)$, where now two different observers are respectively located on the two frames $frame(a), frame(b)$. Each observer will associate to the same point $P$ the velocity vectors $v_(P\/a)$ and $v_(P\/b)$. Now, let us write $r_(P, a)$ equivalently as:
$ r_(P, a) = r_(P, b) + r_(b, a) $ <eq:r_decomp>
then by differentiating we obtain:
$ v_(P\/a) = D_a (r_(b, a) + r_(P, b)) = D_a r_(b, a) + D_a r_(P, b). $ <eq:v_decomp_1>
The first term is the velocity of the origin of frame $frame(b)$ with respect to $frame(a)$, i.e., $v_(b\/a)$. Furthermore, let us apply the law of change of differentiation frame to $D_a r_(P, b)$ obtaining:
$ v_(P\/a) = v_(b\/a) + D_b r_(P, b) + omega_(b\/a) crossp r_(P, b), $ <eq:v_decomp_2>
in which we recognize that $D_b r_(P, b) defeq v_(P\/b)$. Therefore, the *law of composition of linear velocity vectors* immediately follows as:
$ v_(P\/a) = v_(P\/b) + v_(b\/a) + omega_(b\/a) crossp r_(P, b). $ <eq:lin_vel_comp>

==== Points Attached to Rigid Spaces

If the point $P$ belongs to the rigid space of $frame(b)$ then $v_(P\/b) equiv 0$, therefore @eq:lin_vel_comp becomes:
$ v_(P\/a) = v_(b\/a) + omega_(b\/a) crossp r_(P, b), $ <eq:rigid_vel_comp>
which is termed as the *law of composition of linear velocity vectors for points on a rigid space*, which is probably well known to the reader.

=== Time Derivative of Distance Vectors

Having defined the time derivative of points with respect to a frame (i.e., their linear velocity with respect to a frame) let us now tackle the problem of the time-derivative of a distance vector, i.e., of vectors which are really descending from a point difference. Therefore, let us consider the vector:
$ s = (P - Q). $ <eq:dist_vec>
Its time derivative with respect to a generic frame $frame(a)$ is:
$ D_a s defeq v_(s\/a) = D_a P - D_a Q = v_(P\/a) - v_(Q\/a). $ <eq:dist_vec_deriv>

#pagebreak()

= Single Agent Control: a Task Priority Approach

== Case Study: Underwater Floating Manipulator Systems

For the development of the task priority based approach to the control of robotic systems, as well as the cooperation between multiple agents, we shall use the underwater floating manipulator systems (UVMS) as a case study. We will start from a single floating manipulator, which is the simplest case, and increase the complexity by considering a dual-arm floating manipulator and then cooperative agents successively.

=== Notation

Vectors and matrices are expressed with a bold face character, such as $M$, whereas scalar values are represented with a normal font such as $y$. Given a matrix $M$ and a vector $v$:
- $M_((i, j))$ indicates the element of $M$ at the $i$-th row and $j$-th column;
- $v_((k))$ refers to the $k$-th element of $v$;
- $M^pinv$ is the exact generalized pseudo-inverse (see [1] for a review on pseudo-inverses and their properties), i.e., the pseudo-inverse of $M$ performed without any regularizations.

Further, less used, notation will be introduced as needed.

=== Degrees of Freedom of an UVMS

An UVMS is a robotic system composed of:
- a vehicle ($6$ DOFs);
- a manipulator (usually $6$ or $7$ DOFs).

A couple of examples of UVMS from the robotic literature are shown in @fig:uvms_examples.

With DOF (degree of freedom) we mean the number of independent parameters that define the configuration of a mechanical system. Examples:
- an elevator has $1$ DOF (distance along the track);
- a train still has $1$ DOF (if cars are assumed rigidly connected);
- a car has $3$ DOFs (if rigid suspensions are assumed): $x, y$ and orientation;
- a rigid body in space is defined by $6$ DOFs ($3$ for translational and $3$ rotational).

Not all the DOFs of a system are necessarily actuated. For example, most underwater vehicles do not have roll and pitch actuated, but rather they are designed to be passively stable in those DOFs (i.e., they tend to maintain a nominal position).

#figure(
  rect(width: 90%, height: 4cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      *(a)* TRIDENT UVMS #h(1cm) *(b)* MARIS UVMS #h(1cm) *(c)* DexROV UVMS
    ]
  ],
  caption: [(a) TRIDENT UVMS (b) MARIS UVMS (c) DexROV UVMS.]
) <fig:uvms_examples>

=== Reference Frames

For the rest of these notes, we will use the reference frames depicted in @fig:uvms_frames.

#figure(
  rect(width: 90%, height: 4.5cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      Frames: $frame(w)$ world inertial, $frame(v)$ vehicle, $frame(c)$ camera, $frame(o)$ object, $frame(e) equiv frame(t)$ end-effector / tool, $frame(g)$ goal
    ]
  ],
  caption: [Relevant frames for an UVMS: $frame(w)$ world inertial frame, $frame(v)$ vehicle frame, $frame(c)$ camera frame, $frame(o)$ object frame, $frame(e)$ end-effector frame, $frame(t)$ tool frame, $frame(g)$ goal frame.]
) <fig:uvms_frames>

=== Configuration of the System

Let us introduce a few definitions. The *configuration* of the system is the vector of its DOF parameters. In the UVMS example we can define it as
$ c defeq mat(q; eta) $ <eq:sys_config>
where
$ q defeq mat(q_1; dots.v; q_l) $ <eq:arm_q>
is the arm joint vector $in bb(R)^l$ and
$ eta defeq mat(eta_1; eta_2) in bb(R)^6 $ <eq:veh_eta>
is the position and orientation of the vehicle. In particular
$ eta_1 defeq mat(x; y; z), quad eta_2 defeq mat(phi; theta; psi) $ <eq:veh_eta_parts>
where $eta_1$ is the vehicle frame position w.r.t. the world frame and $eta_2$ is the vehicle frame orientation expressed through its roll-pitch-yaw (RPY) representation which allows defining the rotation matrix $pre(w, v, R)$. The order of application of RPY angles is the following one: $"yaw" (z) -> "pitch" (y) -> "roll" (x)$ (see Section 2.1.6.1).

=== Sensory Equipment of an UVMS

How does the robot know its configuration vector?

==== Robot Position Estimation

$eta_1$ (robot position) is usually estimated through GPS for aerial and ground vehicles. However, for underwater vehicles this cannot be done, since GPS signal is absorbed by the water. A similar principle (triangulation) can be employed, but instead of electromagnetic signals, acoustic ones are used. Ultra-short baseline (USBL) or long baseline (LBL) systems are usually employed for estimating the robot's position, and an example of how they work is shown in @fig:localization.

The problem is that since the acoustic waves propagate with approximately $1500 " m/s"$ in the water column, the update rate is very slow. This fact increases the difficulties of working in an underwater environment. Furthermore, note that:
- in LBL systems we need either clock synchronization or two-way ranging to estimate the time of flight (and thus the distance from the buoy); furthermore, the robot needs to receive periodically the buoy's position, unless it is moored;
- in USBL systems, the boat tracks the position of the underwater robot. Thus, the computed position must still be transmitted to the robot through an acoustic modem.

#figure(
  rect(width: 90%, height: 4cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      *(a)* LBL localization with surface buoys ($t_1, t_2, t_3$) \
      *(b)* USBL localization with boat-mounted multiple hydrophones (ping / pong)
    ]
  ],
  caption: [(a) LBL localization scheme: the vehicle triangulates its position on the basis of the time of flight of pings sent from the surface buoys. (b) USBL localization scheme: the USBL head on the boat emits a ping, the vehicle responds as soon as it receives the signal. The different hydrophones mounted on the USBL head will receive the pong signal with a slight delay depending on their mounting position w.r.t. the UVMS position. Through the analysis of the phase lag between these signals, the device computes the two angles (azimuth and elevation) to estimate the direction of the signal. The distance is estimated through the time of flight computation.]
) <fig:localization>

==== Robot Orientation Estimation

$eta_2$ (robot orientation) can be estimated through the fusion of different sensory information:
- rate-gyroscope provides the angular velocity of the body;
- inclinometers or accelerometers provide the roll and pitch measurements;
- magnetometer provides the heading (yaw).

Together, these sensors form the INS (Inertial Navigation System).

== General Control Framework Architecture

Let us consider as an explicative scenario the recovery of an object from the seafloor. The mission could be divided into different sequential phases:
+ Do a survey of the seafloor, to create a georeferenced photomosaic to allow the operator to individuate the object;
+ Once the operator has found the object, go to the approximate location;
+ Recover the object.

In each of the different phases, the UVMS has a different primary goal. For example, during the survey it is important to do path following, to ensure full coverage of the area. During the second phase, the UVMS should reach a waypoint. Finally in the last phase, the end-effector should reach the object's position allowing the recovery of the object.

We introduce the concept of *action*, which will be more formally explained later. For now, we can consider an action as a self-standing capability of the system. Therefore, navigation to a waypoint, survey execution, and end-effector positioning are examples of actions. Through their sequencing, the UVMS can be instructed to do a more complex mission. A more formal definition of action will be given in Section 3.5.

The control framework discussed in these notes is based on the cascade of blocks shown in @fig:control_arch. In particular, the architecture is constituted by three main blocks:
+ The *Mission Manager* is in charge of supervising the execution of the current mission, and generates the corresponding actions to be executed by the Kinematic Control Layer.
+ The *Kinematic Control Layer (KCL)* implements the task priority control framework, and is in charge of reactively accomplishing the control objectives that make up the current action to be executed, generating the desired system velocity vector.
+ The *Dynamic Control Layer (DCL)* tracks the desired system velocity vector by generating appropriate force/torque references for the vehicle and the manipulator.

These notes will focus on the Kinematic Control Layer, since it is the one implementing the task priority approach. The interfaces with the higher level (Mission Manager) and the lower one (DCL) are highlighted whenever relevant.

#figure(
  rect(width: 90%, height: 3.5cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      Mission Manager $->$ (Action) $->$ Kinematic Control Layer $->$ (Reference Velocities) $->$ Dynamic Control Layer / Thruster Force Allocator $->$ System (Feedback positions, velocities, Action progress)
    ]
  ],
  caption: [The overall architecture: the Kinematic Control Layer is the one implementing the proposed task priority approach, executing the current action scheduled by a Mission Manager; the output of the Kinematic Control Layer are the system velocities, tracked by the underlying Dynamic Control Layer.]
) <fig:control_arch>

== Control Objectives

What does the robot need to accomplish? Suppose the robot's main mission is to recover an object from the seafloor. It turns out that the robot must take care of many concurrent objectives not strictly related to the mission. We shall see in the following how they can be defined, how they can be grouped and a few real-life examples.

=== Objective Definition

How are the control objectives defined?

Consider a configuration-dependent scalar variable $x(c)$. We have an *equality control objective* when it is eventually required to satisfy
$ x(c) = x_0, $ <eq:obj_eq>
or an *inequality control objective* when it is required to satisfy
$ x(c) >= x_m $ <eq:obj_ineq_min>
or
$ x(c) <= x_M, $ <eq:obj_ineq_max>
where the subscripts $m$ and $M$ indicate a minimum and maximum value respectively. The case where a variable needs to stay within an interval can be represented by two separate objectives.

*Remark 1:* We can also consider as $x(c)$ the modulus of a certain vector $p$. This allows controlling its norm to a particular value (for instance if we want to nullify some error vector), to be below a given threshold (if we just need to keep a reasonable error bound), or to be above a threshold (for instance if such a vector is a distance between two objects to avoid collisions).

*Remark 2:* We can also consider $x(c)$ to be the $i$-th component of a vector $p in bb(R)^m$. Then if we consider $m$ different variables $x_i (c)$, it is possible to control the vector $p$ to any desired value.

=== Categories of Objectives

With the definition of the action concept given in Section 3.2, control objectives can be immediately divided into two groups: *action defining objectives*, and all the others. For example, the path following objective and the vehicle position control (to reach a waypoint) are those defining the respective actions. However, while executing both actions, it is important to stay away from the seafloor as a safety measure. There will be a control objective to ensure a minimum altitude from the seafloor.

In general, non-action defining objectives can be further divided into different categories. In the end, the control objectives of the UVMS can be divided into five broad categories:
- *objectives related to physical constraints*, i.e., tasks that deal with the interaction with the environment;
- *objectives related to the safety of the system*, e.g., avoiding joint limits or obstacles;
- *objectives that are a prerequisite for the execution of the current action*, e.g., maintaining the object to be manipulated in the camera vision system;
- *action oriented objectives*, i.e., what the system really needs to accomplish at this stage;
- *optimization objectives*, i.e., objectives that do not influence the mission, but allow choosing between multiple solutions, in case multiple solutions exist.

We will see later why this division is very convenient. A more precise definition of what an action is will also be given later.

=== Examples of Control Objectives for an UVMS

#figure(
  rect(width: 85%, height: 3.5cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      Vehicle frame $frame(v)$ with axes $(i_v, j_v, k_v)$, end-effector/tool frame $frame(e) equiv frame(t)$, goal frame $frame(g)$, object frame $frame(o)$, and transformation $pre(e, g, T)$
    ]
  ],
  caption: [Relevant vectors and frames for the end-effector position control objective.]
) <fig:ee_pos_obj>

1. *End-effector/Tool-frame Position Control (equality, action defining):* this objective requires that the tool frame $frame(t)$, rigidly attached to the end-effector space, converges to a given goal frame $frame(g)$ (@fig:ee_pos_obj). In other words, the following two equality objectives must be eventually satisfied:
   $ r_((i)) = 0, quad i = 1, 2, 3 ; quad theta_((i)) = 0, quad i = 1, 2, 3 ; $ <eq:ee_pos_eq>
   where $r$ is the position error and $theta$ the orientation error between the tool and goal frames. Note that we have chosen a component-by-component zeroing for achieving a straight convergence to the target (especially important for grasping tasks).
   This is the easiest objective to be identified, since it is related to the mission (i.e., grasping an object from the seafloor). But what are the other objectives?

2. *Joint Limits Objective (inequality, safety):* the manipulator must operate within its joint limits, which means having the following inequality control objectives fulfilled:
   $ cases(
     q_i >= q_(i, m) & quad i = 1, ..., l,
     q_i <= q_(i, M) & quad i = 1, ..., l,
   ) $ <eq:joint_limits>
   where $q_i$ is the $i$-th joint variable, $q_(i, m)$ is the lower bound and $q_(i, M)$ is the higher one for the joint $i$, and where $l$ is the total number of joints of the manipulator.

3. *Dexterity Objective (inequality, operational prerequisite):* Not all the arm configurations are the same from the dexterity point of view. In certain configurations, the control effort to achieve a desired end-effector velocity is greater than in others. For these reasons, the arm must maintain a certain minimum level of dexterity, to be able to perform the manipulation tasks.
   How do we measure the dexterity of a configuration? One possible index is the so-called *manipulability measure*:
   $ mu defeq sqrt(det(J J^transp)). $ <eq:manipulability>
   If $mu$ is small we are close to a kinematic singularity, i.e., a configuration where the determinant is zero. In its vicinities, the control action $dot(y)$ tends to infinity for certain $dot(x)$. The objective thus can be stated in the following terms:
   $ mu > mu_m. $ <eq:manip_obj>

4. *Camera Centering Objective (inequality, operational prerequisite):* Since in the underwater environment the availability of an absolute positioning system is not always guaranteed, the navigation toward a particular target and especially the grasping of an object is often carried out by means of the stereo vision of the target itself (see @fig:trident_snapshots). Thus, it becomes important that the visual contact between the system and the target is maintained as the vehicle approaches it. This can be achieved by requiring that the target is roughly centered within the vision system. Toward that end, the control must ensure that the norm of the misalignment vector $xi$ between the vector $p$ joining the object $frame(o)$ and the camera frame $frame(c)$ with the $z$ axis of the camera frame itself (supposed going outwards the camera image plane, as in @fig:uvms_frames and @fig:cam_center) is within a maximum threshold, i.e.,
   $ norm(xi) <= xi_M. $ <eq:cam_center>

5. *Camera Occlusion Objective (inequality, operational prerequisite):* a further inequality objective that might be required for the manipulator is to keep its links away from the camera system's cone of vision (assumed fixed to the vehicle), to avoid unnecessary occlusions of the target object frame $frame(o)$. This task depends on the specific configuration of the arm: unavoidable occlusions might occur when the end-effector is in close proximity to the target, but in other cases other types of avoidable occlusions may happen, for instance when the elbow of the arm interferes with the camera well before the final grasping phases. In this case, a further inequality control objective can be introduced to force the elbow to stay outside the vision system cone.

#figure(
  rect(width: 90%, height: 3.5cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      *(a)* $t = 0 " [s]"$ ($2.84 " [m]" times 2.89 " [m]"$) #h(0.5cm) *(b)* $t = 12 " [s]"$ ($2.05 " [m]" times 2.14 " [m]"$) \
      *(c)* $t = 128 " [s]"$ ($1.85 " [m]" times 1.98 " [m]"$) #h(0.5cm) *(d)* Object grasped
    ]
  ],
  caption: [Sequence of snapshots taken from the onboard camera during the TRIDENT final experiments.]
) <fig:trident_snapshots>

#figure(
  rect(width: 85%, height: 3.5cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      Vehicle frame $frame(v)$, camera z-axis $k_v$, vector to target $p$, misalignment rotation vector $xi$, goal frame $frame(g)$, transformation $pre(v, g, T)$
    ]
  ],
  caption: [Relevant vectors and frames for the camera centering objective.]
) <fig:cam_center>

#figure(
  rect(width: 90%, height: 3.5cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      Left: Vehicle frame $frame(v)$ moving toward goal frame $frame(g_v)$ via $pre(v, g_v, T)$. \
      Right: Lawn-mower survey pattern covering target area with waypoints at leg endpoints.
    ]
  ],
  caption: [In the vehicle position control objective the goal is to get the vehicle frame $frame(v)$ on top of the goal frame $frame(g_v)$. This is usually exploited to perform a scan of a given area as depicted on the right side, where $frame(g_v)$ is set to the end point of each leg of the survey, and updated once the vehicle has reached the waypoint.]
) <fig:veh_pos_obj>

6. *Horizontal Attitude Objective (inequality, operational prerequisite):* the vehicle attitude should be maintained within reasonable bounds, to avoid situations where the vehicle is upside-down. However, especially for vehicles and arms with comparable masses, such thresholds should be big enough to avoid excessive energy consumption to keep the vehicle perfectly horizontal whenever the arm moves its joints away from the center of buoyancy and thus tilts the vehicle. The above outlined control objective requires the achievement of the following inequality:
   $ norm(phi) <= phi_M, $ <eq:horiz_att>
   where $phi$ represents the misalignment vector that the absolute world frame $z$ axis forms with respect to the vehicle $z$ axis one. Note that most ROVs or AUVs are passively stable in roll and pitch and these DOFs are not controllable. For this reason, this objective should be considered only for fully actuated vehicles.

7. *Vehicle Position Control (equality, action defining):* another control objective is to have the vehicle frame $frame(v)$ aligned with a particular goal frame $frame(g_v)$. This could be required in order to bring the vehicle close to the area where the manipulation activity needs to be carried out, or to perform a scan of a given area (survey), as depicted in @fig:veh_pos_obj.
   This case is similar to the end-effector position control. This goal requires the achievement of the following equality conditions:
   $ norm(r_v) = 0 ; quad norm(theta_v) = 0, $ <eq:veh_pos_eq>
   where $r_v$ is the position error and $theta_v$ the orientation error.
   Note that, in certain applications, it could be enough to reach the waypoint within a sphere of certain radius. In such a case, the goal would require the achievement of the following inequality conditions:
   $ norm(r_v) <= r_(v, M) ; quad norm(theta_v) <= theta_(v, M). $ <eq:veh_pos_ineq>

8. *Vehicle Alignment (inequality, operational prerequisite):* Another objective could be aligning the vehicle's longitudinal axis to a particular direction. For example, this was needed in the ESA rover control, during the extraction of the solar array. However, an alignment with the object to be manipulated could be very convenient to avoid having the arm assume weird configurations, and also to avoid moving too much the center of mass. If we denote with $zeta$ the misalignment vector between the vehicle's longitudinal axis and the desired direction, then the objective is to have:
   $ norm(zeta) <= zeta_M. $ <eq:veh_align>

9. *Vehicle Altitude (inequality, safety):* the vehicle must maintain a certain distance from the seafloor to avoid collision. This objective can be simply stated as maintaining the altitude $h$ above a certain threshold:
   $ h >= h_m. $ <eq:veh_alt>

10. *Vehicle Distance from Obstacles (inequality, safety):* the UVMS must maintain a certain distance from known obstacles. This objective can be simply stated as maintaining the norm of the vector $d_i$ joining the vehicle frame $frame(v)$ with each obstacle frame $frame(o_i)$ above a certain threshold value, i.e.,
    $ norm(d_i) >= d_m. $ <eq:veh_obs>

11. *Arm Motion Minimality (equality, optimization):* once an object has been grasped, it might be better if the arm minimizes its movements, leaving the bulk of the work to move the end-effector to the vehicle body. This allows using the arm only to compensate the vehicle controller errors in tracking its reference velocity, as will be explained in Section 3.8.7.

12. *Vehicle Motion Minimality (equality, optimization):* during the grasping and manipulation phases it might be preferred to have the vehicle roughly stationary, unless its movement is strictly needed. This is a consequence of the fact that, usually, the control performances of the vehicle are fairly worse than those of the arms.

13. *Arm Preferred Shape (inequality, optimization):* another objective that might be useful is to have the arm maintaining a predefined desired shape. This can help maintaining a good dexterity (of course only if the predefined shape is chosen wisely!). If we define
    $ e_q defeq mat(overline(q)_1 - q_1; dots.v; overline(q)_l - q_l) $ <eq:arm_shape_err>
    and then require the following objective to be satisfied:
    $ norm(e_q) <= e_(q_M). $ <eq:arm_shape_obj>

== Control Tasks

=== Closed Loop Feedback Reference Rates

So far we have considered the set of objectives of our robot and divided them into groups. But how does a certain variable $x$ reach its desired value (or region)?

We need to consider its time derivative $dot(x)$. We introduce the *reference rate*:
$ dot(overline(x)) defeq lambda (overline(x) - x), quad lambda > 0 $ <eq:ref_rate>
which represents the desired rate of change of the variable $x$. How does this law behave?
- if $x > overline(x)$ then $dot(overline(x)) < 0$;
- if $x < overline(x)$ then $dot(overline(x)) > 0$;
- if $x = overline(x)$ then $dot(overline(x)) = 0$.

How do we choose $overline(x)$?
- for equality objectives (see @eq:obj_eq) we have $overline(x) = x_0$;
- for inequality objectives, $overline(x)$ can be set equal to any point within the validity region of @eq:obj_ineq_min or @eq:obj_ineq_max.

Graphically for our objectives, see @fig:ref_rates.

#figure(
  rect(width: 90%, height: 3.5cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      *(a)* $x < x_M$ (valid region $x <= x_M$ highlighted, $overline(x) < x_M$) \
      *(b)* $x > x_m$ (valid region $x >= x_m$ highlighted, $overline(x) > x_m$) \
      *(c)* $x = x_0$ (linear slope passing through $overline(x) = x_0$)
    ]
  ],
  caption: [Reference rate for objectives of type: (a) $x < x_M$ (b) $x > x_m$ (c) $x = x_0$.]
) <fig:ref_rates>

We note that a desired behavior is imposed even when $x$ is within its inequality range. This is not desirable, as it over-constrains the system. For example, imagine the joint limit task, which has the highest priority. It would not allow any movement of the arm at all!

=== Tasks and Their Relationship with Control Variables

Now that we have defined a desired behavior for our variables of interest (with the caveat of not over-constraining when not necessary), how do we make our robot follow them? Clearly, the derivative of the variables of interest is not under our direct control. Instead, we can influence them by acting on some other variables. These are called *control variables*, and at the kinematic level are represented by the vehicle linear and angular velocities and the arm joint velocities:
$ dot(y) = mat(dot(q); nu), quad nu = mat(nu_1; nu_2), quad nu_1 = preone(v, v)_(v\/w), quad nu_2 = preone(v, omega)_(v\/w). $ <eq:ctrl_vars>

Note that $dot(y) != dot(c)$ because $nu_2$ is not the derivative of the RPY angles. However, there exists a Jacobian relationship between the angular velocity and the Euler angle derivatives, so $dot(c)$ is still a function of $dot(y)$:
$ mat(dot(phi); dot(theta); dot(psi)) = mat(
  1, tan(theta) sin(phi), tan(theta) cos(phi);
  0, cos(phi), -sin(phi);
  0, (sin(phi)) / (cos(theta)), (cos(phi)) / (cos(theta))
) nu_2. $ <eq:rpy_jacobian>

Since the variables we are considering are $x(c)$, a Jacobian relationship exists between them and $dot(y)$:
$ dot(x) = g^transp (c) dot(y). $ <eq:scalar_jac>

=== Reactive and Non-reactive Control Task Definitions

We define as *reactive control task* the need of tracking at best a suitable reference rate $dot(overline(x))$ (as defined above), capable of driving the associated variable $x$ toward the corresponding objective. Thus, for instance, a task is tracking at best a velocity reference rate generated to bring the arm's end-effector in the required Cartesian position.

Sometimes, a control task is defined directly in a certain task velocity space, without having an associated control objective. As an example, consider the case where a human operator wants to control the end-effector by generating velocity references through a joystick. In such a case, the reference rate $dot(overline(x))$ is generated by the user, rather than being the output of a feedback control loop as in @eq:ref_rate. In this case, tracking the desired $dot(overline(x))$ is termed a *non-reactive control task*.

== Actions

In the terminology of these notes, an *action* is a prioritized list of control tasks (and, for reactive ones, of their associated control objectives) to be concurrently managed. The meaning is that lower priority tasks should not influence the achievement of higher priority ones. If two or more scalar control tasks are assigned to the same priority level, then they are grouped into a (multidimensional) control task.

For example, for a robotic manipulator, a manipulation action $cal(A)_m$ could be represented by the following list of prioritized control objectives:
+ Arm joint limits;
+ Arm manipulability;
+ End-effector position control;
+ End-effector attitude control;
+ Arm preferred shape;

where it is natural to see safety objectives such as joint limits at the highest priority. Further remarks on how a list composing an action can be constructed will be given in Section 3.8.5 and Section 3.10. For the time being, let us assume that a list of prioritized control tasks has been established.

== Task Activation Functions

One of the innovative points of this control architecture is the ability of handling inequality control objectives without overconstraining the system. Consider the aforementioned action $cal(A)_m$, in which the joint limits avoidance is the highest priority control objective. Clearly, to maintain a joint away from its end of race, the associated reactive control task needs to be activated only in the vicinity of the limit itself. On the contrary, reactive control tasks corresponding to equality control objectives, like for instance driving the end-effector toward a precise position and attitude, must always be maintained active.

Motivated by the above considerations, for every control objective (and its reactive control task) there is always an associated *activation function* to be considered. The role of the activation function, as the name implies, is to specify whenever the reactive control task associated to a control objective is relevant for the system. Therefore, for each scalar inequality control objective, let us define an activation function
$ a^i (x) in [0, 1] $ <eq:act_func_range>
as a continuous sigmoidal function of the objective variable $x(c)$, which assumes zero values within the validity region of the associated inequality objective. For example, assuming an objective of the class $x(c) > x_(min)$:
$ a^i (x) = cases(
  1 & quad x(c) < x_(min),
  s(x) & quad x_(min) <= x(c) <= x_(min) + Delta,
  0 & quad x(c) > x_(min) + Delta,
) $ <eq:act_func_def>
where $s(x)$ is any smooth, strictly decreasing function joining the two extrema, and $Delta$ is a value that creates a buffer zone, where the inequality is already satisfied, but the activation value is still greater than zero, preventing chattering problems around the inequality control objective threshold $x_(min)$. An example of activation function @eq:act_func_def is reported in @fig:act_func. A similar function can be defined for objectives of the class $x(c) < x_(max)$.

#figure(
  rect(width: 85%, height: 4cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      Plot of $a^i (x)$ vs $x$: $a^i (x) = 1$ for $x <= 3$, smooth sigmoidal decrease over $3 < x < 7$ ($Delta = 4$), $a^i (x) = 0$ for $x >= 7$.
    ]
  ],
  caption: [An example of activation function $a^i (x)$ for a control objective that requires $x > 3$, where $Delta = 4$.]
) <fig:act_func>

It is important to note that, once the activation function is introduced with a given buffer $Delta$, the reference rate must be made pointing to the smaller subregion where the activation function is zero. For the example in @fig:act_func, it means any point $overline(x) > 7$. The reason for this requirement is that, if a desired value is chosen in the region $x_(min) < overline(x) < x_(min) + Delta$, then the task will always try to stay within its transition zone, possibly overconstraining the system. Indeed, in the case of $x > overline(x)$, even if the contribution of lower priority tasks were in the direction of increasing $x$, the task itself would impose a negative behavior back to $overline(x)$. A good choice is thus choosing $overline(x)$ as the first point where the activation is zero, i.e., $overline(x) = x_(min) + Delta$.

Finally, for both reactive control tasks associated to an equality control objective and for non-reactive control tasks, the activation function is always the unitary one, i.e., $a^i (x) equiv 1$. From now on, the distinction between reactive and non-reactive control tasks will be dropped, and the generic term *control task* will be used, unless otherwise specified.

== Priorities between Control Tasks

Once all the control tasks have been individuated, their priority must be established. The task priority control in fact allows establishing a strict priority order between the control tasks and their associated objectives. The meaning is that lower priority tasks cannot influence the achievement of higher priority ones. If two or more scalar control objectives are assigned to the same priority level, then they are grouped into a (multidimensional) control objective.

After the above procedure has been followed, for each priority level $k$ the following matrices and vectors are defined:
- $dot(overline(x))_k defeq mat(dot(overline(x))_(1, k), dots.c, dot(overline(x))_(m, k))^transp$ is the stacked vector of all the reference rates;
- $J_k$ is the Jacobian relationship expressing the current rate-of-change of the $k$-th task vector $mat(dot(x)_(1, k), dots.c, dot(x)_(m, k))^transp$ w.r.t. the system velocity vector $dot(y)$, simply resulting from the stacking of the row vector ones in @eq:scalar_jac;
- $A_k defeq t("diag")(a_(1, k), dots.c, a_(m, k))$ is the diagonal matrix of all the activation functions described in @eq:act_func_range.

== Task Priority Inverse Kinematics

=== Preliminaries on Least Squares Problems

Before introducing the core of these notes, it is useful to recall the fundamentals of pseudo-inverses and the regularization mechanism. Toward that end, let us consider the following Jacobian relationship:
$ dot(x) = J dot(y), $ <eq:jac_rel>
with $J in bb(R)^(m times n)$, $dot(y) in bb(R)^n$ and $dot(x) in bb(R)^m$.

Given a reference velocity vector $dot(overline(x))$, it is well known that the minimum norm velocity vector $dot(y)$ that realizes $dot(overline(x))$ at best, in a least-squares sense, can be found as the minimum norm solution of the following minimization problem:
$ min_(dot(y)) norm(dot(overline(x)) - J dot(y))^2. $ <eq:ls_prob>
Such a solution can be found by computing the square:
$ norm(dot(overline(x)) - J dot(y))^2 = (dot(overline(x)) - J dot(y))^transp (dot(overline(x)) - J dot(y)) = dot(overline(x))^transp dot(overline(x)) + dot(y)^transp J^transp J dot(y) - 2 dot(y)^transp J^transp dot(overline(x)) $ <eq:ls_expand>
and taking the derivative equal to zero:
$ (partial) / (partial dot(y)) (dots.c) = 2 J^transp J dot(y) - 2 J^transp dot(overline(x)) = 0. $ <eq:ls_grad>
This leads to the condition:
$ (J^transp J) dot(y) = J^transp dot(overline(x)), $ <eq:normal_eq>
which can be solved using the pseudo-inverse as:
$ dot(y) = (J^transp J)^pinv J^transp dot(overline(x)). $ <eq:ls_sol>
For more details on pseudo-inverses, see the book [1] or briefly Appendix A.1.

Since for the rest of the work we will focus on exploiting the residual arbitrariness in the solution, it is worth considering the actual manifold of all solutions, by also including the null space, that is the manifold:
$ dot(y) = (J^transp J)^pinv J^transp dot(overline(x)) + (I - (J^transp J)^pinv J^transp J) dot(z), quad forall dot(z). $ <eq:ls_manifold_1>
Then, by exploiting the identities involving pseudo-inverses, we note that @eq:ls_manifold_1 can be equivalently rewritten in the following, more usual form:
$ dot(y) = J^pinv dot(overline(x)) + (I - J^pinv J) dot(z), quad forall dot(z). $ <eq:ls_manifold_2>

Performing a *regularization* means changing the original minimization problem @eq:ls_prob by adding an additional regularization cost, as in the following:
$ min_(dot(y)) norm(dot(overline(x)) - J dot(y))^2 + norm(dot(y))_(R)^2 ; quad R >= 0, $ <eq:reg_ls_prob>
where the notation $norm(dot(y))_(R)^2$ indicates the weighted norm, i.e., $dot(y)^transp R dot(y)$.

This is usually done to deal with the ill-definition of the solution near a singularity of the matrix $J$. The solution of the regularized problem is found along the same steps performed for the original one, as the minimum norm solution of the following equation:
$ (J^transp J + R) dot(y) = J^transp dot(overline(x)) $ <eq:reg_normal_eq>
that is
$ dot(y) = (J^transp J + R)^pinv J^transp dot(overline(x)), $ <eq:reg_ls_sol>
while the manifold of all solutions is
$ dot(y) = (J^transp J + R)^pinv J^transp dot(overline(x)) + (I - (J^transp J + R)^pinv (J^transp J + R)) dot(z), quad forall dot(z). $ <eq:reg_ls_manifold_strict>
However, it is important to note that the above projection matrix $(I - (J^transp J + R)^pinv (J^transp J + R))$ preserves the overall minimum of problem @eq:reg_ls_prob, including that of the regularization cost $norm(dot(y))_(R)^2$. This means that if $R > 0$ then the projection matrix becomes equal to $0$ (e.g., in the case of damped least squares, see the next subsection) and no arbitrariness is available.

For the above reason, the following substitution is instead typically performed:
$ J^pinv -> (J^transp J + R)^pinv J^transp $ <eq:reg_pinv_sub>
and a manifold of solutions with $J$ regularized by $R$ is consequently constructed by analogy with @eq:ls_manifold_2 as:
$ dot(y) = (J^transp J + R)^pinv J^transp dot(overline(x)) + (I - (J^transp J + R)^pinv J^transp J) dot(z), quad forall dot(z). $ <eq:reg_ls_manifold_practical>
It is noteworthy to see that the projection matrix $(I - (J^transp J + R)^pinv J^transp J)$ is not anymore an orthogonal projector on the null space of $J$ whenever $R != 0$.

==== Damped Least Squares

Among the different regularizations we can cite the *damped least squares (DLS)*:
$ min_(dot(y)) norm(dot(overline(x)) - J dot(y))^2 + gamma^2 norm(dot(y))^2, $ <eq:dls>
where thus $R = gamma^2 I$. In this case, finding the solution to the original problem @eq:ls_prob is balanced with the requirement of also maintaining all the components of the velocity vector $dot(y)$ limited. The scalar value $gamma$ balances this trade-off: smaller values of $gamma$ will favor accomplishing the original minimization, while greater values will maintain $dot(y)$ much more limited. A more detailed discussion on DLS can be found in the book [2] and in [3].

==== Singular Value Oriented Regularization

Another popular regularization is the SVD-based one (see the book [4] or Appendix A.2 for a deeper investigation). In this case, the Jacobian matrix is first decomposed along its singular values:
$ J = U Sigma V^transp, $ <eq:svd_j>
with $U in bb(R)^(m times m)$, $Sigma in bb(R)^(m times n)$ and $V in bb(R)^(n times n)$. $Sigma$ is a rectangular diagonal matrix, whose diagonal elements are the singular values. $U$ and $V$ are orthogonal matrices, where the $m$ columns of $U$ and the $n$ columns of $V$ are called the *left-singular vectors* and *right-singular vectors* of $J$ and are respectively the eigenvectors of $J J^transp$ and $J^transp J$.

It is easy to see that, if a singular value is small, there is a need for a big effort along the corresponding control direction in $V$ to accomplish a given task along the corresponding task direction of $U$. To prevent the control from growing unbounded as the singular value approaches zero, a diagonal singular value oriented regularization matrix $P in bb(R)^(n times n)$ can be computed as follows: each diagonal element $p_((i, i))$ of $P$ is a bell-shaped, finite support function of the corresponding singular value, or it is zero if $i > m$ (i.e., the corresponding singular value does not exist).

With this definition, the *singular value oriented (SVO) regularization* problem becomes that of minimizing:
$ min_(dot(y)) norm(dot(overline(x)) - J dot(y))^2 + norm(V^transp dot(y))_(P)^2, $ <eq:svo_prob>
where thus $R = V P V^transp$. In this case it is possible to see that the regularized solution is:
$ dot(y) = V (Sigma^transp Sigma + P)^pinv Sigma^transp U^transp dot(overline(x)) $ <eq:svo_sol>
and that the projection matrix becomes:
$ V (I - (Sigma^transp Sigma + P)^pinv Sigma^transp Sigma) V^transp. $ <eq:svo_proj>
Given the definition of $P$ it is simple to see that only the directions with small singular values, such that $p_((i, i)) != 0$, are affected by the regularization. Finally, it is evident how with the use of the SVO regularization the matrix $(Sigma^transp Sigma + P)$ is always of constant rank $n$. An application of such a regularization method can be found in [5].

=== Classic Task Priority Algorithm

In this section we shall outline how the basic mechanism of any task priority algorithm works, using the original version proposed by [4] and generalized to any number of tasks in [6]. Let us consider the highest priority task. The solutions $dot(y)$ which satisfy at best, in a minimum norm fashion, the need of tracking $dot(overline(x))_1$ can be found by minimizing the following problem:
$ S_1 defeq { arg min_(dot(y)) norm(dot(overline(x))_1 - J_1 dot(y))^2 } $ <eq:tp_s1_prob>
whose corresponding manifold $S_1$ of non-regularized solutions is:
$ dot(y) = (J_1)^pinv dot(overline(x))_1 + (I - (J_1)^pinv J_1) dot(z), quad forall dot(z). $ <eq:tp_s1_man>

The key mechanism in the task priority algorithm is properly exploiting any residual arbitrariness that is allowed by the manifold @eq:tp_s1_man. Indeed, if the matrix $(I - (J_1)^pinv J_1)$ has a rank greater than $0$, then it spans a subspace of $bb(R)^n$ which can be further exploited by subsequent, lower priority tasks. Let us now consider a second task, for which the minimization problem can be stated as:
$ S_2 defeq { arg min_(dot(y) in S_1) norm(dot(overline(x))_2 - J_2 dot(y))^2 }, $ <eq:tp_s2_prob>
where the key difference is that the manifold of solutions $S_2$ must now be found inside the manifold $S_1$ of the solutions of the first, higher priority task. To do so, let us substitute the expression of the manifold @eq:tp_s1_man within @eq:tp_s2_prob:
$ S_2 defeq { arg min_(dot(z)) norm(dot(overline(x))_2 - J_2 (J_1)^pinv dot(overline(x))_1 - J_2 (I - (J_1)^pinv J_1) dot(z))^2 }, $ <eq:tp_s2_sub>
where now the minimization is done with respect to the arbitrary vector $dot(z)$. Let us now highlight a few interesting properties. First, let us define the modified reference rate as:
$ dot(tilde(x))_2 defeq dot(overline(x))_2 - J_2 (J_1)^pinv dot(overline(x))_1. $ <eq:mod_ref_rate>
We can notice how the reference rate for the secondary task must naturally take into account the contribution imposed by the higher priority task. Indeed $J_2 (J_1)^pinv dot(overline(x))_1$ is the effect, in the secondary task space, of the minimum norm solution $(J_1)^pinv dot(overline(x))_1$ of the first task. In other terms, the second problem needs to minimize "what remains to be done" after a part of the solution has been set by the highest priority task. The second remark concerns the form of the Jacobian $J_2 (I - (J_1)^pinv J_1)$, which represents the projection of the Jacobian $J_2$ in the kernel of $J_1$, hence it holds:
$ J_1 (J_2 (I - (J_1)^pinv J_1))^pinv = 0. $ <eq:proj_orth_prop>
Therefore, whatever the choice of $dot(z)$, it will not have any influence on the resulting $dot(x)_1$, enforcing the concept of "priority" between tasks.

Let us now proceed and find the expression of the manifold of solutions $S_2$. First, let us compute:
$ dot(z) = (J_2 Q_1)^pinv dot(tilde(x))_2 + (I - (J_2 Q_1)^pinv J_2 Q_1) dot(w), quad forall dot(w), $ <eq:tp_z_sol>
where, for notation compactness, we have introduced the definition $Q_1 defeq (I - (J_1)^pinv J_1)$. The final expression of the manifold can be found by substituting $dot(z)$ within the manifold of the first task @eq:tp_s1_man:
$ dot(y) = (J_1)^pinv dot(overline(x))_1 + Q_1 (J_2 Q_1)^pinv dot(tilde(x))_2 + Q_1 (I - (J_2 Q_1)^pinv J_2 Q_1) dot(w), quad forall dot(w). $ <eq:tp_s2_man>

The above process can be repeated for a third task, exploiting the new residual arbitrariness expressed by the vector $dot(w)$, and so forth. While at first glance the expression seems to get more and more complicated, luckily it can be expressed in a compact iterative form. Let us start the algorithm with the initialization:
$ rho_0 = 0, quad Q_0 = I $ <eq:classic_tp_init>
then for $k = 1, ..., p$, where $p$ is the total number of priority levels:
$ Q_k &= Q_(k-1) (I - (J_k Q_(k-1))^pinv J_k Q_(k-1)) \
  rho_k &= rho_(k-1) + Q_(k-1) (J_k Q_(k-1))^pinv (dot(overline(x))_k - J_k rho_(k-1)) $ <eq:classic_tp_iter>
where the final solution is $dot(y) = rho_p$.

=== Modern Task Priority Algorithms

The shortcomings of the classic task priority implementation lie mainly in the discontinuities that can be generated by a change of rank of any of the Jacobians involved. Indeed, it is intuitive to see that, as the rank of $J_1$ diminishes by one, and its corresponding kernel increases by one, then the subsequent tasks find themselves operating in a bigger subspace, and hence the solution is likely to abruptly change. While this problem can be somehow limited by the introduction of the regularized pseudo-inverse, the traditional regularization methods such as DLS or SVO do not allow for the proper introduction of a task activation/deactivation mechanism. For this reason, the original task priority was seen as a "redundancy optimization" technique: the highest priority task was considered the movement of the end-effector, and subsequent tasks were attempted in its null space, including safety ones. Clearly, no guarantee that safety tasks could be accomplished can be given with this priority ordering.

For the aforementioned reasons, the last decade has seen many efforts in developing novel task priority frameworks capable of properly handling inequality control objectives, allowing them to be put at a high priority level without generating discontinuities or chattering phenomena. The interested reader can see, for example, the works [7, 8, 9].

In these notes, we will exploit the approach presented in [10, 11], which is based on the definition of a new regularized pseudo-inversion operator $(X)^(pinv, A, Q)$ as in the following:
$ X^(pinv, A, Q) defeq (X^transp A X + eta (I - Q)^transp (I - Q) + V^transp P V)^pinv X^transp A A $ <eq:mod_pinv>
where $V$ is the right orthonormal matrix of the SVD decomposition of $X^transp A X + eta (I - Q)^transp (I - Q)$.

The final algorithm for the TPIK is very similar, in shape, to the original one. It is initialized with:
$ rho_0 = 0, quad Q_0 = I $ <eq:mod_tp_init>
then for $k = 1, ..., p$, where $p$ is the total number of priority levels:
$ W_k &= J_k Q_(k-1) (J_k Q_(k-1))^(pinv, A_k, Q_(k-1)) \
  Q_k &= Q_(k-1) (I - (J_k Q_(k-1))^(pinv, A_k, I) J_k Q_(k-1)) \
  rho_k &= rho_(k-1) + Q_(k-1) (J_k Q_(k-1))^(pinv, A_k, I) W_k (dot(overline(x))_k - J_k rho_(k-1)) $ <eq:mod_tp_iter>
thus ending up with the final control law:
$ dot(y) = rho_p. $ <eq:mod_tp_final>

The details of the procedure are briefly recalled in Appendix C, while the complete development can be found in [10].

=== Building a Mission through Action Sequencing

Let us now highlight a few aspects of how actions can be sequenced and how they can be therefore used by a Mission Control Module:
- Usually the main difference between actions will be the objective(s) needed to achieve its particular ultimate goal and possibly some other prerequisite ones, while the safety tasks will be the same.
- Actions can be temporally sequenced accordingly with a mission plan represented by a decisional action graph, having the actions as nodes and the arcs as logic decision alternatives, with just a few parameters relevant to the action ultimate-goal only.
- The aforementioned two points highlight how the interface of the KCL with the Mission Control Module should therefore result simplified, allowing an easier implementation of the latter.
- Moreover, transitions from an action to another one located at the end of a selected arc should be smoothly activated.

To the aim of satisfying the last point, consider the following two actions $cal(A)_1, cal(A)_2$, composed by objectives abstractly labelled with alphabetic letters, where $A < B$ denotes that $A$ has higher priority than $B$ and where $B, C$ means that $B$ has equal priority to $C$:
$ cal(A)_1 : A < B, C, D \
  cal(A)_2 : A < D < C, E $ <eq:action_seq_ex>
where $A, C, D$ are in common, but with $D$ at a different priority ordering w.r.t. $C$. Now consider the following merged list:
$ cal(U) : A < D_1 < B, C, D_2, E ; $ <eq:merged_list>
where $D_1$ and $D_2$ represent the same objective $D$, but with a different priority. It is clear that, through insertion/deletion of some of the entries, the two original lists can be reconstructed. For example, $cal(A)_1$ can be obtained by removing $D_1$ and $E$ from the unified list. Conversely, $cal(A)_2$ can be obtained by removing the control objectives $D_2$ and $B$.

To enable such transitions, the activation function @eq:act_func_range is modified to become:
$ a(x, p) = a^i (x) a^p (p), $ <eq:act_func_ext>
where $a^p (p) in [0, 1]$ is a continuous sigmoidal function of a vector of parameters $p$ external to the control task itself. In particular, $a^p (p)$ can be conveniently parametrized by the previous and current action being executed, and the time elapsed in the current action, to obtain the desired activation/deactivation smooth transition. Of course, this new activation function $a^p (p)$ applies to both reactive and non-reactive control tasks since it does not depend on the variable $x(c)$. An example of transition from action $cal(A)_1$ to $cal(A)_2$ is reported in @tab:action_switch, where $s_("dec")(t, t_(max))$ represents a sigmoidal function similar to @fig:act_func} whose values go from $1$ to $0$ as the time $t$ within the current action goes from $0$ to the threshold time $t_(max)$, after which the transition between $cal(A)_1$ and $cal(A)_2$ is completed. Similarly, $s_("inc")(t, t_(max))$ goes from $0$ to $1$.

#figure(
  table(
    columns: 4,
    align: center,
    [*Control Task*], [*Previous Action $cal(A)_1$*], [*Current Action $cal(A)_2$*], [*$a^p (p)$*],
    [$A$], [active], [active], [$1$],
    [$D_1$], [inactive], [active], [$s_("inc")(t, t_(max))$],
    [$B$], [active], [inactive], [$s_("dec")(t, t_(max))$],
    [$C$], [active], [active], [$1$],
    [$D_2$], [active], [inactive], [$s_("dec")(t, t_(max))$],
    [$E$], [inactive], [active], [$s_("inc")(t, t_(max))$],
  ),
  caption: [Switching between Actions]
) <tab:action_switch>

Once all the actions that the system can execute have been defined, the unified list can be constructed. Many safety tasks will be common to all actions, and they will be at the same (high) priority level in each of them, therefore for such tasks it will result that $a^p (p) equiv 1$. Conversely, $a^p (p)$ will be mostly exploited to activate/deactivate action-defining objectives and prerequisite ones.

=== Remarks on Conflicting Objectives

Until now, no remarks on the feasibility of a hierarchy of control objectives and corresponding tasks was made. An action is concluded successfully when its action-defining objectives are satisfied. For example, a grasping action $cal(A)_g$ is concluded when the end-effector is in the desired final position and the gripper has been closed. However, the action-defining objectives are usually at a low priority in the hierarchy, as objectives that deal with safety considerations or that represent necessary preconditions (e.g., centering the camera on the object to be grasped) need to have higher priority.

Therefore, a necessary condition to guarantee that an action can be terminated is the existence of a non-void set of configurations, to be eventually reached by the system, where all high priority and action-defining objectives are contemporaneously satisfied. Only control objectives that are lower priority than the action-defining one(s) can remain unsatisfied (e.g., maintaining a preferred shape), since they usually express a preference.

The presence of such a non-conflicting zone is, however, not a sufficient condition, as it does not imply its reachability in correspondence of all system initial configurations starting outside it. A classical example regards navigation in presence of obstacles, where it is well known that reactive control strategies might get stuck in local minima. Avoidance of the obstacle is guaranteed, but convergence to the final desired position is not. Such a reachability problem affects all the task priority strategies, and in general all reactive control approaches.

In the proposed architecture, this problem needs to be addressed at a higher level, within the Mission Control Module block. The creation of different control actions helps in defining a set of well-structured blocks, that can be sequenced by the Mission Control Module. Furthermore, the KCL should continuously monitor its objectives, and eventually report to the higher level the inability of completing the required action (e.g., since it is stuck in a local minimum). At that point, the Mission Control Module's job would be to devise an alternative solution, e.g., a different sequencing of actions or different action parameters (i.e., a new path to follow). A detailed discussion of how the Mission Control Module could be implemented falls outside the scope of the current work.

=== Control in Presence of Vehicle Underactuations

Until now the vehicle was assumed fully actuated in all its degrees of freedom. In any case, the proposed architecture can also be used for managing underactuated vehicles to the best extent possible. Consider an example where the vehicle does not have thrusters allowing to control the angular velocities along the vehicle $x$ and $y$ axes (roll and pitch), which is often the case for small size vehicles. Then, consider the following non-reactive control task where:
- Its reference $dot(overline(x))$ is composed by the vector of the measured vehicle velocities (all vehicle velocities, including the non-actuated ones, are assumed measurable). Therefore, for such a task $dot(overline(x)) = mat(nu_1^transp, omega_x, omega_y, omega_z)^transp$ where $nu_2$ has been explicitly written in terms of its components;
- Its Jacobian is simply $mat(0_(6 times l), I_(6 times 6))$, where the first block of zeroes regards the arm joint velocities that are kinematically non-influencing the vehicle ones;
- Its activation function, in the considered roll and pitch underactuation example, is the constant diagonal matrix $t("diag")(0, 0, 0, 1, 1, 0)$ selecting the non-actuated velocities only.

Then, provided such a task is located at the top of the hierarchy, the following facts hold true:
- The vehicle angular velocity components of $rho_1$, formally evaluated as if all vehicle velocities were actuated, will therefore be returned, by the procedure itself, just coinciding with the measured ones, i.e., $rho_1 = mat(0_(1 times l), 0_(1 times 3), omega_x, omega_y, 0)^transp$.
- The matrix $Q_1$, which for a highest priority task with constant activation matrix, such as the proposed one, reduces to be the orthogonal projector $(I - J_1^pinv J_1)$, will prevent all the lower priority tasks from interfering with the highest priority one, effectively inhibiting them from changing the values of $rho_k$ in the $x$ and $y$ angular velocity components.
- Each lower priority task will take into account the current angular velocities $omega_x$ and $omega_y$ of the vehicle, during the computation of their task references $(dot(overline(x))_k - J_k rho_(k-1))$. Therefore, the final control vector is necessarily the best that the procedure can provide, given that some vehicle velocities are non-actuated, but measured.

At the end of the procedure, the values of $dot(overline(y))$ corresponding to the non-actuated degrees of freedom are then trivially discarded, while the remaining (actuated) ones are instead sent to the DCL to be tracked. In general, with a proper choice of the activation function, the proposed architecture can actually cope with any kind of vehicle underactuation; thus, possibly, even underactuation caused by actuator failures, provided they are detected and the vehicle velocities remain all measurable.

Naturally, the remarks made in Section 3.8.5 are more demanding if the vehicle is underactuated. For example, centering a vehicle-fixed camera on the target might be more difficult as arm movements would move the center of mass and therefore create a different passively stable point in roll and pitch, with possibly negative consequences on target camera centering. Also, the assumed underactuated pitch velocity could obviously create risks of having the pitch angle getting close to its upper limit of $90$ degrees.

In any case, for reducing the risks of the above inconveniences, nothing prevents the addition of a further objective aimed at maintaining the overall system center of mass substantially aligned under the center of buoyancy, along the $z$-axis of the vehicle frame.

Summing up, the above discussion has briefly outlined how the proposed control architecture is able to manage, to the best extent possible, the existence of vehicle underactuations, even when caused by occasional actuator failures, via a suitable structuring of its objectives and tasks.

=== Arm-Vehicle Coordination Scheme

An important feature of the proposed architecture, relevant when the UVMS needs to perform floating manipulative operations, is that the effects of the vehicle velocity tracking inaccuracy are taken into account. As is well known, due to the prominent nonlinear properties of thrusters [12, 13, 14], the velocity control of the vehicle results worse than the one for the manipulator's joints. Furthermore, the lower ratios of force/mass for the vehicle than for the manipulator exacerbate this issue.

If manipulator and vehicle motions are not kinematically decoupled, then disturbances of the floating base would propagate through the coupled kinematics immediately to the end-effector of the manipulator. The idea of decoupling the two subsystems is well known in ground mobile manipulation, where delayed or imprecise wheel actuation has similar effects to those of the thrusters, and some strategies were proposed in [15] and successively in [16]. However, these approaches are not framed within a task priority approach, and therefore the mobile base does not support the manipulator in achieving all its control objectives such as joint limits or obstacle avoidance.

To cope with this problem, the idea is to have two optimizations (@eq:ap_c_iter) running in parallel as depicted in @fig:veh_arm_coord. Given an action $cal(A)$ to be executed, the parallel scheme which coordinates the vehicle and arm movements works as follows:
+ The first optimization (*TPIK 1*) considers the vehicle together with the manipulator, as a fully controllable system. The hierarchy of tasks corresponding to action $cal(A)$ is solved as outlined in Section 3.8.3, and of the whole result $dot(overline(y))$, only the vehicle reference velocity is used, while the manipulator part is discarded. If the vehicle is underactuated, the additional non-reactive control task presented in Section 3.8.6 is placed at the top of the task hierarchy;
+ The second optimization (*TPIK 2*) considers the vehicle as totally non-controllable. Therefore, the non-reactive control task presented in Section 3.8.6 is always used and all the vehicle degrees of freedom are initialized with the corresponding measured velocities. Therefore, the vehicle constrained velocity task is placed on top of the task hierarchy of action $cal(A)$, as depicted in the TPIK 2 block of @fig:veh_arm_coord. In such an optimization, de-facto only the manipulator variables are subject to be optimized. In fact, the outputs of this procedure are the optimal joint velocities in correspondence of the measured vehicle velocity.

#figure(
  rect(width: 90%, height: 4cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      Action $cal(A)$ enters both *TPIK 1* (Action $cal(A) ->$ Vehicle Reference Velocity) and *TPIK 2* ($o_1$) Vehicle Constrained Velocity + Action $cal(A)$, fed by Vehicle Feedback Velocity $->$ Joint Reference Velocities). Both outputs combine into System Reference Velocity.
    ]
  ],
  caption: [A detailed view of the Kinematic Control Layer, with the two Task Priority Inverse Kinematics blocks highlighted, performing the vehicle velocity tracking compensation scheme.]
) <fig:veh_arm_coord>

The two outputs are then forwarded to the corresponding parts of the DCL to be tracked. Therefore, thanks to the TPIK 2 optimization, the arm joint velocities are always the optimal ones based on the current vehicle velocities, independently of any vehicle inaccuracy in tracking the desired ones generated by TPIK 1. As a remark, note that if the vehicle were tracking its velocities perfectly, the joint velocities output of TPIK 2 would be exactly the same as the ones discarded in TPIK 1.

=== Arm-Vehicle Multi-rate Control

The parallel strategy for arm-vehicle coordinated control is also suitable for implementing multi-rate control of the two subsystems. For example, let us consider the control rates of $10 " Hz"$ for the vehicle and $100 " Hz"$ for the manipulator:
+ At time $t = 0 " s"$, both TPIK 1 and 2 will be executed, and the corresponding vehicle and joint velocities will be generated and sent to the DCLs.
+ At $t = 0.01 " s"$, TPIK 2 will run and generate new reference velocities for the manipulator, taking into account any new feedback (joint positions, vehicle velocity, etc.), while the reference velocity for the vehicle will be kept constant (i.e., the one generated in point 1 of this procedure).
+ The above step is repeated until the period for the vehicle control has elapsed (i.e., $100 " ms"$).
+ At $t = 0.1 " s"$ both TPIKs will be run and everything will proceed from point 1 again.

== Multi Arm UVMS Control

Let us consider a multi-arm system, such as the ones represented in @fig:dual_arm_rov and @fig:dual_arm_frames, where for simplicity of discussion we are limiting the number of arms to two. The extension of the task priority approach seen until now to this case is quite straightforward.

#figure(
  rect(width: 90%, height: 3.5cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      *(a)* Dual-arm ROV (photo courtesy of GEOMAR) #h(1cm) *(b)* Dual-arm hybrid ROV-AUV used in the DexROV project
    ]
  ],
  caption: [(a) An example of dual arm ROV (photo courtesy of GEOMAR) (b) dual arm hybrid ROV-AUV used in the DexROV project.]
) <fig:dual_arm_rov>

#figure(
  rect(width: 85%, height: 4cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      Frames: $frame(w)$ world, $frame(v)$ vehicle, $frame(c)$ camera, $frame(o)$ object, $frame(e_a), frame(e_b)$ end-effectors for arms $a, b$, $frame(g_a), frame(g_b)$ goal frames on object
    ]
  ],
  caption: [Relevant frames for a dual arm UVMS: $frame(w)$ world inertial frame, $frame(v)$ vehicle frame, $frame(c)$ camera frame, $frame(o)$ object frame, $frame(e_a)$ end-effector frame for arm $a$, $frame(e_b)$ end-effector frame for arm $b$, $frame(g_a)$ goal frame for arm $a$, $frame(g_b)$ goal for arm $b$.]
) <fig:dual_arm_frames>

First of all, let us re-define the main variables:
$ c defeq mat(q_a; q_b; eta), $ <eq:dual_config>
where $q_a in bb(R)^(l_a)$ represents the DOFs of arm $a$, while $q_b in bb(R)^(l_b)$ does the same for arm $b$. Similarly, the control vector becomes:
$ dot(y) = mat(dot(q)_a; dot(q)_b; nu). $ <eq:dual_ctrl>

Now, some tasks like the manipulability one are defined both for manipulator $a$ and $b$. Since there is no reason to have one at a higher priority w.r.t. the other one, they can be simply stacked, resulting in the following multidimensional task:
$ mat(dot(overline(x))_(mu_a); dot(overline(x))_(mu_b)) = mat(
  J_(mu_a, a), 0, 0;
  0, J_(mu_b, b), 0
) dot(y), $ <eq:dual_manip>
where the notation $J_(x, y)$ indicates the sole contribution of the subsystem $y$ to the Jacobian of task $x$. The same procedure can be applied to other tasks such as joint limits, camera occlusions, etc. For example, for the end-effector approach we have:
$ mat(dot(x)_(e e_a); dot(x)_(e e_b)) = mat(
  J_(e e_a, a), 0, J_(e e_a, v);
  0, J_(e e_b, b), J_(e e_b, v)
) dot(y). $ <eq:dual_ee_approach>
In the above equation, the vehicle provides different rigid body contributions to the two end-effectors, as two different frames are considered.

The introduction of a second arm however creates the possibility of manipulating the same object. Let us consider the case where the two arms have firmly grasped the object. Furthermore, let us now consider the control point of each end-effector prolonged to the object frame $frame(o)$. Then, the following equation holds:
$ J_(o, a) dot(q)_a + J_(o, v) nu = J_(o, b) dot(q)_b + J_(o, v) nu, $ <eq:dual_grasp_vel>
where the rigid-body contribution of the vehicle is of course the same since a single frame is now considered. The equation can be rewritten as:
$ mat(J_(o, a), -J_(o, b), 0) dot(y) = 0 $ <eq:dual_kin_const>
which is the kinematic constraint imposed by the object, assuming a firm grasp by both end-effectors. Since the velocity of the rigid body (object) is uniquely defined, the constraint simply states that the velocity of the two end-effectors, once considered rigidly translated to the same point (this is embedded in the definition of the Jacobians), must be equal. By defining:
$ J_(o k c) defeq mat(J_(o, a), -J_(o, b), 0), $ <eq:j_okc>
then the object kinematic constraint requires that $dot(y) in N(J_(o k c))$. Since this constraint is enforced by the firm grasp assumption, there is no reason for the control to generate a reference velocity that does not lie in the null space of $J_(o k c)$. Following this reasoning, a new control task arises. The *object kinematic constraint task* can be simply defined as the requirement of having:
$ 0 = J_(o k c) dot(y) $ <eq:okc_task>
and is an example of the physical constraint type of task. For this reason, it should be placed at the top of the hierarchy. It is easy to see that this task can always be guaranteed when it is the highest priority one.

== Exploiting the Task Priority Approach: Actions and Possible Applications

This section highlights different operative scenarios where the control of the UVMS can take advantage of the proposed architecture, showing its flexibility in being adapted to many applications. In the following, the actions to carry out the specific operations will be presented using the following compact notation:
- `[R/NR, I/E, C/S/P/AD/O] Name of the task/objective;`

where:
- `R/NR` specifies if the task is reactive or non-reactive;
- `I/E` specifies if the task is of inequality or equality type;
- `C/S/P/AD/O` specifies the category of the task, i.e., constraint, safety, prerequisite, action-defining, optimization.

Finally, all the actions that will be presented in the following sections can be thought as having the underactuation constraint task, presented in Section 3.8.6, at the top of the hierarchy, i.e.:
- `[NR, E, C] Vehicle underactuation constraint.`

=== Safe Waypoint Navigation

Let us consider the requirement of having the UVMS reaching a new position, expressed for example in global coordinates through an ultra-short or long baseline system. In such a scenario, other than having the vehicle in the required position, there are a number of other objectives that the system needs to satisfy, which can be summarized in the following list (highest to lowest priority objective):
+ `[R, I, S] Vehicle minimum altitude;`
+ `[R, I, S] Vehicle obstacle avoidance;`
+ `[R, I, S] Vehicle horizontal attitude;`
+ `[R, I, P] Vehicle auto-heading;`
+ `[R, I, AD] Vehicle position (x, y and depth);`

where all the objectives are of inequality type, since for floating vehicles attaining a precise positioning would require excessive energy consumption. The altitude task and obstacle avoidance one are written separately just because they usually work with different sensors, i.e., an altimeter and a forward-looking sonar.

#figure(
  rect(width: 90%, height: 3.5cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      Vehicle trajectory (blue) follows desired depth (red-dashed) until terrain rises; vehicle climbs above seafloor (brown solid) respecting minimum altitude profile (black-dashed), then returns to desired depth.
    ]
  ],
  caption: [Desired behaviour of the safe waypoint navigation action: (brown solid) sea-floor depth, (black-dashed) minimum altitude, (red-dashed) depth desired value, (blue) resulting behaviour of the task priority approach, considering the higher priority altitude objective and the depth one.]
) <fig:safe_waypoint>

The above defined navigation to a waypoint action allows us to make a few important remarks:
- There is a natural conflict between certain objectives. In the above example, the minimum altitude might conflict with the auto-depth objective, which is implicitly considered in the vehicle position one. However, the altitude objective is activated only when really necessary.
- The specified higher priority of the altitude task allows ensuring that the altitude is maintained at the cost of the depth setpoint whenever necessary. The resulting task-priority behavior is depicted in @fig:safe_waypoint.
- Thanks to the possibility of activating and deactivating tasks, the priority of the objectives can follow a natural order without over-constraining the system: safety objectives first, then operational enabling objectives (auto-heading), then actual action-defining objectives (vehicle position).

=== Assisted Teleoperation of UVMS Degrees of Freedom

The flexibility of the proposed control framework also allows implementing an assisted teleoperation of the UVMS, in a sort of advanced ROV operational mode. Typically, the ROV operator controls the vehicle through body frame velocities, i.e., using the surge, sway, heave and angular velocity commands, while he/she sets the desired joint velocities for the manipulator. This means that the system velocity vector $dot(y)$ is exactly the variable that contains the desired inputs for the operator. Therefore, a non-reactive control task for the manual control can be easily defined:
- The Jacobian relationship is simply the identity matrix;
- The activation function is set to one in correspondence of the degrees of freedom that need to be manually controlled, zero otherwise;
- The reference rate vector $dot(overline(x))$ is initialized with the values generated by the operator's console.

A control task so defined, placed at the top of the control task hierarchy, will directly set the corresponding control vector to the desired one provided by the operator. It is important to note that if only some of the degrees of freedom are activated for manual control, all the others can be used by the control system for the achievement of the remaining control objectives. Furthermore, the task priority approach will automatically take into account the contribution of the manually controlled degrees of freedom to the remaining control tasks.

To clarify, let us consider the following example action of safe navigation with manual/assisted teleoperation, characterized by the following list of tasks:
+ `[NR, E, AD] Manual control;`
+ `[R, I, S] Vehicle minimum altitude;`
+ `[R, I, S] Vehicle obstacle avoidance;`
+ `[R, I, S] Vehicle horizontal attitude;`
+ `[R, I, P] Vehicle auto-heading;`
+ `[R, I, AD] Vehicle position (x, y and depth);`

which is the same one as the previous section, with the addition of the non-reactive "Manual control" task.

Let us suppose that the operator configures the manual control task, through a proper choice of the activation function, to take control of surge, sway and angular velocity along the $z$ axis, leaving the degrees of freedom of heave, and the rotation along the $x$ and $y$ axes to the control system. In such a configuration, if the operator moves the vehicle with a certain surge velocity, and the pitch of the vehicle points slightly down, the depth will increase and altitude decrease. However, the control system, through the vehicle position depth objective, will automatically regulate the heave motion to compensate for the possible increase in depth. Finally, the altitude control objective will prevent the operator from getting too close to the seafloor, at the expense of the depth regulation task, accordingly with the desired priority and safety requirements.

=== Grasping

Another action that can be defined with the proposed architecture regards the grasping of an object. In this case, the action involves also the manipulator, therefore the number of control objectives is naturally higher than in the previous examples. The following hierarchy could be used to define such an action:
+ `[R, I, S] Vehicle minimum altitude;`
+ `[R, I, S] Vehicle obstacle avoidance;`
+ `[R, I, S] Arm joint limits;`
+ `[R, I, P] Arm manipulability;`
+ `[R, I, P] Camera centering;`
+ `[R, I, P] Camera-arm occlusions;`
+ `[R, E, AD] End-effector linear position control;`
+ `[R, E, AD] End-effector angular position control;`
+ `[R, I, O] Arm preferred shape;`
+ `[NR, E, O] Vehicle motion minimization;`

where the need of avoiding occlusions between the manipulator and the camera system providing the feedback as well as the need of maintaining the object in the camera frame are clearly prerequisites for guiding the end-effector on top of the object, therefore they have higher priority. Finally, it might be desirable to move the vehicle as little as possible, for the same considerations made in Section 3.8.7, hence the final motion minimization task.

=== Assisted End-Effector Teleoperation

A further advanced assisted ROV application consists in considering a teleoperation of the end-effector of the manipulator, rather than a set of degrees of freedom of the UVMS, as done in Section 3.10.2. In this scenario, the operator generates reference velocities for the end-effector, and the control system assists him in a set of prerequisite and safety objectives. This can lead to the creation of an action similar to the one presented in Section 3.10.3:
+ `[R, I, S] Vehicle minimum altitude;`
+ `[R, I, S] Vehicle obstacle avoidance;`
+ `[R, I, S] Arm joint limits;`
+ `[R, I, P] Arm manipulability;`
+ `[R, I, P] Camera centering (if visual feedback is available);`
+ `[R, I, P] Camera-arm occlusions (if visual feedback is available);`
+ `[NR, E, AD] End-effector linear velocity teleoperation;`
+ `[NR, E, AD] End-effector angular velocity teleoperation;`
+ `[R, I, O] Arm preferred shape;`
+ `[NR, E, O] Vehicle motion minimization;`

In this case, the camera objectives are included only if an acoustic/vision feedback is available, since it is not anymore strictly necessary as in the fully autonomous operation of Section 3.10.3. Let us remark how the control loop to do the manipulative operation is now "closed" by the human operator, hence the end-effector tasks are of non-reactive type.

=== Inspection

Another interesting action that can be defined within the proposed architecture stems from one of the reference missions of the DexROV project and regards the inspection of a pipeline. An electromagnetic sensor placed at the end-effector needs to be put in contact with the pipeline's weld and follow it in order to discover any possible cracks or leaks.

#figure(
  rect(width: 90%, height: 4cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      *(a), (b), (c), (d)* Four screenshots showing the DexROV UVMS manipulator tracking along the weld of an underwater pipeline.
    ]
  ],
  caption: [Screenshots of the UVMS as it performs the pipe welding inspection task.]
) <fig:pipe_screenshots>

This application is very interesting since it requires interaction between the UVMS and the environment, and allows us to show how the proposed task priority framework can enforce kinematic constraints, as well as, despite being at kinematic level, manage interaction tasks.

Let us consider a surface, characterized by its normal $n in bb(R)^3$, and let us call $J_(e l) in bb(R)^(3 times n)$ the total linear Jacobian of the end-effector frame, comprehensive of both the vehicle and the manipulator contributions. For a moment, let us consider the end-effector to be bilaterally constrained on the surface, then the following holds:
$ 0 = n^transp J_(e l) dot(y). $ <eq:bilat_const>
If the control vector $dot(overline(y))$ is such that @eq:bilat_const would be violated, a force is exerted on the surface, and the actual $dot(y)$ will not converge to $dot(overline(y))$ due to the constraint and consequently the tracking of the control task reference rates cannot be anymore guaranteed.

For the aforementioned reasons, the control algorithm should take the constraint into account at the highest priority. Therefore, a reactive control task of the following kind can be placed at the top of the hierarchy:
$ S_1 defeq { arg R-min_(dot(overline(y))) norm(0 - n^transp J_(e l) dot(overline(y)))^2 }. $ <eq:bilat_task>
Introducing the above task will make the subsequent ones avoid generating system velocities in the direction of the constraint, which would not be trackable by the DCL. In case of perfect tracking, no interaction with the environment will occur. Note that this is actually a reactive control task, since the control objective corresponds to maintaining the geometric constraint which is guaranteed by the assumption made at the start of the section, hence the reference is always zero.

Let us now relax the assumption, and consider the actual unilateral constraint. In this case, an interaction with the environment is desired to maintain contact with the surface through force regulation. To that aim, the idea is to impose a value $dot(overline(x))_f$ rather than $0$ as task reference of @eq:bilat_task, obtaining:
$ S_1 defeq { arg R-min_(dot(overline(y))) norm(dot(overline(x))_f - n^transp J_(e l) dot(overline(y)))^2 }, $ <eq:unilat_task>
where $dot(overline(x))_f$ can be used to implement any force control scheme reported at velocity level, see for example [17, 18, 19].

Following the aforementioned requirement of having interaction tasks at the top of the task hierarchy, the pipeline inspection action results to be:
+ `[R, E, C] Constraint complying and force regulation;`
+ `[R, I, S] Arm joint limits;`
+ `[R, I, S] Arm manipulability;`
+ `[R, I, S] Vehicle horizontal attitude;`
+ `[R, I, P] End-effector alignment with the surface's normal;`
+ `[R, E, AD] End-effector linear position tracking;`
+ `[R, E, AD] End-effector angular position tracking;`
+ `[R, I, O] Arm preferred shape.`

To carry out the inspection of the weld, a reference path has been defined in the horizontal plane, in correspondence of the projection of the weld. Therefore, there is no knowledge of the actual shape or radius of the pipe. The expected result is that the end-effector follows the path projected on the pipe's surface, adapting to the unknown surface. A frictionless multi-point contact between the end-effector and the pipe surface was simulated. All the simulated forces and moments have been transferred to a unique point on the end-effector's rigid body space, where the presence of a force/torque sensor has been assumed.

#figure(
  rect(width: 90%, height: 5cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      *(a)* Force norm regulated around $10 " N"$ over $30 " s"$ \
      *(b)* Arm joint velocities $dot(q)_1 dots.c dot(q)_7$ bounded within $[-1, 1] " rad/s"$ \
      *(c)* Vehicle reference velocities bounded within $[-0.2, 0.2] " m/s & rad/s"$ \
      *(d)* Activation values of joint limit tasks $A j l_1 dots.c A j l_7$ \
      *(e)* Activation values of manipulability, force, and preferred posture tasks \
      *(f)* Reference path (red) vs actual trajectory (blue) in $x-y$ plane
    ]
  ],
  caption: [Pipeline inspection action simulation results: (a) the time behaviour of the norm of the force (reference value is $10 " N"$), (b) the arm joint velocities (saturation value at $1 " rad/s"$), (c) vehicle reference velocities (saturation value at $0.2 " rad/s"$ and $0.2 " m/s"$), (d) the activation values of the joint limit tasks, (e) the activation values of the other tasks, (f) reference path (red) and actual trajectory (blue).]
) <fig:pipe_sim>

Screenshots of the UVMS performing the inspection task are reported in @fig:pipe_screenshots. The results are summarized in @fig:pipe_sim, where in particular @fig:pipe_sim (a) shows how the force is regulated close to the desired value of $10 " N"$, while following the path on the pipe with a maximum deviation of approximately $3 " cm"$, as shown in @fig:pipe_sim (f). The above results are achieved notwithstanding the activation of different safety tasks such as joint limits (see @fig:pipe_sim (d)) and prerequisite ones such as manipulability (see @fig:pipe_sim (e)). Finally, the generated system velocity references take into account the saturations as can be clearly appreciated in both @fig:pipe_sim (b) and @fig:pipe_sim (c).

=== Landing

Finally, a landing action is considered. This action is the result of the initial investigations of the ROBUST project [20]. The AUV needs to land in front of a manganese nodule, to perform an in-situ measurement of the nodule itself and identify the presence of possible Rare Earth Elements deposits in the seafloor. The landing is achieved using the following hierarchy of objectives:
+ `[R, I, S] Vehicle horizontal attitude;`
+ `[R, I, P] Vehicle longitudinal alignment to the nodule;`
+ `[R, I, P] Vehicle distance to the nodule;`
+ `[R, E, AD] Vehicle altitude.`

After the successful landing, the in-situ measurement is executed through the arm manipulation action presented in Section 3.5.

=== Case Study Examples

==== Aligning to a Target

Let us consider the following problem. We want to align the longitudinal axis of the vehicle (the $x$-axis $i_v$) so that the vehicle faces a given target $P$. Let us assume that we can compute the distance vector:
$ d defeq P - O_v $ <eq:target_dist>
between the origin of the vehicle frame $frame(v)$ and the point $P$. The problem is thus solved if the $x$-axis of the vehicle is aligned to the unit vector $n_d defeq d / norm(d)$ of $d$. Hence, let us consider the misalignment vector (which can be computed with the reduced versor lemma):
$ rho = theta n = (theta) / (sin theta) i_v crossp n_d $ <eq:target_misalign>
between the unit vector $i_v$ and the unit vector $n_d$. To solve the problem we will need to create a task which is able to bring $rho$ to zero. Among many possible choices, one is to require the derivative to be proportional to the misalignment vector itself, i.e.,
$ dot(overline(rho)) defeq -lambda rho = -lambda theta n, quad lambda > 0. $ <eq:target_ref_rate>
If the true derivative $D_v rho$ follows the desired value, this would guarantee an asymptotic convergence of $rho -> 0$.

To do so, we need to find out the relationship between how $rho$ evolves in time and our system velocity vector $dot(y)$ which is the collection of the variables which we can act upon. The derivative of the vector $rho$ with respect to an observer $frame(alpha)$ is given by @eq:rhodot_final_alpha (with $a defeq i_v$ and $b defeq n_d$):
$ D_alpha rho = n dot(theta) + theta D_alpha n = n n dotp w_(n_d \/ i_v) + theta N(theta) w_(n_d \/ alpha) - theta M(theta) w_(i_v \/ alpha). $ <eq:target_drho_alpha>
Note that, if we consider our observer on one of the two vectors the equation simplifies. For example, considering the derivative with respect to frame $frame(v)$, which is the same as an observer on vector $i_v$, we obtain:
$ D_v rho = n n dotp w_(n_d \/ i_v) + theta N(theta) w_(n_d \/ v). $ <eq:target_drho_v>

We cannot stop here, as $w_(n_d \/ i_v)$ needs to be expressed in terms of the actual control variables (within $dot(y)$). To this aim, let us express $w_(n_d \/ i_v)$ as:
$ w_(n_d \/ i_v) = w_(n_d \/ w) - w_(i_v \/ w). $ <eq:target_w_diff>
The second term $w_(i_v \/ w)$ is the angular velocity of the $x$-axis of the frame $frame(v)$. Looking at the class of angular velocity vectors for a vector @eq:ang_vel_manifold, it is clear that the angular velocity of the frame $frame(v)$ belongs to them, hence we can use $w_(i_v \/ w) = omega_(v\/w)$ which is one of our control variables.

Concerning $w_(n_d \/ w)$, we know that the tip of the vector $d$ moves with a velocity which satisfies:
$ v_(d\/w) = w_(d\/w) crossp d. $ <eq:target_vdw>
We can solve the inverse cross product problem, finding out $w_(d\/w)$, which is a vector orthogonal to both $v_(d\/w)$ and $d$, whose length is equal to $norm(v_(d\/w)) / norm(d)$, hence:
$ w_(n_d \/ w) defeq w_(d\/w) = ( (d) / (norm(d)) crossp (v_(d\/w)) / (norm(v_(d\/w))) ) (norm(v_(d\/w))) / (norm(d)) = (d crossp v_(d\/w)) 1 / (norm(d)^2). $ <eq:target_inv_cross>
The velocity $v_(d\/w)$ can be computed from the definition of $d$:
$ v_(d\/w) = v_(P\/w) - v_(v\/w) $ <eq:target_vdw_diff>
where we recognize $v_(v\/w)$ as one of our control variables.

To simplify the analysis, let us consider the point $P$ as fixed in space, hence $v_(P\/w) = 0$. We have that:
$ w_(n_d \/ w) = (d crossp v_(d\/w)) 1 / (norm(d)^2) = -1 / (norm(d)^2) (d crossp v_(v\/w)), $ <eq:target_wndw>
which gives us the relationship:
$ w_(n_d \/ i_v) = -1 / (norm(d)^2) (d crossp v_(v\/w)) - omega_(v\/w). $ <eq:target_wndiv_final>
By recalling that:
$ theta N(theta) = -(theta) / (sin theta) a crossp { b crossp [(I_(3 times 3) - n (n dotp))] } $ <eq:target_theta_n>
then the final expression is:
$ D_v rho = (n n^transp - (theta) / (sin theta) [a crossp] [b crossp] (I_(3 times 3) - n n^transp)) mat(
  0_(3 times l), -1 / (norm(d)^2) [d crossp], -I_(3 times 3)
) mat(dot(q); v_(v\/w); omega_(v\/w)) defeq J_(a t) dot(y). $ <eq:target_jat_vec>
Notice that, if we are interested only in the derivative of $theta$, then we have:
$ dot(theta) = n^transp mat(
  0_(3 times l), -1 / (norm(d)^2) [d crossp], -I_(3 times 3)
) mat(dot(q); v_(v\/w); omega_(v\/w)) defeq J_(a t) dot(y). $ <eq:target_jat_scalar>

#pagebreak()

= Cooperative Control of Multiple Agents

== Cooperative Transportation and Manipulation

In this section we shall tackle the extension of the above outlined control framework to the case of cooperating UVMSs, when transporting and deploying a grasped, shared object. For the sake of simplicity, the discussion is limited to two UVMSs, even though it can be easily extended to more than two agents.

In this case, by assuming a firm object grasping by part of both agents, we have that the tool frames $frame(t_a), frame(t_b)$ can be respectively assigned by the agents to coincide with the shared object fixed frame $frame(o)$, that is $frame(t_a) equiv frame(t_b) equiv frame(o) defeq frame(t)$ as exemplified in @fig:coop_frames.

#figure(
  rect(width: 90%, height: 4cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      *(a)* Two UVMSs $frame(v_a), frame(v_b)$ grasping shared object with frames $frame(e_a), frame(e_b)$ and object frame $frame(t)$ \
      *(b)* Two Kuka YouBot mobile manipulators carrying a shared bar with frames $frame(v), frame(e_a), frame(e_b), frame(t) equiv frame(o)$
    ]
  ],
  caption: [The frames involved in cooperative transportation: (a) for two UVMS and (b) for two YouBot mobile manipulators.]
) <fig:coop_frames>

=== Introduction

Assuming a firm object grasping by part of two agents $a, b$, the tool control points $frame(t_a), frame(t_b)$ are assigned by the agents to coincide with the shared object fixed frame $frame(o)$, that is $frame(t_a) equiv frame(t_b) equiv frame(o) defeq frame(t)$, as exemplified in @fig:coop_frames. In the following we will only consider the tool-frame velocities, and whenever the term end-effector is used it is to be intended prolonged at the tool control point $frame(t)$.

In these conditions, the following differential constraints are imposed as consequence of the geometric ones:
$ dot(x)_t = J_(t, a) dot(y)_a = J_(t, b) dot(y)_b, $ <eq:coop_kin_const_1>
with $dot(x)_t$ the object velocity with components on $frame(t)$ and $J_(t, a), J_(t, b)$ the system absolute Jacobians (i.e., w.r.t. an inertial observer) of frame $frame(t)$, with output components on $frame(t)$ itself, which is the sole frame common to both agents. Let us rewrite the second equation in @eq:coop_kin_const_1 as:
$ mat(J_(t, a), -J_(t, b)) mat(dot(y)_a; dot(y)_b) defeq G dot(y)_(a b) = 0 <==> dot(y)_(a b) in ker(G), $ <eq:coop_kin_const_2>
which represents the subspace where $dot(y)_(a b)$ is constrained to lie as a consequence of the firm grasp assumption. The definition of the constrained space $G$ of the overall system velocities of both mobile manipulators clearly couples the separate system velocities of the two agents, and it could be exploited to find a centralized solution satisfying the constraints at the kinematic level. However, such a possibility is discarded due to its required high rate of information exchange between the systems and the required context switch between separate controllers and a centralized one. Instead, the coordination policy proposed here is based on a reduced set of information that qualifies the evolution of the cooperation objectives, i.e., to comply with the grasp condition and to transfer the object to the desired location, and does not require changing the individual controllers.

#figure(
  rect(width: 90%, height: 4.5cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      Reference generator (desired object velocity) $->$ Agent a & Agent b TPIK (Action $cal(A)_m$) $->$ Non-cooperative tool frame velocity $->$ Bidirectional exchange of Non-cooperative tool frame velocity & Admissible subspace in Coordination Policy $->$ Feasible cooperative tool frame velocity $->$ Vehicle-Arm Coordination TPIK (Action $cal(A)_c$) $->$ System velocities to be tracked.
    ]
  ],
  caption: [Block diagram of the cooperation. 1) A TPIK (action $cal(A)_m$) is first solved, acting as if the agent were alone, using the desired object velocity $dot(overline(x))_t$ generated by the reference generator. 2) The system velocity vector output of the TPIK is used to compute the non-cooperative tool-frame velocity. 3) The non-cooperative tool frame velocity, together with the admissible Cartesian subspace, is exchanged with the other agent. Then, the feasible cooperative velocity is computed through @eq:coop_weighted_vel and @eq:coop_feasible_vel. 4) Each agent now solves a coordinated TPIK (action $cal(A)_c$), constrained to the feasible cooperative tool-frame velocity.]
) <fig:coop_block>

Before proceeding with the coordination policy, let us compute the subspace of the combined end-effector velocities that are compatible with the grasp constraints. Let us first consider the motion space of a single agent, i.e.,
$ H_i defeq J_(t, i) J_(t, i)^pinv. $ <eq:agent_motion_space>
Then, since $dot(x)_t$ belongs to the motion spaces of both agents, @eq:coop_kin_const_1 can be written as follows:
$ dot(x)_t = H_a dot(x)_t = H_b dot(x)_t, $ <eq:coop_h_eq>
which in matrix form becomes:
$ mat(H_a, -H_b) mat(dot(x)_t; dot(x)_t) defeq C dot(x)_(t, a b) = 0 ; $ <eq:coop_c_mat>
which is satisfied iff $dot(x)_(t, a b) in ker(C) = t("Span")(I - C^pinv C)$. During the cooperation, the actual end-effector velocities $dot(x)_(t, a b)$ necessarily lie in such a subspace, as a result of the constraint. From a control point of view, if one is interested in avoiding interaction between the mobile manipulators and the object, the desired end-effector velocities must be forced to lie within this subspace. Hence, projecting the ideally desired, even possibly different, tool-frame velocities $dot(overline(x))_(t, a), dot(overline(x))_(t, b)$ as follows:
$ dot(tilde(x))_(t, a b) = (I - C^pinv C) mat(dot(overline(x))_(t, a); dot(overline(x))_(t, b)) $ <eq:coop_proj_ker_c>
forces $dot(tilde(x))_(t, a b) in ker(C)$, and hence makes it compliant with the constraints. Note that this does not imply that the first six components of the projected reference velocities $dot(tilde(x))_(t, a b)$ are equal to the second six ones. Indeed, there might be components outside of the motion spaces of each agent (i.e., each one respectively belonging to the separate infeasible output spaces $ker(J_(t, a)^transp)$ and $ker(J_(t, b)^transp)$ of each agent) that are naturally compliant with the constraints, since they do not correspond to any tool frame $frame(t)$ motion.

However, despite the possible differences, if these projected reference velocities $dot(tilde(x))_(t, a b)$ are respectively given to the corresponding agent and provided each one has the non-reactive tool-frame velocity tracking task located at the highest priority, then the actual tool-frame velocities $dot(x)_(t, a b) in bb(R)^12$ result to be:
$ dot(x)_(t, a b) = mat(dot(x)_t; dot(x)_t) = mat(H_a, 0_(6 times 6); 0_(6 times 6), H_b) (I - C^pinv C) mat(dot(overline(x))_(t, a); dot(overline(x))_(t, b)) defeq H_(a b) (I - C^pinv C) mat(dot(overline(x))_(t, a); dot(overline(x))_(t, b)) $ <eq:coop_actual_vel>
which are consequently composed by identical six-dimensional partitions compliant with the grasp constraints.

From the above equation we can see that $H_(a b) (I - C^pinv C)$ maps from the full $bb(R)^12$ space of tool-frame velocities to the subspace of tool-frame velocities feasible by both mobile manipulators and compliant with the object kinematic constraint. To better understand the role of the subspace $t("Span")(H_(a b) (I - C^pinv C))$, let us remark that the whole $bb(R)^12$ space can be divided into two orthogonal subspaces:
- $t("Span")(H_(a b)) subset.eq bb(R)^12$ represents the *end-effectors unconstrained motion subspace* and is the direct sum of the unconstrained motion spaces of each single agent when the object is not yet grasped.
- $ker(H_(a b)) = t("Span")(I - H_(a b)^pinv H_(a b)) subset.eq bb(R)^12$ represents the *end-effectors infeasible motion subspace*, i.e., all the velocities that, even if separately commanded to both agents when the object is not yet grasped, are infeasible for both agents.

Clearly, to simultaneously control the object motion and its internal wrenches, it is useful to consider reference velocities belonging only to $t("Span")(H_(a b))$, as those lying on $ker(H_(a b))$ do not generate neither motion nor interaction forces and can consequently be neglected. Once an object has been grasped by both agents, the original unconstrained subspace $t("Span")(H_(a b))$ can be further subdivided into two orthogonal subspaces, namely:
- $t("Span")(H_(a b) (I - C^pinv C))$ represents the subspace of tool-frame velocities which are compliant with the object kinematic constraints, and are feasible by both agents. Hence, it is termed the *end-effectors constrained motion subspace*. Since the tool frames are prolonged to the same point $frame(t)$, this subspace is only composed by vectors $dot(x)_(t, a b) in bb(R)^12$ whose first six and second six components are equal and feasible by both agents.
- $t("Span")(H_(a b) C^pinv C)$ instead represents the subspace of tool-frame velocities which violate the object kinematic constraints, and therefore would generate internal wrenches. Hence it is termed the *end-effectors internal-wrenches subspace*.

Therefore, to ensure a pure motion of the object (i.e., with no internal wrenches), $(I - C^pinv C)$ must be formerly used to project any non-compliant set of desired tool-frame velocities into compliant ones:
$ mat(dot(tilde(x))_(t, a); dot(tilde(x))_(t, b)) = (I - C^pinv C) mat(dot(overline(x))_(t, a); dot(overline(x))_(t, b)). $ <eq:coop_pure_motion_proj>
Of course, one will start with desired velocities which are equal, i.e., $dot(overline(x))_t = dot(overline(x))_(t, a) = dot(overline(x))_(t, b)$, however the above projection process is anyway necessary to cope with possible defectiveness of each agent, while still satisfying the grasp constraints.

While the use of the sole projection matrix $(I - C^pinv C)$ is sufficient to ensure that the resulting desired velocities $dot(tilde(x))_(t, a), dot(tilde(x))_(t, b)$ are compliant with the grasp constraints, they might still contain components belonging to the separate infeasible output spaces $ker(J_(t, a)^transp)$ and $ker(J_(t, b)^transp)$ of each agent. For clarity purposes, the successive projection in the feasible subspace is also performed, as follows:
$ mat(dot(tilde(x))_t; dot(tilde(x))_t) = H_(a b) (I - C^pinv C) mat(dot(overline(x))_(t, a); dot(overline(x))_(t, b)). $ <eq:coop_feasible_proj>
In this way, the projected velocities are also the same ones, since they are now constituted only by feasible components.

Therefore, if the feasible tool-frame velocity $dot(tilde(x))_t$, lying on $t("Span")(H_(a b) (I - C^pinv C))$, is separately commanded to both agents and the corresponding non-reactive tool-frame velocity tracking task is located at the highest priority in both agents' task priority lists, then the object kinematic constraint is satisfied at the kinematic level.

At this point, accordingly with the above conclusion and the expressed general requirements, the following coordination policy development can be therefore proposed.

=== Coordination Policy

For the development of the coordination policy the following assumptions are made:
- A reference generator software computes the desired object velocity and broadcasts it to all the involved agents. This desired velocity could be generated to asymptotically transfer the object to a given goal location (e.g., the velocity is the output of a position loop), or be directly generated by a user in case of teleoperation. Note that this reference generator could be hosted by one of the involved agents, if required.
- The coordination policy is distributed between all the agents. In case of a perfect wireless network (no packet loss, infinite bandwidth, no delay), this corresponds to having a centralized coordinator software doing the computation and broadcasting the result. However, the first solution is clearly preferable from a practical implementation point of view.

Then, during each sampling interval, the following sequential steps are executed, as sketched in @fig:coop_block and reported in @alg:coop_tpik (as seen from a generic agent $i$):

#figure(
  block(
    width: 95%,
    stroke: (top: 1pt, bottom: 1pt),
    inset: 8pt,
    align(left)[
      *Algorithm 1* $"CooperativeTPIK"(cal(A)_m)$ \
      #line(length: 100%, stroke: 0.5pt)
      *Require:* The manipulation action $cal(A)_m$, the constrained manipulation action $cal(A)_c$ \
      *Ensure:* The reference system velocity vector $dot(overline(y))_i$ \
      1: $dot(overline(x))_t <- "GetDesiredObjectVelocity"()$ \
      2: $dot(y)_i <- "TPIK"(cal(A)_m, dot(overline(x))_t)$ \
      3: $dot(x)_(t, i) <- J_(t, i) dot(y)_i$ \
      4: $H_i <- J_(t, i) J_(t, i)^pinv$ \
      5: $"sendDataToAgent"(j, dot(x)_(t, i), H_i)$ \
      6: $dot(x)_(t, j), H_j <- "GetLatestDataFromAgent"(j)$ \
      7: $mu_i <- mu_0 + norm(dot(overline(x))_t - dot(x)_(t, i))$ \
      8: $mu_j <- mu_0 + norm(dot(overline(x))_t - dot(x)_(t, j))$ \
      9: $dot(hat(x))_t <- (1) / (mu_i + mu_j) (mu_i dot(x)_(t, i) + mu_j dot(x)_(t, j))$ \
      10: $C <- mat(H_i, -H_j)$ \
      11: $mat(dot(tilde(x))_t^transp, dot(tilde(x))_t^transp)^transp <- H_(i j) (I - C^pinv C) mat(dot(hat(x))_t^transp, dot(hat(x))_t^transp)^transp$ \
      12: $dot(overline(y))_i <- "CoordinatedTPIK"(cal(A)_c, dot(tilde(x))_t, nu_i)$ \
      13: *return* $dot(overline(y))_i$
    ]
  ),
  caption: [Cooperative TPIK Algorithm]
) <alg:coop_tpik>

1. The latest velocity $dot(overline(x))_t$ generated by the reference generator is acquired (line 1).
2. Each agent runs the TPIK procedure detailed in Section 3.8.3 as if it were the sole one acting on the object, with its original task hierarchy $cal(A)_m$ having safety and prerequisite tasks located at higher priority than the tool control point motion. The two TPIK procedures separately provide the vectors $dot(y)_a, dot(y)_b$ (line 2).
3. Each agent evaluates the Cartesian velocity that it would impose to the object if it were alone and it were applying $dot(y)_a$ or $dot(y)_b$ respectively, i.e., the following non-cooperative tool-frame velocities (line 3):
   $ dot(x)_(t, i) = J_(t, i) dot(y)_i, quad i = a, b. $ <eq:non_coop_vel>
   Note that the separate Cartesian velocities in @eq:non_coop_vel might not satisfy the kinematic constraint @eq:coop_kin_const_1, i.e., $dot(x)_(t, a) != dot(x)_(t, b)$, due to higher priority tasks within each agent's task hierarchy. Furthermore, each agent evaluates its corresponding matrix $H_i$ (line 4) as defined in @eq:agent_motion_space, which represents the admissible tool-frame velocity space of each agent whenever standalone acting.
4. Both agents transfer their computed quantities $H_i$ and $dot(x)_(t, i)$ to the other involved agents (lines 5--6).
5. Each agent, in a distributed way, evaluates the cooperative tool-frame velocity vector (lines 7--9):
   $ dot(hat(x))_t = (1) / (mu_a + mu_b) (mu_a dot(x)_(t, a) + mu_b dot(x)_(t, b)), quad mu_a, mu_b > 0, $ <eq:coop_weighted_vel>
   which corresponds to a weighted compromise between the two output velocities $dot(x)_(t, a), dot(x)_(t, b)$. The rationale and the details underlying such a weighting policy will be given at the end of the description of this procedure.
   If both agents have their safety objectives satisfied, and their current tool-frame Jacobians $J_(t, i)$ are non-defective, i.e., $H_i = I$ for both $i = a, b$, then $dot(hat(x))_t = dot(x)_(t, a) = dot(x)_(t, b)$ independently from the weights, and the kinematic constraints are clearly satisfied.
   Instead, in the general case, when $dot(x)_(t, a) != dot(x)_(t, b)$, their weighted sum @eq:coop_weighted_vel might not lie in the end-effectors constrained motion subspace, therefore it must be projected on such a subspace, as performed in the next two steps.
6. Each agent evaluates the Cartesian constraint matrix $C$ as defined in @eq:coop_c_mat (line 10).
7. Each agent considers the vector $dot(hat(x))_t$ as its reference velocity, i.e., $dot(overline(x))_(t, i) = dot(hat(x))_t$, and projects it on the end-effectors constrained motion subspace $t("Span")(H_(a b) (I - C^pinv C))$, obtaining the so-called *feasible cooperative velocity vector* (line 11):
   $ mat(dot(tilde(x))_t; dot(tilde(x))_t) defeq H_(a b) (I - C^pinv C) mat(dot(hat(x))_t; dot(hat(x))_t). $ <eq:coop_feasible_vel>
8. Both agents separately run a new TPIK procedure, implementing the vehicle-arm coordination of Section 3.8.7, with the original task-priority hierarchy now modified into the one having the non-reactive tool-frame velocity tracking of $dot(tilde(x))_t$ at the highest priority (line 12):
   - $o_1$) constrained tool velocity tracking;
   - $o_2$) arm joint limits;
   - $o_3$) obstacle avoidance;
   - $o_4$) arm manipulability;
   - $o_5$) arm preferred pose.
   In this way, both systems independently optimize their safety tasks under the imposed constraint of the common tool frame velocity. Such a new hierarchy is termed action $cal(A)_c$ in @fig:coop_block and @alg:coop_tpik.
9. Each agent actuates the output of the second TPIK procedure (line 13).

In order to explain the rationale supporting the proposed coordination procedure, first of all note that, as regards the proposed choice for the assignment of weights $mu_a, mu_b$ within @eq:coop_weighted_vel, the following choice is actually made:
$ mu_a &= mu_0 + norm(dot(overline(x))_t - dot(x)_(t, a)) defeq mu_0 + norm(e_a), \
  mu_b &= mu_0 + norm(dot(overline(x))_t - dot(x)_(t, b)) defeq mu_0 + norm(e_b), $ <eq:weights_def>
with $mu_0 > 0$ and where the norms $norm(e_i)$ serve as a measure of the difficulties that agent $i$ has in tracking the original object reference velocity, due to higher priority safety and prerequisite tasks. Thus, with the above weighting choice, the resulting cooperative velocity $dot(hat(x))_t$ will be closer to the one evaluated by the agent exhibiting the greatest difficulty in tracking the original desired object velocity, than to the one evaluated by the other agent.

For example, in case $norm(e_a) / norm(e_b) -> infinity$ then $dot(hat(x))_t -> dot(x)_(t, a)$, which implies that agent $a$ progressively imposes its non-cooperative tool-frame velocity as the cooperative one. Consequently, agent $b$ will progressively follow what is imposed by agent $a$ at the Cartesian level. Such a situation, and its opposite one, correspond to the extreme cases. In all the other situations, the weighting rule @eq:weights_def provides an adequate compromise.

The above discussion is strongly based on the implicitly assumed property that nothing can change, for an agent, whenever an equality task is transferred to the highest priority, provided that its velocity is maintained equal to the result it provided when it was at a lower priority level. Such an assumed property, despite appearing as an evident one at a first glance, is proven in Appendix C.

Furthermore, it should be noted how the proposed coordination policy does not require an explicit, a priori, definition of any leader or follower roles (contribution $C_2$ highlighted in the introduction), since the tendency of an agent to become leader or follower within the team is governed by its comparative difficulty with the other agent in accomplishing the required object motion task. Such an emerging behavior is very similar to how we operate in everyday life when transporting a big object with another human, as we naturally adapt to the other person if he/she is in difficulty, e.g., due to an obstacle or to a worse grasp of the object.

Finally, a remark should be made on the possibility of imposing desired internal wrenches. During step 7 (line 11 of @alg:coop_tpik) of the coordination policy, the cooperative object velocity $mat(dot(hat(x))_t^transp, dot(hat(x))_t^transp)^transp$ was projected using the projection matrix $H_(a b) (I - C^pinv C)$, thus guaranteeing that its result was feasible, i.e., compatible with the object kinematic constraint, therefore ensuring that the motion of the agents would not generate unwanted internal object forces. However, @eq:coop_feasible_vel could be modified to take into account desired internal wrenches using the orthogonal space projection matrix $H_(a b) C^pinv C$:
$ mat(dot(tilde(x))_(t, a); dot(tilde(x))_(t, b)) defeq H_(a b) (I - C^pinv C) mat(dot(hat(x))_t; dot(hat(x))_t) + H_(a b) (C^pinv C) mat(dot(overline(x))_(w, a); dot(overline(x))_(w, b)) $ <eq:internal_wrenches>
where $dot(overline(x))_(w, i)$ are velocity requests that are projected to be against the constraint and therefore, after a small transient, will generate wrenches in the same direction. For example, one could generate both $dot(overline(x))_(w, i)$ to point from the $i$-th end-effector grasping point to the object's center, to keep it compressed. However, this possibility could not be tested and validated during the experiments since the YouBot mobile manipulators are not equipped with wrench sensors able to measure the interaction with the object, and therefore is left for future investigations.

=== Experimental Results

In this section we present some experimental results of the proposed cooperative control architecture. The setup used to test the proposed algorithm is composed of two Kuka YouBot mobile manipulators, as already shown in @fig:coop_frames. The YouBot robot is constituted by a platform actuated by $4$ omnidirectional wheels and by a $5$ DOF manipulator. Therefore, the quantities defined in Section 3 can now be narrowed to the following ones:
- $c defeq mat(q^transp, eta^transp)^transp in bb(R)^8$ contains the robot DOFs, i.e., the arm joint positions $q in bb(R)^5$ and the vehicle position and orientation vector $eta = mat(x, y, psi)^transp in bb(R)^3$;
- $dot(y) defeq mat(dot(q)^transp, nu^transp)^transp in bb(R)^8$, and represents the controls to actuate the robot, i.e., the joint velocities $dot(q) in bb(R)^5$ and vehicle linear and yaw angular velocities $nu defeq mat(dot(x), dot(y), dot(psi))^transp in bb(R)^3$.

The two agents operate in a motion capture area, which is used to assess their absolute position, and to compute the transformation matrices necessary for setting their tool-frames $frame(t_a) equiv frame(t_b) equiv frame(o) defeq frame(t)$. The use of the motion capture environment allows simplifying the perception problem and focusing this work on the kinematic control strategy. During each experiment, the software process running the KCL is executed at $100 " Hz"$. During every loop, the controller sends the computed quantities $H_i$ and $dot(x)_(t, i)$ to the other involved agents using non-reliable UDP (User Datagram Protocol) packets (line 5 of @alg:coop_tpik), and it uses the latest information received in the same manner from the other agents (line 6). The choice of UDP is made to avoid queuing messages when only the latest one is actually useful. If one of the agents does not receive the corresponding information for a time longer than a time-out threshold, the cooperation process is stopped. No time synchronization is needed between the agents.

Finally, let us recall how the DCLs of the YouBot arm and vehicle are predefined and could not be modified. Hence, the KCL performances were tuned, acting on the task gains and thresholds, to cope with the underlying DCL performances.

==== Teleoperation Experiment

In the first experiment, a user teleoperates the cooperating agents by generating desired object velocities. The outcome of the experiment is shown through some snapshots in @fig:teleop_snaps, while the user-generated object reference velocity $dot(overline(x))_t$ is depicted in @fig:teleop_res (a).

#figure(
  rect(width: 90%, height: 3.5cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      *(a), (b), (c), (d)* Snapshots of two Kuka YouBots teleoperating a shared wooden plank across various orientations.
    ]
  ],
  caption: [Teleoperation experiment: snapshots of the two YouBots during the teleoperated manipulation.]
) <fig:teleop_snaps>

#figure(
  rect(width: 90%, height: 5cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      *(a)* Desired object velocity $dot(overline(x)) frame(w)$ ($75$--$115 " s"$) \
      *(b)* Manipulability Task Activation Function ($A_a approx 0$, $A_b$ rises up to $0.35$) \
      *(c)* Non-cooperative tool frame velocity $dot(x)_(t, a) frame(w)$ \
      *(d)* Non-cooperative tool frame velocity $dot(x)_(t, b) frame(w)$ (shows $dot(z)$ deviation) \
      *(e)* Cooperative tool frame velocity $dot(hat(x)) frame(w)$ (tuned toward agent $b$) \
      *(f)* Control Input tracking error norms $norm(e_a)$ and $norm(e_b)$
    ]
  ],
  caption: [Teleoperation experiment results: (a) the desired object velocity, (b) manipulability task activation function, (c) non-cooperative tool-frame velocities for agent $a$, (d) non-cooperative tool-frame velocities for agent $b$, (e) cooperative tool-frame velocities (tuned toward agent $b$), (f) norms of object velocity tracking errors, showing how agent $b$ is in higher difficulty.]
) <fig:teleop_res>

@fig:teleop_res shows an excerpt of the experiment, which can be seen in the attached video. In particular, at the start of the graphs ($t = 75 " s"$) the two mobile manipulators are in a configuration similar to the one represented in @fig:teleop_snaps (c), where agent $b$ is close to a singular configuration. This is shown by the fact that the manipulability task's activation function is greater than zero, as depicted in @fig:teleop_res (b). From $t = 80$ to $t = 100 " s"$ the operator specifically gives a desired object reference velocity which agent $b$ cannot track exactly. This fact can be seen comparing @fig:teleop_res (a) with @fig:teleop_res (c) and @fig:teleop_res (d) for agents $a$ and $b$ respectively, and it is highlighted by the error norms $norm(dot(overline(x))_t - dot(x)_(t, i))$ shown in @fig:teleop_res (f). As can be seen in @fig:teleop_res (e), the feasible cooperative tool frame velocity is tuned in favor of agent $b$. Indeed, components on the linear $z$-direction are now present, which instead were zero in the original reference velocity. Thanks to the proposed coordination policy, agent $b$ manages to keep its manipulability above the required threshold, as confirmed by the fact that its activation value in @fig:teleop_res (b) never reaches the value one, while both systems instantaneously generate system velocities complying with the firm grasp object kinematic constraint.

==== Obstacle Avoidance Experiment

In this experiment an obstacle has been placed within the motion capture area. As the YouBots are not endowed with perception sensors, its position is known a priori to both agents. Of course, in a real scenario, the position of the obstacle would be perceived in real-time through the use of dedicated sensors and detection algorithms. The desired object velocity is generated to reach a final goal position on the other side of the motion capture area, with respect to the initial position of the YouBots and the object.

#figure(
  rect(width: 90%, height: 3.5cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      *(a), (b), (c), (d)* Snapshots of the two YouBots carrying the shared plank while agent $b$ circumvents a wicker basket obstacle.
    ]
  ],
  caption: [Obstacle avoidance experiment: snapshots of the two YouBots as they cooperatively avoid the obstacle and reach the desired final position.]
) <fig:obs_snaps>

#figure(
  rect(width: 90%, height: 5cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      *(a)* Desired object velocity $dot(overline(x)) frame(w)$ ($20$--$44 " s"$) \
      *(b)* Obstacle Avoidance Task Activation Functions ($A_a = 0$, $A_b$ peaks at $0.53$ around $t=25 " s"$) \
      *(c)* Non-cooperative tool frame velocity $dot(x)_(t, a) frame(w)$ \
      *(d)* Non-cooperative tool frame velocity $dot(x)_(t, b) frame(w)$ (shows $dot(x), dot(y)$ avoidance maneuver) \
      *(e)* Cooperative tool frame velocity $dot(hat(x)) frame(w)$ (follows agent $b$) \
      *(f)* Control Input tracking error norms $norm(e_a)$ and $norm(e_b)$
    ]
  ],
  caption: [Obstacle avoidance experiment results: (a) the desired object velocity, (b) obstacle avoidance task activation function, (c) non-cooperative tool-frame velocities for agent $a$, (d) non-cooperative tool-frame velocities for agent $b$, (e) cooperative tool-frame velocities (tuned toward agent $b$), (f) norms of object velocity tracking errors, showing how agent $b$ is in higher difficulty.]
) <fig:obs_res>

The execution of this experiment is depicted in @fig:obs_snaps. Roughly at $t = 24 " s"$, agent $b$ is getting close to the obstacle, and therefore the activation function of the obstacle avoidance task rises, as shown in @fig:obs_res (b). For this reason, the error norm $norm(e_b)$ of the end-effector position and attitude tasks increases, as shown in @fig:obs_res (f). The non-cooperative Cartesian velocity of agent $b$, shown in @fig:obs_res (d), mainly differs from the desired object velocity (@fig:obs_res (a)) in the $x$ and $y$ linear velocity components. This is due to the fact that the vehicle needs to avoid the obstacle moving in the $(x, y)$ horizontal plane. Instead, agent $a$ has no problem in tracking the desired object velocity, and indeed its non-cooperative Cartesian velocity shown in @fig:obs_res (c) is very close to the desired one. Thanks to the proposed coordination policy, the two agents agree on a cooperative tool-frame velocity (@fig:obs_res (e)) which is substantially the one of agent $b$, due to its higher tracking error. In this way, the two YouBots coordinate themselves for avoiding the obstacle, as agent $a$ adapts to the movement imposed by agent $b$ for avoiding the obstacle.

#pagebreak()

#counter(heading).update(0)
#set heading(numbering: "A.1.1")

= Pseudo Inverses and SVD

== Moore-Penrose Pseudo Inverse

A pseudoinverse $A^pinv$ of a matrix $A$ is a generalization of the inverse matrix. The most widely known type of matrix pseudoinverse is the *Moore-Penrose pseudoinverse*.

Let us consider a matrix $A in bb(R)^(m times n)$. A pseudoinverse of $A$ is defined as a matrix $A^pinv in bb(R)^(n times m)$ satisfying all of the following four criteria:
$ A A^pinv A &= A \
  A^pinv A A^pinv &= A^pinv \
  (A A^pinv)^transp &= A A^pinv \
  (A^pinv A)^transp &= A^pinv A $ <eq:mp_criteria>

The pseudoinverse $A^pinv$ exists for any matrix. However, when $A$ has full rank, then it can be expressed as a simple algebraic formula. In particular, when $A$ has linearly independent columns (therefore $A^transp A$ is invertible), then:
$ A^pinv = (A^transp A)^(-1) A^transp. $ <eq:left_inv>
The above pseudoinverse is also called a *left inverse*, since in this case $A^pinv A = I$.

When $A$ has linearly independent rows (therefore $A A^transp$ is invertible), then:
$ A^pinv = A^transp (A A^transp)^(-1). $ <eq:right_inv>
The above pseudoinverse is also called a *right inverse*, since in this case $A A^pinv = I$.

Among others, the following identities hold for a Moore-Penrose pseudoinverse:
$ A^pinv = (A^transp A)^pinv A^transp, $ <eq:mp_id_1>
$ A^pinv = A^transp (A A^transp)^pinv. $ <eq:mp_id_2>

== Singular Value Decomposition

*Theorem.* Given a matrix $A in bb(R)^(m times n)$, it can always be decomposed as:
$ A = U Sigma V^transp $ <eq:svd_thm>
where:
$ U &in bb(R)^(m times m) t(" orthonormal ") U^(-1) = U^transp \
  V &in bb(R)^(n times n) t(" orthonormal ") V^(-1) = V^transp $ <eq:svd_uv>
$ Sigma in bb(R)^(m times n), quad Sigma = cases(
  mat(overline(Sigma), 0) & quad t("if ") m <= n quad (t("if ") m = n -> Sigma = overline(Sigma)),
  mat(overline(Sigma); 0) & quad t("if ") m > n
) $ <eq:svd_sigma>
with
$ overline(Sigma) in bb(R)^(k times k), quad k = min[m, n] \
  overline(Sigma) = t("diag")(sigma_1, sigma_2, ..., sigma_k) $ <eq:svd_sigma_bar>
where
$ sigma_i = cases(
  sqrt(lambda_i (A A^transp)) & quad m < n,
  sqrt(lambda_i (A^transp A)) & quad m >= n
) $ <eq:svd_sing_vals>
and ordered within $overline(Sigma)$ as $sigma_1 >= sigma_2 >= dots.c >= sigma_(k-1) >= sigma_k$. $lambda$ is a generic eigenvalue.

What is the geometric meaning?

=== Geometric Interpretation of SVD

$ y &= A x \
  y &= (U Sigma V^transp) x $ <eq:svd_geom_1>
$ U^transp y &= U^transp U Sigma V^transp x \
  U^transp y &= Sigma V^transp x \
  xi &= Sigma theta $ <eq:svd_geom_2>
where
$ cases(
  xi defeq U^transp y,
  theta defeq V^transp x
) $ <eq:svd_geom_vars>

#figure(
  rect(width: 90%, height: 4cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      Top: Direct mapping $x ->^A y$. \
      Bottom: Decomposed mapping via $V^transp$ (change of input basis), $Sigma$ (independent axis scaling), and $U$ (output rotation).
    ]
  ],
  caption: [Analysis of the geometric meaning of the SVD decomposition of a transformation $A$. First the vector $x$ (depicted in red) is decomposed along the axes of $V^transp$ (depicted in blue). Along these new axes the transformation is independent, and each scalar factor is applied. Finally, the rotation $U$ is applied to obtain the final decomposition, which yields the vector $y$.]
) <fig:svd_geom>

Notice that the product $U^transp U$ in @eq:svd_geom_2 is equal to $I$ because $U$ is orthonormal ($U^transp = U^(-1)$). The geometric meaning is: SVD allows changing the frames of the input and the output so that the transformation matrix is $Sigma$. $U$ and $V$ are partially unique; we have arbitrariness on some columns if some $sigma$ are equal to zero.

Consider:
$ A = mat(1.4142, 1.4142; -0.7071, 0.7071) $ <eq:svd_ex_a>
then its SVD decomposition is:
$ A = mat(-1, 0; 0, 1) mat(2, 0; 0, 1) mat(-0.7071, -0.7071; -0.7071, 0.7071). $ <eq:svd_ex_decomp>
Then if we consider $y = A x$ and we choose $x = mat(1; 0)$, the result is $y = mat(1.4142; -0.7071)$. @fig:svd_geom reports a step-by-step analysis of the transformation applied by $A$ thanks to its SVD decomposition.

=== Pseudo Inversion through SVD

Let us consider the case $m < n$:
$ J^pinv &= J^transp (J J^transp)^(-1) = (V Sigma^transp U^transp) [(U Sigma V^transp)(V Sigma^transp U^transp)]^(-1) \
  &= (V Sigma^transp U^transp) [U Sigma Sigma^transp U^transp]^(-1) \
  &= (V Sigma^transp U^transp) (U overline(Sigma)^(-2) U^transp) \
  &= V Sigma^transp overline(Sigma)^(-2) U^transp $ <eq:svd_pinv_m_lt_n_1>
$ Sigma^transp overline(Sigma)^(-2) = mat(overline(Sigma); 0) overline(Sigma)^(-2) = mat(overline(Sigma)^(-1); 0) $ <eq:svd_pinv_m_lt_n_2>
$ J^pinv = V mat(overline(Sigma)^(-1); 0) U^transp = V mat(
  1 / sigma_1, , , ;
  , dots.down, , ;
  , , 1 / sigma_m, ;
  0, dots.c, 0,
) U^transp. $ <eq:svd_pinv_m_lt_n_3>
Looking at the transformed spaces we have:
$ theta = mat(overline(Sigma)^(-1); 0) xi = mat(
  1 / sigma_1, , ;
  , dots.down, ;
  , , 1 / sigma_m;
  0, dots.c, 0
) xi. $ <eq:svd_pinv_trans_space>
The last $n - m$ components are zero. However, with the loss of rank, $1 / sigma_m -> infinity$ and consequently $theta_((m)) -> infinity$.

Let us now focus on $m > n$:
$ J^pinv &= (J^transp J)^(-1) J^transp = [(V Sigma^transp U^transp)(U Sigma V^transp)]^(-1) (V Sigma^transp U^transp) \
  &= [V Sigma^transp Sigma V^transp]^(-1) V Sigma^transp U^transp \
  &= V (Sigma^transp Sigma)^(-1) Sigma^transp U^transp \
  &= V overline(Sigma)^(-2) Sigma^transp U^transp $ <eq:svd_pinv_m_gt_n_1>
$ overline(Sigma)^(-2) Sigma^transp = overline(Sigma)^(-2) mat(overline(Sigma), 0) = mat(overline(Sigma)^(-1), 0). $ <eq:svd_pinv_m_gt_n_2>
Consequently:
$ J^pinv = V mat(overline(Sigma)^(-1), 0) U^transp = V mat(
  1 / sigma_1, , , 0;
  , dots.down, , dots.v;
  , , 1 / sigma_n, 0
) U^transp. $ <eq:svd_pinv_m_gt_n_3>

=== Singular Value Oriented Regularization

We consider:
$ J^pinv = (J^transp J + K)^(-1) J^transp. $ <eq:svo_app_1>
Now $K$ is a matrix. How do we choose it? Let us structure $K$ in the following way:
$ K defeq V Gamma V^transp $ <eq:svo_app_k>
with
$ Gamma defeq mat(
  gamma_1, , ;
  , dots.down, ;
  , , gamma_n
) in bb(R)^(n times n), $ <eq:svo_app_gamma>
and where
$ gamma_i defeq gamma_i (sigma_i). $ <eq:svo_app_gamma_i>
Then we have:
$ J^pinv &= (J^transp J + K)^(-1) J^transp = [(V Sigma^transp U^transp)(U Sigma V^transp) + K]^(-1) (V Sigma^transp U^transp) \
  &= [V Sigma^transp Sigma V^transp + V Gamma V^transp]^(-1) V Sigma^transp U^transp \
  &= [V (Sigma^transp Sigma + Gamma) V^transp]^(-1) V Sigma^transp U^transp \
  &= V (Sigma^transp Sigma + Gamma)^(-1) V^transp V Sigma^transp U^transp \
  &= V (Sigma^transp Sigma + Gamma)^(-1) Sigma^transp U^transp. $ <eq:svo_app_deriv>

Now, if $m < n$:
$ (Sigma^transp Sigma + Gamma)^(-1) Sigma^transp &= (mat(overline(Sigma)^2, 0; 0, 0) + Gamma)^(-1) mat(overline(Sigma); 0) \
  &= mat(
    sigma_1^2 + gamma_1, , , , , ;
    , dots.down, , , , ;
    , , sigma_m^2 + gamma_m, , , ;
    , , , gamma_(m+1), , ;
    , , , , dots.down, ;
    , , , , , gamma_n
  )^(-1) mat(overline(Sigma); 0) = mat(
    sigma_1 / (sigma_1^2 + gamma_1), , ;
    , dots.down, ;
    , , sigma_m / (sigma_m^2 + gamma_m);
    0, dots.c, 0
  ). $ <eq:svo_app_m_lt_n>

If $m > n$:
$ (Sigma^transp Sigma + Gamma)^(-1) Sigma^transp &= (overline(Sigma)^2 + Gamma)^(-1) mat(overline(Sigma), 0) \
  &= mat(
    sigma_1^2 + gamma_1, , ;
    , dots.down, ;
    , , sigma_n^2 + gamma_n
  )^(-1) mat(overline(Sigma), 0) = mat(
    sigma_1 / (sigma_1^2 + gamma_1), , , 0;
    , dots.down, , dots.v;
    , , sigma_n / (sigma_n^2 + gamma_n), 0
  ). $ <eq:svo_app_m_gt_n>

In both cases, with the addition of matrix $Gamma$, we are performing a regularization oriented on the specific singular value below threshold. All the directions corresponding to singular values above threshold will be unaffected by regularization on the others.

Equivalent results can be obtained, for both cases, if one starts with:
$ J^pinv = J^transp (J J^transp + K)^(-1) $ <eq:svo_app_alt_1>
and
$ K = U Gamma U^transp. $ <eq:svo_app_alt_2>

#pagebreak()

= Inverse Kinematics: a Geometric Interpretation

Let us focus on the problem of finding out which joint velocities $dot(q)$ allow obtaining a desired end-effector Cartesian velocity $dot(overline(x))$, which is known as the *inverse kinematic problem*, by exploiting the Jacobian relationship:
$ dot(x) = J dot(q). $ <eq:ik_jac>

== Full Row Rank Jacobian Case

Let us suppose to have $n >= 6$. If $rho(J) = 6$ then matrix $J$, interpreted as a linear transformation, maps all of $bb(R)^6$. Thus, there will certainly exist a $dot(q)$ that is mapped in $dot(overline(x))$. We can write the solution as two separate parts:
$ dot(q) = dot(q)_0 + dot(q)_1 $ <eq:ik_split>
where $dot(q)_1$ is any solution of @eq:ik_jac, and $dot(q)_0$ is any solution of the homogeneous equation $0 = J dot(q)_0$, i.e., $dot(q)_0 in N(J)$, as depicted in @fig:ik_full_row.

#figure(
  rect(width: 85%, height: 4cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      Orthogonal subspaces $I(J^transp)$ and $N(J)$. General solution $dot(q) = dot(q)_1 + dot(q)_0$ (magenta) vs minimum norm solution $dot(q) in I(J^transp)$ (purple).
    ]
  ],
  caption: [Representation of two possible solutions $dot(q)$. The magenta one is decomposed in two parts, $dot(q)_0 in N(J)$ and another solution $dot(q)_1$. The purple one instead lies in $I(J^transp)$.]
) <fig:ik_full_row>

Which criterion exists to choose one of the solutions of the equation? *Minimum norm criterion*:
$ cases(
  min norm(dot(q))^2,
  dot(overline(x)) = J dot(q)
) $ <eq:ik_min_norm_crit>
The minimum norm solution is orthogonal to the null space of $J$. Suppose to choose $dot(q)_1 in I(J^transp)$. Since $N(J) perp I(J^transp)$, then $dot(q)_0 perp dot(q)_1$. So it follows:
$ norm(dot(q))^2 &= (dot(q)_0 + dot(q)_1)^transp (dot(q)_0 + dot(q)_1) \
  &= dot(q)_0^transp dot(q)_0 + dot(q)_0^transp dot(q)_1 + dot(q)_1^transp dot(q)_0 + dot(q)_1^transp dot(q)_1 \
  &= norm(dot(q)_0)^2 + norm(dot(q)_1)^2. $ <eq:ik_pythag>
Since $dot(q)_0$ does not contribute to the solution of the problem, then the minimum norm for $dot(q)$ is reached when $dot(q)_0 = 0$ and thus $dot(q) = dot(q)_1 in I(J^transp)$.

For the above reasons, we should look for $dot(overline(q))^*$ directly in the space orthogonal to the null space of $J$. Let us consider:
$ cases(
  dot(q) = J^transp alpha,
  dot(overline(x)) = J dot(q)
) $ <eq:ik_lagrange>
Substituting we have:
$ dot(overline(x)) &= J J^transp alpha \
  alpha &= (J J^transp)^(-1) dot(overline(x)) \
  dot(overline(q)) &= J^transp (J J^transp)^(-1) dot(overline(x)). $ <eq:ik_right_inv_deriv>
In the above equation we identify the right inverse @eq:right_inv, therefore:
$ dot(overline(q)) = J^pinv dot(overline(x)). $ <eq:ik_right_inv_sol>

== Full Column Rank Jacobian Case

Let us now consider the case where $n < 6$. Since $rho(J) < 6$, from the Jacobian relationship
$ dot(x) = J dot(q) $ <eq:ik_col_jac>
it follows that $dot(x)$ is found within a subspace of $bb(R)^6$. In particular, $dot(x) in I(J) subset bb(R)^6$. Then we want to find out the best approximation that gives us:
$ dot(overline(x)) approx J dot(overline(q)). $ <eq:ik_col_approx>

#figure(
  rect(width: 85%, height: 4cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      Desired velocity $dot(overline(x))$ projected orthogonally onto the image subspace $I(J)$ yielding $J dot(overline(q))$.
    ]
  ],
  caption: [When the Jacobian matrix is not full row rank, then it only maps a subspace. The best solution is the one such that the error is orthogonal to $I(J)$ as depicted in the figure.]
) <fig:ik_full_col>

From @fig:ik_full_col, it is clear that the error must be orthogonal to the image space of $J$, thus:
$ (dot(overline(x)) - J dot(overline(q)))^transp perp I(J) $ <eq:ik_col_orth>
thus:
$ (dot(overline(x)) - J dot(overline(q)))^transp J &= 0 \
  J^transp (dot(overline(x)) - J dot(overline(q))) &= 0 \
  J^transp dot(overline(x)) &= J^transp J dot(overline(q)) \
  dot(overline(q)) &= (J^transp J)^(-1) J^transp dot(overline(x)). $ <eq:ik_left_inv_deriv>
In the above equation we identify the left inverse @eq:left_inv, therefore:
$ dot(overline(q)) = J^pinv dot(overline(x)). $ <eq:ik_left_inv_sol>

#pagebreak()

= Task Priority Inverse Kinematics: Detailed Developments

== Solving the First Priority Level

Let us consider a single task. Our goal is to find out a solution that tracks at best the rows corresponding to active tasks, while not over-constraining the system whenever the activation value is zero and the task is inactive. The straightforward initial idea is to consider the following minimization problem:
$ min_(dot(q)) norm(A (dot(overline(x)) - J dot(q)))^2, $ <eq:ap_c_1>
whose corresponding manifold of non-regularized solutions is:
$ dot(q) = (A J)^pinv A dot(overline(x)) + (I - (A J)^pinv A J) dot(z), quad forall dot(z). $ <eq:ap_c_2>
Equation @eq:ap_c_2 unfortunately exhibits discontinuities in $dot(q)$ when $A$ is varied, since the resulting weighted pseudo-inverse $(A J)^pinv A$ is invariant to the weights on the rows of $J$ that are linearly independent [21]. More specifically, the discontinuity occurs whenever a value of $A_((i, i))$ changes from $0$ to $epsilon > 0$ and vice versa.

=== Task Oriented Regularization

Since solely imposing a weight $A$ is insufficient to obtain the desired continuous behavior of activating and deactivating some rows of $J$ without discontinuity, and both the DLS and SVO regularizations, even if assuring a theoretical continuity, are however affected by practical discontinuities, the additional idea is therefore to modify the original minimization problem @eq:ap_c_1 by introducing a novel regularization, the here-called *task oriented regularization*:
$ min_(dot(q)) [ norm(A (dot(overline(x)) - J dot(q)))^2 + norm(J dot(q))_(A (I - A))^2 ]. $ <eq:ap_c_3>
The above problem is a special instance of the general regularized problem @eq:reg_ls_prob, where the regularization matrix $R$ results to be:
$ R = J^transp A (I - A) J. $ <eq:ap_c_4>
The rationale of this choice is that we want to preserve the rows that have their corresponding $A_((i, i)) = 1$, while at the same time we want to introduce a regularization on those with $A_((i, i)) < 1$. The choice of using $A (I - A)$ guarantees that a regularization is added only to the rows in transition. Indeed, it is easy to see that the cost vanishes for all the rows with $A_((i, i)) = 0$ or $A_((i, i)) = 1$. Thus, if $A$ is made of only such values, the regularization cost vanishes and the solution just corresponds to the pseudo-inverse of the active rows, as it will be evident in the following discussion.

The definition @eq:ap_c_4, substituted into @eq:reg_ls_manifold_practical, gives the following form for the manifold of regularized solutions:
$ dot(q) &= (J^transp A J)^pinv J^transp A A dot(overline(x)) + (I - (J^transp A J)^pinv J^transp A J) dot(z) \
  &defeq rho + Q dot(z), quad forall dot(z). $ <eq:ap_c_5>
The main results are (proof in Section C.3):
- if a row $i$ is linearly independent from all the others, and its $A_((i, i)) = 1$ then $(J Q)_({i}) = 0$;
- for a set of rows of $J$ that are linearly dependent between each other, but linearly independent from the others, the orthogonality property holds if and only if all the corresponding $A_((i, i))$ are equal to one.

However, the task oriented regularization alone is insufficient to remove all the actual and practical discontinuities. It needs to be coupled with the SVO regularization, leading to the following problem:
$ min_(dot(q)) [ norm(A (dot(overline(x)) - J dot(q)))^2 + norm(J dot(q))_(A (I - A))^2 + norm(V^transp dot(q))_(P)^2 ], $ <eq:ap_c_6>
where $V^transp$ is the right orthonormal matrix of the SVD decomposition of $J^transp A J = U Sigma V^transp$, and $P$ is the SVO regularization matrix described in Section 3.8.1.2. The manifold of solutions of the above problem can be thus written as:
$ dot(q) &= (J^transp A J + V^transp P V)^pinv J^transp A A dot(overline(x)) + (I - (J^transp A J + V^transp P V)^pinv J^transp A J) dot(z) \
  &defeq rho + Q dot(z), quad forall dot(z). $ <eq:ap_c_7>
and coincides with @eq:ap_c_5 whenever $P = 0$.

Finally, the residual arbitrariness $dot(z)$ should be exploited to ensure the continuity by minimizing the following cost:
$ min_(dot(z)) [ norm(rho + Q dot(z))^2 + eta norm((I - Q) dot(z))^2 ]. $ <eq:ap_c_8>

#figure(
  rect(width: 90%, height: 5cm, stroke: 0.5pt + gray)[
    #align(center + horizon)[
      *(a), (b)* SVO regularization: $dot(q)_1, dot(q)_2$ and $dot(x)_((1)), dot(x)_((2))$ vs $A_((2, 2))$ (transition compressed near $0.05$--$0.2$) \
      *(c), (d)* Task oriented regularization only: sharp discontinuity near $A_((2, 2)) = 0$ \
      *(e), (f)* Proposed combined approach: smooth transition across the entire range $[0, 1]$ of $A_((2, 2))$
    ]
  ],
  caption: [Comparison between the different regularization techniques, as the second row of task @eq:ap_c_9 is deactivated. (a) and (b) show what happens to control vector $dot(q)$ and task velocities $dot(x)$ in the case of SVO regularization. As is evident, the transition does not occur over the whole variation of $A_((2, 2))$. (c) and (d) show what happens when only the task oriented regularization is used: a discontinuity occurs near $A_((2, 2)) = 0$. Finally, (e) and (f) show the final result with the proposed approach.]
) <fig:reg_comp>

An example of the resulting behavior is reported in @fig:reg_comp for the case of:
$ J = mat(-1, -0.5; 1, 1) $ <eq:ap_c_9>
with a velocity reference $dot(overline(x)) = mat(0.1, 0.1)^transp$ and by varying the value of $A_((2, 2))$, i.e., activating/deactivating the second task, represented by the second row of $J$. Details on the minimization problems @eq:ap_c_6 and @eq:ap_c_8 are not given here. The interested reader can find all the details in the paper [10].

== Extension to Multiple Priority Levels

In the previous section, the methodology for activating and deactivating rows of a single task has been presented, with the introduction of the so-called task oriented regularization, the use of the SVO one and a final minimization on the control vector to ensure the continuity of the solution. In this section, we shall first tackle the possible discontinuity that can arise when a second level of priority is introduced, and then generalize the proposed framework to any number of priority levels.

=== Removing the Discontinuities in the Prioritized Control

Let us now consider another task that has to be executed with lower priority, represented by the following Jacobian relationship:
$ dot(x)_2 = J_2 dot(q), $ <eq:ap_c_10>
with $J_2 in bb(R)^(m_2 times n)$, $dot(q) in bb(R)^n$ and $dot(x)_2 in bb(R)^(m_2)$. The minimization for this second task must be performed taking into account that $dot(q)$ has been partially fixed by the higher priority task. The manifold of solutions of the first task is given by @eq:ap_c_7 and is $dot(q) = rho_1 + Q_1 dot(z)_1$. Let us remark how, for the time being, we are not considering the minimization on the control vector, because that completely consumes any residual arbitrariness. We shall later see in Section C.2.2 how that minimization is used in a hierarchy of tasks.

With that in mind, the second minimization problem can only exploit the arbitrariness of $dot(z)_1$, leading to:
$ min_(dot(z)_1) [ norm(A_2 (dot(tilde(x))_2 - J_2 Q_1 dot(z)_1))^2 + norm(J_2 Q_1 dot(z)_1)_(A_2 (I - A_2))^2 + norm(V_2^transp dot(z)_1)_(P_2)^2 ] $ <eq:ap_c_11>
with the definition $dot(tilde(x))_2 defeq dot(overline(x))_2 - J_2 rho_1$, and where the same task oriented and SVO regularizations have been employed to deal with the activation matrix $A_2$.

Whenever a second level of priority is considered, a new source of possible discontinuities is represented by the non-orthogonal projection matrix $Q_1$. In this case we have the dual problem that was present in @eq:ap_c_1, i.e., the fact that the minimization problem can be invariant to the weights on the columns (which is how $Q_1$ is acting). Thus, even if $Q_1$ varies smoothly, the solution will not, except abruptly near zero.

To solve this additional problem, the idea is to compute a new task reference in lieu of $dot(tilde(x))_2$. In particular, we want to find which is the best velocity obtainable minimizing the use of control directions in transition. Toward that end, we exploit the following auxiliary problem:
$ min_(dot(u)_1) [ norm(A_2 (dot(tilde(x))_2 - J_2 Q_1 dot(u)_1))^2 + norm(J_2 Q_1 dot(u)_1)_(A_2 (I - A_2))^2 + eta norm((I - Q_1) dot(u)_1)^2 + norm(hat(V)_2^transp dot(u)_1)_(hat(P)_2)^2 ] $ <eq:ap_c_12>
where this time $hat(V)_2^transp$ is the right orthonormal matrix of the SVD decomposition of:
$ Q_1^transp J_2^transp A_2 J_2 Q_1 + eta (I - Q_1)^transp (I - Q_1). $
The corresponding task velocity is:
$ dot(x)_2^* = J_2 Q_1 dot(u)_1 defeq W_2 dot(tilde(x))_2 $ <eq:ap_c_13>
which is then used as a reference velocity in @eq:ap_c_11. In practice, $Q_1 (J_2 Q_1)^pinv W_2 dot(tilde(x))_2$ operates in this way: first it finds the best $dot(x)_2^* = W_2 dot(tilde(x))_2$ that can be obtained minimizing the use of control directions in transition, and then it exploits the standard weighted pseudo-inverse to obtain the corresponding weighted minimum norm solution (i.e., $Q_1 (J_2 Q_1)^pinv dot(x)_2^*$).

=== Minimization of the Control Vector as the Final Task

In the previous section we have seen how to deal with a secondary task, exploiting @eq:ap_c_12 to cope with the fact that the standard weighted pseudo-inverse $Q_1 (J_2 Q_1)^pinv$ is insufficient.

Let us now go back to the minimization of the control vector @eq:ap_c_8. It is clear that such a minimization can actually be seen as another task to be executed. This can be simply done considering $J_2 = I$, $A_2 = I$ and $dot(overline(x))_2 = 0$. Then, we can see how @eq:ap_c_8 is just a special instance of @eq:ap_c_12.

Then, this task should be placed as the very last task of the hierarchy, consuming all the residual arbitrariness for minimizing the control vector, eliminating any practical discontinuities during task activations.

=== Unifying Formula for the Pseudo Inverse

Before proceeding to the extension to any number of priority levels, let us first introduce a more compact notation by introducing the operator $(X)^(pinv, A, Q)$ as in the following:
$ X^(pinv, A, Q) defeq (X^transp A X + eta (I - Q)^transp (I - Q) + V^transp P V)^pinv X^transp A A $ <eq:ap_c_14>
where $V$ is the right orthonormal matrix of the SVD decomposition of $X^transp A X + eta (I - Q)^transp (I - Q)$. The task oriented regularization @eq:ap_c_6 can be simply obtained by writing $J^(pinv, A, I)$ and the auxiliary problem @eq:ap_c_12 can be obtained by writing $(J Q)^(pinv, A, Q)$.

=== Extension to Any Number of Priority Levels

Putting all the pieces together, and with the definition of the pseudo-inverse given in the previous section, the extension to any number of priority levels is straightforward. With the initializations:
$ rho_0 = 0, quad Q_0 = I $ <eq:ap_c_15>
then for $k = 1, ..., p$, where $p$ is the total number of priority levels:
$ W_k &= J_k Q_(k-1) (J_k Q_(k-1))^(pinv, A_k, Q_(k-1)) \
  Q_k &= Q_(k-1) (I - (J_k Q_(k-1))^(pinv, A_k, I) J_k Q_(k-1)) \
  rho_k &= rho_(k-1) + Q_(k-1) (J_k Q_(k-1))^(pinv, A_k, I) W_k (dot(overline(x))_k - J_k rho_(k-1)) $ <eq:ap_c_iter>
thus ending up with the final control law:
$ dot(q) = rho_p $ <eq:ap_c_17>
because, according to Section C.2.2, the $p$-th and final task should be the minimization of the control vector $dot(q)$, which consumes any residual arbitrariness.

== Residual Orthogonality Properties of the Projector Matrix

In the classical task priority framework the projection operator is orthogonal, and guarantees that lower priority tasks can only act inside the null space of the higher priority ones. This ensures the invariance of the main task w.r.t. lower priority ones. However, in the here-proposed case, the projection matrix is not orthogonal whenever any of the activation values are different from $0$ and $1$, i.e., whenever some task is in the transition zone. As we shall see, this is actually a positive fact, since the DOFs that are being released from the higher priority tasks can be exploited, at least partially, by the lower priority ones. For the time being, let us prove the fact that, under some assumptions, the projection matrix admits some residual orthogonality property: it is orthogonal with respect to the active rows of $J$, i.e., $(J Q)_({i}) = 0$ for every $i$-th row for which $A_((i, i)) = 1$.

To simplify the subsequent analysis, it is convenient to note that:
$ (J^transp A J)^pinv J^transp A &= (J^transp sqrt(A) sqrt(A) J)^pinv J^transp sqrt(A) sqrt(A) \
  &= (sqrt(A) J)^pinv sqrt(A) $ <eq:ap_c_18>
where the identity @eq:mp_id_1 has been used. Substituting this relationship in the manifold @eq:ap_c_5 yields:
$ dot(q) &= (sqrt(A) J)^pinv sqrt(A) A dot(overline(x)) + (I - (sqrt(A) J)^pinv sqrt(A) A J) dot(z) \
  &defeq rho + Q dot(z), quad forall dot(z). $ <eq:ap_c_19>

Let us start the discussion by considering $A_((i, i)) > 0, forall i$ and $J$ full rank, which implies that $sqrt(A) J$ is full row rank. Let us compute $(sqrt(A) J)^pinv$:
$ (sqrt(A) J)^pinv &= J^transp sqrt(A) (sqrt(A) J J^transp sqrt(A))^(-1) \
  &= J^transp sqrt(A) sqrt(A)^(-1) (J J^transp)^(-1) sqrt(A)^(-1) \
  &= J^transp (J J^transp)^(-1) sqrt(A)^(-1) \
  &= J^pinv sqrt(A)^(-1) $ <eq:ap_c_20>
which substituted into @eq:ap_c_19 gives:
$ dot(q) &= J^pinv A dot(overline(x)) + (I - J^pinv A J) dot(z) \
  &defeq rho + Q dot(z), quad forall dot(z). $ <eq:ap_c_21>

It is easy to see that the projection matrix $(I - J^pinv A J)$ is actually orthogonal to the active rows. Indeed, multiplying the projector by $J$ yields:
$ J (I - J^pinv A J) = (J - J J^pinv A J) = (I - A) J $ <eq:ap_c_22>
since $J J^pinv = I$ under the above assumptions. The above result implies that, for every row where $A_((i, i)) = 1$, then $(J Q)_({i}) = 0$ as it was claimed. However, the projection matrix $Q$ does not prevent $dot(z)$ from influencing the other rows. As said before, this is a positive fact, as those rows are being deactivated and thus there is not anymore any need to guarantee the fulfillment of their corresponding velocity reference. Indeed, when $A_((i, i))$ reaches zero, the corresponding velocity should be unconstrained.

Let us now drop the two assumptions of full rankness of $A$ and $J$. If $A$ contains any value equal to zero in its diagonal, then the above formula cannot be used, since it contains $(sqrt(A))^(-1)$ which cannot be computed. Instead, without losing generality, let us suppose that the rows with $A_((i, i)) = 0$ are at the bottom, and let us partition $A$ and $J$ in the following way:
$ A = mat(overline(A), 0; 0, 0) ; quad J = mat(overline(J); hat(J)) $ <eq:ap_c_23>
where $overline(J)$ only contains the $i$-th rows for which $A_((i, i)) != 0$.

Let us still compute the value of $(sqrt(A) J)^pinv$. Using @eq:mp_id_2 let us write it as:
$ (sqrt(A) J)^pinv = J^transp sqrt(A) (sqrt(A) J J^transp sqrt(A))^pinv. $ <eq:ap_c_24>
Then using the definition @eq:ap_c_23 it is simple to compute:
$ sqrt(A) J = mat(sqrt(overline(A)) overline(J); 0) $ <eq:ap_c_25>
and
$ sqrt(A) J J^transp sqrt(A) = mat(sqrt(overline(A)) overline(J) overline(J)^transp sqrt(overline(A)), 0; 0, 0). $ <eq:ap_c_26>
After some simple algebra, the formula for the pseudo-inverse $(sqrt(A) J)^pinv$ becomes:
$ (sqrt(A) J)^pinv &= J^transp sqrt(A) (sqrt(A) J J^transp sqrt(A))^pinv \
  &= mat(overline(J)^pinv, 0) sqrt(A)^pinv $ <eq:ap_c_27>
which substituted into the control law @eq:ap_c_19 yields:
$ dot(q) &= mat(overline(J)^pinv, 0) A dot(overline(x)) + (I - mat(overline(J)^pinv, 0) A J) dot(z) \
  &defeq rho + Q dot(z), quad forall dot(z). $ <eq:ap_c_28>
This could not be otherwise, as the added cost in @eq:ap_c_3 vanishes whenever $A$ is composed only of ones and zeros, and thus the obtained solution is just the pseudo-inverse of $J$ with only the relevant rows.

The projection matrix $(I - mat(overline(J)^pinv, 0) A J)$ is still orthogonal to the active rows. Indeed:
$ J Q &= (I - mat(overline(J); hat(J)) mat(overline(J)^pinv, 0) A) J \
  &= (I - mat(overline(J) overline(J)^pinv, 0; hat(J) overline(J)^pinv, 0) A) J \
  &= mat(
    (I - overline(J) overline(J)^pinv overline(A)) overline(J);
    (I - hat(J) overline(J)^pinv overline(A)) overline(J)
  ). $ <eq:ap_c_29>
We have the following results:
- if a row $i$ is linearly independent from all the others, and its $A_((i, i)) = 1$ then $(J Q)_({i}) = 0$ as it was claimed;
- for a set of rows of $J$ that are linearly dependent between each other, but linearly independent from the others, the orthogonality property holds if and only if all the corresponding $A_((i, i))$ are equal to one.

The clear advantage of the proposed regularization method is that the activation value is directly 
linked with the regularization itself, unlike in the SVO case. 
This allows exploiting the full range of variation of the activation value 
to perform the transition, clearly mitigating the possible practical discontinuities. 
Furthermore, the above analysis shows that the regularization is oriented along the task in transitions, 
preserving those that are active (whenever they are linearly independent from those in transition).

= Cooperative control of multiple agents

The rigid grasp of the common object generates the following object kinematic constraint (o.k.c.):
$ dot(underline(x))_t = J_"t,a" dot(underline(y))_a = J_"t,b" dot(underline(y))_b $

$ mat(J_"t,a", -J_"t,b") mat(dot(underline(y))_a; dot(underline(y))_b) := G dot(underline(y))_"ab" = underline(0) arrow.r.double dot(underline(y))_"ab" in "Ker"(G) $

Let us analyze the subspace of end-effector velocities compatible with the constraint.
First, recall the motion subspace projector of an agent $i$:
$ H_i = J_"t,i" J_"t,i"^dagger $

Then we can rewrite the constraint as:
$ dot(underline(x))_t = H_a dot(underline(x))_"t,a" = H_b dot(underline(x))_"t,b" $
$ mat(H_a, -H_b) mat(dot(underline(x))_"t,a"; dot(underline(x))_"t,b") := C dot(underline(x))_"t,ab" = underline(0) $
$ dot(underline(x))_"t,ab" in "Ker"(C) = "span"(I - C^dagger C) $

During cooperation, the actual tool velocities must necessarily lie in the intersection of the two motion subspaces.
From a control point of view, we project the desired velocities into this subspace:
$ dot(overline(underline(x)))_"t,ab" = (I - C^dagger C) mat(dot(overline(underline(x)))_"t,a"; dot(overline(underline(x)))_"t,b") $

To avoid having possibly different velocities for the two agents $a$ and $b$ in $dot(overline(underline(x)))_"t,ab"$, we apply the following projection:
$ dot(underline(x))_"t,ab" = mat(dot(underline(x))_t; dot(underline(x))_t) = mat(H_a, 0_(6 times 6); 0_(6 times 6), H_b) (I - C^dagger C) mat(dot(overline(underline(x)))_"t,a"; dot(overline(underline(x)))_"t,b") = H_"ab" (I - C^dagger C) mat(dot(overline(underline(x)))_"t,a"; dot(overline(underline(x)))_"t,b") $

$H_"ab" (I - C^dagger C)$ maps from the full 12D space to the tool-frame velocities feasible by both agents and compatible with the object kinematic constraint.

The whole 12D space can be decomposed as:
- $"span"(H_"ab") subset.eq RR^12$ represents the tool unconstrained motion subspace;
- $"Ker"(H_"ab") = "span"(I - H_"ab"^dagger H_"ab") subset.eq RR^12$ represents the tool infeasible motion subspace.

Focusing on the first subspace, we can split it into two orthogonal subspaces:
- $"span"(H_"ab" (I - C^dagger C))$: subspace of tool-frame velocities compatible with the o.k.c. and feasible by both agents' constrained motion subspaces;
- $"span"(H_"ab" C^dagger C)$: subspace of internal wrenches / squeezing velocities between the tools.

If feasible tool-frame velocities $dot(tilde(underline(x)))_t$ lying in $"span"(H_"ab" (I - C^dagger C))$ are commanded to both agents separately, and the corresponding non-reactive tool-frame velocity tracking task is placed at the highest priority, then the o.k.c. is satisfied at the kinematic level.


== Cooperation policy

Assumptions:
- A reference generator computes the desired object velocity $dot(overline(underline(x)))_t$;
- The coordination policy is distributed between all the agents.

At each sampling interval, the following steps are performed:
  + Acquire the latest $dot(overline(underline(x)))_t$ generated for the object;
  + Each agent runs a TPIK algorithm as if it were the only agent acting upon the object, computing $dot(underline(y))_a, dot(underline(y))_b$ separately;
  + Each agent evaluates the Cartesian velocity that would be imposed on the object, i.e., the non-cooperative velocity:
    $ dot(underline(x))_"t,i" = J_"t,i" dot(underline(y))_i $
    Note that in general $dot(underline(x))_"t,a" != dot(underline(x))_"t,b"$, so they might not satisfy the o.k.c.;
  + Both agents exchange $H_i$ and $dot(underline(x))_"t,i"$;
  + Each agent, in a distributed way, evaluates the cooperative velocity:
    $ dot(hat(underline(x)))_t = 1 / (mu_a + mu_b) (mu_a dot(underline(x))_"t,a" + mu_b dot(underline(x))_"t,b"), quad mu_a, mu_b > 0 $
    where the weights are computed as:
    - $mu_a = mu_0 + norm(dot(overline(underline(x)))_t - dot(underline(x))_"t,a")^2 := mu_0 + norm(underline(e)_a)^2$
    - $mu_b = mu_0 + norm(dot(overline(underline(x)))_t - dot(underline(x))_"t,b")^2 := mu_0 + norm(underline(e)_b)^2$
    with $mu_0 > 0$ a small constant to prevent $mu_a, mu_b$ from becoming zero. Since $dot(underline(x))_"t,a" != dot(underline(x))_"t,b"$, their weighted average $dot(hat(underline(x)))_t$ might not lie in the feasible constrained subspace;
  + Evaluate the Cartesian constraint matrix $C = mat(H_a, -H_b)$;
  + Project the cooperative velocity vector into the feasible motion subspace:
    $ mat(dot(tilde(underline(x)))_t; dot(tilde(underline(x)))_t) = H_"ab" (I - C^dagger C) mat(dot(hat(underline(x)))_t; dot(hat(underline(x)))_t) $
  + Both agents run a second TPIK procedure where the original task hierarchy is modified to place the constrained tool-frame velocity tracking task at the highest priority. For example, the hierarchy becomes:
      + Constrained tool velocity tracking $dot(tilde(underline(x)))_t$;
      + Joint limits;
      + Obstacle avoidance;
      + Manipulability;
      + Desired tool velocity tracking $dot(overline(underline(x)))_t$.
    At the end of this procedure, each agent computes its own optimal command $dot(underline(y))_i^*$;
  + Both agents actuate $dot(underline(y))_a^*, dot(underline(y))_b^*$ separately.

If needed, internal interaction (squeezing/stretching) velocities $dot(overline(underline(x)))_(omega,i)$ can also be superimposed via the complementary projector:
$ mat(dot(tilde(underline(x)))_"t,a"; dot(tilde(underline(x)))_"t,b") = H_"ab" (I - C^dagger C) mat(dot(hat(underline(x)))_t; dot(hat(underline(x)))_t) + H_"ab" C^dagger C mat(dot(overline(underline(x)))_(omega,a); dot(overline(underline(x)))_(omega,b)) $

= Appendix A
== Pseudo Inverses and SVD

=== A.1 Moore-Penrose Pseudo Inverse
A pseudoinverse $A^(+) $ of a matrix $A in RR^(m times n)$ satisfies the four Moore-Penrose conditions:
- $A A^(+) A = A$
- $A^(+) A A^(+) = A^(+) $
- $(A A^(+) )^top = A A^(+) $
- $(A^(+) A)^top = A^(+) A$

=== A.2 Singular Value Decomposition
Any matrix $A in RR^(m times n)$ can be decomposed as:
$ A = U Sigma V^top $ (A.9)
where $U$ and $V$ are orthogonal matrices containing left- and right-singular vectors, and $Sigma$ contains the singular values $sigma_i$.