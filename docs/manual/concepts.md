# 3 Concepts {#manual_concepts}

This chapter explains the model behind ODE: what a rigid body is to ODE, how joints and contacts constrain bodies,
what happens during a time step, and which parameters control how strictly constraints are enforced. The chapters
that follow describe the functions one object at a time. This one explains why they work the way they do, and the
rest of the manual assumes you know it.

## 3.1 Background {#concepts_background}

ODE simulates rigid bodies: objects that move and rotate but never deform. Joints connect bodies and restrict how
they can move relative to each other. Bodies also touch each other and the static environment. ODE handles touching
with contact joints, which you create from the results of collision detection. Joints and contacts are both
constraints.

ODE advances a simulation in discrete time steps. A step doesn't handle the constraints one at a time. It gathers
the constraints of each group of connected bodies into one system of equations and solves it for all the
constraint forces together, so that a load passed along a chain of bodies is balanced within the step. The
constraints are written at the velocity level: the solver looks for the forces that make the velocities at the end
of the step satisfy every constraint. Some constraints are inequalities: a contact can push but not pull, and
friction resists sliding only up to a limit. These become bounds on the constraint forces, which makes the system a
linear complementarity problem (LCP).

Once the new velocities are known, ODE moves each body with its new velocity for the length of the step. This is a
first-order, semi-implicit integrator. The constraint forces are computed for the end of the step, which is the
implicit part, and the positions are then advanced with the updated velocities (semi-implicit Euler).

This design has consequences that you'll meet throughout the manual:

- Constraints hold exactly only for velocities. Positions drift away from what the joints require, a little in
  each step, and ODE pulls them back with a correction that the [error reduction parameter](@ref concepts_erp)
  controls.
- Constraints can be made softer than rigid with [constraint force mixing](@ref concepts_cfm), which also makes
  the equations easier to solve.
- Constraint forces are computed implicitly, so a very stiff joint stays stable at a step size where an equally
  stiff spring force that you apply yourself would make the simulation blow up. Model stiff connections with
  joints, not with forces.
- Collision detection finds bodies after they overlap, so contacts start from penetration that has already
  happened. Contact joints push the bodies apart over the next steps rather than preventing the overlap.
- Accuracy is first order: the error per unit of simulated time is roughly proportional to the step size. Smaller
  steps give more accurate results, and results change when you change the step size.
- ODE has no units. Any consistent set of units works. The examples in this manual use SI units (meters,
  kilograms, seconds). Some default values assume that typical quantities are of the order of 1, see
  [other advice](@ref good_other).

## 3.2 Rigid bodies {#concepts_bodies}

A body (dBodyID, created with dBodyCreate()) is the unit of dynamics. It has mass and a state that changes over
time, but no shape. Shape belongs to geoms, the objects of the [collision system](@ref manual_collision). You attach
geoms to a body so that they move with it.

\image html body.svg "Two rigid bodies, each with its body frame at its point of reference"

### 3.2.1 State {#concepts_body_state}

At any moment, a body's state consists of:

- the position of its point of reference, a point fixed in the body, in world coordinates;
- its linear velocity, which is the velocity of the point of reference;
- its orientation, which ODE keeps both as a unit quaternion and as a 3x3 rotation matrix;
- its angular velocity, a vector in world coordinates: its direction is the axis of rotation and its length the
  rate of rotation, in radians per unit of time.

The point of reference and the orientation define the body frame, a coordinate system that moves with the body.
Its origin is the point of reference, and its axes are the columns of the rotation matrix, given in world
coordinates. Anything specified "relative to the body", such as the mass properties or the offset of a geom, is in
this frame. dBodyGetRelPointPos() and dBodyGetPosRelPoint() convert points between the body frame and the world
frame, and dBodyVectorToWorld() and dBodyVectorFromWorld() do the same for vectors.

During a step ODE integrates the quaternion, normalizes it and recomputes the matrix from it. dBodySetQuaternion()
and dBodySetRotation() each update both representations. The quaternion's real part comes first; see
[the rotation functions](@ref support_rotation) for both representations.

### 3.2.2 Mass properties {#concepts_mass}

A body's mass properties are held in a dMass structure:

- the total mass;
- the position of the center of mass, in the body frame;
- the inertia tensor, a symmetric 3x3 matrix in the body frame. It describes how the mass is distributed around
  the point of reference, which determines how hard the body is to turn about each axis.

ODE requires the center of mass to be at the point of reference: dBodySetMass() expects a dMass whose center of
mass is at the origin of the body frame. In debug builds it reports an error otherwise. Builds that define
`dNODEBUG` (with CMake, every configuration except Debug; with autotools, `--disable-asserts`) skip the check. The
stepper never reads the stored center of
mass either, so a misplaced center of mass is silently treated as if it were at the point of reference. In
practice, then, a body's position is the position of its center of mass.

If you build a body from several shapes, or want a shape whose center of mass isn't at its geometric center,
combine the mass properties first. Then move the result with dMassTranslate() so that its center of mass is at the
origin, and offset the geoms instead (dGeomSetOffsetPosition()). The composite object that the `x` key creates in
`command()` in [demo_boxstack.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_boxstack.cpp) is built
this way.

The mass must be positive and the inertia tensor positive definite (dMassCheck() tests both). The mass functions,
such as dMassSetBox() and dMassSetSphere(), compute consistent values for common shapes; see
[the mass functions](@ref support_mass) and [setting a body's mass](@ref bodies_mass). A new body has a mass of 1
and an identity inertia tensor, which is rarely what you want.

A body can also be made kinematic with dBodySetKinematic(). It then keeps the velocity you give it, and nothing in
the simulation changes that velocity: not forces, not joints, not contacts. It acts as if its mass were infinite.
See [kinematic bodies](@ref bodies_kinematic).

## 3.3 Islands and disabled bodies {#concepts_islands}

At the start of each step ODE sorts the bodies into islands. An island is a set of bodies connected through joints,
either directly or through other bodies in the island. The static environment connects nothing: two bodies that are
each hinged to the environment, but not to each other, are in separate islands. Contact joints count like any other
joint, so a pile of touching boxes is one island for as long as the contacts exist.

Islands don't interact during a step, so ODE solves each one separately. This is cheaper than solving one large
system, because the solver's cost grows faster than the number of constraints. It also lets ODE step islands in
parallel when the world has a [threading implementation](@ref world_threading).

Each body is either enabled or disabled. Disabled bodies are left out of the step: they don't move, and they take
no solver time. You disable a body with dBodyDisable(), or the auto-disable feature does it when the body has come to
rest. A disabled body wakes up when:

- you call dBodyEnable(), or
- during a step, an enabled joint connects it, directly or through other bodies, to an enabled body. ODE builds
  islands only from enabled bodies, and enables every body that it reaches. In practice, a sleeping box wakes up as
  soon as a moving box touches it, because the contact joint connects the two.

Islands that contain only disabled bodies are skipped entirely. That's why disabling pays off: a scene full of
objects at rest costs little stepping time.

Auto-disable is off by default. You turn it on with dWorldSetAutoDisableFlag() for bodies created afterwards, or
with dBodySetAutoDisableFlag() for one body. When it's on, ODE checks each enabled body at the start of every step.
It disables the body, and sets its velocities to zero, once the body's linear and angular velocities, averaged over a
number of recent steps, have stayed below thresholds for both a minimum number of steps and a minimum amount of
simulated time. A body with no joint at all, not even a contact, is never auto-disabled, so a falling body keeps
falling. The parameters and their defaults are described in [automatic disabling](@ref bodies_auto_disable).

Some consequences to keep in mind:

- Adding a force or setting a velocity doesn't wake a body. Call dBodyEnable() when you want a sleeping body to
  react. Forces added to a disabled body stay in its [accumulator](@ref concepts_force_accumulators) until the body
  is stepped again.
- dBodyDisable() keeps the body's velocities, and the body continues with them when it's enabled again.
  Auto-disable sets them to zero.
- The geoms of disabled bodies still take part in collision detection.
- Joints can be disabled too, with dJointDisable(). A disabled joint is ignored by the step and doesn't connect
  bodies into an island.

## 3.4 Integration {#concepts_integration}

dWorldStep() and dWorldQuickStep() advance the world by one time step of the length that you pass in. A step does
the following:

1. Checks the enabled bodies that have auto-disable turned on, and disables those that have been idle long enough.
2. Builds the islands from the enabled bodies, enabling the disabled bodies that they reach.
3. For each island:
   1. Adds gravity to each body's force accumulator, unless dBodySetGravityMode() turned it off for that body, and
      the gyroscopic torque of each body, unless dBodySetGyroscopicMode() turned it off.
   2. Asks every joint for its constraint rows: the directions it constrains, the velocities it wants along them
      (including error correction and motor speeds), its CFM values and the bounds on its forces.
   3. Solves for the constraint forces.
   4. Updates the velocities from the constraint forces and from the accumulated forces and torques.
   5. Limits the angular speed of bodies that have a maximum (dBodySetMaxAngularSpeed()), moves each body with its
      new velocities, normalizes its quaternion, recomputes its rotation matrix and updates its geoms.
   6. Applies [damping](@ref world_damping) where it's turned on, and clears the force and torque accumulators.

Use the same step size for every step. ERP and CFM are defined per step, so the stiffness and damping they produce
depend on the step size (see [the next sections](@ref concepts_spring_damper)). Damping removes a fraction of the
velocity per step, and auto-disable counts steps. Accuracy depends on the step size too. If the step size follows
the frame rate, the simulation behaves differently on every machine and every time the frame rate changes. Instead,
accumulate elapsed time and take as many fixed steps as fit into it. [Stepping the world](@ref world_stepping) and
[choosing the step size](@ref good_step_size) go into the details.

ODE has two steppers. Both handle the same bodies and joints, and you can switch between them at any step:

- dWorldStep() builds the complete system matrix of each island and solves it with a direct LCP method, an
  implementation of Dantzig's algorithm. It's the accurate stepper. Its time grows roughly with the cube of the
  number of constraint rows in an island, and its memory with the square. Use it for small and medium islands,
  articulated mechanisms and anything that needs accurately balanced forces.
- dWorldQuickStep() solves the same problem iteratively, with successive over-relaxation (a projected
  Gauss-Seidel method), for a set number of iterations: 20 by default, see dWorldSetQuickStepNumIterations(). Its
  time grows with the number of rows times the number of iterations, and its memory with the number of rows, so
  it's much faster for large islands such as stacks and piles of objects. It doesn't solve the problem exactly.
  With few iterations, or for nearly singular systems such as many high-friction contacts, strong motors or closed
  loops of joints, constraints become visibly soft or jittery.

Both return 0, and leave the world unchanged, if they can't allocate the working memory they need.

## 3.5 Force accumulators {#concepts_force_accumulators}

Each body has a force accumulator and a torque accumulator:

- dBodyAddForce(), dBodyAddTorque() and their variants add to them. dBodyAddRelForce() and dBodyAddRelTorque()
  take vectors in the body frame. dBodyAddForceAtPos(), dBodyAddForceAtRelPos() and the other "AtPos" variants
  apply a force at a given point, which also adds the torque that the force produces about the center of mass.
- dBodySetForce() and dBodySetTorque() overwrite them.
- dBodyGetForce() and dBodyGetTorque() return them.

The next step applies the accumulated force and torque over the whole step, then sets both accumulators to zero.
So a force isn't a lasting property of a body: to apply a constant force, such as a thrust or a wind load, add it
again before every step. Forces added between two steps add up.

You don't add gravity yourself: each step adds it from the world's gravity vector (dWorldSetGravity()). To give a
body a sudden change of momentum, an impulse, convert the impulse into the force that produces it in one step with
dWorldImpulseToForce(), which divides it by the step size, and add that force.

A disabled body isn't stepped, so its accumulators aren't cleared. Forces you add while it sleeps are all applied
in the first step after it wakes up.

## 3.6 Joints and constraints {#concepts_joints}

A joint is a relationship between two bodies that ODE enforces. A ball-and-socket joint keeps a point of one body at
a point of the other. A hinge also keeps an axis of each body lined up, so the bodies can only turn about it. A
slider lets the bodies move along one axis but not rotate relative to each other. Two free bodies can move relative
to each other with six degrees of freedom, three of translation and three of rotation. Each joint removes some of
them: a ball-and-socket joint removes three, and a hinge and a slider remove five each.

\image html joint_types.svg "Pairs of bodies joined by a ball-and-socket joint, a hinge joint and a slider joint"

Internally, each removed degree of freedom is a constraint row: one linear equation in the velocities of the two
bodies. Joint limits (stops) and motors add rows while they're active. A contact joint adds a row for the normal
direction and one for each friction direction. The number of rows in an island sets how much work the solver has.

A joint connects two bodies, or one body and the static environment. You attach it with dJointAttach(), passing 0
for the missing body. A joint attached to the environment holds its body relative to the world frame, like a door
hinged to a wall. A joint with no bodies attached has no effect.

You create a joint with one of the dJointCreate functions, such as dJointCreateHinge(), attach it, then set its
anchor and axes. ODE records the anchor and axes relative to each body at the time you set them, so position the
bodies first. To find out what force a joint applies, give it a feedback structure with dJointSetFeedback(), see
[joint feedback](@ref joints_feedback). [The joints chapter](@ref manual_joints) describes each joint type.

## 3.7 Joint groups {#concepts_joint_groups}

A joint group (dJointGroupID) is a container whose joints you destroy all at once:

- dJointGroupCreate() creates a group. Its argument is no longer used; pass 0.
- Passing the group to a dJointCreate function puts the new joint in it.
- dJointGroupEmpty() destroys all the joints in the group and keeps the group, ready for new joints.
- dJointGroupDestroy() destroys the joints and the group.

Groups exist mainly for contact joints. Contacts are valid only for the positions that collision detection saw, so
a program creates new contact joints before every step and destroys them after it (see
[collision handling](@ref concepts_collision_handling)). A group allocates its joints from a shared block of memory
and releases them all in one go when it's emptied, which is much faster than creating and destroying each joint
separately.

Any type of joint can be put in a group. Two rules come with it:

- You can't destroy a joint in a group on its own: dJointDestroy() ignores it. It's destroyed when its group is
  emptied or destroyed.
- Destroy or empty your groups before you destroy the world. dWorldDestroy() only deactivates grouped joints, and
  prints a warning when it finds any.

## 3.8 Joint error and the error reduction parameter {#concepts_erp}

The solver makes the velocities satisfy the constraints, but then moves each body along a straight line for a whole
step. So the joints don't stay exactly satisfied. Think of a pendulum hanging from a ball-and-socket joint: the bob
moves along a circle, but each step moves it along the tangent to the circle, slightly off it, and the two halves of
the joint come apart a little. Rounding errors, soft constraints, large forces and positions or orientations that
you set directly without regard to the joints all add to this. Joint error is the distance or angle by which a joint
is not satisfied.

\image html joint_error.svg "Joint error: the anchor points of a ball-and-socket joint on its two bodies have drifted apart"

To keep the error from growing, each constraint row asks for a correcting velocity, the velocity that would remove a
fraction ERP of the error \f$ e \f$ in one step of length \f$ h \f$:

\f[ v_{\mathrm{correct}} = \frac{\mathrm{ERP} \cdot e}{h} \f]

ERP, the error reduction parameter, is a number between 0 and 1:

- With ERP = 0 there is no correction, and the error keeps growing.
- With ERP = 1, ODE tries to remove all of the error in one step. That's not recommended. The correction is worked
  out from a linear approximation of the joint, so it overshoots, and the correcting velocity stays in the bodies
  after the step, adding energy.
- In between, the error shrinks by roughly that fraction in each step. The world's default ERP is 0.2, and values
  from 0.1 to 0.8 are typical.

dWorldSetERP() sets the world's ERP, which most constraint rows use. Some rows have their own value:

- the ball-and-socket, fixed, double-ball and transmission joints: dParamERP, set with dJointSetBallParam(),
  dJointSetFixedParam(), dJointSetDBallParam() and dJointSetTransmissionParam(). For the fixed joint it applies only
  to the three rows that hold the position; the rows that hold the orientation use the world's ERP;
- joint stops: dParamStopERP;
- the suspension of the hinge-2 joint: dParamSuspensionERP;
- contacts: the `soft_erp` field of dSurfaceParameters, when its mode includes dContactSoftERP.

A per-joint value starts as the world's ERP at the moment the joint is created. Changing the world's ERP afterwards
doesn't change it. See [stop and motor parameters](@ref joints_params) for the joint parameters.

Contacts are corrected the same way. The penetration depth is the error, so a contact asks for a separating
velocity of ERP times the depth divided by the step size. Deep penetrations can therefore throw bodies apart. The
world's [contact parameters](@ref world_contact_params) limit this velocity and let bodies rest slightly inside each
other.

## 3.9 Soft constraints and constraint force mixing {#concepts_cfm}

Each constraint row is a linear equation in the velocities of the bodies it connects. Stack the linear and angular
velocities of all the bodies of an island into one vector \f$ v \f$, and the rows into a matrix \f$ J \f$, the
Jacobian. The constraints then read

\f[ J v = c \f]

where \f$ c \f$ holds the velocity that each row asks for: zero for a joint that is satisfied, the correcting
velocity when there is joint error, or the target speed of a motor. The solver finds one force multiplier
\f$ \lambda \f$ per row. The forces and torques that the constraints apply to the bodies are \f$ J^T \lambda \f$.

These are hard constraints: the velocities must satisfy them exactly. Constraint force mixing (CFM) relaxes them:

\f[ J v = c - \mathrm{CFM} \cdot \lambda \f]

With CFM, a constraint gives way in proportion to the force it carries, as a spring would. (With the opposite sign
convention for \f$ \lambda \f$, the same equation is written \f$ J v = c + \mathrm{CFM} \cdot \lambda \f$.)

- With CFM = 0 a constraint is hard.
- With a positive CFM it's soft: it can be violated, more so as the force on it grows. The larger the CFM, the
  softer the constraint.
- A positive CFM also helps the solver. In the system that the solver works on, CFM is added to the diagonal.
  When constraints are redundant, as with the four contacts of a box resting on the ground or a closed loop of
  joints, that system is singular without CFM, and a small CFM gives it a unique, well-behaved solution.

The world's default CFM is \f$ 10^{-5} \f$ when ODE is built with single precision and \f$ 10^{-10} \f$ with double
precision. CFM has units of velocity per force, so whether a value is small depends on the masses and the step size
of your simulation; see [using CFM for stability](@ref good_cfm).

dWorldSetCFM() sets the world's CFM, which most constraint rows use. These rows have their own value:

- the ball-and-socket, fixed, double-ball and transmission joints: dParamCFM, set with the joint's parameter
  function. For the fixed joint it applies only to the rows that hold the position;
- joints that have stops and motors, such as the hinge and the slider: dParamCFM is the CFM of the motor row when
  the joint is not at a stop, and dParamStopCFM the CFM of a stop;
- the suspension of the hinge-2 joint: dParamSuspensionCFM;
- contacts: the `soft_cfm` field of dSurfaceParameters with dContactSoftCFM for the normal direction, and `slip1`
  and `slip2` with dContactSlip1 and dContactSlip2 for the friction directions. CFM in a friction direction gives
  force-dependent slip: the surfaces slide at a speed proportional to the friction force.

As with ERP, a per-joint value starts as the world's CFM at the moment the joint is created.

## 3.10 Using ERP and CFM together {#concepts_spring_damper}

ERP and CFM together are equivalent to a spring and a damper on the constraint. Let \f$ x \f$ be the constraint's
error measured along a row, so that the row's velocity \f$ J v \f$ is its rate of change. A spring with constant
\f$ k_p \f$ and a damper with constant \f$ k_d \f$ produce the force

\f[ \lambda = -k_p x - k_d \dot{x} \f]

Integrating this implicitly over a step of length \f$ h \f$, with the force evaluated at the end of the step, gives
exactly the soft constraint of the previous section, with

\f[ \mathrm{ERP} = \frac{h k_p}{h k_p + k_d} \qquad \mathrm{CFM} = \frac{1}{h k_p + k_d} \f]

and, the other way round,

\f[ k_p = \frac{\mathrm{ERP}}{h \cdot \mathrm{CFM}} \qquad k_d = \frac{1 - \mathrm{ERP}}{\mathrm{CFM}} \f]

For example, a step of 0.01 s with \f$ k_p = 10000 \f$ N/m and \f$ k_d = 100 \f$ N s/m gives ERP = 0.5 and
CFM = 0.005.

This has several uses:

- You can make springy joints and contacts with known physical constants: compute ERP and CFM from \f$ k_p \f$
  and \f$ k_d \f$ and set them on the joint (dParamERP and dParamCFM, or dParamSuspensionERP and dParamSuspensionCFM
  on a hinge-2 suspension) or on the contact surface (`soft_erp` and `soft_cfm`). Because the solver handles them
  implicitly, such springs stay stable at stiffnesses where a spring force that you compute and apply yourself
  would not.
- The equations show what a given pair of values means. ERP = 0.2 with a tiny CFM is a very stiff spring with
  strong damping. Raising CFM with ERP fixed lowers both constants.
- The same physical spring needs different ERP and CFM at a different step size. If you change the step size,
  recompute them.

## 3.11 Collision handling {#concepts_collision_handling}

Collision detection and dynamics are separate parts of ODE. Geoms have a shape but no mass, and bodies have mass
but no shape. A geom attached to a body with dGeomSetBody() moves with it; a geom without a body is part of the
static environment. Geoms are kept in spaces, which quickly find the pairs of geoms that might touch. Collision
detection doesn't change the motion of anything by itself. Your program turns its results into contact joints,
before every step:

1. Call dSpaceCollide(). For each pair of geoms that might touch, the space calls a near callback function that you
   provide.
2. In the callback, decide whether the pair should collide at all. For example, bodies already connected by a joint
   usually shouldn't, which dAreConnectedExcluding() checks. Then call dCollide() to compute the contact points.
   Each one has a position, a normal and a penetration depth (dContactGeom).
3. For each contact point, fill in the surface parameters (dSurfaceParameters): friction, bounce, softness and so
   on. Typically you derive them from the materials of the two geoms, which you can find through dGeomSetData().
   Then create a contact joint with dJointCreateContact(), in a [joint group](@ref concepts_joint_groups) kept for
   contacts, and attach it to the two geoms' bodies (dGeomGetBody(), which returns 0 for static geoms).
4. Step the world. The contact joints keep the bodies from sinking further into each other, push them apart where
   they already overlap, and apply friction.
5. Empty the contact group with dJointGroupEmpty(). The next step needs contacts computed for the new positions.

The surface parameters are where you choose how a contact behaves; see
[surface parameters](@ref collision_surface) and [the contact joint](@ref joints_contact). The
[collision chapter](@ref manual_collision) explains geoms, spaces and [contact points](@ref collision_contact_points).

## 3.12 Typical simulation code {#concepts_typical_code}

Most ODE programs have the same structure:

1. Initialize the library with dInitODE2(), and call dAllocateODEDataForThread() in each thread that uses ODE (see
   [initialization](@ref support_init)).
2. Create a world with dWorldCreate() and set its parameters, such as gravity (dWorldSetGravity()), ERP and CFM,
   auto-disable and the contact parameters.
3. Create a space for the geoms, such as dHashSpaceCreate(), and a joint group for the contacts,
   dJointGroupCreate().
4. Create the bodies, set their positions and mass properties, create their geoms and attach the geoms to them.
   Create the static geoms, such as a ground plane with dCreatePlane(). Create the joints, attach them to bodies and
   set their anchors and axes.
5. Run the simulation loop. In each iteration:
   1. Apply forces and torques to the bodies, and set motor targets on joints.
   2. Call dSpaceCollide(), whose near callback creates contact joints in the contact group.
   3. Take a step with dWorldStep() or dWorldQuickStep(), always with the same step size.
   4. Empty the contact group with dJointGroupEmpty().
   5. Read the positions and orientations of the bodies or geoms to draw them or use them in another way.
6. Clean up: destroy the contact group with dJointGroupDestroy(), the space with dSpaceDestroy() (which also
   destroys the geoms in it unless you changed that with dSpaceSetCleanup()), the world with dWorldDestroy() (which
   destroys its bodies and the joints not in groups), and finally call dCloseODE().

[demo_boxstack.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_boxstack.cpp) is a complete program
with this structure, which lets you drop objects of various shapes onto the ground. Look at these functions in it:

- `main()` initializes ODE, creates the world, the space and the contact group, sets the world's parameters
  (including auto-disable, damping and the contact parameters), sets up threading, runs the loop and cleans up.
- `command()` creates objects: a body, its mass, and one or more geoms attached to it, including a composite object
  whose mass is moved to the body's origin.
- `nearCallback()` is the near callback. It skips pairs of bodies connected by a joint, calls dCollide(), fills in
  the surface parameters and creates a contact joint for each contact point.
- `simLoop()` is called once per frame. It calls dSpaceCollide(), takes a step with dWorldQuickStep(), empties the
  contact group and draws the objects, showing disabled ones in a different color.

## 3.13 The physics model {#concepts_physics_model}

Most of ODE's physics follows from the sections above: rigid bodies, implicitly solved constraints and a
first-order integrator. Contacts and friction need a closer look, because they're where ODE approximates the
physics most.

### 3.13.1 Contacts {#concepts_contacts}

A contact joint constrains the two bodies at one contact point. In the direction of the contact normal it's a
one-sided constraint: it can push the bodies apart but not pull them together, so its force is bounded below by
zero. It asks for a separating velocity of ERP times the penetration depth divided by the step size, reduced by the
world's surface layer and capped by its maximum correcting velocity (see
[contact parameters](@ref world_contact_params)).

With dContactBounce in the surface mode, a contact can also make the bodies bounce. If the bodies approach each
other faster than `bounce_vel`, the contact asks them to separate at `bounce` times their approach speed, unless the
penetration correction already asks for more. `bounce` is the coefficient of restitution, from 0 for no bounce to 1
for a fully elastic bounce. The maximum correcting velocity doesn't limit a bounce.

### 3.13.2 Friction {#concepts_friction}

The common model of dry friction is Coulomb's law. The friction force acts in the plane of contact and is at most
\f$ \mu \f$ times the normal force:

\f[ |F_T| \le \mu F_N \f]

where \f$ F_N \f$ is the normal force, \f$ F_T \f$ the friction (tangential) force and \f$ \mu \f$ the friction
coefficient. While the friction force needed to stop sliding is below this limit, the surfaces stick; otherwise
they slide, and the friction force takes its maximum value and opposes the sliding. The forces allowed by this law
fill a cone around the contact normal whose half-angle \f$ \varphi \f$ satisfies \f$ \tan\varphi = \mu \f$.

\image html friction_cone.svg "The friction cone and the friction pyramid that approximates it. N is the normal force, T the friction force and R the total contact force."

A cone can't be expressed as bounds on separate constraint rows, so ODE approximates it. A contact has two friction
directions, perpendicular to each other and to the normal, and each is a separate constraint row with its own bounds.
By default ODE picks the two directions itself. With dContactFDir1 in the surface mode, the first direction is the
`fdir1` field of dContact, and the second is perpendicular to it and to the normal. How the bounds are set depends on
the approximation flags in the surface mode:

- Without any approximation flag (dContactApprox0, the default), `mu` is a force: the friction force in each
  direction is limited to the range from \f$ -\mu \f$ to \f$ \mu \f$, whatever the normal force. The friction
  limits form a box instead of a cone. That's cheap to solve, but the limit doesn't follow the load: the same `mu`
  holds a light object firmly and lets a heavy one slide easily. You have to choose `mu` with the expected normal
  force in mind.
- dContactApprox1_1 makes the limit in the first friction direction \f$ \mu \f$ times the normal force of the same
  contact, and dContactApprox1_2 does the same for the second direction. dContactApprox1 sets both, together with
  dContactApprox1_N, which does the same for spinning friction (see below). With both directions proportional, the
  limits form a pyramid with a rectangular base around the normal: a friction pyramid. Along each friction
  direction it matches the cone exactly; along the diagonals it allows up to \f$ \sqrt{2} \f$ times more friction
  force. dWorldStep() computes these limits once per step, from the normal forces that it has solved before it
  deals with the friction rows. dWorldQuickStep() updates them at every iteration.

The pyramid is a better model than the box when normal forces vary, such as for objects of different weights or for
loads that change. Since the pyramid is aligned with the two friction directions, the friction an object feels
depends slightly on the direction in which it slides. Setting `fdir1` along the sliding direction, for example
along the rolling direction of a tire, makes the approximation exact in that direction.

The friction fields of dSurfaceParameters mean:

- `mu` is the friction limit in the first friction direction, and in the second too unless dContactMu2 is set. Its
  meaning, force or coefficient, depends on the approximation flags as above. With `mu` = 0 the contact is
  frictionless and adds no friction rows at all. Negative values are treated as 0.
- `mu2` is the friction limit in the second direction, used only when dContactMu2 is in the mode (dContactAxisDep
  is the same flag). Use it for surfaces that grip differently in two directions.
- With `mu` = dInfinity the friction force has no limit, so the contact never slides, even when the normal force is
  small. This is useful for objects that must not slip. The approximation flags make no useful difference then,
  since any positive normal force times infinity is still infinite.

ODE can also model rolling and spinning friction, with dContactRolling and the `rho`, `rho2` and `rhoN` fields: torque
limits about the friction directions and about the normal. The approximation flags apply to them in the same way:
dContactApprox1_1 and dContactApprox1_2 make the rolling limits proportional to the normal force, and
dContactApprox1_N the spinning limit. See [surface parameters](@ref collision_surface) for all the fields and flags.
