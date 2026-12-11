# 6 Rigid bodies {#manual_bodies}

A rigid body, identified by a dBodyID, is an object whose shape never changes. ODE describes its state by:

- the position of its point of reference, which is also its center of mass;
- its orientation, the rotation from the body frame to the world frame;
- its linear velocity and its angular velocity;
- its mass and its inertia tensor about the center of mass;
- the forces and torques you add before the next step.

A body has no shape for collision purposes. To make it collide, attach one or more geoms to it (see
[geoms](@ref collision_geoms)); the geoms then follow the body. This chapter covers what you can do with the body
itself.

\image html body.svg "Two rigid bodies with their body frames"

## 6.1 Creating and destroying bodies {#bodies_create}

dBodyCreate() creates a body in a world. The new body:

- is at the origin with the identity orientation, at rest, with no accumulated force or torque;
- has mass `1` and the inertia tensor of the identity matrix, centered at its origin;
- is enabled, affected by gravity, and computes gyroscopic torques;
- uses infinitesimal rotation updates (see [rotation updates](@ref bodies_rotation_modes));
- copies the world's current auto-disable settings, damping settings and maximum angular speed.

Set a real mass with dBodySetMass() before you simulate (see [mass and forces](@ref bodies_mass)).

dBodyDestroy() destroys a body. Geoms attached to it are detached and stay in their spaces at their last position.
Joints attached to it are not destroyed: they are detached from both of their bodies and have no effect until you
attach them again or destroy them. dWorldDestroy() destroys all the bodies of the world.

## 6.2 Position and orientation {#bodies_pose}

dBodySetPosition() sets the position of the body's point of reference in world coordinates. The orientation can be
set in two ways:

- dBodySetRotation() takes a rotation matrix (dMatrix3);
- dBodySetQuaternion() takes a quaternion (dQuaternion), in the order \f$ (w, x, y, z) \f$.

The body stores both and keeps them consistent. When you set one, ODE normalizes it and computes the other from it.
During a step, ODE integrates the quaternion, normalizes it and recomputes the matrix from it, so the quaternion is the
one that is integrated, and the matrix always follows it. Pass a proper rotation matrix to dBodySetRotation(). ODE
tries to orthonormalize it (see dOrthogonalizeR() in [the math functions](@ref support_math)), but it doesn't fix
everything, and the quaternion is computed from the matrix you passed, so a matrix that is far from a rotation gives
an orientation you didn't intend. The
[rotation functions](@ref support_rotation) build matrices and quaternions for you.

dBodyGetPosition(), dBodyGetRotation() and dBodyGetQuaternion() return pointers to the body's own data. The pointers
stay valid as long as the body exists, and the values they point to change at each step. The matrix is stored as
three rows of four dReal values each, the fourth of which is padding. dBodyCopyPosition(), dBodyCopyRotation() and
dBodyCopyQuaternion() copy the values into your own arrays instead.

Setting the position or orientation updates the attached geoms, so you can call these functions between steps to
place or teleport a body. If the body is connected to other bodies by joints, moving it alone breaks those joints;
ODE then pulls the bodies back together over the next steps, at a rate set by the
[error reduction parameter](@ref concepts_erp), which can make them jump. Move connected bodies together, keeping
the joints satisfied.

## 6.3 Linear and angular velocity {#bodies_velocity}

dBodySetLinearVel() and dBodySetAngularVel() set the velocities, and dBodyGetLinearVel() and dBodyGetAngularVel()
return pointers to them. Both are in world coordinates. The linear velocity is the velocity of the point of reference.
The angular velocity is a vector along the rotation axis whose length is the rotation rate, in radians per unit of
time.

Setting a velocity is not a physical action: it changes the momentum of the body instantly without regard to joints
or contacts, which then resist it at the next step. For gradual changes, apply forces instead. Setting the velocity is
the right tool for initial conditions and for [kinematic bodies](@ref bodies_kinematic).

Setting the velocity of a disabled body doesn't enable it; call dBodyEnable() as well.

## 6.4 Mass and forces {#bodies_mass}

### 6.4.1 Setting the mass {#bodies_mass_setting}

dBodySetMass() sets the body's mass and inertia tensor from a dMass structure, and dBodyGetMass() returns them. Build
the structure with the [mass functions](@ref support_mass), for example dMassSetBox() for a box of a given density.

ODE requires the center of mass to be at the body's point of reference: the `c` member of the dMass structure must be
zero. Debug builds check this and report an error; release builds ignore `c`, which gives wrong dynamics. If your
object's center of mass isn't at the origin of your geometry, shift the mass with dMassTranslate() so that `c` becomes
zero, and offset the geoms by the opposite amount with dGeomSetOffsetPosition(). The mass must be positive and the
inertia tensor positive definite.

### 6.4.2 Adding forces and torques {#bodies_forces}

Each body has a force accumulator and a torque accumulator. The functions below add to them; at the next step ODE
applies the totals and then clears the accumulators, so you add your forces again before every step.

- dBodyAddForce() and dBodyAddTorque() add a force or torque given in world coordinates.
- dBodyAddRelForce() and dBodyAddRelTorque() add a force or torque given in the body frame.
- dBodyAddForceAtPos() adds a force at a point; both are in world coordinates. A force that doesn't act through the
  center of mass also produces a torque, which ODE adds for you.
- dBodyAddForceAtRelPos() takes the force in world coordinates and the point in the body frame.
- dBodyAddRelForceAtPos() takes the force in the body frame and the point in world coordinates.
- dBodyAddRelForceAtRelPos() takes both in the body frame.

dBodyGetForce() and dBodyGetTorque() return the current accumulators, and dBodySetForce() and dBodySetTorque()
overwrite them. Forces of constraints (joints and contacts) are not in the accumulators; use
[joint feedback](@ref joints_feedback) to read them.

The accumulators of a disabled body are not cleared, and adding a force doesn't enable the body. The force stays in
the accumulator and is applied, together with anything added later, at the first step after the body is enabled again.

To apply an impulse, convert it into a force with dWorldImpulseToForce() (see
[applying impulses](@ref world_impulses)).

### 6.4.3 Gravity mode {#bodies_gravity}

dBodySetGravityMode() decides whether the world's gravity acts on the body (nonzero, the default) or not (zero), and
dBodyGetGravityMode() returns the setting. Turning gravity off is useful for objects that float or fly, or when you
apply your own gravity model with forces.

## 6.5 Kinematic bodies {#bodies_kinematic}

A kinematic body moves with the velocity you give it, and forces, gravity, joints and contacts can't change that
velocity. It behaves as if it had infinite mass. Use it for objects that you
animate yourself, such as moving platforms, doors or elevators, that dynamic bodies should ride on or be pushed by.

- dBodySetKinematic() makes a body kinematic. ODE keeps the body's mass data but sets the inverse mass and inverse
  inertia it uses in the solver to zero.
- dBodySetDynamic() makes it dynamic again, restoring the stored mass. Calling dBodySetMass() also makes a kinematic
  body dynamic.
- dBodyIsKinematic() tells you whether a body is kinematic.

At each step, ODE moves a kinematic body by its current linear and angular velocity, like any other body. To follow
a path, set the velocity before each step to the displacement you want divided by the step size. The demo
[demo_kinematic.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_kinematic.cpp) moves a kinematic
platform in a circle this way, with a dynamic body attached to it by a hinge and boxes resting on it. Setting the
position directly also works, but then the body has no velocity, so friction doesn't carry the objects resting on it.

Joints and contacts between a kinematic body and a dynamic body act on the dynamic body only. A joint between two
kinematic bodies, or between a kinematic body and the static environment, can't affect either.

Damping and the maximum angular speed still change a kinematic body's velocity at each step, so leave them off for
kinematic bodies (a new body copies the world's settings).

\note The auto-disable test doesn't distinguish kinematic bodies. A kinematic body that is connected to something
and moves slowly can be disabled, and disabling sets its velocity to zero. Turn auto-disable off for kinematic bodies
with dBodySetAutoDisableFlag().

## 6.6 Frame conversions and point velocities {#bodies_conversions}

These functions convert between the body frame and the world frame, using the body's current position and
orientation. Each writes its result into a dVector3 you provide.

- dBodyGetRelPointPos() converts a point from body coordinates to world coordinates, and dBodyGetPosRelPoint() does
  the opposite.
- dBodyVectorToWorld() rotates a vector, such as a direction or a force, from the body frame to the world frame, and
  dBodyVectorFromWorld() does the opposite. They don't translate.
- dBodyGetRelPointVel() gives the world velocity of a point given in body coordinates, and dBodyGetPointVel() the
  velocity of a point given in world coordinates. The result is
  \f$ \mathbf{v} + \boldsymbol{\omega} \times (\mathbf{p} - \mathbf{x}) \f$, where \f$ \mathbf{x} \f$ is the body
  position.

## 6.7 Rotation updates and gyroscopic torques {#bodies_rotation_modes}

### 6.7.1 Finite rotation mode {#bodies_finite_rotation}

At each step, ODE updates the orientation from the angular velocity. By default it uses an infinitesimal update,
which is fast and accurate when the body turns by a small angle per step. For a body that spins fast, the angle per
step is large and the update loses accuracy; this shows up most in bodies that are connected by joints.

dBodySetFiniteRotationMode() with `1` switches the body to a finite rotation update, which rotates the quaternion by
the exact angle of the step. It costs a little more. `0` restores the infinitesimal update.
dBodyGetFiniteRotationMode() returns the mode.

dBodySetFiniteRotationAxis() refines the finite mode. With a nonzero axis, ODE applies the finite update only to the
rotation about that axis and the infinitesimal update to the rest. This suits a wheel that spins fast about its axle
but turns slowly otherwise: pass the axle direction. The axis is in world coordinates and ODE normalizes it; if the
axle changes direction, for example on a steered wheel, update the axis before each step. A zero axis, the default,
gives a full finite update. dBodyGetFiniteRotationAxis() returns the axis.

Finite rotation fixes only one source of error for fast-spinning bodies. Joint error and collision detection also
suffer at high rotation rates; see [the maximum angular speed](@ref bodies_misc_max_speed).

### 6.7.2 Gyroscopic mode {#bodies_gyroscopic}

A body whose inertia isn't the same about all axes feels a gyroscopic torque when it spins: the angular momentum
changes direction as the body turns. This makes a spinning top precess and a tumbling box flip. ODE computes this
torque for each body by default, with an implicit method that stays stable at large rotation rates.

dBodySetGyroscopicMode() with `0` turns the gyroscopic torque off for a body, and dBodyGetGyroscopicMode() returns
nonzero when it is on. Turning it off can make a simulation more stable and helps with bodies such as car wheels, at
the cost of realism; the demos
[demo_gyroscopic.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_gyroscopic.cpp) and
[demo_gyro2.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_gyro2.cpp) show the difference. Kinematic
bodies never get gyroscopic torques.

## 6.8 Automatic enabling and disabling {#bodies_auto_disable}

A disabled body takes no part in a step: it doesn't move, and the solver doesn't spend time on it. Disabling bodies
that have come to rest, such as the objects at the bottom of a pile, saves a lot of time in large scenes. See
[islands](@ref concepts_islands) for how this fits into stepping.

### 6.8.1 Enabling and disabling by hand {#bodies_enable}

- dBodyDisable() disables a body.
- dBodyEnable() enables it and restarts its idle countdown.
- dBodyIsEnabled() tells you whether it is enabled.

### 6.8.2 Automatic disabling {#bodies_auto_disable_rules}

When a body's auto-disable flag is set, ODE checks it at the start of each step and disables it once it has been idle
long enough:

1. ODE records the body's linear and angular velocity at each step and averages the last *N* samples, *N* being the
   average samples count. Until *N* samples are collected, the body counts as moving.
2. The body is idle in this step if the average linear speed is at most the linear threshold and the average angular
   speed is at most the angular threshold.
3. Each idle step counts down the remaining idle steps by one and the remaining idle time by the step size. A step in
   which the body isn't idle resets both countdowns.
4. When both the idle steps and the idle time have run out, ODE disables the body and sets its velocities to zero.

Bodies that aren't connected to anything, through a joint or a contact, are never disabled automatically, so that an
object doesn't freeze in mid-air. A body with an average samples count of zero is never disabled automatically.

The per-body settings are:

| Setting | Functions | Default |
|---|---|---|
| Auto-disable flag | dBodySetAutoDisableFlag(), dBodyGetAutoDisableFlag() | world value (off) |
| Linear threshold | dBodySetAutoDisableLinearThreshold(), dBodyGetAutoDisableLinearThreshold() | world value (`0.01`) |
| Angular threshold | dBodySetAutoDisableAngularThreshold(), dBodyGetAutoDisableAngularThreshold() | world value (`0.01`) |
| Idle steps | dBodySetAutoDisableSteps(), dBodyGetAutoDisableSteps() | world value (`10`) |
| Idle time | dBodySetAutoDisableTime(), dBodyGetAutoDisableTime() | world value (`0`) |
| Average samples count | dBodySetAutoDisableAverageSamplesCount(), dBodyGetAutoDisableAverageSamplesCount() | world value (`1`) |

Set the idle steps or the idle time to `0` to rely on the other one only. A samples count above 1 avoids disabling
bodies that pass through zero velocity for a moment, such as a pendulum at the end of its swing.

dBodySetAutoDisableDefaults() copies the world's current settings (see
[auto-disable defaults](@ref world_auto_disable)) into the body, including the flag. Note that turning the flag off
with dBodySetAutoDisableFlag() also enables the body and resets its idle steps, idle time and samples count to the
world's values.

### 6.8.3 Automatic enabling {#bodies_auto_enable}

ODE enables a disabled body again when it becomes connected to an enabled body: during island building, every
disabled body that is linked to an enabled body through an enabled joint or contact is enabled and stepped with it.
A falling object that lands on a disabled pile therefore wakes up the bodies it touches. Because of this, the bodies
of a group that touch each other usually go to sleep together, when the last of them becomes idle.

Contacts are the usual way bodies wake up, so keep creating contact joints for disabled bodies. Collision detection
still tests the geoms of disabled bodies. A contact between two disabled bodies, or between a disabled body and the
static environment, has no effect, so you may skip creating those.

A disabled body doesn't wake up when you move it, set its velocity or add a force to it. Call dBodyEnable() in those
cases.

## 6.9 Per-body damping {#bodies_damping}

Each body has its own copy of the damping settings described in [damping](@ref world_damping), taken from the world
when the body is created:

- dBodySetLinearDamping() and dBodySetAngularDamping() set the damping scales, and dBodySetDamping() sets both. A
  scale of `0` turns that damping off for the body.
- dBodySetLinearDampingThreshold() and dBodySetAngularDampingThreshold() set the speeds below which the body isn't
  damped.
- dBodySetDampingDefaults() copies the world's current damping settings into the body.

Each setter has a getter, such as dBodyGetLinearDamping().

## 6.10 Miscellaneous body functions {#bodies_misc}

### 6.10.1 Maximum angular speed {#bodies_misc_max_speed}

dBodySetMaxAngularSpeed() limits how fast the body can rotate: before integrating, ODE scales the angular velocity
down to this value if it is larger. dInfinity, the default unless the world sets another (see
[maximum angular speed](@ref world_damping)), turns the limit off. dBodyGetMaxAngularSpeed() returns it. A limit keeps
small, light bodies that are hit hard from spinning so fast that the simulation becomes unstable.
dBodySetDampingDefaults() doesn't copy this value.

### 6.10.2 User data and world {#bodies_misc_data}

dBodySetData() stores a pointer of your choice in the body and dBodyGetData() returns it; ODE doesn't use it. A common
use is to point to your application object, for example from a collision callback that gets the body with
dGeomGetBody(). dBodyGetWorld() returns the body's world.

### 6.10.3 Joints of a body {#bodies_misc_joints}

- dBodyGetNumJoints() returns the number of joints attached to the body, contacts included, and dBodyGetJoint()
  returns one of them by index.
- dConnectingJoint() returns a joint that connects two bodies, or 0, and dConnectingJointList() lists all of them.
  Pass 0 for one body to look for joints to the static environment.
- dAreConnected() tells you whether two bodies are connected by any joint, and dAreConnectedExcluding() whether they
  are connected by a joint of a type other than the one you give. A collision callback often uses
  dAreConnectedExcluding() with dJointTypeContact to skip contacts between bodies that are already jointed together.

### 6.10.4 Moved callback {#bodies_misc_moved}

dBodySetMovedCallback() registers a function that ODE calls with the body each time a step has moved it, after the
attached geoms are updated and before damping is applied. Use it to update a scene graph or another external
structure only for the bodies that moved; disabled bodies don't trigger it. Pass NULL to remove the callback. With a
multi-threaded stepping implementation, the callback can run in several threads at once (see
[threading](@ref world_threading)).

### 6.10.5 Geoms of a body {#bodies_misc_geoms}

dBodyGetFirstGeom() returns the first geom attached to the body, and dBodyGetNextGeom() returns the geom after a given
one, or 0 at the end of the list. Together they let you iterate over the geoms that move with the body. Attach and
detach geoms with dGeomSetBody() (see [geoms](@ref collision_geoms)).
