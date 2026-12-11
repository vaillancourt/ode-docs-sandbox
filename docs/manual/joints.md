# 7 Joints {#manual_joints}

A joint constrains how two bodies can move relative to each other. One of the two can be the static environment
instead of a body. A hinge lets two bodies turn about one shared axis, a slider lets them slide along
one axis, a contact joint keeps two touching bodies from passing through each other. During each step the solver
computes the forces that keep every joint satisfied, together with the forces of the joint motors and stops. The
[concepts chapter](@ref manual_concepts) explains how constraints, ERP and CFM work in general; this chapter goes
through the joint API: how to create and attach joints, how to set their geometry and read their state, how motors
and stops work, and what each joint type does.

## 7.1 Joint types {#joints_types}

The table lists the joint types, the function that creates each one, and how many degrees of freedom it removes
when it connects two free bodies (a free body has six: three of translation, three of rotation).

| Joint | Created by | Removes | What stays free |
|---|---|---|---|
| [Ball and socket](@ref joints_ball) | dJointCreateBall() | 3 | rotation in every direction about the anchor |
| [Hinge](@ref joints_hinge) | dJointCreateHinge() | 5 | rotation about one axis |
| [Slider](@ref joints_slider) | dJointCreateSlider() | 5 | translation along one axis |
| [Universal](@ref joints_universal) | dJointCreateUniversal() | 4 | rotation about two perpendicular axes |
| [Hinge-2](@ref joints_hinge2) | dJointCreateHinge2() | 4 | rotation about two axes, plus an optional suspension |
| [Prismatic-rotoide (PR)](@ref joints_pr) | dJointCreatePR() | 4 | translation along one axis, rotation about a perpendicular one |
| [Prismatic-universal (PU)](@ref joints_pu) | dJointCreatePU() | 3 | translation along one axis, rotation about two axes |
| [Piston](@ref joints_piston) | dJointCreatePiston() | 4 | translation along and rotation about the same axis |
| [Fixed](@ref joints_fixed) | dJointCreateFixed() | 6 | nothing |
| [Contact](@ref joints_contact) | dJointCreateContact() | 1, one-sided | everything except moving into the other body; friction resists sliding |
| [Angular motor](@ref joints_amotor) | dJointCreateAMotor() | 0 | everything; adds motors and stops on up to three rotation axes |
| [Linear motor](@ref joints_lmotor) | dJointCreateLMotor() | 0 | everything; adds motors on up to three translation axes |
| [Plane 2D](@ref joints_plane2d) | dJointCreatePlane2D() | 3 | translation in the world XY plane, rotation about the world Z axis |
| [Double ball](@ref joints_dball) | dJointCreateDBall() | 1 | everything except the distance between two points |
| [Double hinge](@ref joints_dhinge) | dJointCreateDHinge() | 4 | rotation about the axis, and the swing of one anchor around the other |
| [Transmission](@ref joints_transmission) | dJointCreateTransmission() | 1 | couples the rotation of two wheels |

dJointGetType() returns the type of a joint as a dJointType value: dJointTypeBall, dJointTypeHinge,
dJointTypeSlider, dJointTypeContact, dJointTypeUniversal, dJointTypeHinge2, dJointTypeFixed, dJointTypeNull,
dJointTypeAMotor, dJointTypeLMotor, dJointTypePlane2D, dJointTypePR, dJointTypePU, dJointTypePiston,
dJointTypeDBall, dJointTypeDHinge or dJointTypeTransmission. dJointTypeNull belongs to the joint that
dJointCreateNull() makes, which constrains nothing; you don't need it in a simulation.

## 7.2 Creating and destroying joints {#joints_create}

Every dJointCreate function takes the world the joint belongs to and a joint group, and returns a dJointID. The
contact joint also takes the dContact that describes the contact. A new joint is attached to no body, so it has no
effect until you attach it (see [Attaching joints to bodies](@ref joints_attach)).

The group argument decides how the joint's memory is managed:

- With 0, the joint is allocated on its own. It lives until you destroy it with dJointDestroy(), which detaches it
  from its bodies and removes it from the world.
- With a dJointGroupID, the joint is allocated inside that group. You can't destroy it on its own: dJointDestroy() has
  no effect on it. It is destroyed when you empty or destroy the whole group.

### 7.2.1 Joint groups {#joints_groups}

A joint group is a container for joints that are created and thrown away together, the typical case being the
contact joints of one step (see [joint groups](@ref concepts_joint_groups) in the concepts chapter). Joints in a group
are allocated one after the other from a stack, which is faster than allocating each joint separately, and they are
all released with one call.

- dJointGroupCreate() creates a group. Its argument is no longer used: pass 0.
- dJointGroupEmpty() destroys every joint in the group and keeps the group, ready for the next step.
- dJointGroupDestroy() empties the group and then frees it.

The usual pattern creates one group for contacts at startup, fills it from the collision callback before each step,
and empties it after each step (see [a typical simulation program](@ref concepts_typical_code)).

### 7.2.2 What happens when bodies or worlds go away {#joints_lifetime}

Destroying a body does not destroy the joints attached to it. dBodyDestroy() detaches each of those joints from both
of its bodies, which leaves the joint in "limbo": it still exists but connects nothing and has no effect. Destroy the
joint, or attach it again, as you need.

dWorldDestroy() destroys every joint of the world that is not in a group. Joints in a group are only deactivated,
because their memory belongs to the group, and ODE prints a warning about them. To avoid the warning, empty or
destroy your joint groups before you destroy the world. Destroy the group in any case, to free its memory.

## 7.3 Attaching joints to bodies {#joints_attach}

dJointAttach() connects a joint to two bodies, given as dJointAttach(joint, body1, body2). Either body can be 0,
which stands for the static environment: the joint then holds the other body relative to the world, as if it were
fixed to the ground. If both are 0 the joint is in limbo. The two bodies must be different and must belong to the
joint's world. Hinge-2 and transmission joints need two bodies; attaching them to one body is an error that ODE
reports in debug builds.

If the joint is already attached, dJointAttach() first detaches it from its old bodies, so you can move a joint from
one pair of bodies to another, or detach it with dJointAttach(joint, 0, 0). demo_feedback.cpp breaks overloaded
hinges this way.

The order of the bodies matters. It decides which body is "body 1" and which is "body 2" in everything the joint
reports: angles and positions are those of body 1 relative to body 2, and axes such as the first axis of a universal
joint are fixed in body 1. Pick the order once and keep to it.

### 7.3.1 Joints that connect a body to the static environment {#joints_static}

When a joint holds a body to the static environment, pass the body first: dJointAttach(joint, body, 0). ODE accepts
dJointAttach(joint, 0, body) and most getters then report values for the order you asked for, but not every part of
every joint follows. For example a hinge attached as (0, body) reports its angle with one sign while its motor and
stops act on the opposite sign: a positive dParamVel makes dJointGetHingeAngle() decrease, and dParamHiStop limits
the negative of the reported angle. Other joints have similar problems in that order: the PR and piston joints'
rotation motors and stops also act on the opposite sign of the reported angle, and a universal joint applies the
parameters of its first axis to its second axis. Attaching the body first avoids all of them.

## 7.4 Anchors, axes and joint state {#joints_geometry}

Most joints have an anchor point and one or more axes, set with functions such as dJointSetHingeAnchor() and
dJointSetHingeAxis(). These rules apply to all of them.

### 7.4.1 Setting the geometry {#joints_geometry_set}

- **Attach first, then set the anchor and axes.** You give anchors and axes in world coordinates. The joint converts
  them at once into the local frame of each attached body, using the bodies' positions and orientations at the time
  of the call, and stores the local versions. Before the joint is attached there is no body frame to convert into,
  and the values are not kept.
- **Place the bodies first.** Because of that conversion, set the anchor and axes with the bodies in the pose that
  the joint should hold. If you move a body afterwards with dBodySetPosition() or dBodySetRotation(), the joint keeps
  its body-relative anchor and the solver pulls the bodies back together over the next steps, which looks like a
  jump.
- **Setting the geometry also sets the zero.** Joints that report an angle or a position measure it from the pose the
  bodies had when you set the anchor or axis (each joint's section says which call does it). Set them in the pose you
  want to call zero, or use the offset variants below.
- **Re-attaching resets the geometry.** When you attach an already configured joint to new bodies, it re-derives its
  body-relative anchor and axes from the new first body and makes the current pose the zero. If the first body
  changed, set the anchor and axes again.

Axes don't need to be unit length: the joint normalizes them. They must not be zero.

Some joints have **offset** variants of these setters: dJointSetHingeAxisOffset(), dJointSetUniversalAxis1Offset(),
dJointSetUniversalAxis2Offset(), dJointSetPistonAnchorOffset() and dJointSetPUAnchorOffset(). They set the geometry
as the plain setter does, but declare that the current pose is not the zero: the joint then reports the angle or
position you pass for the current pose. Use them when you build a mechanism in a posed configuration, or restore a
saved simulation, and want the stops and readings to keep their meaning. The slider and hinge also have **delta**
variants, dJointSetSliderAxisDelta() and dJointSetHingeAnchorDelta(), which only matter when the joint connects a
body to the static environment: they shift the environment's side of the joint by a given vector, so the joint pulls
the body by that amount.

### 7.4.2 Reading the state {#joints_state}

The getters return values in world coordinates, computed from the bodies' current positions:

- Anchor getters come in pairs, such as dJointGetHingeAnchor() and dJointGetHingeAnchor2(). The first returns the
  anchor as attached to body 1, the second as attached to body 2. When the joint is perfectly satisfied the two are
  the same point. When they differ, the difference is the joint error: how far the joint has come apart because of
  numerical drift or large forces (see [ERP](@ref concepts_erp)).
- Axis getters return the axis as attached to the body it belongs to.
- Angles are those of body 1 relative to body 2, measured about the axis by the right-hand rule: the angle grows when
  body 1 turns counterclockwise about the axis as seen from the axis tip, or when body 2 turns clockwise. They are
  in radians, in the range from \f$-\pi\f$ to \f$\pi\f$, and wrap around at half a turn; each joint's section notes
  the exceptions. Angles are extracted from the relative orientation of the two bodies on the assumption that the
  joint holds, so they are only meaningful while the joint error is small.
- Positions of sliding joints are the displacement of body 1 relative to body 2 along the axis, in your length unit.
- Rates (dJointGetHingeAngleRate(), dJointGetSliderPositionRate() and so on) are the time derivatives of those
  angles and positions, computed from the bodies' current velocities.

ODE has no units: angles are always radians, and the other values use whatever consistent units you chose for
lengths, masses and time.

## 7.5 Other joint functions {#joints_misc}

- dJointGetType() returns the [joint type](@ref joints_types).
- dJointGetNumBodies() returns how many bodies the joint is attached to: 0, 1 or 2.
- dJointGetBody() returns body 1 (index 0) or body 2 (index 1), in the order you passed to dJointAttach(). A 0
  result stands for the static environment.
- dJointSetData() and dJointGetData() store and return a pointer of yours, for example to the object of your
  application that the joint belongs to. ODE never looks at it.
- dJointDisable() and dJointEnable() switch a joint off and on without destroying it; dJointIsEnabled() tells which
  state it is in. A disabled joint keeps its anchors, axes and parameters but has no effect on the simulation. It
  also no longer links its two bodies into one [island](@ref concepts_islands), so it doesn't wake a disabled body
  up. Joints are enabled when created. Independently of this flag, a joint between two kinematic bodies, or between a
  kinematic body and the environment, has no effect (see [kinematic bodies](@ref bodies_kinematic)).
- dJointSetFeedback() and dJointGetFeedback() set and return the structure that receives the joint's forces; see
  [Joint feedback](@ref joints_feedback).

### 7.5.1 Connections between bodies {#joints_connections}

These functions look through the joints attached to a body. They count every attached joint, enabled or not,
including contact joints.

- dAreConnected() returns 1 if a joint connects the two bodies. Pass 0 as the second body to ask whether the first is
  attached to the static environment.
- dAreConnectedExcluding() does the same but ignores joints of one type. In a collision callback,
  dAreConnectedExcluding(b1, b2, dJointTypeContact) tells you whether the two bodies are already connected by a real
  joint, in which case you often don't want contacts between them (two links of a chain that overlap at the hinge,
  for example).
- dConnectingJoint() returns one joint that connects the two bodies, or 0. Either body can be 0.
- dConnectingJointList() writes every joint that connects the two bodies into an array you supply and returns how
  many there are. The array must be large enough: dBodyGetNumJoints() of a nonzero body is an upper bound.

## 7.6 Joint feedback {#joints_feedback}

The solver computes the force that each joint applies to keep its bodies in place, but by default nothing keeps
that result. To read it, declare a dJointFeedback structure and pass its address to dJointSetFeedback(). After
each dWorldStep() or dWorldQuickStep(), the structure holds the forces of that step. Both steppers fill it in. Its
four vectors are:

| Member | Meaning |
|---|---|
| `f1` | force the joint applied to body 1 |
| `t1` | torque the joint applied to body 1 |
| `f2` | force the joint applied to body 2 |
| `t2` | torque the joint applied to body 2 |

Forces and torques are in world coordinates; the torques are about each body's center of mass (its position). When
two bodies are connected, `f2` is usually `-f1`, but the torques differ because the bodies' centers are at different
places.

Things to know about the values:

- They are the constraint forces the solver found, motors and stops included. Forces you add yourself, with
  dBodyAddForce() or the [dJointAdd functions](@ref joints_add_forces), are not part of them, and neither is the
  extra force that a powered joint applies while it rests against a stop.
- When a joint connects a body to the static environment, the body's force and torque are always in `f1` and `t1`,
  even if you attached it as dJointAttach(joint, 0, body) and dJointGetBody() calls it body 2. `f2` and `t2` are not
  written at all.
- They are written only when the joint takes part in a step. If the joint is disabled, if its bodies are disabled, or
  if it had no active constraint that step (an angular motor with no motor or stop in action, for example), the
  structure keeps its old values. Clear it before the step if you need to tell the difference.
- They are valid from the end of a step until the next step overwrites them.

ODE allocates nothing for feedback: you own the structure and decide where it lives, and the joint only keeps a
pointer to it. The structure must stay valid as long as the joint points to it; call dJointSetFeedback(joint, 0) to
stop the updates. Collecting feedback is not free (QuickStep keeps an extra copy of the constraint rows of each such
joint), so ask for it only on the joints you need.

For contact joints, which live for one step in a joint group, keep an array of dJointFeedback with one element per
contact you create, set each element on its joint, and read them after the step and before you empty the group.

Feedback is how you measure loads: the force on a bridge support, the torque a robot joint needs, or whether a
joint should break. [demo_feedback.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_feedback.cpp)
detaches hinges whose force stays above a threshold for several steps.

## 7.7 Stops and motors {#joints_params}

Joints that leave an axis free can limit it with stops and drive it with a motor. Each joint type has a pair of
functions to set and read these parameters, such as dJointSetHingeParam() and dJointGetHingeParam(), which take one
of the dParam constants below and a value. Setting a parameter that a joint doesn't implement has no effect; reading
one returns 0.

### 7.7.1 Parameters {#joints_param_list}

| Parameter | Meaning | Default | Used by |
|---|---|---|---|
| dParamLoStop | Low stop: the smallest angle (radians) or position the axis may reach. | `-dInfinity`: no stop | hinge, slider, universal, hinge-2 (axis 1), PR, PU, piston, angular motor |
| dParamHiStop | High stop: the largest angle or position. | `dInfinity`: no stop | as dParamLoStop |
| dParamVel | Target velocity of the motor: angular for rotation axes, linear for sliding axes. | 0 | every joint with a motor: the joints above, the linear motor and plane 2D |
| dParamFMax | Largest force (sliding axis) or torque (rotation axis) the motor may use. 0 turns the motor off. Negative values are ignored. | 0 | as dParamVel |
| dParamFudgeFactor | Scale of the motor force while a powered axis moves away from a stop, between 0 and 1. Values outside that range are ignored. | 1 | joints with stops |
| dParamBounce | Restitution of the stops, from 0 (no bounce) to 1. | 0 | joints with stops |
| dParamCFM | On joints with motors: the CFM of the motor while it is not at a stop. On ball, fixed, double ball, double hinge and transmission joints: the CFM of the joint's own constraint. | world CFM | every joint type except contact |
| dParamStopERP | ERP of the stops: how much of an overshoot is corrected per step. | world ERP | joints with stops |
| dParamStopCFM | CFM of the stops. With dParamStopERP it makes soft, springy stops. | world CFM | joints with stops |
| dParamSuspensionERP | ERP of the hinge-2 anchor along axis 1 (the suspension). | world ERP | hinge-2 |
| dParamSuspensionCFM | CFM of the hinge-2 anchor along axis 1. | world CFM | hinge-2 |
| dParamERP | ERP of the joint's own constraint. | world ERP | ball, fixed, double ball, double hinge, transmission |
| dParamLoVel, dParamHiVel | Declared in the enumeration, not used by any joint. | | none |

The defaults marked "world ERP" and "world CFM" are copied from the world (see dWorldSetERP() and dWorldSetCFM())
when the joint is created. Changing the world's values later does not change them.

\note This matters most for the ball, fixed, double ball, double hinge and transmission joints, whose constraints
use their own dParamERP and dParamCFM instead of the world's. If you change the world's ERP or CFM, do it before you
create these joints, or set the joint parameters as well. The other joints use the world's current ERP and CFM for
their constraints; only their motor, stop and suspension rows keep the copied values.

### 7.7.2 Motors {#joints_motors}

A motor adds one constraint row along its axis. The row asks for a relative velocity of dParamVel between the two
bodies along that axis, and may use up to dParamFMax of force or torque to get it. If that is enough, the axis
reaches the target velocity within the step; if not, the motor applies its full strength and the axis lags behind.
Because the motor is part of the constraint solution rather than an external force, it stays stable with a large
dParamFMax, where an explicit force of the same size could overshoot and oscillate.

Some ways to use a motor:

- **Velocity control.** Set dParamFMax to the strength of the actuator and update dParamVel before each step. To
  reach a target angle, make the velocity proportional to the remaining error, as
  [demo_buggy.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_buggy.cpp) does for its steering.
- **Friction or a brake.** dParamVel 0 with a small dParamFMax resists any motion of the axis with up to that force,
  like friction in a bearing. [demo_motor.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_motor.cpp)
  uses angular and linear motors this way.
- **Locking an axis.** Setting both stops to the same value locks the axis more reliably than a zero-velocity motor
  with an enormous force.

dParamCFM makes the motor row soft: with a positive value the motor no longer insists on the exact velocity, and
behaves more like a viscous coupling.

### 7.7.3 Stops {#joints_stops}

When the angle or position of an axis passes dParamLoStop or dParamHiStop, the joint adds a one-sided constraint
row that pushes the axis back into its range but never pulls it. The stop works like any other constraint:
dParamStopERP sets what fraction of the overshoot is removed in each step, and dParamStopCFM lets the stop give way,
so together they model a spring and damper (see [ERP](@ref concepts_erp) and [CFM](@ref concepts_cfm)). dParamBounce
makes the axis rebound: an axis that hits a stop at speed \f$v\f$ leaves it at up to \f$\textrm{bounce} \cdot v\f$.

- If both stops are equal, the axis is locked at that value: the row becomes two-sided and the motor is ignored.
- If the high stop is below the low stop, both are ignored, except on the angular motor.
- Rotational stops are compared with angles in the range \f$-\pi\f$ to \f$\pi\f$, so a stop outside it is never
  reached and you can't limit a hinge to more than one turn. An axis that turns fast can also cross the wrap from
  \f$\pi\f$ to \f$-\pi\f$ in one step and skip past a stop placed close to it.

While a powered axis rests against a stop, the stop row takes over and the motor is applied as an explicit force of
dParamFMax instead: in full when it pushes into the stop, scaled by dParamFudgeFactor when it pulls away from it. The
scaling exists because, without it, an axis leaving a stop receives the whole motor force at once and visibly jumps.
Lower the fudge factor if you see that jump; set it too low and the motor can no longer pull the axis off the stop.
On a soft stop, a powered axis that pushes into the stop compresses it further, under the full motor force.

### 7.7.4 Second and third axes {#joints_param_groups}

Joints with more than one axis use the same parameter names with a suffix: dParamLoStop2, dParamVel2 and so on for
the second axis, dParamLoStop3, dParamVel3 for the third. The constants are spaced by dParamGroup, so
`dParamVel2 == dParamVel + dParamGroup` and `dParamVel3 == dParamVel + 2 * dParamGroup`. dParamGroup1, dParamGroup2
and dParamGroup3 are the first value of each group, which lets you write `dParamGroup2 | dParamFMax` for dParamFMax2;
dParamsInGroup is the number of parameters in a group.

| Joint | No suffix | Suffix 2 | Suffix 3 |
|---|---|---|---|
| Hinge, slider | the joint's axis | | |
| Universal | axis 1 | axis 2 | |
| Hinge-2 | axis 1: stops, motor and suspension | axis 2: motor only | |
| PR | sliding axis (axis 1) | rotation axis (axis 2) | |
| PU | universal axis 1 | universal axis 2 | sliding axis |
| Piston | sliding along the axis | rotation about the axis | |
| Angular motor | axis 0 | axis 1 | axis 2 |
| Linear motor | axis 0, motor only | axis 1, motor only | axis 2, motor only |
| Plane 2D | motor only, with one function per axis: dJointSetPlane2DXParam(), dJointSetPlane2DYParam(), dJointSetPlane2DAngleParam() | | |

Parameters with a suffix that a joint doesn't have are ignored.

## 7.8 Applying torques and forces through a joint {#joints_add_forces}

Instead of a motor, you can apply a torque or force along a joint's axis yourself:

| Function | Applies |
|---|---|
| dJointAddHingeTorque() | a torque about the hinge axis |
| dJointAddSliderForce() | a force along the slider axis |
| dJointAddUniversalTorques() | a torque about each of the two axes |
| dJointAddHinge2Torques() | a torque about each of the two axes |
| dJointAddPRTorque() | a torque about the rotation axis |
| dJointAddPUTorques() | a torque about each of the two universal axes |
| dJointAddPistonForce() | a force along the axis |
| dJointAddAMotorTorques() | a torque about each motor axis; values beyond the number of axes are ignored |

Each of them computes the joint's current axes in world coordinates and calls dBodyAddTorque() or dBodyAddForce():
the given value on body 1, the opposite on body 2, and nothing on the static environment. A positive torque turns
body 1 counterclockwise about the axis relative to body 2. The slider and piston versions also add a pair of
compensating torques when two bodies are connected, so that the force acts along the joint's axis instead of making
the pair spin. The other joints have no such function; use the body functions directly.

Like any force added to a body, these are accumulated and cleared after every step, so call them before each step
for as long as the force should act. They are not part of the [joint feedback](@ref joints_feedback).

Choose between the two approaches by what you know. A motor is the right tool when you want a velocity and know how
strong the actuator is. A direct torque is right when you know the torque itself: an engine's torque curve, a spring
you compute yourself, a controller whose output is a torque. Direct torques are explicit forces that the solver
doesn't anticipate, so a large torque on a light body, or a stiff spring computed this way, can make the simulation
unstable where a motor of the same strength would not.

## 7.9 Ball and socket {#joints_ball}

\image html joint_ball.svg "Ball and socket joint"

A ball and socket joint keeps one point of body 1 and one point of body 2 together, at the anchor. The bodies can
turn freely about it in every direction, like a shoulder or a trailer hitch. It removes the three translational
degrees of freedom.

- dJointSetBallAnchor() sets the anchor, in world coordinates. dJointGetBallAnchor() and dJointGetBallAnchor2()
  return it as attached to body 1 and to body 2; any difference between the two is joint error.
- dJointSetBallAnchor2() sets the anchor on the second side only, without touching the first: the point is given in
  the second body's own frame, or in world coordinates when the second side is the static environment. It lets the
  two anchors differ, so the joint starts out with an error for the solver to remove. You rarely need it.

The joint has no axis, no stops and no motor. Its parameters, set with dJointSetBallParam() and read with
dJointGetBallParam(), are dParamERP and dParamCFM, which the joint uses instead of the world's ERP and CFM. To limit
or drive the rotation, add an [angular motor](@ref joints_amotor) between the same bodies.

[demo_chain1.c](https://github.com/odedevs/ode/blob/master/ode/demo/demo_chain1.c) builds a chain of bodies linked
by ball joints.

## 7.10 Hinge {#joints_hinge}

\image html joint_hinge.svg "Hinge joint"

A hinge lets two bodies turn about one shared axis through the anchor, like a door on its hinges or a wheel on its
axle. It removes five degrees of freedom: the three translations at the anchor and the two rotations perpendicular
to the axis.

Geometry:

- dJointSetHingeAnchor() and dJointSetHingeAxis() set the anchor and the axis. Each of them makes the current pose
  the zero angle.
- dJointSetHingeAxisOffset() sets the axis and declares that the current pose is at the given angle, as if body 1
  had already turned that far about the new axis.
- dJointSetHingeAnchorDelta() is for a hinge that holds a body to the static environment: it sets the body's side of
  the anchor at the given point and the environment's side at that point plus the given vector, so the joint pulls
  the body by that vector. With two bodies the vector is ignored.

State:

- dJointGetHingeAnchor(), dJointGetHingeAnchor2() and dJointGetHingeAxis() return the geometry.
- dJointGetHingeAngle() returns the angle of body 1 relative to body 2 about the axis, between \f$-\pi\f$ and
  \f$\pi\f$, and dJointGetHingeAngleRate() its rate. If the hinge holds a body to the static environment, see
  [the notes on attachment order](@ref joints_static).

The hinge has one axis of [stops and motor](@ref joints_params), set with dJointSetHingeParam() and read with
dJointGetHingeParam(), using the parameters without a suffix. dJointAddHingeTorque() applies a torque about the axis
(see [Applying torques and forces](@ref joints_add_forces)).

[demo_hinge.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_hinge.cpp) shows a hinge between two
bodies.

## 7.11 Slider {#joints_slider}

\image html joint_slider.svg "Slider joint"

A slider, or prismatic joint, lets two bodies slide along one axis without turning relative to each other, like a
drawer or a telescope. It removes five degrees of freedom: the three rotations and the two translations
perpendicular to the axis.

The slider has no anchor. When you set the axis, the joint records where body 1's center of mass is relative to body
2; from then on body 1's center stays on the line through that point along the axis.

- dJointSetSliderAxis() sets the axis and makes the current pose position zero. dJointGetSliderAxis() returns it.
- dJointSetSliderAxisDelta() is for a slider that holds a body to the static environment: it moves the joint's
  reference point from the body's current position by the given vector, so the body is pulled onto the line through
  that point, and positions are measured from it. With two bodies the vector is ignored.
- dJointGetSliderPosition() returns the displacement of body 1 relative to body 2 along the axis, positive when body 1
  has moved in the direction of the axis. dJointGetSliderPositionRate() returns its rate.

The slider has one axis of [stops and motor](@ref joints_params), set with dJointSetSliderParam() and read with
dJointGetSliderParam(). The stops are positions, in your length unit; dParamVel is a linear velocity and dParamFMax a
force. The motor force acts along the axis through the point midway between the two bodies' centers, so it doesn't
make the pair spin. dJointAddSliderForce() applies a force along the axis.

[demo_slider.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_slider.cpp) shows a slider between two
bodies.

## 7.12 Universal {#joints_universal}

\image html joint_universal.svg "Universal joint"

A universal joint, or Cardan joint, connects two bodies at an anchor and lets them turn about two perpendicular axes:
axis 1 is fixed in body 1 and axis 2 in body 2. It is the coupling found on drive shafts: body 1 can't turn about the
direction perpendicular to both axes relative to body 2. It removes four degrees of freedom: the three translations
at the anchor and that one rotation.

The two axes should be perpendicular. If they aren't, the joint's error correction turns the bodies until they are.
It constrains the bodies the same way as a [hinge-2](@ref joints_hinge2) whose axes are perpendicular and whose
suspension is rigid.

Geometry:

- dJointSetUniversalAnchor(), dJointSetUniversalAxis1() and dJointSetUniversalAxis2() set the anchor and the axes.
  Each of them makes the current pose zero for both angles.
- dJointSetUniversalAxis1Offset() and dJointSetUniversalAxis2Offset() set one axis and declare the two angles of the
  current pose.

State:

- dJointGetUniversalAnchor(), dJointGetUniversalAnchor2(), dJointGetUniversalAxis1() and dJointGetUniversalAxis2()
  return the geometry.
- dJointGetUniversalAngle1() and dJointGetUniversalAngle2() return the rotation about axis 1 and about axis 2, each
  between \f$-\pi\f$ and \f$\pi\f$, with the same sign convention as their rates, dJointGetUniversalAngle1Rate() and
  dJointGetUniversalAngle2Rate(). dJointGetUniversalAngles() returns both angles in one call, which costs less than
  two separate calls.

The universal joint has two axes of [stops and motors](@ref joints_params): the parameters without a suffix act on
axis 1, those with suffix 2 on axis 2. Set them with dJointSetUniversalParam() and read them with
dJointGetUniversalParam(). dJointAddUniversalTorques() applies a torque about each axis.

## 7.13 Hinge-2 {#joints_hinge2}

\image html joint_hinge2.svg "Hinge-2 joint"

A hinge-2 joint is two hinges in series, meeting at the anchor: body 2 turns about axis 2, which is fixed in body 2,
and that assembly turns relative to body 1 about axis 1, which is fixed in body 1. Its model use is the steered
wheel of a car: body 1 is the chassis, axis 1 the steering axis, body 2 the wheel and axis 2 its axle. The joint can
also act as a suspension, letting the anchor move along axis 1 like a spring and damper.

It removes four degrees of freedom: the three translations at the anchor (one of them softened by the suspension)
and the rotation that would change the angle between the two axes. The axes don't need to be perpendicular: the
joint keeps the angle they had when you set them. They must not be parallel.

A hinge-2 joint needs two bodies.

Geometry:

- dJointSetHinge2Anchor() sets the anchor.
- dJointSetHinge2Axes() sets both axes at once. Each argument is a pointer to three dReal values; pass `NULL` for an
  axis you want to keep. Setting both in one call avoids an intermediate state where the new axis 1 is parallel to
  the old axis 2. dJointSetHinge2Axis1() and dJointSetHinge2Axis2() are deprecated in its favor.
- Setting the anchor or the axes makes the current pose zero for both angles.

State:

- dJointGetHinge2Anchor(), dJointGetHinge2Anchor2(), dJointGetHinge2Axis1() and dJointGetHinge2Axis2() return the
  geometry.
- dJointGetHinge2Angle1() returns the angle about axis 1 (the steering angle), between \f$-\pi\f$ and \f$\pi\f$, and
  dJointGetHinge2Angle1Rate() its rate. Both measure body 1 relative to body 2.
- dJointGetHinge2Angle2() returns the angle about axis 2 (the wheel's rotation), between \f$-\pi\f$ and \f$\pi\f$, and
  dJointGetHinge2Angle2Rate() its rate.

\note dJointGetHinge2Angle2() and dJointGetHinge2Angle2Rate() use opposite signs: the angle measures body 2 relative
to body 1, the rate and the axis-2 motor measure body 1 relative to body 2. A positive dParamVel2 makes the rate
positive and the angle decrease.

Parameters, set with dJointSetHinge2Param() and read with dJointGetHinge2Param():

- Without a suffix: [stops and motor](@ref joints_params) for axis 1, plus dParamSuspensionERP and
  dParamSuspensionCFM. These two replace the world's ERP and CFM for the part of the anchor constraint that lies
  along axis 1. A positive suspension CFM lets the anchor move along axis 1 under load, and the pair behaves as a
  spring and damper (see [ERP](@ref concepts_erp) and [CFM](@ref concepts_cfm) for how to compute them from a spring
  constant and a damping coefficient).
- With suffix 2: the motor of axis 2. Axis 2 has no stops: the stop parameters of axis 2 are stored but have no
  effect.

To keep a wheel from steering, set both stops of axis 1 to 0. dJointAddHinge2Torques() applies a torque about each
axis.

[demo_buggy.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_buggy.cpp) builds a three-wheeled car with
hinge-2 joints, steering the front wheel with a motor on axis 1 and driving it with the motor of axis 2.

## 7.14 Prismatic-rotoide (PR) {#joints_pr}

\image html joint_pr.svg "Prismatic-rotoide (PR) joint"

A PR joint puts a slider and a hinge in series. The anchor is where the hinge sits on body 2: body 2 turns about the
rotation axis (axis 2) at the anchor, and the anchor slides relative to body 1 along the prismatic axis (axis 1),
which is fixed in body 1. The two axes must be perpendicular. The joint removes four degrees of freedom: the two
rotations perpendicular to the rotation axis, and the two translations perpendicular to the prismatic axis.

Geometry:

- dJointSetPRAnchor() sets the anchor and makes the current pose position zero.
- dJointSetPRAxis1() sets the prismatic axis and dJointSetPRAxis2() the rotation axis. Each makes the current pose
  angle zero.

State:

- dJointGetPRAnchor() returns the anchor as attached to body 2. dJointGetPRAxis1() and dJointGetPRAxis2() return the
  axes.
- dJointGetPRPosition() returns the displacement of body 1 relative to body 2 along the prismatic axis, and
  dJointGetPRPositionRate() its rate.
- dJointGetPRAngle() returns the angle of body 1 relative to body 2 about the rotation axis, between \f$-\pi\f$ and
  \f$\pi\f$, and dJointGetPRAngleRate() its rate.

The parameters without a suffix are the [stops and motor](@ref joints_params) of the prismatic axis, those with
suffix 2 of the rotation axis. Set them with dJointSetPRParam() and read them with dJointGetPRParam().
dJointAddPRTorque() applies a torque about the rotation axis.

[demo_jointPR.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_jointPR.cpp) shows a PR joint.

## 7.15 Prismatic-universal (PU) {#joints_pu}

\image html joint_pu.svg "Prismatic-universal (PU) joint"

A PU joint puts a slider and a [universal joint](@ref joints_universal) in series. The anchor is where the universal
joint sits on body 2: body 2 turns about the two universal axes at the anchor, and the anchor slides relative to body
1 along the prismatic axis, which is fixed in body 1. As in the universal joint, axis 1 is fixed in body 1, axis 2 in
body 2, and the two are kept perpendicular; the prismatic axis must be perpendicular to axis 1. The joint removes
three degrees of freedom: the two translations perpendicular to the prismatic axis, and the rotation perpendicular to
both universal axes.

Geometry:

- dJointSetPUAnchor() sets the anchor. dJointSetPUAnchorOffset() sets it and declares the position of the current
  pose: afterwards dJointGetPUPosition() reports the component of the given vector along the prismatic axis.
  dJointSetPUAnchorDelta() is deprecated.
- dJointSetPUAxis1() and dJointSetPUAxis2() set the universal axes. dJointSetPUAxis3() sets the prismatic axis;
  dJointSetPUAxisP() is another name for it.
- Setting the anchor makes the current pose zero for the position and both angles; setting an axis does it for the
  angles.

State:

- dJointGetPUAnchor() returns the anchor as attached to body 2. dJointGetPUAxis1(), dJointGetPUAxis2() and
  dJointGetPUAxis3() (or dJointGetPUAxisP()) return the axes.
- dJointGetPUPosition() returns the displacement of body 1 relative to body 2 along the prismatic axis, and
  dJointGetPUPositionRate() its rate.
- dJointGetPUAngle1() and dJointGetPUAngle2() return the angles about the universal axes, between \f$-\pi\f$ and
  \f$\pi\f$, and dJointGetPUAngle1Rate() and dJointGetPUAngle2Rate() their rates. dJointGetPUAngles() returns both
  angles in one call.

The PU joint has three axes of [stops and motors](@ref joints_params): no suffix for universal axis 1, suffix 2 for
universal axis 2, and suffix 3 for the prismatic axis. Set them with dJointSetPUParam() and read them with
dJointGetPUParam(). dJointAddPUTorques() applies a torque about each universal axis.

[demo_jointPU.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_jointPU.cpp) shows a PU joint.

## 7.16 Piston {#joints_piston}

\image html joint_piston.svg "Piston joint"

A piston joint, or cylindrical joint, lets two bodies slide along one axis and turn about that same axis, like a
piston in its cylinder or a telescopic shaft. It removes four degrees of freedom: the two translations and the two
rotations perpendicular to the axis.

Geometry:

- dJointSetPistonAnchor() sets a point on the axis and makes the current pose zero for both the position and the
  angle. dJointSetPistonAnchorOffset() sets it and declares the position of the current pose: afterwards
  dJointGetPistonPosition() reports the component of the given vector along the axis.
- dJointSetPistonAxis() sets the axis and makes the current pose angle zero. dJointSetPistonAxisDelta() is
  deprecated.

State:

- dJointGetPistonAnchor() and dJointGetPistonAnchor2() return the anchor as attached to body 1 and to body 2. Because
  the bodies slide along the axis, the two points coincide only in the directions perpendicular to it; along the
  axis they are apart by the joint's position. dJointGetPistonAxis() returns the axis.
- dJointGetPistonPosition() returns the displacement of body 1 relative to body 2 along the axis, and
  dJointGetPistonPositionRate() its rate.
- dJointGetPistonAngle() returns the angle of body 1 relative to body 2 about the axis, between \f$-\pi\f$ and
  \f$\pi\f$, and dJointGetPistonAngleRate() its rate.

The parameters without a suffix are the [stops and motor](@ref joints_params) of the sliding motion, those with
suffix 2 of the rotation. Set them with dJointSetPistonParam() and read them with dJointGetPistonParam().
dJointAddPistonForce() applies a force along the axis.

[demo_piston.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_piston.cpp) shows a piston joint.

## 7.17 Fixed {#joints_fixed}

\image html joint_fixed.svg "Fixed joint"

A fixed joint keeps two bodies, or a body and the static environment, at a constant relative position and
orientation. It removes all six degrees of freedom.

After attaching the joint, call dJointSetFixed(): it records the current relative position and orientation of the
bodies as the ones to keep. dJointAttach() doesn't do this for you, so call dJointSetFixed() again after every
attach.

The joint's parameters, set with dJointSetFixedParam() and read with dJointGetFixedParam(), are dParamERP and
dParamCFM. They apply to the position part of the constraint; the orientation part uses the world's ERP and CFM.

A fixed joint is a constraint like any other: it costs solver time and gives way a little under load. If two parts
never need to come apart, one body carrying several geoms is cheaper and perfectly rigid. Use a fixed joint when the
connection must be made or broken while the simulation runs. To make an object that never moves, give it a geom
without a body (see [geoms](@ref collision_geoms)).

## 7.18 Contact {#joints_contact}

\image html joint_contact.svg "Contact joint"

A contact joint keeps two touching bodies from moving into each other at one contact point, and applies friction
there. Your collision callback creates one for each contact point that dCollide() reports (see
[collision handling](@ref concepts_collision_handling)).

dJointCreateContact() takes a dContact, which combines:

- `geom`, the dContactGeom that dCollide() filled in: position, normal, depth and the two geoms (see
  [contact points](@ref collision_contact_points));
- `surface`, the dSurfaceParameters you choose: friction, bounce, softness and the other contact properties (see
  [contact surface parameters](@ref collision_surface));
- `fdir1`, the first friction direction, used when `surface.mode` includes dContactFDir1.

The joint copies the dContact when it is created, so you can reuse the structure for the next contact. A contact
joint has no other functions: to change a contact, create a new joint.

Attach the joint to the bodies of the two geoms, in the same order as the geoms in the contact: the body of
`geom.g1` first, then the body of `geom.g2`, each found with dGeomGetBody(). The order matters because the contact
normal points into the first geom's body. Either body can be 0, for a geom
that has no body; the joint corrects the normal's direction itself when the first one is 0.

What the joint constrains:

- **Along the normal**, the bodies may separate but not approach. The joint can push them apart but never pull them
  together; dContactInelastic in the surface mode allows a limited pull, for inelastic collisions. Penetration is
  corrected with the world's ERP and CFM, or the surface's own values with dContactSoftERP and dContactSoftCFM. The
  world's maximum correcting velocity and surface layer (see [contact parameters](@ref world_contact_params)) limit
  that correction. With dContactBounce the bodies rebound.
- **Along the surface**, friction resists sliding with up to two constraint rows, one per friction direction, whose
  force is bounded by `mu` (see [friction](@ref concepts_friction)).
- **About the contact point**, rolling and spinning friction add up to three more rows when the surface mode
  includes dContactRolling.

Contact joints are usually created in a joint group that you empty after each step. You can set
[feedback](@ref joints_feedback) on them to measure contact forces.

## 7.19 Angular motor {#joints_amotor}

\image html joint_amotor.svg "Angular motor"

An angular motor (AMotor) controls the relative rotation of two bodies about up to three axes. It constrains
nothing by itself: it only adds the [motor and stop](@ref joints_params) rows of its axes. Its main use is alongside
a [ball and socket](@ref joints_ball) joint between the same bodies, to give that joint motors and a range of motion,
as in a shoulder or a hip. Attached to one body, it drives or limits that body's rotation relative to the world.

### 7.19.1 Axes {#joints_amotor_axes}

- dJointSetAMotorNumAxes() sets how many axes the motor controls, from 0 to 3. A new angular motor has none and does
  nothing until you set them. dJointGetAMotorNumAxes() returns the number.
- dJointSetAMotorAxis() sets axis 0, 1 or 2. Its `rel` argument says what the axis is fixed to: 0 for the world, 1
  for body 1, 2 for body 2. You always give the direction in world coordinates; for `rel` 1 or 2 it is converted
  into the body's frame at the time of the call, so attach the motor first. dJointGetAMotorAxis() returns an axis in
  world coordinates and dJointGetAMotorAxisRel() its `rel` value.

The parameters without a suffix belong to axis 0, those with suffix 2 to axis 1 and those with suffix 3 to axis 2.
Set them with dJointSetAMotorParam() and read them with dJointGetAMotorParam(). dJointAddAMotorTorques() applies a
torque about each axis.

### 7.19.2 Modes {#joints_amotor_modes}

dJointSetAMotorMode() selects how the motor treats its axes, and dJointGetAMotorMode() returns the mode.

**dAMotorUser**, the default, uses the axes exactly as you set them. The motors work without further help, but the
motor has no way to measure the angle about an arbitrary axis, so stops need your help: before each step, compute the
current angle about each axis that has stops and pass it to dJointSetAMotorAngle(). dJointGetAMotorAngle() returns
the value you passed. dJointGetAMotorAngleRate() returns the relative angular velocity of body 1 with respect to body
2 about the axis, computed from the bodies.

**dAMotorEuler** computes the angles itself, as Euler angles. Set it up in this order: attach the motor, select the
mode, then set axis 0 fixed to body 1 (`rel` 1) and axis 2 fixed to body 2 (`rel` 2), perpendicular to each other.
Axis 1 is computed at each step, perpendicular to the other two, and the motor always has three axes in this mode.
The pose in which you last set the mode or an axis is the one where all three angles are zero.

- Angles 0 and 2 range from \f$-\pi\f$ to \f$\pi\f$. Angle 1 ranges from \f$-\pi/2\f$ to \f$\pi/2\f$: when it reaches
  either end, axes 0 and 2 line up (gimbal lock) and angles 0 and 2 are no longer defined. Keep the stops of axis 1
  well inside that range.
- The motor of axis 0 acts about the direction perpendicular to axes 1 and 2, and the motor of axis 2 about the
  direction perpendicular to axes 0 and 1, so that each motor changes only its own angle. In this mode
  dJointGetAMotorAxis() returns those directions for axes 0 and 2, which are not unit length in general, and
  dJointGetAMotorAngleRate() returns the relative angular velocity about them.
- The angles are computed at the start of each step, from the pose the bodies have then. dJointGetAMotorAngle()
  therefore returns the angles from the start of the last step, one step behind the bodies, and 0 before the first
  step.

[demo_motor.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_motor.cpp) uses angular and linear motors
with zero velocity and a small force as rotational and sliding friction.

## 7.20 Linear motor {#joints_lmotor}

\image html joint_lmotor.svg "Linear motor with its axes fixed to the world"

A linear motor (LMotor) controls the relative linear velocity of two bodies, or of one body relative to the world,
along up to three axes. Like the angular motor it constrains nothing by itself. It has motors only: the stop
parameters have no effect.

- dJointSetLMotorNumAxes() sets the number of axes, from 0 to 3; a new linear motor has none.
  dJointGetLMotorNumAxes() returns it.
- dJointSetLMotorAxis() sets axis 0, 1 or 2, with the same `rel` argument as the angular motor: 0 for the world, 1
  for body 1, 2 for body 2. A `rel` of 2 on a motor without a second body is treated as 1.
- dJointGetLMotorAxis() returns the axis as the motor stores it: in world coordinates when it is fixed to the world,
  but in the body's own frame when it is fixed to a body.

The parameters without a suffix belong to axis 0, those with suffix 2 to axis 1 and those with suffix 3 to axis 2;
only dParamVel, dParamFMax and dParamCFM have an effect. Set them with dJointSetLMotorParam() and read them with
dJointGetLMotorParam(). The motor force acts through the body's center of mass, or, with two bodies, along a line
through the point midway between their centers. There is no function to add a force through a linear motor: use
dBodyAddForce().

A linear motor attached to one body with axes fixed to the world is a convenient way to move a body at a controlled
velocity, for example a character or a platform, while it still reacts to collisions within the motor's force.

## 7.21 Plane 2D {#joints_plane2d}

\image html joint_plane2d.svg "Plane-2D joints, one per body"

A plane-2D joint confines a body to the world's XY plane: it keeps the body's z coordinate at 0 and prevents it from
rotating about the X and Y axes. The body keeps three degrees of freedom: translation along X and Y, and rotation
about Z. Use it to build 2D simulations with ODE, one joint per body, attached with dJointAttach(joint, body, 0).
The plane is always z = 0 in world coordinates.

The joint has three motors: along the world X axis, along the world Y axis, and about the world Z axis. Set their
parameters with dJointSetPlane2DXParam(), dJointSetPlane2DYParam() and dJointSetPlane2DAngleParam(). Only dParamVel,
dParamFMax and dParamCFM have an effect; there are no stops and no functions to read the parameters back.

The joint corrects drift of the body's z coordinate, but it constrains rotation only through the angular velocity:
it keeps the rotation rate about X and Y at zero, but doesn't undo a tilt that is already there. Tilt can come from
rounding errors, from collisions, or from setting the body's rotation yourself, and nothing removes it. If your
bodies must stay flat, remove the tilt after each step:

```c
/* Call after each step for every body held by a plane-2D joint. */
static void keep_flat(dBodyID body)
{
    const dReal *q = dBodyGetQuaternion(body);   /* (w, x, y, z) */
    const dReal *w = dBodyGetAngularVel(body);
    dQuaternion flat;

    /* Keep only the rotation about the z axis: drop the x and y parts of the
       quaternion and scale the rest back to unit length. */
    flat[0] = q[0];
    flat[1] = 0;
    flat[2] = 0;
    flat[3] = q[3];
    if (!dSafeNormalize4(flat)) {
        flat[0] = 1;  /* upside down: no rotation about z to keep */
    }
    dBodySetQuaternion(body, flat);

    /* The joint keeps these near zero; clear what the solver left over. */
    dBodySetAngularVel(body, 0, 0, w[2]);
}
```

Dropping the x and y components of the orientation quaternion leaves the part of the rotation that is about the Z
axis. The z coordinate and the linear velocity along Z need no correction, since the joint handles them.

[demo_plane2d.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_plane2d.cpp) moves a set of bodies in the
plane with the joint's motors.

## 7.22 Double ball {#joints_dball}

\image html joint_dball.svg "Double ball joint"

A double ball joint keeps two points, one on each body, at a constant distance. It behaves like a massless rigid rod
with a ball joint at each end, and removes one degree of freedom. Modeling the rod as a body of its own would take
that extra body and two ball joints (six constraint rows instead of one), and a light, thin body is hard to simulate
well.

- dJointSetDBallAnchor1() and dJointSetDBallAnchor2() set the two points, in world coordinates. Each call also sets
  the distance to keep to the current distance between the points. dJointGetDBallAnchor1() and
  dJointGetDBallAnchor2() return them.
- dJointSetDBallDistance() sets the distance explicitly; it must not be negative. dJointGetDBallDistance() returns it.

The parameters, set with dJointSetDBallParam() and read with dJointGetDBallParam(), are dParamERP and dParamCFM. A
positive CFM turns the rod into a spring (see [CFM](@ref concepts_cfm)).

[demo_dball.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_dball.cpp) shows double ball joints.

## 7.23 Double hinge {#joints_dhinge}

\image html joint_dhinge.svg "Double hinge joint"

A double hinge joint is the hinge counterpart of the double ball: two hinges with parallel axes, one on each body,
joined by a massless rigid rod. It keeps the two anchors at a constant distance, keeps the axes of the two bodies
parallel, and keeps both anchors in the same plane perpendicular to the axis. It removes four degrees of freedom; the
two that remain are rotations about the axis direction, one at each anchor.

- dJointSetDHingeAxis() sets the axis and dJointGetDHingeAxis() returns it.
- dJointSetDHingeAnchor1() and dJointSetDHingeAnchor2() set the anchors, in world coordinates, and set the distance
  to the current distance between them. dJointGetDHingeAnchor1(), dJointGetDHingeAnchor2() and
  dJointGetDHingeDistance() return them.

The parameters, set with dJointSetDHingeParam() and read with dJointGetDHingeParam(), are dParamERP, which applies to
the whole joint, and dParamCFM, which applies to the distance constraint only.

[demo_dhinge.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_dhinge.cpp) shows double hinge joints.

## 7.24 Transmission {#joints_transmission}

\image html joint_transmission.svg "Transmission joint with parallel axes, and a hinge holding each gear"

A transmission joint couples the rotation of two wheels, as meshing gears or a chain do: it keeps the velocities of
the two wheels' contact points equal along the direction of the mesh. It removes one degree of freedom. It doesn't
hold the wheels in place: give each wheel its own hinge, to the static environment or to another body. A
transmission joint needs two bodies.

Select the mode first with dJointSetTransmissionMode(), because the geometry functions that are valid depend on it
(dJointGetTransmissionMode() returns it):

- **dTransmissionParallelAxes**, the default: gears on parallel axes, which turn in opposite directions.
- **dTransmissionIntersectingAxes**: bevel gears, whose axes intersect.
- **dTransmissionChainDrive**: two sprockets and a chain, which turn in the same direction.

Geometry:

- dJointSetTransmissionAnchor1() and dJointSetTransmissionAnchor2() set the centers of the wheels, in world
  coordinates.
- dJointSetTransmissionAxis() sets the common axis of both wheels in the parallel and chain modes.
  dJointSetTransmissionAxis1() and dJointSetTransmissionAxis2() set each wheel's axis in the intersecting mode.
- dJointSetTransmissionRatio() sets the ratio in the parallel mode: the second wheel turns `ratio` times as fast as
  the first. The joint places the contact point between the centers so that the radius of the first wheel is `ratio`
  times the radius of the second. In the intersecting mode the wheels touch on the line where their planes meet,
  and the ratio follows from the distances of the centers to that line; in the chain mode it follows from the radii.
- dJointSetTransmissionRadius1() and dJointSetTransmissionRadius2() set the sprocket radii in the chain mode.
- dJointSetTransmissionBacklash() sets the clearance between the teeth, in length units: the distance the contact
  point can travel before the wheels engage. For a wheel of radius \f$r\f$, a backlash \f$b\f$ is \f$b / r\f$ radians
  of free play. With a backlash the joint only pushes, in the direction in which the teeth are engaged.

The joint computes the contact points, the radii and its reference angles at the first step after you change the
geometry, and resets the angles to zero then. These getters therefore return values from the last step:

- dJointGetTransmissionRatio(), dJointGetTransmissionRadius1() and dJointGetTransmissionRadius2();
- dJointGetTransmissionAngle1() and dJointGetTransmissionAngle2(): the angle the contact point has traveled around
  each wheel since the geometry was set, accumulated over turns rather than wrapped to \f$\pm\pi\f$;
- dJointGetTransmissionContactPoint1() and dJointGetTransmissionContactPoint2(): the contact point on each wheel, in
  world coordinates.

dJointGetTransmissionAnchor1(), dJointGetTransmissionAnchor2(), dJointGetTransmissionAxis1(),
dJointGetTransmissionAxis2() and, in the parallel mode, dJointGetTransmissionAxis() return the geometry. The
parameters, set with dJointSetTransmissionParam() and read with dJointGetTransmissionParam(), are dParamERP and
dParamCFM.

[demo_transmission.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_transmission.cpp) shows the three
modes, with and without backlash.
