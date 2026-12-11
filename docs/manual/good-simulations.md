# 10 Making good simulations {#manual_good_simulations}

This chapter collects practical advice for simulations that are accurate enough, fast enough and stable. Each piece of
advice comes with the reason behind it, so that you can judge when it applies to your simulation. Most of the
reasons go back to the ideas in [the concepts chapter](@ref manual_concepts), especially
[integration](@ref concepts_integration), [ERP](@ref concepts_erp) and [CFM](@ref concepts_cfm).

## 10.1 Integrator accuracy and stability {#good_integrator}

ODE's integrator is first order. In each step it computes new velocities, then moves the bodies with them in a
straight line. The error over a fixed stretch of simulated time is roughly proportional to the step size: halving
the step roughly halves the error. ODE isn't meant for high accuracy over long simulated times, such as orbits that
must close; it's meant to be robust and fast for systems of many contacting and jointed bodies.

The integrator is semi-implicit, and the two halves behave differently:

- Constraint forces, including those of motors, stops and contacts, are computed implicitly, for the end of the
  step. They stay stable even when they are very stiff. The ERP and CFM of a constraint act as a spring with a
  damper (see [the spring-damper equivalent](@ref concepts_spring_damper)), so constraints tend to remove energy
  from the system rather than add it.
- Forces that you add yourself with dBodyAddForce() and the like are computed from the positions and velocities at
  the start of the step and held for the whole step. They are integrated explicitly, with semi-implicit Euler. For a
  spring of stiffness \f$ k \f$ acting on a mass \f$ m \f$, this is stable only if

  \f[ h < 2 \sqrt{\frac{m}{k}} \f]

  and a damping force \f$ -c v \f$ that you apply is stable only if \f$ h c / m < 2 \f$; it keeps the velocity
  from reversing direction in a single step only if \f$ h c / m < 1 \f$. Beyond these limits the simulation gains
  energy in each step and blows up.

So model stiff springs and strong dampers with ERP and CFM, on a joint or a contact, rather than with forces; and
when you must compute forces yourself, keep them soft compared with the masses and the step size.

As for energy: a simulation usually loses energy slowly, through the damping implied by ERP and CFM and the
truncation error of the integrator. It can gain energy from error correction (a joint or contact with a large error
is pulled back with a velocity that stays in the bodies after the step), from explicit forces as described above,
and from setting positions or velocities directly. If a simulation gains energy, look for these sources first.

The gyroscopic torque of a spinning body, the torque that makes a rotating object precess, is also computed
implicitly by default, which keeps fast-spinning, asymmetric bodies from gaining energy. You can turn it off for a
body with dBodySetGyroscopicMode(). That's physically wrong for a freely spinning body, but can help with wheels
that spin fast and must still steer.

## 10.2 The step size {#good_step_size}

Keep the step size fixed. Pass the same value to every call of dWorldStep() or dWorldQuickStep(). Varying it causes
several problems:

- ERP and CFM are defined per step. The same values mean a different spring and damper at a different step size,
  so joints and contacts get stiffer or softer as the step changes. Contacts in particular jitter or sink.
- [Damping](@ref world_damping) removes a fraction of the velocity in each step, so its effect per second depends
  on how many steps you take.
- [Auto-disable](@ref bodies_auto_disable) counts idle steps as well as idle time.
- The accuracy and the stability limits of the previous section depend on the step size. A long step after a
  slow frame can be the one that makes the simulation blow up.
- A simulation whose step follows the frame rate behaves differently on every machine, and can't be replayed.

To decouple the simulation from the display, accumulate the real time that has passed and take as many fixed steps
as fit into it, carrying the remainder over to the next frame. If the program falls far behind, drop time rather
than taking larger steps.

Choose a step small enough for the fastest motion you need to resolve: the stiffest springs you apply as forces,
the fastest moving objects compared with the thinnest geoms they can hit (see
[fast objects](@ref good_fast_objects)), and fast motor or contact dynamics. Smaller steps cost proportionally more
time. [Stepping the world](@ref world_stepping) describes the stepping functions.

## 10.3 Making simulations faster {#good_faster}

- **Use dWorldQuickStep() for large islands.** dWorldStep() needs time roughly proportional to the cube of the
  number of constraint rows in an island, dWorldQuickStep() time proportional to the number of rows times its
  number of iterations. For stacks, piles and other scenes with many contacts, QuickStep is much faster. Keep
  dWorldStep() for small islands and for mechanisms that need accurate forces.
- **Tune the QuickStep iteration count.** The default is 20 iterations (dWorldSetQuickStepNumIterations()). Fewer
  iterations are faster but leave constraints softer, so stacks sag and contacts jitter. More iterations help only
  up to a point, see [making simulations more stable](@ref good_stable). QuickStep can also stop early when the
  forces stop changing, or add extra iterations when they don't settle; see
  dWorldSetQuickStepDynamicIterationParameters().
- **Turn on auto-disable.** Bodies at rest then cost no stepping time; see [islands](@ref concepts_islands) and
  [automatic disabling](@ref bodies_auto_disable). The thresholds trade speed against objects that freeze too early
  in slow motion, such as an object that is slowly tipping over.
- **Skip collisions that don't matter.** Collision detection still runs for the geoms of disabled bodies. If many of
  your bodies sleep, your near callback can return early when neither geom's body is enabled (dBodyIsEnabled()).
  The cost is that a body woken up during a step misses those contacts for that one step. Category and collide
  bits ([collision bits](@ref collision_bits)) filter out pairs of geoms that should never collide before the
  callback is even called.
- **Use an appropriate space.** A simple space tests every pair of geoms, which is fine for a few dozen geoms but
  not for thousands. A hash space, a sweep-and-prune space or a quadtree space avoids most tests between geoms that
  are far apart. Static geometry and groups of geoms that belong together can go into their own spaces, nested in
  the main one. See [spaces](@ref collision_spaces).
- **Generate fewer contact points.** Each contact joint adds one row for the normal and up to two for friction (and
  up to three more for rolling friction). Ask dCollide() for only as many contact points per pair as you need: three
  or four keep a box steady on a surface, and more add rows without adding stability. A frictionless contact
  (`mu` = 0) has a single row. See [contact points](@ref collision_contact_points).
- **Use threads.** ODE can step separate islands in parallel, given a threading implementation, see
  [threading](@ref world_threading). This helps scenes with many independent islands, not one big island.

## 10.4 Making simulations more stable {#good_stable}

An unstable simulation is one where small errors grow instead of dying out: bodies jitter, joints come apart, or
objects fly off. The causes below are the most common, roughly in order of how often they're to blame.

### 10.4.1 Step size {#good_stable_step}

A step that's too long for the fastest dynamics in the scene is the first suspect. Try halving it: if the problem
goes away or changes character, the step size is involved. See [the step size](@ref good_step_size) and
[integrator accuracy and stability](@ref good_integrator).

### 10.4.2 ERP and CFM {#good_stable_erp_cfm}

An ERP close to 1 overcorrects joint errors and adds energy. A CFM of zero, or one too small for the masses in the
scene, leaves the solver with nearly singular equations whenever constraints are redundant. The defaults (ERP 0.2,
CFM \f$ 10^{-5} \f$ in single precision and \f$ 10^{-10} \f$ in double precision) work for many scenes with masses of
the order of 1. If yours is different, see [using CFM for stability](@ref good_cfm).

### 10.4.3 Mass ratios {#good_mass_ratios}

Avoid large mass ratios between bodies that are connected directly, by a joint or a contact: a heavy body hanging
from a light one, or a heavy load resting on a light part. The forces that the light body must pass on are large
compared with its own inertia, so a small error in them changes its velocity a lot. The solver's equations become
poorly conditioned, and QuickStep in particular converges slowly, which shows up as jitter and stretching. The same
applies to a body with a very small inertia tensor about one axis, such as a thin rod. Where you can, keep ratios
between connected bodies moderate, and make light parts heavier than they really are if the result doesn't depend on
their mass.

### 10.4.4 Contacts {#good_stable_contacts}

- A contact that is made in one step and broken in the next makes resting objects jitter. A small surface layer
  (dWorldSetContactSurfaceLayer()) lets bodies settle slightly inside each other, so contacts persist.
- A deep penetration is corrected with a velocity of ERP times the depth divided by the step size, which can throw
  objects apart ("popping"). A maximum correcting velocity (dWorldSetContactMaxCorrectingVel()) limits it. Both
  values default to no effect; see [contact parameters](@ref world_contact_params).
  [demo_boxstack.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_boxstack.cpp) sets them to 0.001 and
  0.1.
- More contact points per pair aren't more stable. Several contacts at nearly the same place, or more of them than
  needed to support an object, are redundant constraints, which make the equations nearly singular. Ask for a small
  number of contact points per pair, and give contacts a little CFM (`soft_cfm` with dContactSoftCFM).
- High friction makes the equations harder to solve, for QuickStep especially. Don't use more friction than the
  scene needs, and consider force-dependent slip (dContactSlip1 and dContactSlip2) for things like tires.

### 10.4.5 Joint chains and loops {#good_chains}

In a long chain of bodies, such as a rope, a ragdoll or a robot arm, forces must travel through many joints, and
joint errors add up along the chain. QuickStep, being iterative, spreads the effect of a force along a chain over
several iterations, so a long chain needs many iterations, or dWorldStep(), to hold together. Closed loops of
joints, and legged creatures that form loops through their contacts with the ground, have redundant constraints,
which need some CFM. Keep chains as short as the model allows, and use stops and motors with moderate forces.

### 10.4.6 Fast objects and thin geoms {#good_fast_objects}

Collision detection only looks at positions at the end of each step. An object that moves farther in one step than
the thickness of what it could hit can pass through it without a contact ever being found ("tunneling"), or be
found so deep inside that it's pushed out on the wrong side. Make sure that in one step no object moves more than a
fraction of the thickness of the thinnest geom it can hit. To get there:

- reduce the step size;
- make walls and floors thicker. A plane (dCreatePlane()) counts everything behind it as inside, so nothing passes
  through it;
- for very fast, small objects such as projectiles, cast a ray (dCreateRay()) along the path covered in each step
  and handle hits yourself.

Fast rotation causes trouble too. An object spinning so fast that it turns a large angle per step is badly
integrated: a maximum angular speed (dBodySetMaxAngularSpeed(), or dWorldSetMaxAngularSpeed() for new bodies) puts
a cap on it. For wheels that must spin fast, finite rotation mode with the wheel's axis
(dBodySetFiniteRotationMode() and dBodySetFiniteRotationAxis()) integrates the rotation about that axis more
accurately.

## 10.5 Using CFM for stability {#good_cfm}

A small positive CFM is the most useful single tool for a simulation that jitters or won't settle. It makes each
constraint a little soft, which does two things:

- it gives a unique solution when constraints are redundant (several contacts supporting one object, closed loops of
  joints), instead of a singular system whose solution jumps between steps;
- it makes the equations better conditioned, so QuickStep converges in fewer iterations.

The cost is that constraints give way a little under load: joints stretch and contacts sink, more so for heavier
bodies.

CFM has units of velocity per force, so a value is only small or large compared with the masses and the step size.
In the equations that the solver works with, a row's CFM is added to a term of roughly \f$ h / m \f$, where \f$ m \f$
is the effective mass that the row moves. The CFM starts to soften the constraint noticeably when it approaches that
term. For example, with a step of 0.01 s, the single-precision default of \f$ 10^{-5} \f$ is negligible for bodies
of 1 kg (\f$ h/m = 10^{-2} \f$) but is about as large as \f$ h/m \f$ for a body of 1000 kg. Using the
[spring-damper equivalent](@ref concepts_spring_damper), it corresponds to a stiffness of
\f$ 2 \times 10^{6} \f$ N/m with the default ERP of 0.2. A 1000 kg body resting on one such contact sinks by about
5 mm, a 1 kg body by about 0.005 mm.

So:

- Scale CFM with the masses. For heavy objects, use a smaller value; for light ones you can afford more.
- Increase CFM, by factors of 10, when a scene jitters, until it settles, then check that joints and contacts are
  still stiff enough.
- Give soft contacts their own value with `soft_cfm` rather than raising the world's CFM for everything.
- Remember that the default differs between single- and double-precision builds, so the same program can behave
  differently in the two. Set the world's CFM explicitly with dWorldSetCFM().

## 10.6 Avoiding singularities {#good_singularities}

Some joints have configurations where the directions they constrain become undefined or nearly parallel to each
other. Near these configurations, the solver gets nearly dependent rows and the joint misbehaves: it jumps, spins or
applies huge forces. Keep the joints well away from them.

- **Hinge-2 joint.** Its constrained rotation is about the cross product of its two axes, so the two axes must
  never be parallel. The joint keeps the angle between them at the value it had when you set the axes
  (dJointSetHinge2Axes()). Set them perpendicular, as for a steering axis and a wheel axle, and they stay that way
  as long as the joint holds.
- **Universal joint.** ODE keeps its two axes perpendicular; set them that way, because parallel axes leave the
  constrained direction undefined. Like a mechanical cardan joint, a universal joint can't pass on rotation about
  the bodies' long axes (for each body, the direction that is perpendicular to both joint axes when both joint
  angles are zero) when it is bent by 90 degrees, that is, when either of its angles reaches \f$ \pm\pi/2 \f$.
  Close to that point, small motions on one side need large speeds and forces on the other. Keep the joint's range
  away from it, for example with stops.
- **Angular motor in Euler mode** (dAMotorEuler). The motor's axis 0 is fixed to the first body and axis 2 to the
  second, and ODE computes axis 1 in each step as the cross product of the other two. When the middle angle, about
  axis 1, approaches \f$ \pm\pi/2 \f$, axes 0 and 2 line up. Axis 1 is then undefined, and the rows that the motor
  adds for axes 0 and 2 become the same row: the gimbal lock of Euler angles. Keep the middle angle well inside
  that range, for example with stops on axis 1 (dParamLoStop2 and dParamHiStop2 set with dJointSetAMotorParam()).

## 10.7 Other advice {#good_other}

- **Choose units that keep values near 1.** ODE has no units, but `dReal` may be a `float`, with only about seven
  significant digits, and several defaults assume moderate values: the world's CFM (see
  [using CFM for stability](@ref good_cfm)) and the auto-disable thresholds of 0.01 for linear and angular speed,
  for example. A scene measured in millimeters and grams, or one with objects of a few micrograms next to objects
  of many tonnes, needs those values adjusted, or different units.
- **Prefer forces and motors to setting velocities.** Setting a body's velocity every step overrides what the
  joints and contacts did in the previous step, and the solver can't take it into account: the body pushes into
  neighbors with whatever force that takes. Apply forces instead, or, better, use a joint motor (dParamVel with a
  force limit dParamFMax). A motor is solved together with the other constraints, so it respects contacts and
  joints and stays stable even with high limits.
- **Don't teleport bodies.** Setting a body's position or orientation directly creates joint errors and
  penetrations that ERP then corrects with large velocities. If you must move a body that way, move the bodies
  jointed to it consistently, and clear their velocities if needed. For objects that follow a prescribed path, such
  as moving platforms, use [kinematic bodies](@ref bodies_kinematic).
- **Give bodies realistic mass properties.** Compute the inertia tensor from the body's shape with the mass
  functions (see [mass functions](@ref support_mass)) rather than leaving the default or guessing.
- **Treat damping and speed limits as safety nets.** [Damping](@ref world_damping) and a maximum angular speed hide
  instability rather than fix it. Use them for effects you want, such as air resistance, or to keep a rare
  extreme case from exploding, after you have checked the step size, ERP, CFM and mass ratios.
- **Develop with a debug build of ODE.** It checks arguments and reports misuse, such as a center of mass that
  isn't at the body's origin, that a release build silently accepts. See [debugging](@ref conventions_debugging).
- **Seed the random number generator for repeatable runs.** QuickStep shuffles the order of the constraint rows
  with ODE's own random number generator. To repeat a run exactly, set the seed with dRandSetSeed() before it.
