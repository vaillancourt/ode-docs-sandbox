# 5 World {#manual_world}

A world, identified by a dWorldID, holds rigid bodies and the joints that connect them, together with the parameters
that apply to the whole simulation: gravity, the default error correction values, the stepping method settings,
threading and the defaults that new bodies inherit. Collision geoms and spaces are separate objects that you manage
on your own (see [the collision chapter](@ref manual_collision)); the world only sees their effect through the
contact joints you create in it.

Bodies and joints in different worlds never interact. Most programs use one world; several worlds are useful when
you want to run independent simulations, possibly in parallel threads.

## 5.1 Creating and destroying a world {#world_create}

dWorldCreate() returns a new, empty world with the default parameters listed below. dWorldDestroy() destroys a world
and everything in it:

- every body in the world is destroyed with dBodyDestroy(); geoms attached to those bodies are not destroyed, but
  they are detached and stay in their spaces at their last position;
- every joint that isn't part of a joint group is destroyed;
- joints that belong to a joint group are only detached from their bodies and deactivated, because the group owns
  their memory. ODE prints a warning through dMessage() when this happens. Empty or destroy the group afterwards
  with dJointGroupEmpty() or dJointGroupDestroy().

To avoid the warning, empty your contact joint groups before you destroy the world. Destroy spaces and geoms
separately.

## 5.2 Default parameters {#world_defaults}

A new world starts with these values. "Inherited by new bodies" means the value is copied into each body when you
call dBodyCreate(); changing the world value later doesn't change bodies that already exist.

| Parameter | Default | Set with |
|---|---|---|
| Gravity | `(0, 0, 0)` | dWorldSetGravity() |
| Global ERP | `0.2` | dWorldSetERP() |
| Global CFM | `1e-5` in single precision, `1e-10` in double precision | dWorldSetCFM() |
| QuickStep iterations | `20` (dWORLDQUICKSTEP_ITERATION_COUNT_DEFAULT) | dWorldSetQuickStepNumIterations() |
| QuickStep over-relaxation | `1.3` | dWorldSetQuickStepW() |
| QuickStep premature exit delta | `1e-8` | dWorldSetQuickStepDynamicIterationParameters() |
| QuickStep extra iteration factor | `1.0` | dWorldSetQuickStepDynamicIterationParameters() |
| QuickStep extra iteration requirement delta | `1e-2` | dWorldSetQuickStepDynamicIterationParameters() |
| Contact maximum correcting velocity | infinite (dInfinity) | dWorldSetContactMaxCorrectingVel() |
| Contact surface layer | `0` | dWorldSetContactSurfaceLayer() |
| Auto-disable (inherited by new bodies) | off | dWorldSetAutoDisableFlag() |
| Auto-disable linear and angular thresholds | `0.01` each | dWorldSetAutoDisableLinearThreshold(), dWorldSetAutoDisableAngularThreshold() |
| Auto-disable steps | `10` | dWorldSetAutoDisableSteps() |
| Auto-disable time | `0` | dWorldSetAutoDisableTime() |
| Auto-disable average samples count | `1` | dWorldSetAutoDisableAverageSamplesCount() |
| Linear and angular damping (inherited) | `0` (off) | dWorldSetLinearDamping(), dWorldSetAngularDamping() |
| Damping thresholds | `0.01` each | dWorldSetLinearDampingThreshold(), dWorldSetAngularDampingThreshold() |
| Maximum angular speed (inherited) | infinite (no limit) | dWorldSetMaxAngularSpeed() |
| Threading implementation | ODE's global self-threaded implementation | dWorldSetStepThreadingImplementation() |
| Island and island-stepping thread limits | unlimited (dWORLDSTEP_THREADCOUNT_UNLIMITED) | dWorldSetSteppingThreadingParameters() |
| LCP solving thread limit | `1` | dWorldSetSteppingThreadingParameters() |
| Step memory reservation | factor `1.2`, minimum `65536` bytes | dWorldSetStepMemoryReservationPolicy() |
| User data | `NULL` | dWorldSetData() |

Each setter has a matching getter (dWorldGetGravity(), dWorldGetERP() and so on).

## 5.3 Gravity {#world_gravity}

dWorldSetGravity() sets the gravity vector and dWorldGetGravity() reads it. At each step, ODE adds a force of
\f$ m \mathbf{g} \f$ to every body whose gravity mode is on (the default; see dBodySetGravityMode()). The default is
zero, so you must set it. ODE has no fixed axis convention and no units: with meters and seconds and the Z axis
pointing up, use `(0, 0, -9.81)`.

## 5.4 Global ERP and CFM {#world_erp_cfm}

dWorldSetERP() and dWorldSetCFM() set the world's error reduction parameter and constraint force mixing value, and
dWorldGetERP() and dWorldGetCFM() read them. See [ERP](@ref concepts_erp) and [CFM](@ref concepts_cfm) for what they
mean.

- The global ERP controls how fast joint errors are corrected. The default is `0.2`. Joint limits and motors have
  their own stop ERP (see [joint parameters](@ref joints_params)), and a contact can override the global value with
  the soft ERP surface mode (see [contact surfaces](@ref collision_surface)).
- The global CFM is the starting CFM of every constraint row in the world before the joint fills in its own row data.
  Joints and contacts can replace it for their rows (soft CFM, stop CFM and similar parameters). The default is
  `1e-5` when ODE is built in single precision and `1e-10` in double precision.

A small positive CFM keeps the system matrix well conditioned. Increasing it makes all constraints softer, which can
make a simulation more stable at the cost of more visible joint stretch and contact penetration.

## 5.5 Stepping {#world_stepping}

ODE advances a world by a fixed time interval with one of two functions:

- dWorldStep() solves the constraints of each island exactly with a direct method.
- dWorldQuickStep() solves them approximately with an iterative method.

Both take the step size as their second argument, which must be greater than zero. Both return 1 on success and 0
when they can't allocate the working memory they need; when that happens no body has been moved, and you can try
again once memory is available.

Before a step, you run collision detection and create contact joints for the contacts it finds (see
[collision handling](@ref concepts_collision_handling)). The step then works as follows, whichever method you use:

1. Bodies that have been idle long enough are disabled (see [automatic disabling](@ref bodies_auto_disable)).
2. ODE splits the enabled bodies into islands: groups of bodies connected by joints (see
   [islands](@ref concepts_islands)). Disabled bodies that are connected to an enabled body through a joint are
   enabled again and join its island.
3. For each island, ODE adds gravity to the force accumulators, asks every joint for its constraint rows, computes the
   constraint forces, updates the velocities from all forces, and then updates the positions and orientations from
   the new velocities.
4. For each body that moved, ODE updates the attached geoms, calls the body's moved callback if it has one, applies
   damping, and clears the force and torque accumulators.

### 5.5.1 Choosing a stepper {#world_stepping_choice}

dWorldStep() builds, for each island, the full system matrix of the constraint rows (\f$ J M^{-1} J^T \f$ plus the
CFM on its diagonal) and solves the resulting linear complementarity problem with a pivoting (Dantzig-type) solver.
For an island with \f$ m \f$ constraint rows, it takes time on the order of \f$ m^3 \f$ and memory on the order of
\f$ m^2 \f$. The result is accurate: it handles stiff chains, large mass ratios and high-friction contacts well.
It becomes slow when islands get large, for example a pile of many objects touching each other.

dWorldQuickStep() never builds the matrix. It runs a limited number of successive over-relaxation (SOR) sweeps, also
known as projected Gauss-Seidel, over the constraint rows, each sweep improving the constraint forces one row at a
time. Time is on the order of \f$ m N \f$ for \f$ N \f$ iterations and memory is on the order of \f$ m \f$. It is
much faster for large islands and works well for stacks and piles, especially together with auto-disable. Its
weakness is accuracy: when the iterations stop before converging, constraints are only partly satisfied, which shows
as joints that stretch, objects that sink into each other, or motors that are weaker than requested. Problems that
converge slowly include large mass ratios between connected bodies, long chains, closed loops of joints, many
contacts on one body, high friction and strong velocity motors. Ways to help:

- increase the global CFM, or the CFM of the problematic constraints;
- use fewer contact points per pair of geoms;
- avoid unnecessarily high friction coefficients; consider contact slip;
- avoid kinematic loops where you can;
- keep motor forces no stronger than needed;
- increase the iteration count (this helps only when the system isn't close to singular).

You can switch between the two methods at any step, for example use dWorldStep() for a small articulated robot and
dWorldQuickStep() when the scene grows.

### 5.5.2 QuickStep iterations and over-relaxation {#world_quickstep_params}

dWorldSetQuickStepNumIterations() sets the number of SOR iterations per step (default `20`). More iterations give a
more accurate answer and cost proportionally more time. The value must be at least 1.

dWorldSetQuickStepW() sets the over-relaxation factor \f$ \omega \f$ (default `1.3`). Each row's force update is
multiplied by \f$ \omega \f$: values above 1 make the iteration converge faster on well-behaved problems but can make
it oscillate on difficult ones; values below 1 damp the iteration and converge more slowly.

QuickStep first orders the rows so that friction rows, whose limits depend on the force of a contact's normal row,
come after all other rows. It then shuffles the whole row order randomly every 8 iterations, which helps the
iteration converge in many cases. The shuffle uses ODE's global random number generator (see
[random numbers](@ref support_random)), so for repeatable results, set the seed with dRandSetSeed() and don't call the
dRand functions from other threads while stepping.

### 5.5.3 Dynamic iteration count {#world_quickstep_dynamic}

QuickStep can stop early when the solution has settled, and run extra iterations when it hasn't. After each iteration
it measures, for every body, how much the changes in the constraint forces in that iteration affect the body's
motion. The iteration count adapts as follows:

- **Premature exit delta.** If the measure is below this value for every body in the island, QuickStep stops before
  the normal iteration count. `0` disables early exit.
- **Extra iteration factor.** If the normal number of iterations has run and the measure is still too large, up to
  this fraction of the normal iteration count is run in addition. `0` disables extra iterations. The absolute number
  of extra iterations follows when you change the iteration count with dWorldSetQuickStepNumIterations().
- **Extra iteration requirement delta.** The limit used during the extra iterations: they stop as soon as the measure
  falls below it for every body.

With the defaults (`1e-8`, `1.0` and `1e-2`) both features are active: an island may finish in fewer than 20
iterations and may take up to 40. dWorldSetQuickStepDynamicIterationParameters() sets any of the three values (pass
NULL for the ones to keep; negative values are clamped to 0) and dWorldGetQuickStepDynamicIterationParameters() reads
them.

To see what the adjustment does, attach a statistics sink with
dWorldAttachQuickStepDynamicIterationStatisticsSink(). It takes a pointer to a
dWorldQuickStepIterationCount_DynamicAdjustmentStatistics structure that you have prepared with
dWorldInitializeQuickStepIterationCount_DynamicAdjustmentStatistics(); it returns 0 if the structure's size field is
wrong. ODE then increments these counters at each QuickStep:

- `iteration_count`: the number of island solves (despite its name, it counts solves, not iterations);
- `premature_exits`: solves that ended before the normal iteration count;
- `prolonged_execs`: solves that needed some of the extra iterations;
- `full_extra_execs`: solves that used all the extra iterations without meeting the requirement delta.

The structure must stay valid until you detach it (call the function with NULL) or destroy the world. Several worlds
can share one structure; the counters are updated atomically.

### 5.5.4 Choosing the step size {#world_step_size}

Keep the step size constant during a simulation. Several things depend on it:

- ERP and CFM translate into spring and damper constants through the step size, so changing the step size changes
  how stiff joints and contacts are (see [ERP](@ref concepts_erp) and [CFM](@ref concepts_cfm)).
- Damping removes a fraction of the velocity per step, and auto-disable counts steps, so both behave differently
  when steps get shorter or longer.
- Errors and instabilities that show up at one step size may disappear or appear at another, which makes problems
  hard to reproduce.

If your frame rate varies, accumulate the elapsed time and run as many fixed-size steps as fit into it. Smaller steps
are more accurate and more stable but cost more. A good step size depends on the fastest motion in your scene; for
games and robotics, values between `0.001` and `0.02` seconds are common.

### 5.5.5 Applying impulses {#world_impulses}

ODE works with forces, not impulses. To give a body a sudden change in momentum, convert the impulse into the force
that produces it over one step with dWorldImpulseToForce(), then add that force with dBodyAddForce() or a related
function before the next step. The current implementation divides the impulse by the step size you pass, so pass the
size of the next step. Use the same function for angular impulses and torques.

## 5.6 Step working memory {#world_memory}

A step needs temporary memory for islands, matrices and solver state. A world allocates this working memory on its
first step and keeps it between steps, so that later steps don't have to allocate. The memory consists of one block
for island processing and one block per thread that steps islands, each large enough for the largest island.

### 5.6.1 Reservation policy {#world_memory_policy}

When a step needs more memory than the world has, ODE reallocates the block with some reserve. The reservation policy,
described by a dWorldStepReserveInfo structure and set with dWorldSetStepMemoryReservationPolicy(), has two fields:

- `reserve_factor` multiplies the required size to leave room for growth (default dWORLDSTEP_RESERVEFACTOR_DEFAULT,
  `1.2`; it must be at least 1);
- `reserve_minimum` is the smallest block size ODE allocates (default dWORLDSTEP_RESERVESIZE_DEFAULT, `65536`
  bytes).

Set `struct_size` to the size of the structure. Pass NULL to restore the defaults. The blocks only grow; if the number
of bodies and joints drops a lot, call dWorldCleanupWorkingMemory() to free the working memory. The world allocates
it again on the next step.

### 5.6.2 Memory manager {#world_memory_manager}

By default the working memory comes from dAlloc(), dRealloc() and dFree() (see [memory functions](@ref support_memory)).
dWorldSetStepMemoryManager() lets you supply your own functions in a dWorldStepMemoryFunctionsInfo structure:
`alloc_block`, `shrink_block` and `free_block`. Pass NULL to restore the default manager. The current code stores
`shrink_block` but never calls it.

Set the memory manager before the world's first step, or call dWorldCleanupWorkingMemory() before you change it.
Replacing one set of functions with another while memory blocks exist makes ODE free those blocks with the new
functions. Restoring the default with NULL while memory blocks exist is not safe: the blocks keep a reference to the
manager that NULL deletes.

### 5.6.3 Sharing working memory {#world_memory_sharing}

If you have several worlds that you step one after another, never at the same time, they can share one working memory
block: call dWorldUseSharedWorkingMemory() with a world and the source world whose memory it should use. This saves
memory, because only the largest requirement counts. Worlds that share working memory:

- also share the reservation policy and memory manager, so configure these on the source world;
- must not be stepped at the same time;
- must use compatible threading implementations (for example, not one self-threaded and one multi-threaded).

Call dWorldUseSharedWorkingMemory() before the world's first step: a world that already has its own working memory
can't switch to shared memory. Passing NULL as `from_world` detaches the world and returns it to its own memory and
default settings; you can do this first if you need to make a world that has already stepped share memory.
dWorldCleanupWorkingMemory() on any of the sharing worlds frees the shared memory but keeps the sharing.

## 5.7 Threading {#world_threading}

ODE can step a world using several threads. Stepping doesn't create threads by itself: the world posts its work as
jobs to a *threading implementation*, an object that decides which threads run them.

### 5.7.1 Threading implementations {#world_threading_impl}

ODE provides two built-in implementations, declared in `ode/threading_impl.h`:

- **Self-threaded** (dThreadingAllocateSelfThreadedImplementation()): runs every job in the thread that called
  dWorldStep() or dWorldQuickStep(). dInitODE2() creates one global instance, which every world uses until you assign
  another. You need your own instance only to step several worlds in parallel from different threads, as the warning
  below explains.
- **Multi-threaded** (dThreadingAllocateMultiThreadedImplementation()): distributes jobs to threads that serve it.
  It returns NULL if ODE was built without the built-in implementation.

A multi-threaded implementation needs threads to serve it, from one of two sources:

- a built-in thread pool: create it with dThreadingAllocateThreadPool(), giving the number of threads, their stack
  size (`0` for the system default) and the flags for dAllocateODEDataForThread() that each pool thread calls when it
  starts (see [initialization](@ref support_init)); then call dThreadingThreadPoolServeMultiThreadedImplementation(),
  which returns once all pool threads are ready;
- your own threads: each one calls dExternalThreadingServeMultiThreadedImplementation(), which blocks and serves the
  implementation until it is shut down. The optional readiness callback tells you when the thread has registered.
  Don't step until all your threads are registered, or the implementation won't know how many threads it has.

Attach the implementation to a world with dWorldSetStepThreadingImplementation(), passing the functions record from
dThreadingImplementationGetFunctions() and the implementation ID. Passing NULL for both returns the world to the
global self-threaded implementation. The demo
[demo_boxstack.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_boxstack.cpp) steps its world with a
pool of four threads.

To shut down, in this order:

1. call dThreadingImplementationShutdownProcessing() to release the serving threads (only when no step is running);
2. call dThreadingFreeThreadPool() for a pool (it waits for the pool threads), or wait for your own threads to return
   from dExternalThreadingServeMultiThreadedImplementation();
3. detach the implementation from every world by calling dWorldSetStepThreadingImplementation() with NULL for both
   arguments;
4. free it with dThreadingFreeImplementation().

To reuse an implementation after a shutdown, call dThreadingImplementationCleanupForRestart() before serving it
again. dThreadingThreadPoolWaitIdleState() waits until a pool's threads have left the implementation they served, so
the pool can serve another one.

\warning Don't assign one threading implementation to several worlds that you step at the same time. Give each world
its own instance; with the built-in implementations, sharing one between worlds stepped in parallel is likely to
crash.

You can also supply your own implementation, for example to run ODE's jobs on your application's job system: fill in
a dThreadingFunctionsInfo structure (declared in `ode/threading.h`) with your functions and pass it with your own
implementation ID. ODE also uses the threading interface for a few cooperative matrix routines declared in
`ode/cooperative.h`.

### 5.7.2 Thread limits {#world_threading_limits}

A world limits how many threads each part of a step may use. dWorldSetSteppingThreadingParameters() sets the limits
selected by the `param_set` bits of a dWorldSteppingThreadingParameters structure, and
dWorldGetSteppingThreadingParameters() reads them:

| Field | Flag | Default | Limits |
|---|---|---|---|
| `world_islands_iteration_max_threads` | dWSTP_WorldIslandsIterationMaxThreads | unlimited | how many islands are stepped at the same time |
| `island_stepping_max_threads` | dWSTP_IslandSteppingMaxThreads | unlimited | threads used to prepare and finish each island |
| `lcp_solving_max_threads` | dWSTP_LCPSolvingMaxThreads | `1` | threads used by QuickStep's iterations |

dWorldSetStepIslandsProcessingMaxThreadCount() and dWorldGetStepIslandsProcessingMaxThreadCount() set and get the
first limit alone. Unlimited means dWORLDSTEP_THREADCOUNT_UNLIMITED (`0`): ODE uses as many threads as the
implementation has. The self-threaded implementation reports zero threads, which ODE treats as one.

Every thread that steps islands needs its own block of working memory large enough for the largest island, so a high
island limit costs memory. The total number of busy threads can reach the island limit multiplied by the larger of
the two per-island limits.

### 5.7.3 What runs in parallel {#world_threading_parallel}

With a multi-threaded implementation, a step uses threads as follows:

- **Serial:** the auto-disable pass and island building run in the calling thread before anything else.
- **Islands:** up to the island limit, threads take islands one after the other and step them independently.
- **Inside an island, dWorldStep():** adding gravity and computing world-frame inertia and gyroscopic torques,
  building the Jacobians and the system matrix, computing the constraint forces from the solution and integrating
  the bodies all use up to the island-stepping limit. The LCP solve itself runs in one thread; the LCP thread limit
  has no effect on it.
- **Inside an island, dWorldQuickStep():** the preparation and integration stages use up to the island-stepping
  limit. The SOR iterations use up to the LCP thread limit, which defaults to `1` because the single-threaded solver
  is usually faster.

Because bodies are integrated in parallel, the moved callbacks set with dBodySetMovedCallback() can run in pool
threads, several at the same time. Make them thread-safe. ODE serializes its own updates of the attached geoms.

### 5.7.4 Build requirements {#world_threading_build}

Threaded stepping needs two features that are on by default (see [build options](@ref building_options)):

- the threading interface, turned off by the CMake option `ODE_NO_THREADING_INTF` (Autotools:
  `--disable-threading-intf`; premake: `--no-threading-intf`). Without it, all stepping runs in the calling thread and
  you can't assign a threading implementation;
- the built-in threading implementation, turned off by `ODE_NO_BUILTIN_THREADING_IMPL` (Autotools:
  `--disable-builtin-threading-impl`; premake: `--no-builtin-threading-impl`). Without it, you can still assign your
  own implementation.

The `ODE_WITH_OU` option (Autotools: `--enable-ou`; premake: `--with-ou`) isn't needed for threaded stepping; it
makes collision detection in separate spaces safe to run in several threads at once (see
[initialization](@ref support_init)). At run time, dCheckConfiguration() reports the tokens `ODE_EXT_threading` and
`ODE_THR_builtin_impl` when these features are present (see [configuration](@ref support_config)).

## 5.8 Damping and maximum angular speed {#world_damping}

Damping removes a fraction of a body's velocity after each step, which simulates air resistance or friction in
joints and helps a simulation settle. A body is damped when its speed exceeds a threshold: if the linear speed is
above the linear threshold, the linear velocity is multiplied by \f$ 1 - s \f$ where \f$ s \f$ is the linear damping
scale; the angular velocity is treated the same way with its own scale and threshold. Scales go from `0` (no damping)
to `1` (stop the body).

The world holds the defaults that new bodies copy:

- dWorldSetLinearDamping() and dWorldSetAngularDamping() set the scales (default `0`, which turns damping off);
  dWorldSetDamping() sets both at once;
- dWorldSetLinearDampingThreshold() and dWorldSetAngularDampingThreshold() set the speeds below which no damping is
  applied (default `0.01` each).

Each has a getter. Bodies created before the change keep their values; call dBodySetDampingDefaults() to copy the
current world values into an existing body, or set them per body (see [per-body damping](@ref bodies_damping)).

Damping is applied once per step, after the position update, so its effect per second depends on the step size.
Because it scales the velocity directly, it is simpler and cheaper than adding drag forces, but it isn't a physical
drag model.

dWorldSetMaxAngularSpeed() sets the default maximum angular speed of new bodies (default infinite, meaning no limit).
When a body rotates faster, ODE scales its angular velocity down to the maximum before integrating. This prevents
bodies that spin very fast, such as small objects hit hard, from making the simulation unstable. The demos use values
such as `200` (radians per second when time is in seconds). dBodySetMaxAngularSpeed() changes it for one body.

## 5.9 Auto-disable defaults {#world_auto_disable}

The world holds the auto-disable settings that dBodyCreate() copies into each new body. The settings are explained in
[automatic enabling and disabling](@ref bodies_auto_disable).

- dWorldSetAutoDisableFlag() turns auto-disable on or off for new bodies (default off).
- dWorldSetAutoDisableLinearThreshold() and dWorldSetAutoDisableAngularThreshold() set the speeds below which a body
  counts as idle (default `0.01` each).
- dWorldSetAutoDisableSteps() and dWorldSetAutoDisableTime() set how many steps and how much simulated time a body
  must stay idle before it is disabled (defaults `10` steps and `0`).
- dWorldSetAutoDisableAverageSamplesCount() sets how many steps of velocity are averaged before the comparison
  (default `1`).

Each has a getter. dWorldGetAutoDisableFlag() returns nonzero when the flag is set; don't compare the result with 1.
Changing these values doesn't affect existing bodies; call dBodySetAutoDisableDefaults() to copy them into a body.

## 5.10 Contact parameters {#world_contact_params}

Two world parameters control how contact joints correct penetration. When a contact has penetration depth \f$ d \f$,
the contact joint asks for a separating velocity of

\f[ v = \min\left( \frac{\mathrm{ERP}}{h} \max(d - d_{layer}, 0) + v_N,\; v_{max} \right) \f]

where \f$ h \f$ is the step size, ERP is the contact's ERP (the global one unless the contact sets its own),
\f$ v_N \f$ is the contact's normal motion (`motionN`, usually zero), \f$ d_{layer} \f$ is the surface layer and
\f$ v_{max} \f$ the maximum correcting velocity.

- dWorldSetContactSurfaceLayer() sets \f$ d_{layer} \f$ (default `0`). Objects may sink into each other by this depth
  without any correction. A small positive layer stops resting contacts from jittering: without it, ODE pushes the
  objects exactly apart, the contact disappears in the next collision test, the object falls back in, and so on.
  Choose a value that is small compared with your objects, for example `0.001` for objects measured in meters.
- dWorldSetContactMaxCorrectingVel() sets \f$ v_{max} \f$ (default infinite). Deep penetrations, from fast objects or
  objects placed inside each other, otherwise produce a large correcting velocity that makes the objects jump apart.
  A limit such as `0.1` meters per second separates them gradually instead. The limit doesn't apply to bounce.

dWorldGetContactSurfaceLayer() and dWorldGetContactMaxCorrectingVel() read the values.

## 5.11 User data {#world_user_data}

dWorldSetData() stores a pointer of your choice in the world and dWorldGetData() returns it. ODE doesn't use it. It is
useful to reach your own simulation state from a callback that only gets a world or a body (dBodyGetWorld() gives the
body's world).
