# 8 Support functions {#manual_support}

Besides worlds, bodies, joints and geoms, ODE provides functions that every program needs (library initialization)
and helpers that make simulation code easier to write: rotation and mass utilities, vector maths, error and memory
hooks, random numbers and timers. This chapter describes them. All are declared in headers that `ode/ode.h` includes.

## 8.1 Initialization and shutdown {#support_init}

### 8.1.1 Initializing the library {#support_init_library}

Call dInitODE2() before any other ODE function, and dCloseODE() when you no longer need ODE. dInitODE2() sets up
ODE's global data: the collision tables, the trimesh collision libraries, the global self-threaded threading
implementation used by worlds by default (see [threading](@ref world_threading)), and the basic per-thread data of
the calling thread. It returns nonzero on success and zero on failure.

The argument is a combination of flags; pass `0` for the default behavior. The only flag is
dInitFlagManualThreadCleanup, described below.

Call dInitODE2() once, at program start. The implementation counts calls and releases its global data only at the
last matching dCloseODE(), so an extra dInitODE2() and dCloseODE() pair, for example from a library that also uses
ODE, does no harm.

dInitODE() is an older function that you shouldn't use in new code. It does the same as dInitODE2() with `0`
followed by dAllocateODEDataForThread() with dAllocateMaskAll.

### 8.1.2 Per-thread data {#support_init_threads}

Some ODE code, mainly the trimesh colliders, keeps caches that two threads must not use at the same time. When ODE
is built with thread-local storage (the CMake option `ODE_WITH_OU`; see [build options](@ref building_options)), each
thread gets its own copy of this data, so you can run collision detection for separate spaces in several threads at
once. dCheckConfiguration() reports the token `ODE_EXT_mt_collisions` in such builds. Without it, ODE uses one global
copy, and collision detection must run in one thread at a time.

Each thread that calls ODE must first allocate its data with dAllocateODEDataForThread(). The argument says which
data:

- dAllocateFlagBasicData (zero) allocates the data every thread needs; it is always included.
- dAllocateFlagCollisionData adds the data for collision detection. A thread that calls dSpaceCollide(), dCollide()
  or other collision functions needs it.
- dAllocateMaskAll allocates everything ODE has, now or in a future version. Use it alone, not combined with other
  flags.

The function returns nonzero on success. On failure nothing has been allocated and you can try again later. Calling
it again with other flags adds the missing data; data that is already allocated is skipped. dInitODE2() allocates the
basic data for the thread that calls it, but not the collision data. The threads of a built-in thread pool allocate
their data with the flags you pass to dThreadingAllocateThreadPool().

In builds without thread-local storage, dAllocateODEDataForThread() has nothing to allocate beyond what dInitODE2()
set up, but call it anyway: your program then works the same with either build.

### 8.1.3 Releasing per-thread data {#support_init_cleanup}

By default ODE releases a thread's data automatically. On most systems this happens when the thread exits. On Windows
the memory may stay allocated for a while after the thread exits, until another thread calls
dAllocateODEDataForThread() or until dCloseODE().

If you pass dInitFlagManualThreadCleanup to dInitODE2(), you release the data yourself instead:

- each thread that allocated data must call dCleanupODEAllDataForThread() before it exits; otherwise the data stays
  allocated until dCloseODE();
- you must switch every collision space to manual cleanup with dSpaceSetManualCleanup() right after creating it.

dCleanupODEAllDataForThread() may be called several times, and also while ODE is still in use, to release the data
and allocate a different set later. Don't call it if you initialized ODE without dInitFlagManualThreadCleanup.

### 8.1.4 Shutting down {#support_init_close}

dCloseODE() releases everything that dInitODE2() and dAllocateODEDataForThread() allocated, for all threads. Before
you call it, destroy your ODE objects and make sure that every other thread that used ODE has finished. After
dCloseODE(), no ODE function may be called, dCleanupODEAllDataForThread() included.

### 8.1.5 Example {#support_init_example}

This program runs its whole simulation, collision detection included, in its main thread:

```c
#include <ode/ode.h>

int main(void)
{
    dWorldID world;
    dSpaceID space;
    dJointGroupID contacts;

    if (!dInitODE2(0))
        return 1;

    /* This thread runs collision detection, so it needs all the per-thread data. */
    if (!dAllocateODEDataForThread(dAllocateMaskAll)) {
        dCloseODE();
        return 1;
    }

    world = dWorldCreate();
    space = dHashSpaceCreate(0);
    contacts = dJointGroupCreate(0);

    /* ... create bodies and geoms, then run the simulation loop ... */

    dJointGroupDestroy(contacts);
    dSpaceDestroy(space);
    dWorldDestroy(world);

    dCloseODE();
    return 0;
}
```

## 8.2 Configuration queries {#support_config}

ODE can be built with different options, and a program that links to a shared ODE library may want to check what it
got. dGetConfiguration() returns a string of tokens separated by spaces that describes the build, and
dCheckConfiguration() tells you whether one token is present: it returns 1 if it is and 0 if it isn't. The comparison
is exact and case-sensitive. For example,
[demo_heightfield.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_heightfield.cpp) checks for
`ODE_double_precision`.

| Token | Present when |
|---|---|
| `ODE` | always (the first token) |
| `ODE_single_precision`, `ODE_double_precision` | `dReal` is `float` or `double`; exactly one is present |
| `ODE_EXT_no_debug` | ODE was built without its internal checks (`dNODEBUG`) |
| `ODE_EXT_trimesh` | triangle meshes are supported |
| `ODE_EXT_opcode` | the OPCODE library handles triangle meshes |
| `ODE_OPC_16bit_indices` | OPCODE uses 16-bit triangle indices |
| `ODE_OPC_new_collider` | OPCODE uses the new trimesh-trimesh collider |
| `ODE_EXT_gimpact` | the GIMPACT library handles triangle meshes |
| `ODE_EXT_libccd` | libccd handles some collision pairs |
| `ODE_CCD_IMPL_internal` | the copy of libccd included with ODE is used |
| `ODE_CCD_COLL_box_cyl`, `ODE_CCD_COLL_cyl_cyl`, `ODE_CCD_COLL_cap_cyl`, `ODE_CCD_COLL_box_conv`, `ODE_CCD_COLL_cap_conv`, `ODE_CCD_COLL_conv_cyl`, `ODE_CCD_COLL_conv_sph`, `ODE_CCD_COLL_conv_conv` | libccd handles that pair of geom classes (box, cylinder, capsule, convex, sphere) |
| `ODE_EXT_mt_collisions` | per-thread collision data is available (thread-local storage) |
| `ODE_EXT_threading` | the threading interface is compiled in |
| `ODE_THR_builtin_impl` | the built-in multi-threaded implementation is available |
| `ODE_EXT_inelastic_collisions` | always present in current versions |

dCheckConfiguration() currently returns 1 for an empty string and for a string that contains a space, so pass one
token at a time.

## 8.3 Rotation functions {#support_rotation}

ODE represents orientations as 3x3 rotation matrices (dMatrix3) or unit quaternions (dQuaternion). The functions in
`ode/rotation.h` build and convert them. See [conventions](@ref manual_conventions) for how matrices are stored.

A body's rotation matrix \f$ R \f$ maps vectors from the body frame to the world frame:
\f$ \mathbf{v}_{world} = R \, \mathbf{v}_{body} \f$. Its columns are the body's axes expressed in world coordinates.
A dMatrix3 holds 12 dReal values: three rows of four, the fourth value of each row being padding. A quaternion
\f$ (w, x, y, z) \f$ is stored in that order, with \f$ w \f$ the real part; for a rotation by angle \f$ \theta \f$
about the unit axis \f$ \mathbf{a} \f$, \f$ w = \cos(\theta/2) \f$ and
\f$ (x, y, z) = \sin(\theta/2) \, \mathbf{a} \f$.

### 8.3.1 Rotation matrices {#support_rotation_matrices}

- dRSetIdentity() sets a matrix to the identity.
- dRFromAxisAndAngle() builds the rotation by an angle, in radians, about an axis. The axis doesn't have to be unit
  length.
- dRFromEulerAngles() builds a matrix from three angles \f$ \phi, \theta, \psi \f$. The result is
  \f$ \left(R_z(\psi) \, R_y(\theta) \, R_x(\phi)\right)^T \f$, where \f$ R_x, R_y, R_z \f$ are the elementary
  rotations about the coordinate axes. Check this convention against the source of your angles before you rely on
  it.
- dRFrom2Axes() builds the rotation whose body x axis points along a first vector and whose body y axis lies in the
  plane of the first and second vectors; the z axis completes a right-handed frame.
- dRFromZAxis() builds a rotation whose body z axis points along the given vector. The other two axes are chosen for
  you.

dRFrom2Axes() leaves the matrix unchanged when a vector is zero or the two vectors are parallel, and prints a message
in debug builds. Don't pass a zero vector to dRFromZAxis().

### 8.3.2 Quaternions {#support_rotation_quaternions}

- dQSetIdentity() sets the identity quaternion \f$ (1, 0, 0, 0) \f$.
- dQFromAxisAndAngle() builds the rotation by an angle about an axis. The axis is normalized for you; a zero axis gives
  the identity.
- dRfromQ() converts a quaternion into a matrix, and dQfromR() converts a matrix into a quaternion.
- dQMultiply0() computes \f$ q_a = q_b \, q_c \f$, the rotation \f$ q_c \f$ followed by \f$ q_b \f$. The variants use
  the inverse of one or both operands: dQMultiply1() computes \f$ q_b^{-1} q_c \f$, dQMultiply2()
  \f$ q_b \, q_c^{-1} \f$ and dQMultiply3() \f$ q_b^{-1} q_c^{-1} \f$.
- dDQfromW() computes the time derivative of a quaternion from an angular velocity:
  \f$ \dot{q} = \frac{1}{2} (0, \boldsymbol{\omega}) \, q \f$.

dBodySetRotation() and dBodySetQuaternion() accept either form (see [position and orientation](@ref bodies_pose)).

To multiply rotation matrices and rotate vectors, use the matrix functions in `ode/odemath.h` (see
[math functions](@ref support_math)).

## 8.4 Mass functions {#support_mass}

### 8.4.1 The dMass structure {#support_mass_struct}

A dMass structure describes how mass is distributed in a body:

- `mass`, the total mass;
- `c`, the position of the center of mass in the body frame;
- `I`, the 3x3 inertia tensor about the body's point of reference, in the body frame, stored like a dMatrix3.

The functions below fill in and transform this structure; dBodySetMass() then gives it to a body (see
[mass and forces](@ref bodies_mass)). ODE requires a body's center of mass to be at its point of reference, so the
structure you pass to dBodySetMass() must have `c` equal to zero. The shape functions produce that, except
dMassSetTrimesh(); after combining or moving masses, use dMassTranslate() to bring `c` back to zero, and move the
geoms by the same amount.

ODE has no units. Use consistent ones: with kilograms and meters, densities are in kilograms per cubic meter and
inertias in kilogram square meters.

### 8.4.2 Masses of shapes {#support_mass_shapes}

Each shape has two functions: the first takes a density, and the one ending in `Total` takes the total mass. All of
them overwrite the structure with a solid, uniform shape centered at the origin and aligned with the body axes.

- dMassSetSphere() and dMassSetSphereTotal(): a sphere of a given radius.
- dMassSetBox() and dMassSetBoxTotal(): a box with the given side lengths along x, y and z.
- dMassSetCapsule() and dMassSetCapsuleTotal(): a capsule, that is a cylinder with a hemisphere at each end. The
  `direction` argument gives its long axis: 1 for x, 2 for y, 3 for z. The length is the length of the cylindrical
  part, without the caps.
- dMassSetCylinder() and dMassSetCylinderTotal(): a solid cylinder, with the same `direction` convention.
- dMassSetTrimesh() and dMassSetTrimeshTotal(): the solid enclosed by a triangle mesh geom, which must be closed. The
  computation uses the mesh in the geom's current position and orientation, and the center of mass is wherever the
  mesh puts it, usually not at the origin.
- dMassSetZero() sets everything to zero, and dMassSetParameters() sets the mass, the center of mass and the six
  independent elements of the inertia tensor directly.

dMassSetCappedCylinder() and dMassSetCappedCylinderTotal() are deprecated names for the capsule functions.

The demos
[demo_moving_trimesh.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_moving_trimesh.cpp) and
[demo_moving_convex.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_moving_convex.cpp) show how to deal
with a center of mass away from the origin: they shift the mass with dMassTranslate() by \f$ -\mathbf{c} \f$ and
place the geom at \f$ -\mathbf{c} \f$ relative to the body.

\warning In the current code, dMassSetTrimesh() and dMassSetTrimeshTotal() count the parallel-axis term twice when
the mesh's center of mass \f$ \mathbf{c} \f$ isn't at the origin: the inertia tensor comes out too large by
\f$ m \left( |\mathbf{c}|^2 I_3 - \mathbf{c}\,\mathbf{c}^T \right) \f$. For example, a unit cube of mass 1
centered at \f$ (2, 0, 0) \f$ gets 8.17 instead of 4.17 about the y and z axes. Build the mesh with its center of mass
at the origin, or subtract that term from the result.

### 8.4.3 Transforming and combining masses {#support_mass_transform}

- dMassAdjust() scales the mass to a new total, scaling the inertia with it. Use it to set the total mass of a shape
  built from a density, or of a combination of shapes.
- dMassTranslate() moves the mass distribution by a vector relative to the point of reference. `c` moves by the vector
  and the inertia changes according to the parallel axis theorem.
- dMassRotate() rotates the mass distribution about the point of reference by a rotation matrix: the inertia becomes
  \f$ R \, I \, R^T \f$ and `c` is rotated.
- dMassAdd() adds a second mass to a first one. Both must be expressed about the same point of reference; the result
  has the combined mass, a center of mass weighted by the two masses, and the sum of the inertias.
- dMassCheck() returns 1 if the structure is valid: the mass is positive, the inertia tensor is positive definite,
  and the inertia about the center of mass is positive definite too. Otherwise it returns 0 and, in debug builds,
  prints why.

To build a body out of several parts, compute the mass of each part, move it to its place with dMassRotate() and
dMassTranslate(), add the parts together with dMassAdd(), then translate the result so that `c` is zero.

## 8.5 Math functions {#support_math}

`ode/odemath.h` declares small vector and matrix functions that ODE uses internally and that are handy in your own
code. Most are inline. Vectors are dVector3 (three dReal values plus one of padding) and matrices are dMatrix3; see
[conventions](@ref manual_conventions). The most useful ones:

- Vector arithmetic: dAddVectors3(), dSubtractVectors3(), dScaleVector3(), dNegateVector3(), dCopyVector3(),
  dZeroVector3() and dAddScaledVectors3().
- Products: dCalcVectorDot3() for the dot product and dCalcVectorCross3() for the cross product; dAddVectorCross3()
  adds a cross product to a vector. Variants with suffixes such as `_14` or `_41` read their operands with a stride of
  4, which lets you use a row or column of a dMatrix3 directly.
- Lengths and distances: dCalcVectorLength3(), dCalcVectorLengthSquare3() and dCalcPointsDistance3().
- Normalization: dNormalize3() and dNormalize4() scale a vector to unit length; on a zero vector they stop with an
  error in debug builds and return \f$ (1, 0, 0) \f$ or \f$ (1, 0, 0, 0) \f$ otherwise. dSafeNormalize3() and
  dSafeNormalize4() return 0 and leave the vector unchanged if it is zero, and 1 otherwise; prefer them when a zero
  vector can occur.
- dPlaneSpace() computes two unit vectors \f$ p \f$ and \f$ q \f$ that are perpendicular to a unit vector \f$ n \f$
  and to each other, which is useful to build a frame around a contact normal or an axis.
- dOrthogonalizeR() turns a nearly orthogonal matrix back into a rotation matrix and returns 0 if it can't. In the
  current code it normalizes the first row and rebuilds the third, but when the first two rows aren't perpendicular
  it leaves the second row unchanged, not even normalized.
- Matrix products for 3x3 matrices and 3-vectors: dMultiply0_331() computes \f$ R v \f$ and dMultiply1_331()
  \f$ R^T v \f$; dMultiply0_333(), dMultiply1_333() and dMultiply2_333() compute \f$ A B \f$, \f$ A^T B \f$ and
  \f$ A B^T \f$. The `dMultiplyAdd` versions add the product to the result. The result must not be one of the
  inputs.
- dCalcMatrix3Det() computes a determinant and dInvertMatrix3() an inverse; dInvertMatrix3() returns the determinant,
  or 0 if the matrix is singular.

Typical use, rotating a direction from body to world coordinates by hand:
dMultiply0_331() with the matrix from dBodyGetRotation(). dBodyVectorToWorld() does the same for you.

## 8.6 Exporting a world {#support_export}

dWorldExportDIF() writes the state of a world to an open `FILE` as text, in a format the file calls "Dynamics
Interchange Format" version 0.1, which has Lua syntax. The last argument is a prefix for the names of the variables
written, so that you can export several worlds into one file. The output contains:

- the world's gravity, ERP, CFM and auto-disable settings;
- each body's position, quaternion, velocities, mass, inertia, flags, auto-disable settings, accumulated force and
  torque, and the geoms attached to it, with their class, dimensions and category and collide bits (convex, trimesh
  and heightfield geoms are written by class only);
- each joint's type, bodies and parameters, for the main joint types; other joints, such as the double ball, double
  hinge, transmission and plane-2D joints, are written as unknown.

Geoms that aren't attached to bodies, geom offsets and the structure of spaces aren't exported, and ODE has no
function to read the file back. Use it to inspect a scene or to attach a reproducible description to a bug report;
[demo_boxstack.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_boxstack.cpp) writes one when you press
a key. Numbers are written with 7 significant digits in single precision builds and 15 in double precision builds.
Auto-disable thresholds appear as their squares, which is how ODE stores them.

The premake build option `--no-dif` leaves this function out of the library.

## 8.7 Error handling {#support_errors}

ODE reports problems through three functions declared in `ode/error.h`:

- dError() reports a fatal error and then ends the program with `exit(1)`. ODE's own code doesn't call it.
- dDebug() reports an internal error or a failed check and then calls `abort()`. ODE's checks of its own state and of
  your arguments call it in debug builds; see [debugging](@ref conventions_debugging).
- dMessage() reports a warning and returns. ODE uses it, for example, when the LCP solver hits a problem or when you
  destroy a world that contains joints in a group.

Each passes an error number (d_ERR_UNKNOWN, d_ERR_IASSERT for internal checks, d_ERR_UASSERT for checks of your
arguments, d_ERR_LCP for solver problems) and a printf-style message. By default the messages go to `stderr`; on
Windows, errors and debug traps show a message box instead.

dSetErrorHandler(), dSetDebugHandler() and dSetMessageHandler() replace the default output with your own function of
type dMessageFunction, which receives the number, the format string and a `va_list`. Use them to send ODE's messages
to your log. Pass NULL to restore the default. dGetErrorHandler(), dGetDebugHandler() and dGetMessageHandler() return
the current handlers, NULL meaning the default. When an error or debug handler returns, ODE still ends the program; to
continue after a failed check, your handler must not return, for example by jumping back to a known point in your
program. You can also call the three reporting functions from your own code.

## 8.8 Memory allocation {#support_memory}

ODE allocates most of its memory through dAlloc(), dRealloc() and dFree(), which call `malloc()`, `realloc()` and
`free()` by default. dSetAllocHandler(), dSetReallocHandler() and dSetFreeHandler() replace them with your own
functions, for example to track memory use or use a pool; dGetAllocHandler() and the other getters return the current
handlers, NULL meaning the default. The reallocation and free functions receive the size of the block, so your
allocator doesn't need to store it.

Install your handlers before dInitODE2() and leave them in place until after dCloseODE(), so that every block is
freed by the allocator that created it. Not all of ODE's memory goes through these functions: some internal buffers
use the C++ allocator directly. A world's step working memory uses its own memory manager, which calls these
functions by default (see [step working memory](@ref world_memory)).

## 8.9 Random numbers {#support_random}

ODE has a small pseudo-random number generator, declared in `ode/misc.h`. It is a linear congruential generator with
a single global seed, so it is fast but not of high statistical quality.

- dRand() returns the next 32-bit random number.
- dRandInt() returns an integer from 0 to \f$ n - 1 \f$.
- dRandReal() returns a dReal between 0 and 1.
- dRandGetSeed() and dRandSetSeed() read and set the seed. The seed starts at 0.

dWorldQuickStep() uses this generator to shuffle its constraint rows (see
[QuickStep iterations](@ref world_quickstep_params)). To reproduce a QuickStep simulation exactly, set the seed before
it starts, and keep in mind that every call to the dRand functions from your own code also changes the sequence
QuickStep sees. When ODE is built with the threading interface, the generator updates its seed atomically, so calls
from several threads don't corrupt it, but the order of the numbers then depends on timing.

`ode/misc.h` also declares helpers that ODE's own tests use: dTestRand(), dPrintMatrix(), dMakeRandomVector(),
dMakeRandomMatrix(), dClearUpperTriangle(), dMaxDifference() and dMaxDifferenceLowerTriangle().

## 8.10 Timers {#support_timer}

`ode/timer.h` provides simple timing tools based on the platform's high-resolution clock.

- A dStopwatch accumulates time between starts and stops: dStopwatchReset() clears it, dStopwatchStart() and
  dStopwatchStop() start and stop it, and dStopwatchTime() returns the total in seconds.
- The code timer records named points in a piece of code: dTimerStart() starts a run, dTimerNow() marks a point,
  dTimerEnd() ends the run, and dTimerReport() prints the time spent between the points to a file, optionally
  averaged over all runs. Pass string literals as names, because only the pointers are stored. It has one global set
  of up to 100 slots, so use it in one thread only.
- dTimerTicksPerSecond() returns the clock frequency and dTimerResolution() an estimate of the actual resolution in
  seconds.
