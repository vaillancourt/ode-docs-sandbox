# 4 API conventions {#manual_conventions}

ODE's API follows a small set of rules that apply to every chapter of this manual: one scalar type, fixed-size arrays
for vectors and matrices, opaque handles for objects, and a consistent way of passing data in and out. This chapter
describes those rules and explains how ODE reports errors, so that the rest of the manual doesn't have to repeat
them.

## 4.1 Basic data types {#conventions_types}

### 4.1.1 The scalar type dReal {#conventions_dreal}

All floating point values in the API have the type dReal. It is `float` in a single precision build of ODE and
`double` in a double precision build (see [precision](@ref building_precision)). Write your code in terms of dReal
rather than `float` or `double`, so that it compiles against either build, and use the `REAL()` macro to write
constants of the right type:

```c
dReal radius = REAL(0.5);   /* 0.5f in single precision, 0.5 in double */
```

ODE also defines `dInfinity`, a dReal that represents positive infinity (used, for example, to mean "no limit"),
and wrappers for the usual math functions in the matching precision, such as `dSqrt()`, `dSin()`, `dCos()` and
`dFabs()`.

### 4.1.2 Vectors, matrices and quaternions {#conventions_vectors}

Vectors, matrices and quaternions are plain C arrays of dReal. ODE stores 3-vectors and the rows of 3×3 matrices
with one element of padding, so that each occupies four dReal values. A 3-vector and a row of a matrix therefore have
the same layout, and the same code can process either.

| Type | Elements | Contents |
|---|---|---|
| dVector3 | 4 | x, y, z, then one unused padding element |
| dVector4 | 4 | four values; for example a plane's a, b, c, d |
| dMatrix3 | 12 | a 3×3 matrix stored row by row, each row padded to 4 elements |
| dMatrix4 | 16 | a 4×4 matrix stored row by row |
| dMatrix6 | 48 | a 6×6 matrix with each row padded to 8 elements; no public function uses it |
| dQuaternion | 4 | w, x, y, z: the real part first, then the three imaginary parts |

So in a dMatrix3 `R`, the element in row `i` and column `j` (both counted from 0) is `R[i*4 + j]`, and `R[3]`,
`R[7]` and `R[11]` are padding:

\f[
R = \begin{pmatrix}
R_{0} & R_{1} & R_{2} \\
R_{4} & R_{5} & R_{6} \\
R_{8} & R_{9} & R_{10}
\end{pmatrix}
\f]

Vectors are column vectors, multiplied on the right of a matrix. A body's rotation matrix maps coordinates relative
to the body to world coordinates: a point `p` fixed in the body is at `pos + R·p` in the world, where `pos` is the
body's position. The columns of `R` are therefore the body's x, y and z axes expressed in world coordinates.

`common.h` also names the indices, which can make code clearer: `dV3E_X`, `dV3E_Y` and `dV3E_Z` for a dVector3,
`dM3E_XX` to `dM3E_ZZ` for the elements of a dMatrix3 (for example `dM3E_YZ` is row y, column z), and `dQUE_R`,
`dQUE_I`, `dQUE_J` and `dQUE_K` for a dQuaternion.

A unit quaternion and a rotation matrix describe the same orientation, and ODE keeps both for each body. The rotation
functions in `rotation.h` build them and convert between them, for example dRFromAxisAndAngle(), dQFromAxisAndAngle(),
dRfromQ() and dQfromR() (see [rotation functions](@ref support_rotation)).

\warning Always pass a full dMatrix3, never a `dReal[9]`. C converts any `dReal` array to a pointer when you pass it,
so the compiler doesn't complain, but ODE uses the padded layout: a 3×3 matrix without padding is misread, and
functions that fill a matrix, such as dBodyCopyRotation(), write all 12 elements, which overruns a smaller array.
Declare vectors as dVector3 too, rather than `dReal[3]`, so that they have the size the API declares.

## 4.2 Objects and IDs {#conventions_ids}

ODE never lets you see the inside of its objects. Each kind of object is reached through an ID, an opaque pointer to
an internal structure:

| ID type | Object |
|---|---|
| dWorldID | a world, holding bodies and joints |
| dBodyID | a rigid body |
| dJointID | a joint |
| dJointGroupID | a group of joints, used for contact joints |
| dSpaceID | a collision space |
| dGeomID | a geom (collision shape) |
| dTriMeshDataID | the triangle data of one or more triangle mesh geoms |
| dHeightfieldDataID | the height data of one or more heightfield geoms |
| dThreadingImplementationID, dThreadingThreadPoolID | threading support |

The structures behind the IDs are internal to ODE and not declared in its headers, so you can only use an ID by
passing it to ODE's functions. The value 0 means "no object" where the API allows it: for example, a joint attached to
0 instead of a second body is attached to the static environment.

### 4.2.1 Creating and destroying objects {#conventions_create}

Every kind of object has functions that create it and a function that destroys it. Create functions return the new
object's ID:

| Object | Created with | Destroyed with |
|---|---|---|
| world | dWorldCreate() | dWorldDestroy() |
| body | dBodyCreate() | dBodyDestroy() |
| joint | dJointCreateBall(), dJointCreateHinge() and the other dJointCreate* functions | dJointDestroy() |
| joint group | dJointGroupCreate() | dJointGroupDestroy() |
| space | dSimpleSpaceCreate(), dHashSpaceCreate(), dQuadTreeSpaceCreate(), dSweepAndPruneSpaceCreate() | dSpaceDestroy() |
| geom | dCreateSphere(), dCreateBox() and the other dCreate* functions | dGeomDestroy() |
| triangle mesh data | dGeomTriMeshDataCreate() | dGeomTriMeshDataDestroy() |
| heightfield data | dGeomHeightfieldDataCreate() | dGeomHeightfieldDataDestroy() |

Objects contain or refer to each other, and destroying one has these effects on the others:

- Destroying a world destroys all its bodies and all its joints that are not in a joint group. Joints in a group are
  detached from the world and from their bodies but not freed, and ODE prints a warning through the message handler.
  Empty or destroy the group before the world to avoid this.
- Destroying a body detaches the joints and geoms attached to it, but doesn't destroy them. A geom whose body is
  destroyed stays where it was, as a static geom.
- Destroying a joint that belongs to a group does nothing: a group's joints are destroyed together, by
  dJointGroupEmpty() or dJointGroupDestroy().
- Destroying a geom removes it from its space first.
- Destroying a space also destroys the geoms it contains, unless you turned that off with dSpaceSetCleanup(), in
  which case they are only removed from it.
- A geom or a space can't be in more than one space at a time.

Mesh and heightfield data objects are shared by the geoms that use them, so destroy the geoms first and the data
afterwards. Data objects may also refer to your own arrays rather than copies of them (see
[pointers you give to ODE](@ref conventions_pointers_in)).

Call dInitODE2() before you create any object and dCloseODE() after you have destroyed them all
(see [initialization](@ref support_init)).

### 4.2.2 User data {#conventions_user_data}

Worlds, bodies, joints and geoms each have room for one pointer that ODE stores and never uses: set it with
dWorldSetData(), dBodySetData(), dJointSetData() or dGeomSetData(), and read it back with the matching Get function.
Use it to get from an ODE object back to the object in your program that owns it, for example from the two geoms in
a collision callback to your game entities. ODE doesn't free what the pointer points to.

## 4.3 Passing arguments and getting results {#conventions_arguments}

### 4.3.1 Setting values {#conventions_setters}

Most functions that set a vector take its components as separate dReal arguments, so you can pass constants
directly:

```c
dBodySetPosition(body, 0, 0, REAL(1.5));
dBodySetLinearVel(body, REAL(2.0), 0, 0);
```

Matrices and quaternions are passed as arrays, for example dBodySetRotation() takes a `const dMatrix3` and
dBodySetQuaternion() a `const dQuaternion`. Array parameters that ODE only reads are generally declared `const`.

### 4.3.2 Getting values {#conventions_getters}

Functions that return a vector, a matrix or a quaternion come in two forms:

- Get functions, such as dBodyGetPosition(), dBodyGetRotation() and dGeomGetPosition(), return a `const dReal *`
  that points into ODE's own data. They are fast because nothing is copied.
- Copy functions, such as dBodyCopyPosition(), dBodyCopyRotation() and dGeomCopyPosition(), write the values into an
  array that you provide.

Don't keep a pointer returned by a Get function. The data it points to changes when the world is stepped or when you
change the object, and for a geom with an offset it is only brought up to date when ODE needs it, for example when
collision detection runs or when you call one of the geom's Get or Copy functions. The pointer itself can also become
invalid: the header documentation of these functions only promises that it is valid until the object or the system it
belongs to changes, and a geom's position and rotation do move to a different place in memory when you attach the geom
to a body, detach it, or change its offset. Use a Get function to read values straight away, and a Copy function to keep
them; never write through the returned pointer.

### 4.3.3 Pointers you give to ODE {#conventions_pointers_in}

Some functions keep a pointer you pass them instead of copying the data, and use it later:

- the user data pointers described in [user data](@ref conventions_user_data);
- the dJointFeedback structure passed to dJointSetFeedback(), which ODE fills in at each step
  (see [joint feedback](@ref joints_feedback));
- the vertex and index arrays passed to the dGeomTriMeshDataBuild* functions
  (see [triangle meshes](@ref collision_trimesh)), and the height data of a heightfield, unless you ask ODE to copy
  it.

Keep such memory valid and in place for as long as ODE may use it, which is usually until you destroy the object or
pass another pointer.

### 4.3.4 Return values {#conventions_returns}

Functions that can fail without it being a programming error report it through their return value: dWorldStep() and
dWorldQuickStep() return 0 when they run out of memory, for instance. Functions that test something return an `int`
that is non-zero for "true". Programming errors, such as a null ID or an invalid parameter, are not reported through
return values but checked in debug builds (see [debugging](@ref conventions_debugging)).

## 4.4 C and C++ {#conventions_c_cpp}

ODE is written in C++, but its API is a C API: every public header can be included from C, and every function has C
linkage. The same API works unchanged from C++, and it is the only API this manual describes.

When you include `ode/ode.h` from C++, you also get a set of C++ wrapper classes from `ode/odecpp.h` and
`ode/odecpp_collision.h`: `dWorld`, `dBody`, `dJointGroup`, a class for each joint type such as `dHingeJoint`, and for
collision `dSpace`, `dSimpleSpace`, `dHashSpace`, `dGeom`, `dSphere`, `dBox` and others. Each class holds an ID,
creates the object in its constructor or its `create()` method and destroys it in its destructor, and its methods call
the corresponding C functions. Objects of these classes can't be copied. They convert to their ID, so you can mix
them with the C API. Some of the demos use them (see [the demos chapter](@ref manual_demos)). This manual doesn't
cover them further; read the two headers for the details.

Because the library is C++, a C program that links ODE statically must also link the C++ standard library (see
[linking](@ref building_pkgconfig)).

## 4.5 Debugging {#conventions_debugging}

### 4.5.1 Debug and release builds {#conventions_debug_builds}

How much ODE checks depends on how the library itself was built, not on how you build your program (see
[debug checks](@ref building_debug)):

- A **debug build** of ODE checks the arguments of its API functions (for example that IDs are not null, that a joint
  is of the type the function expects, that a mass is positive or that a step size is greater than zero) and many of
  its own internal assumptions. A failed check reports what went wrong and where, then stops the program.
- A **release build** defines `dNODEBUG` and leaves those checks out. An invalid argument is then not detected: the
  program may crash later, corrupt memory or simulate nonsense.

Develop and test with a debug build of ODE, and switch to a release build when your program works. dGetConfiguration()
includes the token `ODE_EXT_no_debug` in a release build, so a program can tell which kind it has.

Some problems that are not programming errors are reported in both kinds of build, as messages that don't stop the
program, for example a warning when you destroy a world that still contains joints in a group. A debug build adds
messages for suspicious but not fatal input, such as a vector of zero length where a direction is expected.

### 4.5.2 Errors, debug messages and messages {#conventions_reporting}

ODE reports problems at three levels:

| Level | Used for | After reporting |
|---|---|---|
| error | fatal errors; the library itself currently reports none at this level | the program exits, with status 1 |
| debug | failed checks, in a debug build | the program aborts, so a debugger stops there |
| message | warnings and information | the program continues |

Each report carries a number, the error code, and a printf-style message. The codes are defined in `common.h`:
`d_ERR_UNKNOWN` (0) for unspecified problems, `d_ERR_IASSERT` (1) for a failed internal check, which indicates a bug
in ODE or a corrupted object, `d_ERR_UASSERT` (2) for a failed check of an argument you passed and for the debug
build's messages about your input, and `d_ERR_LCP` (3) for a problem inside the constraint solver.

By default ODE writes the reports to the standard error output, prefixed with "ODE Error", "ODE INTERNAL ERROR" or
"ODE Message" and the code. On Windows, errors and debug reports are shown in a message box instead.

You can replace the default behavior at each level with a handler function of your own, for example to send the
reports to your program's log, to save the simulation state before the program stops, or to break into a debugger.
A handler can't make ODE carry on after an error or a failed check: when the handler returns, the program exits or
aborts as described above. [The support chapter](@ref manual_support) describes the functions that set and get the
handlers and that let your own code report problems the same way.
