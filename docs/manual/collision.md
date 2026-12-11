# 9 Collision detection {#manual_collision}

ODE has two largely independent halves: the dynamics engine, which moves bodies and enforces joints, and a collision
detection library, which finds where shapes touch. This chapter covers the collision library: the shapes it knows
(geoms), how it organizes them into spaces to avoid testing every pair, how it reports contact points, and how you
turn those points into contact joints that the dynamics engine can use. The C++ wrappers in `odecpp_collision.h`
wrap the same functions; they aren't described here.

## 9.1 Overview {#collision_overview}

A *geom* is a collision shape: a sphere, a box, a triangle mesh and so on. A *body* (see
[the body chapter](@ref manual_bodies)) carries mass and velocity but has no shape. The two meet through
dGeomSetBody(): a geom attached to a body follows it, so when the world steps and the body moves, the geom moves
with it. A geom without a body stays where you put it and acts as fixed scenery, such as the ground or a wall. A body
can have several geoms, which is how you build objects with complicated shapes (see
[composite objects](@ref collision_composite)), and it can also have none, in which case it never collides with
anything.

Each simulation step usually goes like this (see also [collision handling](@ref concepts_collision_handling) and
[the typical simulation loop](@ref concepts_typical_code)):

1. Call dSpaceCollide() on the space that holds your geoms. It finds pairs of geoms whose bounding boxes overlap
   and calls a function you supply, the *near callback*, for each pair.
2. In the near callback, call dCollide() on the pair. It computes the actual contact points, if any.
3. For each contact point, fill in the surface properties (friction, bounce and so on) and create a contact joint
   with dJointCreateContact(), usually in a joint group that holds only contacts.
4. Step the world, then empty the contact group with dJointGroupEmpty() before the next step.

Nothing forces you to use ODE's collision detection. The dynamics engine only needs contact joints, and a contact
joint only needs a position, a normal, a depth and surface parameters, so you can produce them with another library
(see [using another collision library](@ref collision_other_library)). Likewise you can use the collision library
on its own, for example for ray casts or overlap queries, without creating a world or bodies.

## 9.2 Supported collision tests {#collision_tests}

dCollide() dispatches each pair of geoms to a collider function chosen by the two geom classes. The table below
lists which class pairs have a collider. It is symmetric: the order in which you pass the geoms doesn't matter.

| | Sphere | Box | Capsule | Cylinder | Plane | Ray | Convex | Trimesh | Heightfield |
|---|---|---|---|---|---|---|---|---|---|
| **Sphere** | yes | yes | yes | yes | yes | yes | yes, C | T | yes |
| **Box** | yes | yes | yes | yes, C | yes | yes | yes, C | T | yes |
| **Capsule** | yes | yes | yes | C | yes | yes | yes, C | T | yes |
| **Cylinder** | yes | yes, C | C | C | yes | yes | C | T | yes |
| **Plane** | yes | yes | yes | yes | no | yes | yes | T | no |
| **Ray** | yes | yes | yes | yes | yes | no | yes | T | yes |
| **Convex** | yes, C | yes, C | yes, C | C | yes | yes | yes, C | T + C | yes |
| **Trimesh** | T | T | T | T | T | T | T + C | T | T |
| **Heightfield** | yes | yes | yes | yes | no | yes | yes | T | no |

- **yes**: always available.
- **T**: available only when ODE is built with a triangle mesh library (OPCODE, the default, or GIMPACT).
- **C**: available only when ODE is built with libccd and the option for that pair is on.
- **yes, C**: ODE has its own collider for the pair; a libccd-based one replaces it when libccd and the option for
  that pair are on.
- **T + C**: needs both. The convex–trimesh collider is registered whenever a trimesh library is present, but
  without libccd it never returns contacts.
- **no**: no collider. dCollide() returns 0 for the pair.

The libccd colliders are selected with the CMake options `ODE_WITH_LIBCCD` and `ODE_WITH_LIBCCD_BOX_CYL`,
`ODE_WITH_LIBCCD_CAP_CYL`, `ODE_WITH_LIBCCD_CYL_CYL`, `ODE_WITH_LIBCCD_CONVEX_BOX`, `ODE_WITH_LIBCCD_CONVEX_CAP`,
`ODE_WITH_LIBCCD_CONVEX_CYL`, `ODE_WITH_LIBCCD_CONVEX_SPHERE` and `ODE_WITH_LIBCCD_CONVEX_CONVEX`, which default
to on once `ODE_WITH_LIBCCD` is on. The trimesh library is chosen with `ODE_WITH_OPCODE` and `ODE_WITH_GIMPACT`.
See [the build options](@ref building_options). At run time, dCheckConfiguration() tells you what the library was
built with: for example the tokens `ODE_EXT_trimesh`, `ODE_EXT_libccd` and `ODE_CCD_COLL_cyl_cyl`.

Three kinds of geoms aren't in the table, because what they collide with depends on something else:

- A space passed to dCollide() collides everything it contains with the other argument (see
  [collision detection](@ref collision_detection)).
- A geometry transform collides with whatever its encapsulated geom collides with (see
  [geometry transform](@ref collision_transform)).
- A user-defined class collides with the classes its collider lookup function handles (see
  [user-defined classes](@ref collision_user_classes)).

You can replace the collider for any pair of classes, built in or not, with dSetColliderOverride().

## 9.3 Contact points {#collision_contact_points}

dCollide() describes each place where two geoms touch with a dContactGeom:

- `pos`: the contact position in world coordinates. Each collider chooses it in its own way, typically on or
  between the two surfaces where they overlap.
- `normal`: a unit vector in world coordinates. It points into the first geom, `g1`: moving `g1` a distance
  `depth` along the normal, or moving `g2` the same distance the opposite way, separates the two geoms.
- `depth`: how far the geoms interpenetrate along the normal. It is zero or positive.
- `g1`, `g2`: the two geoms in contact. When you call dCollide() on two plain geoms they are the geoms you passed,
  in the same order. When you pass a space, or a geometry transform in its default mode, they are the geoms that
  actually touched.
- `side1`, `side2`: for a triangle mesh, the index of the triangle that was hit; -1 for other geom classes. In
  contacts between a heightfield and a triangle mesh, the triangle index currently ends up on the heightfield's
  side (`side1` when `g1` is the heightfield).

Because the normal points into `g1`, attach the contact joint to the body of `g1` first and the body of `g2`
second: dJointAttach(joint, dGeomGetBody(g1), dGeomGetBody(g2)). With the bodies swapped, the joint pushes them
into each other instead of apart.

The `flags` argument of dCollide() packs two things:

- The low 16 bits are the maximum number of contacts to generate. It must be at least 1, and `contact` must point to
  room for that many. Colliders may return fewer; some never return more than one.
- The bit `CONTACTS_UNIMPORTANT` (defined in `collision.h`) tells the colliders that honor it to return the first
  contacts they find instead of choosing the most useful ones. It is faster, and enough when you only need to know
  *whether* two geoms touch.

Leave all other bits zero.

The `skip` argument is the number of bytes between the start of one dContactGeom and the start of the next in the
output array, and must be at least `sizeof(dContactGeom)`. It lets dCollide() write straight into the `geom` member of an array of larger
structures. The usual case is an array of dContact: pass `&contacts[0].geom` and `sizeof(dContact)`.

dCollide() returns the number of contacts it wrote, starting at the first slot. It returns 0 without calling any
collider when both arguments are the same geom, or when both geoms are attached to the same body.

## 9.4 Contact surface {#collision_surface}

A contact joint is created from a dContact, which holds the dContactGeom that dCollide() filled in, a friction
direction `fdir1` and a dSurfaceParameters describing the two surfaces in contact. The `mode` field of
dSurfaceParameters is a bitwise OR of `dContact*` flags; `mu` is always used, and every other field is read only
when its flag is set, so you need to fill in only the fields you enable. The joint itself is described in
[the contact joint section](@ref joints_contact).

Friction acts in two directions perpendicular to the normal. Unless you set dContactFDir1, ODE picks them itself.
By default `mu` and the rolling coefficients are *force limits* (torque limits for rolling): the friction force in a
direction can't exceed `mu`, whatever the normal force. With the dContactApprox1 flags they become *coefficients*
that are multiplied by the normal force, which is closer to Coulomb friction. See
[the friction model](@ref concepts_friction).

| Flag | Fields | Effect |
|---|---|---|
| (none needed) | `mu` | Friction in direction 1, and in direction 2 too unless dContactMu2 is set. 0 means frictionless; dInfinity means the contact never slips. Negative values are treated as 0. |
| dContactMu2 (same value as dContactAxisDep) | `mu2` | Separate friction for direction 2. With dContactRolling, also makes `rho2` and `rhoN` separate (see below). |
| dContactFDir1 | `fdir1` (in dContact) | Use `fdir1` as friction direction 1 instead of a direction ODE chooses. It must be a unit vector perpendicular to the normal; ODE doesn't normalize it. Direction 2 is the cross product of the normal and `fdir1`. |
| dContactBounce | `bounce`, `bounce_vel` | Restitution. `bounce` runs from 0 (no bounce) to 1 (fully elastic). The bounce is applied only when the bodies approach faster than `bounce_vel`; a negative `bounce_vel` turns it off. |
| dContactSoftERP | `soft_erp` | [ERP](@ref concepts_erp) of the normal constraint, used instead of the world's. |
| dContactSoftCFM | `soft_cfm` | [CFM](@ref concepts_cfm) of the normal constraint, which makes the contact soft. |
| dContactMotion1, dContactMotion2 | `motion1`, `motion2` | Target relative speed of the surfaces along friction direction 1 or 2, as on a conveyor belt. |
| dContactMotionN | `motionN` | Target speed along the normal, pushing the surfaces apart. |
| dContactSlip1, dContactSlip2 | `slip1`, `slip2` | Force-dependent slip in direction 1 or 2: the surfaces slide at a speed proportional to the friction force, as tires do. It is applied as CFM on the friction constraint. |
| dContactRolling | `rho`, `rho2`, `rhoN` | Rolling and spinning friction. `rho` limits the torque about friction direction 1, `rho2` about direction 2 and `rhoN` about the normal (spinning). Without dContactAxisDep, `rho` is used for all three. |
| dContactInelastic | `inward_force_limit` | Lets the normal force pull as well as push, down to `inward_force_limit` (0 or negative, down to -dInfinity), so the contact can hold surfaces together. |
| dContactApprox1_1, dContactApprox1_2, dContactApprox1_N | none | Make limits proportional to the normal force: dContactApprox1_1 for sliding along friction direction 1 and rolling about it, dContactApprox1_2 the same for direction 2, dContactApprox1_N for spinning about the normal. |
| dContactApprox1 | none | All three of the above. dContactApprox0 (zero) uses fixed limits everywhere. |

Two world settings also shape every contact: the surface layer, a depth below which ODE doesn't push the bodies
apart, and the maximum correcting velocity. See [contact parameters](@ref world_contact_params).

To turn rolling friction off, clear dContactRolling rather than setting the coefficients to zero.

## 9.5 Geoms {#collision_geoms}

Every geom is created by a class-specific function such as dCreateSphere() or dCreateBox(), whose first argument is
the space to put the new geom in (0 for none). All geoms are destroyed with the same function, dGeomDestroy(), which
first removes the geom from its space and from its body. Like other ODE objects, geoms are referred to through IDs
(see [objects and IDs](@ref conventions_ids)); a dSpaceID is also a valid dGeomID, because a space is a kind of geom.

### 9.5.1 Placeable and non-placeable geoms {#collision_placeable}

Most geoms are *placeable*: they have a position and a rotation, and can be attached to a body. Their shape is
defined in their own local frame, usually centered on the geom's position, and the rotation turns that frame into
world coordinates. Spheres, boxes, capsules, cylinders, rays, convex hulls, triangle meshes, geometry transforms and
user-defined geoms are placeable.

*Non-placeable* geoms have no position or rotation of their own: their geometry is given directly in world
coordinates. Planes and spaces are non-placeable, and so are heightfields created with `bPlaceable` set to 0.
Setting or reading the position or rotation of a non-placeable geom, attaching it to a body or giving it an offset
is an error that debug builds report.

### 9.5.2 Attaching geoms to bodies {#collision_geom_body}

dGeomSetBody() attaches a placeable geom to a body. From then on the geom and the body share one position and
rotation: moving either moves the other, and when the world steps, the geom follows the body. dGeomGetBody() returns
the body, or 0. Passing 0 to dGeomSetBody() detaches the geom, which keeps the position and rotation it had, so it
stays where the body left it. Destroying a body detaches its geoms in the same way; it doesn't destroy them. To
visit the geoms of a body, use dBodyGetFirstGeom() and dBodyGetNextGeom().

Geoms attached to the same body never collide with each other: the spaces skip such pairs, and dCollide() returns
no contacts for them.

### 9.5.3 Geom offsets {#collision_offsets}

A geom attached to a body sits at the body's position by default, which for an ODE body is its center of mass.
An *offset* places the geom somewhere else in the body's frame, for example a wheel's collision shape that is not
at the car's center of mass, or the parts of a [composite object](@ref collision_composite).

- dGeomSetOffsetPosition(), dGeomSetOffsetRotation() and dGeomSetOffsetQuaternion() set the offset in the body's
  local coordinates.
- dGeomSetOffsetWorldPosition(), dGeomSetOffsetWorldRotation() and dGeomSetOffsetWorldQuaternion() compute the
  offset that puts the geom at the given world position or orientation, given where the body is now.
- dGeomGetOffsetPosition(), dGeomCopyOffsetPosition(), dGeomGetOffsetRotation(), dGeomCopyOffsetRotation() and
  dGeomGetOffsetQuaternion() read the offset; without one they return zero or the identity.
- dGeomClearOffset() removes the offset, putting the geom back at the body's position, and dGeomIsOffset() tells
  whether the geom has one.

The geom must already be attached to a body when you set an offset. Attaching it to a different body later
discards the offset, and so does detaching it. To remove an offset, call dGeomClearOffset() rather than setting a
zero offset: a zero offset is still an offset, and ODE keeps computing the geom's pose from it.

### 9.5.4 Position and orientation {#collision_geom_pose}

- dGeomSetPosition(), dGeomSetRotation() and dGeomSetQuaternion() place a placeable geom.
- dGeomGetPosition() and dGeomGetRotation() return pointers to the geom's internal data, valid until the geom
  changes; dGeomCopyPosition(), dGeomCopyRotation() and dGeomGetQuaternion() copy the values instead.
- dGeomGetRelPointPos() and dGeomGetPosRelPoint() convert points between the geom's frame and world coordinates;
  dGeomVectorToWorld() and dGeomVectorFromWorld() do the same for directions. On a non-placeable geom they return
  their input unchanged.

For a geom attached to a body, the setters move the *body*, and therefore every other geom attached to it. With an
offset, ODE moves the body so that the geom ends up where you asked. The getters always return the geom's own world
position and rotation, which for a geom without an offset is the body's.

\warning In the current code, dGeomSetQuaternion() on a geom whose offset includes a rotation gives the body the
requested orientation instead of the one that would give the geom that orientation. Use dGeomSetRotation() for such
geoms.

### 9.5.5 Bounding box, enabling and user data {#collision_geom_misc}

- dGeomGetAABB() returns the geom's axis-aligned bounding box as `{minx, maxx, miny, maxy, minz, maxz}`. ODE caches
  it and recomputes it only after the geom moves. For a space it is the box around everything in it, except for
  sweep-and-prune and quadtree spaces, which always report an infinite box. Unbounded geoms such as planes report
  infinite bounds in the directions in which they extend.
- dGeomDisable() makes the spaces skip a geom while leaving it in its space; dGeomEnable() brings it back and
  dGeomIsEnabled() returns the state. New geoms are enabled. dCollide() ignores the state: it collides disabled geoms
  if you call it on them. Geoms whose size is zero (a sphere of radius 0, a box with a zero side, and so on) are
  skipped by the spaces in the same way, though dGeomIsEnabled() still reports them as enabled.
- dGeomSetData() and dGeomGetData() store and return a pointer of yours, for example to the game object the geom
  belongs to. ODE never uses it.
- dGeomGetSpace() returns the space that contains the geom, or 0, and dGeomIsSpace() tells whether a geom is a space.

### 9.5.6 Geom classes {#collision_classes}

dGeomGetClass() returns the class of a geom as a number:

| Class number | Geom |
|---|---|
| dSphereClass | [sphere](@ref collision_sphere) |
| dBoxClass | [box](@ref collision_box) |
| dCapsuleClass | [capsule](@ref collision_capsule) |
| dCylinderClass | [cylinder](@ref collision_cylinder) |
| dPlaneClass | [plane](@ref collision_plane) |
| dRayClass | [ray](@ref collision_ray) |
| dConvexClass | [convex hull](@ref collision_convex) |
| dGeomTransformClass | [geometry transform](@ref collision_transform) |
| dTriMeshClass | [triangle mesh](@ref collision_trimesh) |
| dHeightfieldClass | [heightfield](@ref collision_heightfield) |
| dSimpleSpaceClass, dHashSpaceClass, dSweepAndPruneSpaceClass, dQuadTreeSpaceClass | [spaces](@ref collision_spaces), between dFirstSpaceClass and dLastSpaceClass |
| dFirstUserClass to dLastUserClass | [user-defined classes](@ref collision_user_classes) |

The total number of classes is dGeomNumClasses.

## 9.6 Spaces {#collision_spaces}

A space is a container of geoms whose job is to find, quickly, the pairs of geoms that might touch. Testing every
geom against every other costs time proportional to the square of their number; a space uses a cheaper preliminary
test on the axis-aligned bounding boxes, often with a spatial data structure, and passes only the pairs whose boxes
overlap to your near callback. That is the *broad phase*; dCollide() in the callback is the *narrow phase*.

A space is itself a non-placeable geom, so a space can contain other spaces. A geom can be in at most one space at
a time.

### 9.6.1 Space types {#collision_space_types}

- **Simple space**, created with dSimpleSpaceCreate(). It tests the bounding boxes of every pair of geoms it
  holds. That is fine for small numbers of geoms, and it is the natural choice for a small group that lives inside a
  larger space, such as the parts of one vehicle.
- **Hash space**, created with dHashSpaceCreate(). It sorts the bounding boxes into a hierarchy of grids whose cell
  sizes are powers of two, from \f$2^{\mathrm{minlevel}}\f$ to \f$2^{\mathrm{maxlevel}}\f$, and only tests boxes
  that share a cell, at the same level or a coarser one. Each geom goes into the grid whose cells are larger than
  the longest side of its box, but at most twice as large, or into the finest grid if its box is smaller than that.
  Geoms whose boxes are too large for the largest grid, including all geoms with infinite boxes such as planes, are
  tested against every other geom. dHashSpaceSetLevels() sets the two levels and dHashSpaceGetLevels() reads them;
  the defaults are -3 and 10, that is cells from 0.125 to 1024 units. Choose them so that most of your geoms fall
  inside the range.
- **Quadtree space**, created with dQuadTreeSpaceCreate(). It divides a rectangular region into four, each quarter
  into four again, and so on, `Depth` times. `Center` and `Extents` give the region's center and half-sizes; only
  their X and Y components are used, because the tree divides the XY plane and treats Z as up. Each geom is stored
  in the smallest block that contains its bounding box; geoms outside the region go into the root block and are
  tested against everything. The whole tree, \f$(4^{\mathrm{Depth}+1}-1)/3\f$ blocks, is allocated when the space is
  created, so keep `Depth` moderate.
- **Sweep-and-prune space**, created with dSweepAndPruneSpaceCreate(). It sorts the bounding boxes along one axis
  and tests for overlap on the other two only between boxes that overlap on the first. It re-sorts every time it
  collides, so it doesn't depend on objects moving slowly. The `axisorder` argument is one of `dSAP_AXES_XYZ`,
  `dSAP_AXES_XZY`, `dSAP_AXES_YXZ`, `dSAP_AXES_YZX`, `dSAP_AXES_ZXY` and `dSAP_AXES_ZYX`; the first letter is
  the sorting axis. Sort along an axis on which your objects are spread out, not the vertical one: if Y is up,
  `dSAP_AXES_XZY` or `dSAP_AXES_ZXY` usually works best. Geoms whose box is infinite along the sorting axis are tested
  against every other geom. The sort converts positions to single precision even in double-precision builds.

### 9.6.2 Choosing a space {#collision_choosing_space}

The hash space is a good default for most scenes. It handles objects of different sizes and needs no knowledge of
where they are. Use a simple space for small sets. A quadtree suits large, mostly flat Z-up worlds whose extent you
know in advance; if your world uses another up axis, the tree still divides X and Y and loses much of its benefit.
A sweep-and-prune space suits many objects spread along one or two horizontal axes.

Whatever the type, a space recomputes a geom's bounding box only after the geom moves, but each pass still goes
through all its geoms, static ones included, and pairs of static geoms reach your near callback like any other. With
a lot of static scenery, put it in a space of its own inside the main one. The moving objects are then tested
against it through dSpaceCollide2() (see [the near callback](@ref collision_near_callback)), and the static geoms
are never tested against each other.

### 9.6.3 Spaces inside spaces {#collision_nested_spaces}

Creating a space with another space as parent, or adding it with dSpaceAdd(), makes a hierarchy. dSpaceCollide()
on the outer space then treats each inner space as a single geom whose bounding box surrounds its contents: when
that box overlaps another geom, your callback receives the inner space as one of its arguments, and it is up to the
callback to look inside with dSpaceCollide2(). Collisions *within* the inner space aren't tested at all unless you
call dSpaceCollide() on it yourself. This lets you, for instance, keep each vehicle in its own simple space and
never test a vehicle's parts against each other.

Two settings matter for nested spaces:

- **Cleanup mode.** By default a space destroys the geoms it contains when it is destroyed, including contained
  spaces and their contents. dSpaceSetCleanup() with 0 turns this off, so that destroying the space only removes the
  geoms from it; dSpaceGetCleanup() reads the mode. Turn it off when the geoms must outlive the space, for example
  when other code destroys them later.
- **Sublevel.** When dSpaceCollide2() is given two spaces, it normally tests the contents of one against the
  contents of the other. If you give the spaces different sublevels with dSpaceSetSublevel(), it looks only inside
  the space with the greater sublevel, and passes the other space to your callback as a single geom. ODE doesn't
  update sublevels when you move spaces around in the hierarchy; they start at 0 and only change when you set them.
  dSpaceGetSublevel() reads the value.

### 9.6.4 Space functions {#collision_space_functions}

- dSpaceDestroy() destroys a space (dGeomDestroy() does the same).
- dSpaceAdd() and dSpaceRemove() add a geom to a space and remove it. The create functions add a geom for you when
  you pass a space. dSpaceQuery() tells whether a geom is directly in a given space.
- dSpaceGetNumGeoms() and dSpaceGetGeom() let you visit the geoms directly in a space by index, from 0 to the count
  minus 1. Visiting them in increasing order is fast; random access can be slow. The indices change when geoms are
  added, removed or moved, so don't move geoms during such a loop. Quadtree spaces don't implement dSpaceGetGeom():
  it reports an internal error and aborts.
- dSpaceClean() brings the cached bounding boxes and internal structures of the space, and of the spaces inside it,
  up to date for every geom that moved. The collision functions do this themselves; call it when you need the space
  up to date without colliding.
- dSpaceGetClass() returns the space's class number.
- dSpaceSetCleanup(), dSpaceGetCleanup(), dSpaceSetSublevel() and dSpaceGetSublevel() are described
  [above](@ref collision_nested_spaces).
- dSpaceSetManualCleanup() and dSpaceGetManualCleanup() mark a space for manual cleanup of the per-thread data
  that collision functions keep. Call dSpaceSetManualCleanup() with 1 right after creating each space when you
  initialize ODE with `dInitFlagManualThreadCleanup` (see [initialization](@ref support_init)). The triangle mesh
  colliders expect both geoms of a pair to be in spaces with the same setting.

While dSpaceCollide() or dSpaceCollide2() is running on a space, the space is locked: adding or removing geoms,
moving them, or changing their category and collide bits is an error that debug builds report. Make those changes
before or after collision detection, not in the near callback.

## 9.7 Collision detection {#collision_detection}

Three functions do the work:

- dSpaceCollide() finds the candidate pairs among the geoms directly inside one space and calls your near callback
  for each. It doesn't look inside spaces contained in that space; those reach the callback as single geoms.
- dSpaceCollide2() finds the candidate pairs between two objects, each of which may be a geom or a space: a geom
  against the contents of a space, the contents of one space against those of another (subject to the
  [sublevels](@ref collision_nested_spaces)), or two plain geoms. Given the same space twice, it behaves like
  dSpaceCollide(). The callback receives each pair in the same order as the arguments: first the geom from the first
  argument, then the one from the second.
- dCollide() is the narrow phase: it computes the contact points between two geoms, as described in
  [contact points](@ref collision_contact_points). Given a space, it collides everything in the space with the other
  argument and returns all the contacts together, which is convenient but leaves you no say over individual pairs.

The two space functions pass a pair to the callback only when the geoms aren't attached to the same body, their
[category and collide bits](@ref collision_bits) match, and their bounding boxes overlap. Overlapping boxes don't
mean the shapes touch, so expect dCollide() to return 0 for many pairs. Pairs of geoms that both have no body do
reach the callback.

The space functions skip disabled geoms in the space they search. In the current code dSpaceCollide2() doesn't check
the enabled state of a geom you pass it directly, nor, when you pass two spaces, of the geoms of the space it
iterates over (the one with fewer geoms).

### 9.7.1 The near callback {#collision_near_callback}

The callback has the type dNearCallback: it receives the `data` pointer you gave to dSpaceCollide() or
dSpaceCollide2(), and two geoms. A typical callback does three things: if either geom is a space, it looks inside
with dSpaceCollide2(), passing itself as the callback; otherwise it calls dCollide() and turns the contacts into
contact joints. The sketch below keeps the world and the contact group in a structure passed through `data`:

```c
#define MAX_CONTACTS 8

typedef struct {
    dWorldID world;
    dJointGroupID contact_group;
} CollisionContext;

static void near_callback(void *data, dGeomID o1, dGeomID o2)
{
    CollisionContext *ctx = (CollisionContext *)data;
    dContact contacts[MAX_CONTACTS];
    dBodyID b1, b2;
    int i, n;

    if (dGeomIsSpace(o1) || dGeomIsSpace(o2)) {
        /* A space against a geom or another space: test their contents. */
        dSpaceCollide2(o1, o2, data, &near_callback);
        return;
    }

    b1 = dGeomGetBody(o1);
    b2 = dGeomGetBody(o2);
    if (!b1 && !b2)
        return; /* two pieces of static scenery */

    n = dCollide(o1, o2, MAX_CONTACTS, &contacts[0].geom, sizeof(dContact));
    for (i = 0; i < n; i++) {
        dJointID joint;
        contacts[i].surface.mode = dContactApprox1;
        contacts[i].surface.mu = 0.5;
        joint = dJointCreateContact(ctx->world, ctx->contact_group, &contacts[i]);
        dJointAttach(joint, b1, b2);
    }
}
```

Each step, you then call dSpaceCollide(space, &context, &near_callback) on the top-level space. If some inner
spaces also need their contents collided with each other, call dSpaceCollide() on each of them once per step as
well. Don't do that from the callback: the callback may receive the same inner space many times in one pass, once
for each geom its bounding box overlaps, and would create duplicate contacts.

Some common refinements:

- Skip pairs of bodies that are already connected by a joint, with dAreConnectedExcluding(b1, b2,
  dJointTypeContact), when the joint should keep them from colliding.
- Choose the surface parameters per pair, for example from the user data of the geoms (dGeomGetData()).
- Ask for fewer contacts for cheap pairs and more for boxes resting on each other; more contacts make stacks more
  stable but cost solver time.

The callback must not add, remove or move geoms of a space that is being collided; see
[space functions](@ref collision_space_functions).

## 9.8 Category and collide bits {#collision_bits}

Each geom has two bit fields, at least 32 bits wide (they are `unsigned long`): the *category* bits say which groups
the geom belongs to, and the *collide* bits say which groups it wants to collide with. dGeomSetCategoryBits(),
dGeomSetCollideBits(), dGeomGetCategoryBits() and dGeomGetCollideBits() set and read them. New geoms have all bits
set in both fields, so by default everything collides with everything.

The spaces test the bits before the bounding boxes, and drop the pair unless *either* geom wants the other: the
category of the first must share a bit with the collide field of the second, or the other way round. Because a
single match in either direction is enough, keeping a geom away from a group means configuring both sides. In the
example below, debris collides with the ground and nothing else. The robot, like every other geom, has to give up
its default bits, which would otherwise both put it in the ground's category and make it want debris:

```c
/* Spaces keep a pair (a, b) only if
 *   (category(a) & collide(b)) != 0  ||  (category(b) & collide(a)) != 0  */
enum {
    CAT_GROUND = 1 << 0,
    CAT_DEBRIS = 1 << 1,
    CAT_OTHER  = 1 << 2
};

static void set_up_bits(dGeomID ground, dGeomID debris, dGeomID robot)
{
    dGeomSetCategoryBits(ground, CAT_GROUND);
    dGeomSetCollideBits(ground, ~0ul);

    dGeomSetCategoryBits(debris, CAT_DEBRIS);
    dGeomSetCollideBits(debris, CAT_GROUND);

    dGeomSetCategoryBits(robot, CAT_OTHER);
    dGeomSetCollideBits(robot, ~(unsigned long)CAT_DEBRIS);
}
```

Two debris geoms never pair up, because neither has `CAT_DEBRIS` in its collide bits, and the robot doesn't pair
with debris because neither side matches. The ground pairs with everything.

The test is applied only by the space functions, including dCollide() when one of its arguments is a space.
dCollide() on two plain geoms ignores the bits. Spaces have bits too: when an outer space tests an inner space
against another geom, it uses the inner space's bits, so a mismatch skips the inner space as a whole without looking
at its contents.

## 9.9 Geometry classes {#collision_geom_classes}

Shapes are described in the geom's local frame, with the geom's position at the origin unless stated otherwise.
Lengths are in whatever units you use for the rest of the simulation.

### 9.9.1 Sphere {#collision_sphere}

dCreateSphere() creates a sphere of the given radius centered on the geom's position. dGeomSphereSetRadius() and
dGeomSphereGetRadius() set and read the radius. dGeomSpherePointDepth() returns how deep a world point lies inside
the sphere: positive inside, zero on the surface, negative outside.

### 9.9.2 Box {#collision_box}

dCreateBox() creates a box centered on the geom's position, with full side lengths `lx`, `ly` and `lz` along its
local X, Y and Z axes. dGeomBoxSetLengths() and dGeomBoxGetLengths() set and read the lengths, and
dGeomBoxPointDepth() works as for the sphere.

### 9.9.3 Plane {#collision_plane}

dCreatePlane() creates an infinite plane with the equation \f$ a x + b y + c z = d \f$ in world coordinates. The
vector \f$(a, b, c)\f$ is the plane's normal: the solid half-space lies behind it, where \f$ a x + b y + c z < d \f$,
and the normal points out into free space. ODE scales all four parameters so that the normal has unit length; a zero
normal is replaced by the plane \f$ x = 0 \f$. A ground plane for a world with Z up is therefore
dCreatePlane(space, 0, 0, 1, 0).

Planes are non-placeable: you can't move them with dGeomSetPosition() or attach them to bodies. Change them with
dGeomPlaneSetParams() and read them, normalized, with dGeomPlaneGetParams(). dGeomPlanePointDepth() returns
\f$ d - (a x + b y + c z) \f$, positive for points inside the solid half-space.

### 9.9.4 Capsule {#collision_capsule}

dCreateCapsule() creates a capsule: a cylinder of the given radius and length along the local Z axis, closed at
each end by a hemisphere of the same radius. `length` doesn't include the caps, so the capsule is
\f$ \mathrm{length} + 2\,\mathrm{radius} \f$ long overall, centered on the geom's position. A length of 0 gives a
sphere. dGeomCapsuleSetParams() and dGeomCapsuleGetParams() set and read the two dimensions, and
dGeomCapsulePointDepth() works as for the sphere. Capsules used to be called capped cylinders; the old names
dCreateCCylinder, dGeomCCylinderSetParams, dGeomCCylinderGetParams, dGeomCCylinderPointDepth and dCCylinderClass
remain as macros for the new ones.

A capsule's surface is smooth everywhere, so it slides and rolls over edges and seams without catching on them.
That makes it a common choice for limbs and characters.

### 9.9.5 Cylinder {#collision_cylinder}

dCreateCylinder() creates a flat-ended cylinder of the given radius whose axis is the local Z axis. Here `length` is
the full length, and the cylinder is centered on the geom's position. dGeomCylinderSetParams() and
dGeomCylinderGetParams() set and read the dimensions; there is no point depth function.

Cylinders have built-in colliders with spheres, boxes, planes, rays and heightfields, and with triangle meshes when
a trimesh library is present. Cylinder–cylinder, cylinder–capsule and cylinder–convex collisions exist only when
ODE is built with libccd, which can also replace the built-in box–cylinder collider (see
[supported collision tests](@ref collision_tests)). Without libccd, two cylinders pass through each other.

### 9.9.6 Ray {#collision_ray}

A ray is a line segment used to probe the scene. dCreateRay() creates one with the given length. The segment
starts at the geom's position and runs along the local +Z axis, that is, along the third column of the geom's
rotation matrix. dGeomRaySet() sets the start point and the direction (which ODE normalizes) in one call, and
dGeomRayGet() reads them back; dGeomRaySetLength() and dGeomRayGetLength() set and read the length. Like any
placeable geom, a ray can also be moved with dGeomSetPosition() and dGeomSetRotation(), or attached to a body, for
example as a distance sensor.

A ray contact doesn't describe interpenetration. With the ray as `g1`, the contact means:

- `pos` is the point where the ray hits the surface;
- `depth` is how far along the ray that point lies, measured from the ray's origin;
- `normal` is the normal of the hit surface there.

Against primitive shapes, a ray reports at most one contact, the nearest hit within its length. When a ray starts
inside a sphere or a box, the contact is the point where it leaves the shape, with the normal pointing back inside.
Against a triangle mesh it may report one per triangle hit, up to the number you asked for. Rays don't collide with
other rays.

Three flags change how a ray is tested against triangle meshes; other colliders ignore them:

- dGeomRaySetFirstContact(): stop at the first triangle found, which is not necessarily the nearest. Fast, for
  yes-or-no visibility tests.
- dGeomRaySetBackfaceCull(): ignore triangles whose back faces the ray.
- dGeomRaySetClosestHit(): report only the nearest triangle hit.

dGeomRayGetFirstContact(), dGeomRayGetBackfaceCull() and dGeomRayGetClosestHit() read them. The GIMPACT library only
honors the closest-hit flag, and always reports a single contact. dGeomRaySetParams() and dGeomRayGetParams() are
deprecated forms of the first two pairs.

Rays are usually queries, not physical objects: turning a ray contact into a contact joint makes little sense. A
convenient pattern is to keep rays out of the main space (or filter them with
[category bits](@ref collision_bits)), and test each ray against the scene with dSpaceCollide2(ray, space, ...),
using a separate callback that calls dCollide() and records the hits.

### 9.9.7 Convex hull {#collision_convex}

dCreateConvex() creates a convex polyhedron from three arrays, all in the geom's local frame:

- `planes`: `planecount` planes of four dReal each, \f$(n_x, n_y, n_z, d)\f$, one per face. Each describes the face's
  plane as \f$ \mathbf{n} \cdot \mathbf{p} = d \f$, with \f$ \mathbf{n} \f$ a unit normal pointing out of the shape.
- `points`: `pointcount` vertices of three dReal each, packed (not padded like dVector3).
- `polygons`: for each face, in the same order as `planes`, the number of vertices of the face followed by that
  many indices into `points`, listed counter-clockwise as seen from outside the shape.

The local origin must lie inside the shape, so every \f$ d \f$ is positive. Debug builds print a warning for a
plane that doesn't contain the origin and for a face that appears to be listed clockwise. ODE keeps pointers to
the arrays rather than copies, so they must stay valid as long as the geom exists; several geoms can share them.

dGeomSetConvex() replaces the arrays of an existing convex geom.

\warning In the current code dGeomSetConvex() doesn't rebuild the list of edges that the built-in convex–convex
collider uses, and doesn't mark the geom's bounding box out of date. To change a convex geom's shape, destroy it and
create a new one.

### 9.9.8 Triangle mesh {#collision_trimesh}

A triangle mesh (trimesh) geom can represent any shape made of triangles: terrain, buildings, or arbitrary objects.
It needs a trimesh library compiled into ODE: OPCODE, the default, or GIMPACT (see
[the build options](@ref building_options)). Without one, the trimesh functions exist but do nothing, and trimesh
geoms collide with nothing.

The mesh geometry lives in a separate *trimesh data* object (dTriMeshDataID), which holds the vertex and index
arrays and the library's acceleration structures. Several trimesh geoms can share one data object, each with its own
position, rotation and body.

#### 9.9.8.1 Building the mesh data

Create the data object with dGeomTriMeshDataCreate() and fill it with one of the build functions:

- dGeomTriMeshDataBuildSingle() takes single-precision vertices: each vertex record starts with three `float`
  coordinates, and records are `VertexStride` bytes apart. Each triangle record starts with three dTriIndex vertex
  indices, and records are `TriStride` bytes apart. `IndexCount` is the number of indices, three per triangle. The
  strides let you point ODE at arrays of larger structures, such as the vertex buffers of a renderer.
- dGeomTriMeshDataBuildDouble() is the same with `double` coordinates.
- dGeomTriMeshDataBuildSimple() takes dReal vertices laid out as dVector3, that is four dReal per vertex with the
  fourth unused, and tightly packed dTriIndex triples.
- dGeomTriMeshDataBuildSingle1(), dGeomTriMeshDataBuildDouble1() and dGeomTriMeshDataBuildSimple1() take an
  extra array with one unit normal per triangle, three dReal each. ODE uses these normals instead of computing them
  when it preprocesses the mesh, and the old OPCODE trimesh–trimesh collider uses them too.

dTriIndex is a 32-bit unsigned integer, or a 16-bit one when ODE is built with OPCODE and `ODE_16BIT_INDICES`.

ODE computes the normal of a triangle with vertices \f$ v_0, v_1, v_2 \f$ as
\f$ (v_1 - v_0) \times (v_2 - v_0) \f$, so the front of a triangle is the side from which its vertices appear
counter-clockwise. Wind all triangles of a mesh consistently, with the fronts facing out of solid objects.

The data object keeps pointers to your arrays, not copies: they must stay valid and unchanged for as long as the
data object is in use. If you move vertices without changing the triangles, call dGeomTriMeshDataUpdate() so that
OPCODE refits its bounding volume tree; with GIMPACT the call does nothing.

GIMPACT is stricter about the layout: it accepts only tightly packed `float` triples for the vertices and packed
triples of 32-bit indices, that is dGeomTriMeshDataBuildSingle() with strides of `3 * sizeof(float)` and
`3 * sizeof(dTriIndex)`. Debug builds report other layouts when you create the geom.

Then create geoms with dCreateTriMesh(), whose last three arguments are the optional callbacks described below.
dGeomTriMeshSetData() and dGeomTriMeshGetData() change and read the data object of a geom
(dGeomTriMeshGetTriMeshDataID() is the same as the latter). The example below builds a square of two triangles in
the XY plane, facing +Z:

```c
/* Static, so the arrays outlive the mesh data that points to them. */
static const float vertices[4][3] = {
    { 0.0f, 0.0f, 0.0f }, { 1.0f, 0.0f, 0.0f }, { 1.0f, 1.0f, 0.0f }, { 0.0f, 1.0f, 0.0f }
};
static const dTriIndex indices[2][3] = { { 0, 1, 2 }, { 0, 2, 3 } };

static dGeomID create_square(dSpaceID space, dTriMeshDataID *data_out)
{
    dTriMeshDataID data = dGeomTriMeshDataCreate();
    dGeomTriMeshDataBuildSingle(data, vertices, 3 * sizeof(float), 4,
                                indices, 6, 3 * sizeof(dTriIndex));
    *data_out = data;
    return dCreateTriMesh(space, data, NULL, NULL, NULL);
}
```

A geom doesn't own its data object. When you are done, destroy every geom that uses the data first, then the data
with dGeomTriMeshDataDestroy().

dGeomTriMeshGetTriangleCount() returns the number of triangles, dGeomTriMeshGetTriangle() the world coordinates of
a triangle's vertices, and dGeomTriMeshGetPoint() the world position of the point with barycentric coordinates
\f$(u, v)\f$ in a triangle, \f$ (1 - u - v)\, v_0 + u\, v_1 + v\, v_2 \f$.

#### 9.9.8.2 Preprocessing

Some colliders work better with extra information about how the triangles connect. dGeomTriMeshDataPreprocess2()
computes it once for a data object; its second argument is a bit mask of the things to build:

- `1U << dTRIDATAPREPROCESS_BUILD_CONCAVE_EDGES` marks the edges and vertices that are shared with neighboring
  triangles at concave or flat angles, so that colliders don't generate contacts against them. It costs one byte
  per triangle and is used by the OPCODE trimesh–capsule collider.
- `1U << dTRIDATAPREPROCESS_BUILD_FACE_ANGLES` stores the angles between neighboring faces, which the convex–trimesh
  collider uses. The optional third argument is an array indexed by these bit positions; its entry for face angles
  selects the storage: dTRIDATAPREPROCESS_FACE_ANGLES_EXTRA_BYTE_POSITIVE (the default, convex edges only, one byte
  per edge), dTRIDATAPREPROCESS_FACE_ANGLES_EXTRA_BYTE_ALL or dTRIDATAPREPROCESS_FACE_ANGLES_EXTRA_WORD_ALL (all
  edges, one or two bytes per edge).

Requesting an item that the data object already has is an error that debug builds report. The function returns 0
only when it runs out of memory. With GIMPACT, the concave edge request is ignored. dGeomTriMeshDataPreprocess() is
the older form that builds concave edge information only.

Preprocessing a large mesh takes time, so you can save the result: dGeomTriMeshDataGet2() with
`dTRIMESHDATA_USE_FLAGS` returns the concave edge buffer and its size, and dGeomTriMeshDataSet() with the same
identifier installs a saved buffer in a new data object, without copying it. With `dTRIMESHDATA_FACE_NORMALS` the
two functions read and set the per-triangle normals array. dGeomTriMeshDataGetBuffer() and
dGeomTriMeshDataSetBuffer() are deprecated forms of the concave edge calls.

#### 9.9.8.3 Callbacks

A trimesh geom can call your code while it is being collided:

- The *triangle callback* (dTriCallback, set with dGeomTriMeshSetCallback()) receives the mesh, the other geom and a
  triangle index, and returns 0 to make the collider ignore that triangle for this geom. You can use it for
  one-way platforms or for parts of a mesh that only some objects hit.
- The *array callback* (dTriArrayCallback, set with dGeomTriMeshSetArrayCallback()) receives, in one call, the
  indices of all triangles that the other geom might touch. It only informs you; it can't filter.
- The *ray callback* (dTriRayCallback, set with dGeomTriMeshSetRayCallback()) receives the mesh, the ray, the
  triangle hit and the barycentric coordinates \f$(u, v)\f$ of the hit point, and returns 0 to let the ray pass, for
  example where a texture is transparent.
- The *merge callback* (dTriTriMergeCallback, set with dGeomTriMeshSetTriMergeCallback()) is called when a collider
  merges contacts from two triangles into one. It receives the two triangle indices and returns the index to store in
  `side1` or `side2` for the merged contact, which lets you look up the material of the original triangles later.
  Without it, merged contacts get -1.

Each has a matching getter. The triangle and array callbacks are used by the OPCODE sphere, box, capsule and cylinder
colliders, and the triangle callback also by the OPCODE ray collider. The ray callback works with both libraries.
The merge callback is used by the trimesh–trimesh collider and by the OPCODE trimesh–sphere collider when it merges
contacts.

By default, the OPCODE trimesh–sphere collider returns one contact per triangle touched. dGeomLowLevelControl() can
make it merge them: pass the trimesh geom, dGeomColliderControlClass, dGeomColliderSetMergeSphereContactsControlCode
and a pointer to an `int` holding dGeomColliderMergeContactsValue_None, dGeomColliderMergeContactsValue_Normals
(average the normals) or dGeomColliderMergeContactsValue_Full (merge into a single contact), with `*dataSize` set to
`sizeof(int)`. dGeomColliderGetMergeSphereContactsControlCode reads the setting back. Only OPCODE trimesh geoms
accept this control; in debug builds, calling dGeomLowLevelControl() with a class or code that a geom doesn't
support triggers an assertion.

#### 9.9.8.4 Temporal coherence and last transform

With OPCODE, a trimesh geom can remember, for each geom it has collided with, the result of the last query, and use
it to speed up the next one. dGeomTriMeshEnableTC() turns this *temporal coherence* on or off for one geom class
(dSphereClass, dBoxClass or dCapsuleClass), and dGeomTriMeshIsTCEnabled() reads the setting. It is off by default.
The cache grows with the number of different geoms that touch the mesh; dGeomTriMeshClearTCCache() empties it.
The capsule and cylinder colliders currently read the dBoxClass setting rather than the dCapsuleClass one, so enable
it for dBoxClass to use it with capsules and cylinders.

dGeomTriMeshSetLastTransform() stores a 4×4 transform per geom, meant to be the geom's transform at the previous
step, and dGeomTriMeshGetLastTransform() returns it. Only the old OPCODE trimesh–trimesh collider, selected with the
CMake option `ODE_OLD_TRIMESH`, reads it, to estimate how the triangles moved; the default collider ignores it.

### 9.9.9 Heightfield {#collision_heightfield}

A heightfield is terrain described by a regular grid of height samples. Because the samples form a grid, ODE finds
the cells under a geom directly from its bounding box, without the search structures a triangle mesh needs, and
heightfields don't need a trimesh library.

As with triangle meshes, the samples live in a separate data object. Create it with dGeomHeightfieldDataCreate(),
then describe the samples with one of:

- dGeomHeightfieldDataBuildByte(), dGeomHeightfieldDataBuildShort(), dGeomHeightfieldDataBuildSingle() and
  dGeomHeightfieldDataBuildDouble(), for an existing array of `unsigned char`, `short`, `float` or `double`
  heights. With `bCopyHeightData` non-zero ODE copies the array; with 0 it keeps a pointer, and the array must
  outlive the data object.
- dGeomHeightfieldDataBuildCallback(), for heights that a function of yours (dHeightfieldGetHeight) returns on
  demand from the sample indices.

All take the same grid description:

- `width` and `depth`: the size of the terrain along its local X and Z axes.
- `widthSamples` and `depthSamples`: the number of samples along each, at least 2. Samples are evenly spaced, so a
  sample lies every \f$ \mathrm{width} / (\mathrm{widthSamples} - 1) \f$ units along X.
- `scale` and `offset`: each raw sample \f$ h \f$ becomes the height \f$ h \cdot \mathrm{scale} + \mathrm{offset} \f$.
- `thickness`: how far below the lowest sample the bounding box extends. A geom that sinks deep below the surface
  still overlaps the bounding box, so the space still passes it to the collider and the terrain can push it back.
  It isn't scaled.
- `bWrap`: 0 for a finite terrain; non-zero to repeat it endlessly along X and Z.

Heights are stored row by row: sample \f$(x, z)\f$, with \f$ x \f$ from 0 to `widthSamples` - 1 and \f$ z \f$ from 0
to `depthSamples` - 1, is element \f$ x + z \cdot \mathrm{widthSamples} \f$ of the array, and these are also the
indices passed to the callback. When wrapping, the pattern repeats every `width` and `depth` units, and the last
column and row of samples are never read: the first ones take their place.

The bounding box of a heightfield depends on its lowest and highest heights. For arrays, ODE finds them when you
build the data. For a callback it can't, and assumes infinite bounds, which makes the heightfield overlap everything
vertically. dGeomHeightfieldDataSetBounds() sets them explicitly (scale, offset and thickness are applied to the
values you give). Set them before creating the geom: an existing geom keeps its old bounding box until it moves.

dCreateHeightfield() creates the geom. The terrain is centered on the geom's position: it covers
\f$ -\mathrm{width}/2 \f$ to \f$ +\mathrm{width}/2 \f$ along local X and \f$ -\mathrm{depth}/2 \f$ to
\f$ +\mathrm{depth}/2 \f$ along local Z, with the heights along local +Y. If `bPlaceable` is 0, the geom is
non-placeable and stays in that position in world coordinates, centered on the origin with Y up. If it is non-zero,
you can move and rotate the geom like any placeable geom; in a Z-up world, rotate it by 90 degrees about the X axis
so that its local Y axis points up. dGeomHeightfieldSetHeightfieldData() and
dGeomHeightfieldGetHeightfieldData() change and read the data object of a geom.

A geom doesn't own its data object: destroy the geom, then the data with dGeomHeightfieldDataDestroy(). Heightfields
collide with spheres, boxes, capsules, cylinders, rays, convex hulls and (with a trimesh library) triangle meshes,
but not with planes or other heightfields.

### 9.9.10 Geometry transform {#collision_transform}

A geometry transform geom wraps another geom, the *encapsulated* geom, and gives it a position and rotation
relative to the transform. It was the original way to place a shape away from a body's center of mass: you attach
the transform to the body, and set the encapsulated geom's position and rotation relative to the body. Geom
[offsets](@ref collision_offsets) now do the same thing with less code and without the extra geom. All geometry
transform functions are marked deprecated, so MSVC, GCC and Clang warn when you use them, but they still work:

- dCreateGeomTransform() creates the transform; dGeomTransformSetGeom() and dGeomTransformGetGeom() set and read
  the encapsulated geom. The encapsulated geom must not be in a space or attached to a body; its position and
  rotation are interpreted relative to the transform.
- dGeomTransformSetCleanup() with 1 makes the transform destroy its encapsulated geom when it is destroyed or given
  another one; the default is 0. dGeomTransformGetCleanup() reads the mode.
- dGeomTransformSetInfo() with 1 makes the contacts report the transform itself as the colliding geom, instead of
  the encapsulated one; the default is 0. dGeomTransformGetInfo() reads the mode. With the default, `g1` or `g2` of
  a contact is the encapsulated geom, which has no body of its own, so take the body from the geoms passed to your
  callback.

## 9.10 User-defined geom classes {#collision_user_classes}

If none of the built-in classes fits, you can add up to four classes of your own (dMaxUserClasses). Describe the
class in a dGeomClass structure and register it with dCreateGeomClass(), after initializing ODE (see
[initialization](@ref support_init)). It returns the new class number, starting at dFirstUserClass. dCloseODE()
forgets all registered classes.

The fields of dGeomClass are:

- `bytes`: the size of the per-geom data block that ODE allocates for each geom of the class, filled with zeros.
  dGeomGetClassData() returns a pointer to it; store the shape's dimensions there.
- `collider`: a function of type dGetColliderFnFn that receives another class number and returns the collider
  function (dColliderFn) for your class against that class, or 0 if there is none. ODE asks once per pair of classes
  and remembers the answer. If two user classes both provide colliders for each other, ODE uses only one of them,
  whichever it asks first.
- `aabb`: a function of type dGetAABBFn that computes the geom's bounding box in world coordinates, in the same
  `{minx, maxx, miny, maxy, minz, maxz}` order as dGeomGetAABB(). For an unbounded shape, pass dInfiniteAABB().
- `aabb_test`: optional (0 if unused). After the spaces find that a geom's bounding box overlaps yours, they call it
  with your geom, the other geom and the other geom's box; return 0 if your shape can't touch that box, to save a
  call to the collider.
- `dtor`: optional; called when a geom of the class is destroyed, before ODE frees the data block.

A collider function has the same arguments as dCollide() and must behave like the built-in ones: your geom is always
its first argument, it writes at most the requested number of contacts with the given stride, fills in every field
of each dContactGeom (with the normal pointing into your geom, and `side1` and `side2` set to -1 unless your shape
has numbered parts), and returns the number of contacts. ODE reverses the result when your geom was the second
argument of dCollide().

dCreateGeom() creates a geom of a user class. The geom is placeable and starts outside any space, so add it to one
with dSpaceAdd(). Its position and rotation are available with the usual functions, from your collider and bounding
box functions too.

dSetColliderOverride() is a smaller tool: it replaces the collider for one pair of classes, built in or not, with a
function of yours, which receives geoms of the first class number as its first argument. Call it after initializing
ODE. Use it, for example, to plug in a different algorithm for one pair of shapes.

## 9.11 Composite objects {#collision_composite}

A body with several geoms behaves as one rigid object with a combined shape, for instance a table made of a top and
four legs. Use [geom offsets](@ref collision_offsets) to place each geom relative to the body, and give the body
the combined mass of the parts (see [mass functions](@ref support_mass) and [body mass](@ref bodies_mass)):

1. For each part, build its dMass in its own frame (dMassSetBox() and so on), turn it with dMassRotate() to the part's
   orientation within the object, move it with dMassTranslate() to the part's position, and accumulate it with
   dMassAdd().
2. The accumulated mass has its center of mass at some point \f$ \mathbf{c} \f$ of the object frame, but an ODE body's
   frame is always centered on its center of mass, and dBodySetMass() rejects a mass whose center isn't at the
   origin. Move each part's offset by \f$ -\mathbf{c} \f$: set the geom's offset position to its position in the
   object minus \f$ \mathbf{c} \f$, and its offset rotation to its orientation in the object.
3. Translate the mass by \f$ -\mathbf{c} \f$ with dMassTranslate() and pass it to dBodySetMass().
4. Remember that the body's position is now the center of mass, not the origin of your object frame: to place the
   object, add the rotated \f$ \mathbf{c} \f$ to the position you want.

[demo_boxstack.cpp](https://github.com/odedevs/ode/blob/master/ode/demo/demo_boxstack.cpp) builds composite
objects from random parts this way.

The geoms of one body don't collide with each other, so the parts may overlap freely. A composite of simple shapes
is often a better collision model than a triangle mesh of the same object: primitive colliders are faster and give
better contacts, and trimesh–trimesh collisions in particular are expensive.

## 9.12 Utility functions {#collision_utility}

The collision library exports a few of the geometric routines it uses internally:

- dClosestLineSegmentPoints() finds the closest points between the segment from `a1` to `a2` and the segment from
  `b1` to `b2`, writing them to `cp1` and `cp2`. It handles parallel segments, for which the closest points aren't
  unique, and segments of zero length.
- dBoxTouchesBox() returns 1 if two oriented boxes intersect and 0 otherwise. Each box is given by its center, its
  rotation matrix and its full side lengths.
- dBoxBox() is the box–box collider without geoms. It takes the same box description, writes contacts like
  dCollide() (with the same `flags` and `skip`), and also returns a single normal, the maximum penetration depth and a
  code for the kind of contact: 1 to 3 when a face of the first box is involved, 4 to 6 for a face of the second box,
  and 7 to 15 for edge–edge contacts. Only `pos` and `depth` of the contacts are set, and the normal it returns points
  from the first box towards the second, the opposite of the dContactGeom convention.
- dInfiniteAABB() fills in an infinite bounding box. Its signature matches dGetAABBFn, so you can use it directly as
  the `aabb` function of an unbounded [user-defined class](@ref collision_user_classes).

## 9.13 Implementation notes {#collision_implementation}

### 9.13.1 Large environments {#collision_large}

Both the dynamics and the collision code lose accuracy far from the origin. In single precision a dReal has about
seven significant digits, so at 10 km from the origin positions are resolved to about a millimeter, which shows as
jitter in contacts. Build ODE in double precision for large worlds, or keep the active part of the simulation near
the origin, for example by shifting everything when the player moves far.

Large worlds also stress the spaces. In a hash space, each geom's box is divided by the cell size of its level and
the results must fit in the integer range that dReal represents exactly, about 16.7 million in single precision; a
scene that exceeds it stops with an internal error. Keep the smallest cells (dHashSpaceSetLevels()) reasonably large
compared with the size of your world. Group the scene into nested spaces, so that the outer space only sees a few
large bounding boxes, and give static scenery a space of its own (see
[choosing a space](@ref collision_choosing_space)).

Each collider caps the number of contacts it returns at the number you ask for. Large or detailed geoms, such as
triangle meshes and heightfields, can produce many contacts; ask for enough to keep objects stable, and no more.

### 9.13.2 Using another collision library {#collision_other_library}

The dynamics engine doesn't depend on geoms. A contact joint reads only the `pos`, `normal` and `depth` fields of
the dContactGeom in its dContact (plus the surface parameters and `fdir1`), so any collision library that produces
points, normals and depths can drive ODE:

- Fill in a dContact for each contact point, with the normal pointing into the first body and the depth positive,
  following the convention of [contact points](@ref collision_contact_points). The `g1`, `g2`, `side1` and `side2`
  fields aren't read.
- Create the joint with dJointCreateContact() in a contact group and attach it to the two bodies, the first body
  being the one the normal points into. Pass 0 for a body that is static scenery.
- Keep the other library's objects in step with the bodies. You can copy the body transforms after each step, or
  use dBodySetMovedCallback() to be told which bodies moved.

You can also mix the two: register the other library's shapes as a [user-defined class](@ref collision_user_classes),
or replace individual pairs with dSetColliderOverride().
