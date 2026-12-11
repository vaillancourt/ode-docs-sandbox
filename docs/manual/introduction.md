# 1 Introduction {#manual_introduction}

The Open Dynamics Engine (ODE) is a library for simulating articulated rigid bodies: solid objects connected by
joints, moving under forces, colliding with each other and resting on each other with friction. It has a C API, is
written in C++, and comes with its own collision detection. This chapter says what ODE is for, lists what it can do,
explains its license and points you to the project's home.

## 1.1 What ODE is for {#introduction_purpose}

ODE computes how a set of rigid bodies moves over time. You describe the bodies (their mass, shape and initial
state), connect some of them with joints, give them collision shapes, and then advance the simulation in small time
steps. At each step your program asks ODE which shapes touch and turns the points where they touch into contacts;
ODE then works out the constraint forces that keep the joints together and stop bodies from passing through each
other, and updates positions and velocities.

Typical uses are:

- ground vehicles, such as cars with suspension and steered wheels;
- legged creatures and characters, including ragdolls;
- robots, for testing control software before it runs on hardware;
- games and other interactive 3D programs where objects must fall, stack, slide and roll believably;
- tools that need physics in an editor or a virtual environment.

Your program calls ODE once per time step, with a step size it chooses, so ODE fits naturally into programs that
run in real time or at an interactive frame rate. You trade speed against accuracy through the stepper you call and
through a few global and per-joint parameters that control how strictly constraints are enforced (see
[the concepts chapter](@ref manual_concepts)). ODE simulates rigid bodies only: it has no deformable bodies, cloth
or fluids.

The library has two parts that you can use together or separately:

- the **dynamics** part: a world containing bodies and joints, which you step forward in time;
- the **collision** part: geoms (collision shapes) grouped into spaces, which you query for contact points.

The two meet in your code. You ask the collision part for contacts, and you turn each contact into a contact joint
in the world, choosing its friction and bounce as you go. That design leaves you in control of which objects
collide and how; [the concepts chapter](@ref concepts_collision_handling) describes the usual way to do it.

## 1.2 Main features {#introduction_features}

**Rigid bodies**

- A body has a mass, a center of mass and a full inertia tensor. Mass helper functions compute these for spheres,
  boxes, capsules, cylinders and triangle meshes, and combine them (see [mass](@ref bodies_mass)).
- Bodies can be dynamic or kinematic. A kinematic body moves as you tell it and pushes dynamic bodies without being
  pushed back (see [kinematic bodies](@ref bodies_kinematic)).
- Resting bodies can disable themselves automatically, which saves time in large scenes
  (see [auto-disabling](@ref bodies_auto_disable)). Linear and angular damping, a maximum angular speed and a
  per-body gyroscopic mode are available as well.

**Joints**

- Ball-and-socket, hinge, slider, universal, hinge-2, fixed, prismatic-rotoide (PR), prismatic-universal (PU),
  piston, double ball (DBall), double hinge (DHinge), plane-2D and transmission (gears and chain drives) joints.
- Angular motor (AMotor) and linear motor (LMotor) joints that drive or limit relative motion between bodies.
- Contact joints, created from collision results, and a null joint that does nothing.
- Joint limits and motors on the joint axes (see [joint parameters](@ref joints_params)), and optional force feedback
  that reports the forces a joint applies (see [joint feedback](@ref joints_feedback)).
- Joint error correction and constraint softness controlled by ERP and CFM, globally and per joint
  (see [ERP](@ref concepts_erp) and [CFM](@ref concepts_cfm)).

**Collision detection**

- Geom types: sphere, box, capsule, cylinder, plane, ray, convex hull, triangle mesh and heightfield (see
  [geoms](@ref collision_geoms)). Geoms can be offset from the body they belong to, which lets you build one body out
  of several shapes. You can also register your own geom classes.
- Triangle mesh collisions come from one of two bundled libraries, OPCODE (the default) or GIMPACT, chosen when you
  build ODE (see [trimeshes](@ref collision_trimesh)).
- Some shape pairs (for example cylinder against cylinder) are handled by the bundled libccd library, which is an
  optional part of the build (see [build options](@ref building_options)).
- Spaces organize geoms so that only nearby pairs are tested: a simple space, a multi-resolution hash space, a
  quadtree space and a sweep-and-prune space. Spaces can be nested (see [spaces](@ref collision_spaces)).
- Category and collide bits let you filter which geoms are tested against each other
  (see [category and collide bits](@ref collision_bits)).

**Contacts and friction**

- Coulomb friction, with a choice of approximation and an optional second friction coefficient along a direction
  you choose (see [the friction model](@ref concepts_friction)).
- Per-contact bounce, soft contacts (contact ERP and CFM), surface motion for conveyor belts and moving platforms,
  force-dependent slip, rolling friction and inelastic contacts (see [contact surfaces](@ref collision_surface)).

**Stepping and performance**

- Two steppers (see [stepping](@ref world_stepping)): dWorldStep() solves the constraints together with a direct
  method, which is accurate but takes time that grows with the cube of the number of constraint rows;
  dWorldQuickStep() uses an iterative method whose cost grows linearly, which suits large scenes and stacks.
- Bodies connected by joints or contacts are grouped into islands that are solved separately, and islands made
  only of disabled bodies are skipped (see [islands](@ref concepts_islands)).
- A built-in multi-threaded implementation can spread the work of a step over several threads, for example by
  processing several islands at once, and you can plug in your own threading implementation instead (see
  [threading](@ref world_threading)). A build option also lets several threads run collision detection at the same
  time on separate spaces.

**Build and platform**

- Single or double precision, chosen when you build the library: dReal is `float` or `double` accordingly (see
  [conventions](@ref manual_conventions)).
- Three build systems are shipped: CMake, autotools and Premake (see [the building chapter](@ref manual_building)).
- The project's continuous integration builds and tests ODE on Windows (Visual Studio and MSYS2), Linux (Ubuntu and
  Arch Linux) and macOS.
- A C API usable from C and C++. C++ wrapper classes are also provided (see
  [C and C++](@ref conventions_c_cpp)).
- dWorldExportDIF() writes the state of a world to a text file, which helps when you report a problem.
- A set of demo programs shows most features (see [the demos chapter](@ref manual_demos)).

## 1.3 License {#introduction_license}

ODE is free software, distributed under a choice of two licenses. Its SPDX identifier is
`BSD-3-Clause OR LGPL-2.1-or-later`, and the repository contains both texts:

- `LICENSE-LGPL`: the GNU Lesser General Public License, version 2.1. The source files' headers allow version 2.1
  or, at your option, any later version.
- `LICENSE-BSD`: a 3-clause BSD license.

"Or" means that you pick one of the two and follow its terms; you don't have to satisfy both. In short, the BSD
license asks you to keep the copyright notice, the list of conditions and the disclaimer in source code, to reproduce
them in the documentation or other material you ship with binaries, and not to use the names of the copyright holder
or contributors to promote your product. The LGPL has more conditions, in particular about giving recipients the
source of the library and the ability to use a modified version of it. Read the license texts themselves to decide
which one fits your project; this summary is not legal advice.

ODE bundles several third-party libraries, each with its own license file in its directory:

| Library | Used for | License |
|---|---|---|
| OPCODE (`OPCODE/`) | triangle mesh collisions (default) | same terms as ODE, see `OPCODE/COPYING` |
| GIMPACT (`GIMPACT/`) | triangle mesh collisions (alternative) | LGPL 2.1 or later, or BSD |
| libccd (`libccd/`) | optional colliders for some shape pairs | 3-clause BSD |
| OU (`ou/`) | atomic operations, thread-local storage | LGPL 3 or later, BSD, or zlib |

The demo programs and the drawing library they use (see [the demos chapter](@ref manual_demos)) carry the same dual
license as ODE.

## 1.4 Project and community {#introduction_community}

ODE is developed in the open on GitHub, at <https://github.com/odedevs/ode>. There you find:

- the source code, with every release tagged by its version number (see
  [getting the source](@ref building_source));
- the issue tracker, <https://github.com/odedevs/ode/issues>, with templates for bug reports and feature requests;
- pull requests, which is how changes are proposed. Contributions follow the coding style described in `CSR.txt`
  at the top of the repository, and notable changes are recorded in `CHANGELOG.txt`;
- the results of the continuous integration builds for each platform.

The project's web site is <https://www.ode.org/>.

When you report a bug, say which ODE version and build options you use (dGetConfiguration() returns the options the
library was built with as a string), and if you can, attach a small program or a DIF file written by
dWorldExportDIF() that shows the problem.
