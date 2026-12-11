# 11 Demo programs {#manual_demos}

ODE comes with forty demo programs in `ode/demo/`. Each one is short and shows one feature or one kind of
scene: a joint type, a collision shape, a stack of boxes, a vehicle. They are useful in three ways: to see what ODE
can do before you write any code, to find a working example of a function you want to use, and to check that your
build of ODE works. This chapter explains how to build and run them, how to control them, and what each one shows.

## 11.1 The drawstuff library {#demos_drawstuff}

The demos draw their scenes with drawstuff, a small OpenGL library that lives in `drawstuff/`, with its header in
`include/drawstuff/drawstuff.h`. Drawstuff opens a window, runs the simulation loop, moves the camera in response to
the mouse, and draws simple shapes (spheres, boxes, capsules, cylinders, triangles, convex hulls and lines) with
optional textures and shadows. It has backends for Windows, for X11 on Linux and other Unix-like systems, and for
macOS through GLUT.

Drawstuff exists only to support the demos. It is not part of the ODE library, it is not installed, and it isn't
meant for applications: it has no scene management, no fonts and only one window. In your own program, use the
graphics or game engine you already have, and read the position and rotation of each body or geom from ODE to draw
it (see [getting values](@ref conventions_getters)).

Reading a demo is easier if you know how drawstuff calls it. A demo fills in a `dsFunctions` structure with pointers
to its own functions and passes it to `dsSimulationLoop()`, which opens the window and then calls them:

- `start()` once, before the first frame; demos use it to set the camera with `dsSetViewpoint()`;
- `step(pause)` for every frame, where the demo usually advances the simulation (unless `pause` is non-zero) and then
  draws each object with `dsSetColor()` and the `dsDraw*()` functions;
- `command(key)` for each key you press without Ctrl;
- `stop()` once when the window closes.

Drawstuff's coordinate system has the z axis pointing up, so the demos use z as the vertical axis, and those with
gravity set it along −z.

## 11.2 Building and running the demos {#demos_building}

The demos need OpenGL with GLU, plus the X11 development files on Linux and other Unix-like systems, or GLUT on
macOS. Each build system builds them in its own way.

### 11.2.1 CMake {#demos_cmake}

The option `ODE_WITH_DEMOS` is on by default, so a normal CMake build (see [building with CMake](@ref building_cmake))
also builds drawstuff and the demos. Each demo is a target named after its source file, such as `demo_boxstack`, and
its executable is written to the build directory, or to a subdirectory named after the configuration (such as
`Release/`) with Visual Studio and Xcode. The demos are not installed; run them from there:

```sh
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
./build/demo_boxstack
```

Turn the option off with `-DODE_WITH_DEMOS=OFF` on machines without OpenGL, such as build servers.

### 11.2.2 Autotools {#demos_autotools}

`configure` looks for OpenGL and chooses a drawstuff backend automatically; you can force one with
`--with-drawstuff=X11`, `Win32` or `OSX`. If it doesn't find a working OpenGL, it prints a warning and skips the demos.
`--disable-demos` skips them on purpose. `make` builds the demos in `ode/demo/` of the build tree, and you run them from
there:

```sh
./configure --enable-double-precision
make
cd ode/demo
./demo_boxstack
```

### 11.2.3 Premake 4 {#demos_premake}

Give `--with-demos` to `premake4` (see [building with Premake 4](@ref building_premake)). The generated solution then
contains a `drawstuff` project and one project per demo, such as `demo_boxstack`. The executables are written to the
same directory as the library, `lib/<configuration>/`.

### 11.2.4 Textures {#demos_textures}

Drawstuff loads four textures when the window opens: `sky.ppm`, `ground.ppm`, `wood.ppm` and `checkered.ppm`, from
`drawstuff/textures/` in the source tree. Each demo tells drawstuff where that directory is, using the
`DRAWSTUFF_TEXTURE_PATH` macro, which the build system sets:

- CMake and autotools set it to the absolute path of `drawstuff/textures/` in your source tree, so the demos find
  the textures from any working directory as long as the source tree stays where it is.
- Premake 4 doesn't set it, and the demos fall back to the relative path `../../drawstuff/textures`. That path works
  when the working directory is `lib/<configuration>/`, or the project directory under `build/`, which is where Visual
  Studio starts the program by default.

If the textures aren't found, drawstuff stops with an error saying it can't open the image file. This happens even
with the `-notex` flag, which only turns off drawing with textures. Use `-texturepath` to point a demo at the
directory explicitly (see [command-line flags](@ref demos_flags)).

## 11.3 Controlling the demos {#demos_controls}

### 11.3.1 Camera {#demos_camera}

You move the camera by dragging with the mouse in the window:

| Drag with | Effect |
|---|---|
| left button | turn the camera: horizontal movement changes the heading, vertical movement the pitch |
| right button | move the camera: horizontal movement sideways, vertical movement forward and back |
| middle button, or left and right buttons together | move the camera sideways and up or down |

On macOS, a click with Ctrl held counts as the right button, and a click with Option held as the left and right
buttons together, for mice with a single button.

### 11.3.2 Keyboard {#demos_keyboard}

Drawstuff handles the keys pressed with Ctrl itself and passes every other printable key to the demo, which uses them
as described in [the list of demos](@ref demos_list).

| Keys | Action | Windows | X11 | macOS |
|---|---|---|---|---|
| Ctrl+P | pause or resume the simulation | yes | yes | yes |
| Ctrl+O | advance one step while paused | yes, and pauses when running | yes | yes |
| Ctrl+T | turn textures on or off | yes | yes | yes |
| Ctrl+S | turn shadows on or off | yes | yes | yes |
| Ctrl+X | exit | yes | yes | yes |
| Ctrl+V | print the camera position and orientation | no | yes | yes |
| Ctrl+W | start or stop saving each frame to a file | no | yes | yes |

On Windows, the same commands are also in the window's menu, and drawstuff opens a second console window, "DrawStuff
Messages", where the demos' text output appears.

Ctrl+V prints six numbers: the camera's x, y and z position followed by its heading, pitch and roll in degrees. They
are the values that `dsSetViewpoint()` takes, which is a convenient way to choose a camera position for a demo.

Ctrl+W saves every frame drawn while the simulation runs (not while it is paused) as a binary PPM image numbered
from zero. With X11 the files are written as `frame/frame0000.ppm`, `frame/frame0001.ppm` and so on, and the
directory `frame` must already exist in the working directory, otherwise drawstuff stops with an error. On macOS the
files are written to the working directory itself.

\note On macOS, Ctrl+X ends the program immediately, without calling the demo's `stop()` function.

### 11.3.3 Command-line flags {#demos_flags}

Drawstuff recognizes these flags on the command line of any demo that uses it:

| Flag | Effect |
|---|---|
| `-notex` | start with textures turned off |
| `-noshadow` or `-noshadows` | start with shadows turned off |
| `-pause` | start with the simulation paused |
| `-texturepath <directory>` | load the textures from another directory |

Some demos accept further arguments of their own, listed with them below. Drawstuff ignores arguments it doesn't
know, and so do most demos.

## 11.4 The demos {#demos_list}

The demos are grouped by what they mostly show. Unless stated otherwise, each one opens a drawstuff window. The keys
listed are those the demo adds to the controls above; demos without keys can only be watched.

### 11.4.1 Joints and articulated bodies {#demos_list_joints}

- [demo_hinge](https://github.com/odedevs/ode/blob/master/ode/demo/demo_hinge.cpp): two boxes connected by a hinge,
  in zero gravity, twisted by a damped oscillating torque. Key `e` turns occasional random disturbances on and off,
  which shows how ODE corrects the joint error they cause.
- [demo_slider](https://github.com/odedevs/ode/blob/master/ode/demo/demo_slider.cpp): the same scene with a slider
  joint and a spring force between the two boxes. Key `e` works as in demo_hinge.
- [demo_dball](https://github.com/odedevs/ode/blob/master/ode/demo/demo_dball.cpp): two boxes hanging as a double
  pendulum on double ball joints, which keep a fixed distance between two anchor points, pushed sideways now and
  then.
- [demo_dhinge](https://github.com/odedevs/ode/blob/master/ode/demo/demo_dhinge.cpp): the same pendulum with double
  hinge joints; a sideways force acts for one second out of every three.
- [demo_motor](https://github.com/odedevs/ode/blob/master/ode/demo/demo_motor.cpp): linear motor (LMotor) joints
  between two boxes and between one box and the world, with angular motor joints alongside. Keys `q`, `a` and `z` set
  the first motor's velocity along z to +0.1, 0 and −0.1; keys `w`, `e` and `r` set the second motor's velocity along
  x the same way.
- [demo_plane2d](https://github.com/odedevs/ode/blob/master/ode/demo/demo_plane2d.cpp): forty boxes held in a plane
  by plane-2D joints, bouncing inside four walls; the first box is driven around a circle by the joint's velocity
  motors.
- [demo_jointPR](https://github.com/odedevs/ode/blob/master/ode/demo/demo_jointPR.cpp): a prismatic-rotoide (PR)
  joint, with the prismatic axis drawn in red and the rotoide axis in green. Keys `a` and `d`, `w` and `s` push along
  x and y, `q` and `e` apply a torque about z, `o` applies a force, `v` sets a velocity on the rotoide axis, `c`
  clears it, `l` sets limits of ±0.5 rad, `k` removes them, and `i` prints information. Arguments: `-h` for help, `-p`
  or `-r` to keep only the prismatic or the rotoide axis, and `-t <directory>` for the texture path.
- [demo_jointPU](https://github.com/odedevs/ode/blob/master/ode/demo/demo_jointPU.cpp): a prismatic-universal (PU)
  joint. Key `h` prints the full list of keys, which apply forces and torques to the blue body, change the velocity
  along the prismatic axis (`.` and `,`), turn limits (`l`) and gravity (`g`) on and off and print the joint's
  state (`p`). Arguments: `-h`, `-p` to use a PR joint instead, and `-t <directory>`.
- [demo_piston](https://github.com/odedevs/ode/blob/master/ode/demo/demo_piston.cpp): a piston joint, which slides
  along and rotates about the same axis. Key `h` prints the keys, which apply forces and torques, set and remove
  limits on each axis, change the velocity, print the position, step through test cases (`+` and `-`) and remove one
  body (`8` and `9`). Arguments: `-h`, `-s` to use a slider joint, `-1`, `-2` and `-3` to offset the anchor, `-n` for
  free space without gravity, and `-t <directory>`.
- [demo_transmission](https://github.com/odedevs/ode/blob/master/ode/demo/demo_transmission.cpp): the transmission
  joint, coupling two wheels. Keys `1`, `2` and `3` choose gears with parallel axes, gears with intersecting axes or a
  chain drive; `[` and `]` change the ratio or the angle between the axes; `,` and `.` change the speed of the driving
  wheel; `/` turns its motor on and off; `-` and `=` change the backlash.
- [demo_feedback](https://github.com/odedevs/ode/blob/master/ode/demo/demo_feedback.cpp): a bridge of hinged segments
  on which weights fall. It reads the force in each hinge with joint feedback (see
  [joint feedback](@ref joints_feedback)), colors the segments by stress, and breaks a hinge that stays overloaded.
- [demo_chain1](https://github.com/odedevs/ode/blob/master/ode/demo/demo_chain1.c): a chain of spheres connected by
  ball joints, its end pulled up and down by a changing force. It is written in C, as an example of using ODE from C.
- [demo_chain2](https://github.com/odedevs/ode/blob/master/ode/demo/demo_chain2.cpp): the same chain made of boxes,
  written with the C++ wrapper classes.
- [demo_buggy](https://github.com/odedevs/ode/blob/master/ode/demo/demo_buggy.cpp): a three-wheeled car whose wheels
  are attached with hinge-2 joints, using their suspension, driving towards a ramp. The car's geoms are in a space of
  their own inside the main space, so that its parts aren't tested against each other. Keys `a` and `z` change the
  speed, `,` and `.` steer, space stops the car, and `1` saves the world to `state.dif`.
- [demo_crash](https://github.com/odedevs/ode/blob/master/ode/demo/demo_crash.cpp): a car like demo_buggy's drives into
  a wall of boxes, next to a cannon that you can aim and fire. Keys `a`, `z`, `,` and `.` drive, `[` and `]` turn the
  cannon, `1` and `2` raise and lower it, `x` fires, `f` switches between dWorldQuickStep() and dWorldStep(), and space
  or `r` starts again.

### 11.4.2 Collision detection and geoms {#demos_list_collision}

- [demo_collision](https://github.com/odedevs/ode/blob/master/ode/demo/demo_collision.cpp): tests of the collision
  functions: point depth for several shapes, rays against several shapes, and box-box tests. Run without arguments,
  it runs all tests many times with random input and prints whether each passed; this mode needs no window. Run with
  a test number, such as `demo_collision 11`, it shows that test in a window, and space creates a new random case.
- [demo_space](https://github.com/odedevs/ode/blob/master/ode/demo/demo_space.cpp): random boxes in a space. It checks
  that the space reports each overlapping pair of bounding boxes exactly once and no others. Space places the boxes
  again.
- [demo_space_stress](https://github.com/odedevs/ode/blob/master/ode/demo/demo_space_stress.cpp): starts with
  10000 spheres, to compare the speed of the space types. An argument chooses the space: `quad`, `hash`, `sap` (the
  default) or `simple`. Keys add objects as in [demo_boxstack](@ref demos_list_stacking) (here `c` adds a capsule
  and `y` a cylinder), and `o` turns drawing off to measure the simulation alone.
- [demo_cylvssphere](https://github.com/odedevs/ode/blob/master/ode/demo/demo_cylvssphere.cpp): a sphere dropped on
  a cylinder lying on the ground, drawn see-through so that the contact points are visible.
- [demo_convex](https://github.com/odedevs/ode/blob/master/ode/demo/demo_convex.cpp): a block cut into many convex
  pieces falls and breaks apart. Each piece is a convex geom; the bodies use damping and auto-disabling. Space
  starts again.
- [demo_moving_convex](https://github.com/odedevs/ode/blob/master/ode/demo/demo_moving_convex.cpp): drops convex
  hulls of a bunny model among other shapes, computing their mass from the equivalent triangle mesh with
  dMassSetTrimesh(). Keys add objects as in demo_boxstack, with `v` for the convex bunny.
- [demo_heightfield](https://github.com/odedevs/ode/blob/master/ode/demo/demo_heightfield.cpp): objects falling on
  a heightfield whose heights come from a callback function. Keys add objects as in demo_boxstack, `m` adds a
  triangle mesh when ODE is built with trimesh support, and `1` saves the world to `state.dif`.
- [demo_trimesh](https://github.com/odedevs/ode/blob/master/ode/demo/demo_trimesh.cpp): objects falling into a static
  triangle mesh shaped like an upside-down pyramid, with a ray geom cutting through it. Keys add objects as in
  demo_boxstack.
- [demo_moving_trimesh](https://github.com/odedevs/ode/blob/master/ode/demo/demo_moving_trimesh.cpp): objects,
  including bunny-shaped triangle meshes attached to bodies, falling onto two fixed bunny meshes. The demo calls
  dGeomTriMeshSetLastTransform() at each step, which trimesh collisions use to estimate motion. Keys add objects as in
  demo_boxstack, with `m` for a bunny.
- [demo_trimesh_collision](https://github.com/odedevs/ode/blob/master/ode/demo/demo_trimesh_collision.cpp): several
  moving triangle meshes colliding with each other. Space starts again.
- [demo_basket](https://github.com/odedevs/ode/blob/master/ode/demo/demo_basket.cpp): a ball rolling into a basket
  modeled as a triangle mesh. Space resets the ball.
- [demo_cyl](https://github.com/odedevs/ode/blob/master/ode/demo/demo_cyl.cpp): a cylinder and a box on a terrain
  made of a triangle mesh. Space starts again.
- [demo_tracks](https://github.com/odedevs/ode/blob/master/ode/demo/demo_tracks.cpp): two balls rolling down sloped
  rails, one pair of rails made of boxes and the other of a triangle mesh, to compare the contacts of a sphere with
  each. It also shows how to merge nearby contact points, drawing the contacts before merging in red. Space starts
  again.

The demos that use triangle meshes (demo_basket, demo_cyl, demo_moving_convex, demo_moving_trimesh, demo_tracks,
demo_trimesh and demo_trimesh_collision) are not built when ODE is built without trimesh support.

### 11.4.3 Stacking, contacts and friction {#demos_list_stacking}

- [demo_boxstack](https://github.com/odedevs/ode/blob/master/ode/demo/demo_boxstack.cpp): the general test scene.
  You drop objects and watch them pile up. Keys `b`, `s`, `c`, `y` and `v` drop a box, a sphere, a capsule, a cylinder
  or a convex hull; `x` drops a composite object made of several geoms with offsets on one body. Space selects the
  next object, `d` and `e` disable and enable it, `p` prints its position and rotation, and `f` shows the force from
  its joints (see [joint feedback](@ref joints_feedback)). `a` draws the bounding boxes, `t` the contact points, `r`
  drops objects at random positions, and `1` saves the world to `state.dif`. The demo uses auto-disabling and
  ODE's threading support.
- [demo_cards](https://github.com/odedevs/ode/blob/master/ode/demo/demo_cards.cpp): a house of cards built from thin
  boxes. It uses a high friction coefficient and 50 iterations of dWorldQuickStep() to keep the cards standing. Keys
  `-` and `=` remove or add a level, and space rebuilds it.
- [demo_friction](https://github.com/odedevs/ode/blob/master/ode/demo/demo_friction.cpp): a grid of boxes of
  increasing mass pushed by increasing forces, to show the Coulomb friction model: a box slides only if the force
  exceeds the friction, which grows with its mass (see [the friction model](@ref concepts_friction)).
- [demo_rfriction](https://github.com/odedevs/ode/blob/master/ode/demo/demo_rfriction.cpp): spheres rolling down
  ramps of different slopes, slowed by rolling friction. Keys `[` and `]` change the spin they start with, `m` and `n`
  the sliding friction, `j` and `h` the rolling friction, and `r` starts again.
- [demo_motion](https://github.com/odedevs/ode/blob/master/ode/demo/demo_motion.cpp): a moving platform made of a
  geom without a body, which the demo moves by setting its position at each step. Because the geom has no velocity,
  the demo sets contact surface motion so that the objects on it are carried along (see
  [contact surfaces](@ref collision_surface)). Keys `b`, `s`, `c` and `y` drop objects, `m` switches between vertical
  and diagonal motion, space resets the platform, and `a`, `t`, `r` and `1` work as in demo_boxstack.
- [demo_kinematic](https://github.com/odedevs/ode/blob/master/ode/demo/demo_kinematic.cpp): a kinematic body, a
  platform with a pole, moved around a circle by setting its velocity at each step, with a dynamic bar hinged to it
  (see [kinematic bodies](@ref bodies_kinematic)). Space drops a box. The demo uses the C++ wrapper classes.
- [demo_gyroscopic](https://github.com/odedevs/ode/blob/master/ode/demo/demo_gyroscopic.cpp): two spinning tops, one
  with gyroscopic mode on and one with it off, which behave differently (see dBodySetGyroscopicMode()). Space starts
  again, `a` tilts the tops, `t` draws the contacts and `1` saves the world to `state.dif`.
- [demo_gyro2](https://github.com/odedevs/ode/blob/master/ode/demo/demo_gyro2.cpp): three boxes spinning in zero
  gravity, with gyroscopic mode off, with the gyroscopic torque added by the program, and with ODE's default
  gyroscopic handling. Key `a` applies a torque and `r` starts again.

### 11.4.4 Tests and other demos {#demos_list_misc}

- [demo_ode](https://github.com/odedevs/ode/blob/master/ode/demo/demo_ode.cpp): a console program, without a window,
  that tests ODE's math, matrix, solver, mass and rotation functions and prints whether each test passed.
- [demo_joints](https://github.com/odedevs/ode/blob/master/ode/demo/demo_joints.cpp): numbered tests for each joint
  type, run one after the other for a fixed number of steps. Some compute a scaled error that should stay below 1,
  others only show a result to check by eye; the tests are meant for a double precision build. Arguments: `-nNNNN`
  runs a single test, `-g` runs without a window, `-i` keeps the test running and prints its error at every step; any
  other argument is taken as the texture directory.
- [demo_I](https://github.com/odedevs/ode/blob/master/ode/demo/demo_I.cpp): checks the rotational dynamics by
  comparing a body that has an inertia tensor with an equivalent body made of point masses attached by ball joints,
  both under the same random torque.
- [demo_step](https://github.com/odedevs/ode/blob/master/ode/demo/demo_step.cpp): random systems of bodies and ball
  joints under random forces, recreated every frame, to exercise the stepper.
