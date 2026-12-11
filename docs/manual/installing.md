# 2 Building and installing ODE {#manual_building}

ODE is distributed as source code. This chapter explains how to get it, how to build the library with each of the
three build systems that ODE ships, which build options matter, how to install the result and how to use it from
your own program.

ODE keeps three build systems side by side, all maintained: CMake, GNU autotools (`configure` and `make`) and
Premake 4. They build the same library from the same sources and offer mostly the same options under different
names. CMake comes first in this chapter because the project's continuous integration uses it on every platform,
but pick whichever fits your environment.

## 2.1 Getting the source {#building_source}

The source lives in the GitHub repository `odedevs/ode`. Clone it with git:

```sh
git clone https://github.com/odedevs/ode.git
cd ode
```

Each release is tagged with its version number, for example `0.16.6`. To build a release rather than the current
development state, check out its tag (`git tag` lists them):

```sh
git checkout 0.16.6
```

GitHub also offers a source archive for every tag if you don't want to use git.

Between releases, the development branch already carries the number of the next release, so code that tests the
version (see [version macros](@ref building_version)) sees it as newer than the last tagged release.

The top-level directories you will meet in this chapter:

| Directory | Contents |
|---|---|
| `include/ode/` | the public headers |
| `ode/src/` | the library sources |
| `ode/demo/` | the demo programs (see [the demos chapter](@ref manual_demos)) |
| `drawstuff/`, `include/drawstuff/` | the small OpenGL library the demos draw with |
| `tests/` | unit tests |
| `OPCODE/`, `GIMPACT/` | the two triangle mesh collision libraries |
| `libccd/` | the libccd collision library |
| `ou/` | the OU utility library (atomics, thread-local storage) |
| `build/` | the Premake 4 script, `premake4.lua`, and a Windows `premake4.exe` |

## 2.2 Choosing a build system {#building_systems}

| | CMake | Autotools | Premake 4 |
|---|---|---|---|
| Entry point | `CMakeLists.txt` | `bootstrap`, `configure.ac` | `build/premake4.lua` |
| Platforms | all, including Visual Studio and Xcode projects | Unix-like systems, MSYS2, Cygwin | generates Visual Studio, Xcode and makefile projects |
| Precisions per build | one | one | single and double side by side, as separate configurations |
| Installs | yes, with pkg-config file and CMake package | yes, with pkg-config file | no |
| Runs tests | `ctest` | `make check` | after each build of the test program |

All three need a C++ compiler; CMake builds request C++11. CMake 3.10 or later is required. The demos also need
OpenGL and GLU, plus X11 on Linux and other Unix-like systems or GLUT on macOS.

## 2.3 Build options {#building_options}

The table lists the options that change what goes into the library, with the spelling each build system uses.
Defaults are in parentheses. CMake options are set with `-DNAME=ON` or `-DNAME=OFF` on the `cmake` command line
(or in `cmake-gui`/`ccmake`); configure options are given to `./configure`; Premake options are given to `premake4`
before the action name.

| Setting | CMake | Autotools | Premake 4 |
|---|---|---|---|
| Double precision | `ODE_DOUBLE_PRECISION` (ON for 64-bit targets, OFF for 32-bit) | `--enable-double-precision` (single) | `--only-single`, `--only-double` (both, as configurations) |
| Shared or static library | `BUILD_SHARED_LIBS` (ON: shared) | `--enable-shared`, `--disable-static` (static only) | `--only-shared`, `--only-static` (both, as configurations) |
| Trimesh library | `ODE_WITH_OPCODE` (ON), `ODE_WITH_GIMPACT` (OFF) | `--with-trimesh=` `opcode`, `gimpact` or `none` (`opcode`) | `--with-gimpact`, `--no-trimesh` (OPCODE) |
| 16-bit trimesh indices | `ODE_16BIT_INDICES` (OFF) | not available | `--16bit-indices` |
| Old OPCODE trimesh-trimesh collider | `ODE_OLD_TRIMESH` (OFF) | `--enable-old-trimesh` | `--old-trimesh` |
| libccd colliders | `ODE_WITH_LIBCCD` (OFF) and one `ODE_WITH_LIBCCD_*` option per shape pair | `--enable-libccd` and one `--with-<pair>=` option per shape pair | `--with-libccd` (all pairs) |
| libccd source | `ODE_WITH_LIBCCD_SYSTEM` (OFF: bundled copy) | `--with-libccd=` `internal` or `system` (`system`, falling back to the bundled copy) | bundled copy only |
| Thread-local storage for collision data (OU) | `ODE_WITH_OU` (OFF) | `--enable-ou` | `--with-ou` |
| Threading interface | `ODE_NO_THREADING_INTF` (OFF: interface present) | `--disable-threading-intf` | `--no-threading-intf` |
| Built-in multi-threaded implementation | `ODE_NO_BUILTIN_THREADING_IMPL` (OFF: included) | `--disable-builtin-threading-impl` | `--no-builtin-threading-impl` |
| Demos and drawstuff | `ODE_WITH_DEMOS` (ON) | `--disable-demos`, `--with-drawstuff=` `X11`, `Win32`, `OSX` or `none` (auto-detected) | `--with-demos` (off) |
| Unit tests | `ODE_WITH_TESTS` (ON) | built by `make check` | `--with-tests` (off) |
| Debug checks | on in the `Debug` build type only | `--disable-asserts` (on) | on in `Debug*` configurations only |
| SSE2 code on 32-bit x86 | not available | `--disable-sse2` (SSE2 on) | `--no-sse2` (SSE2 on) |

A few options exist in only one build system:

- CMake, Windows only: `ODE_WIN32_LIB_OUTPUT_NAME_BASED_ON_FLOAT_SIZE` (ON) names the library after its precision
  (see [library names](@ref building_names)); `ODE_WIN32_STATIC_LIB_POSTFIX_DEBUG`, `..._RELEASE`,
  `..._RELWITHDEBINFO` and `..._MINSIZEREL` set the suffix of the static library for each build type;
  `ODE_WIN32_INSTALL_STATIC_LIBS_PDB` (OFF) installs the debug symbol files of the static library.
- Autotools: `--enable-gprof` builds with profiling for gprof; `--disable-version-info` leaves the libtool version
  number out of the shared library.
- Premake 4: `--no-dif` leaves out the DIF export code (dWorldExportDIF()); `--all-collis-libs` puts the sources of
  both trimesh libraries into the generated projects; `--to=path` writes the projects to another directory.

The sections below explain the options that need more than a line.

### 2.3.1 Precision {#building_precision}

ODE does all its arithmetic in one floating point type, dReal, which is `float` in a single precision build and
`double` in a double precision build. The choice is made when you build the library and must match in every program
that uses it (see [precision in your project](@ref building_precision_use)).

Double precision leaves more room for rounding errors, which matters in large scenes, for objects far from the origin,
with large mass ratios and with long chains of joints. Single precision halves the size of positions, velocities and
the solver's matrices, which can make it faster. When in doubt, use double precision. Note that the defaults differ:
CMake chooses double for 64-bit targets and single for 32-bit ones, while autotools always defaults to single.

### 2.3.2 Triangle mesh support {#building_trimesh}

Triangle mesh (trimesh) geoms need one of two bundled libraries:

- **OPCODE** is the default. It supports 16-bit indices and the old trimesh-trimesh collider.
- **GIMPACT** is an alternative, marked experimental in the CMake option description. It always uses 32-bit indices.

Only one of them can be built in. With CMake, enabling GIMPACT means disabling OPCODE as well:

```sh
cmake -B build -DODE_WITH_OPCODE=OFF -DODE_WITH_GIMPACT=ON
```

To build without trimesh support, turn both off with CMake, or use `--with-trimesh=none` with configure or
`--no-trimesh` with Premake. The trimesh functions still exist so that programs link, but trimesh geoms then don't
collide with anything. `CMakeLists.txt` also tests a variable `ODE_NO_TRIMESH` that isn't declared as an option;
setting it with `-DODE_NO_TRIMESH=ON` turns both libraries off and also leaves out the demos that need trimeshes.

The 16-bit index option makes dTriIndex a 16-bit type, which halves the size of index arrays but limits a mesh to
65536 vertices. The old trimesh-trimesh collider is kept for compatibility with older programs; leave it off unless
you depend on its exact behavior.

### 2.3.3 libccd colliders {#building_libccd}

libccd is a library of general algorithms for colliding convex shapes. ODE uses it, when enabled, for shape pairs that
it has no dedicated collider for, and optionally in place of some dedicated colliders:

| Shape pair | Without libccd | With libccd | CMake option | configure option |
|---|---|---|---|---|
| box - cylinder | built-in collider | libccd | `ODE_WITH_LIBCCD_BOX_CYL` | `--with-box-cylinder` |
| capsule - cylinder | no collisions | libccd | `ODE_WITH_LIBCCD_CAP_CYL` | `--with-capsule-cylinder` |
| cylinder - cylinder | no collisions | libccd | `ODE_WITH_LIBCCD_CYL_CYL` | `--with-cylinder-cylinder` |
| convex - box | no collisions | libccd | `ODE_WITH_LIBCCD_CONVEX_BOX` | `--with-convex-box` |
| convex - capsule | no collisions | libccd | `ODE_WITH_LIBCCD_CONVEX_CAP` | `--with-convex-capsule` |
| convex - cylinder | no collisions | libccd | `ODE_WITH_LIBCCD_CONVEX_CYL` | `--with-convex-cylinder` |
| convex - sphere | built-in collider | libccd | `ODE_WITH_LIBCCD_CONVEX_SPHERE` | `--with-convex-sphere` |
| convex - convex | built-in collider | libccd | `ODE_WITH_LIBCCD_CONVEX_CONVEX` | `--with-convex-convex` |

With CMake, `ODE_WITH_LIBCCD=ON` turns all eight pair options on, and you can turn individual ones off again. Each
configure option takes the value `libccd`, or `default` for the pairs that have a built-in collider and `none` for
the others. `--enable-libccd` sends all eight pairs to libccd, and a `--with-<pair>=default` or `=none` given with it
sends that pair back. Premake's `--with-libccd` always enables all eight. If your scene contains cylinders or convex
hulls, enable libccd: without it, the pairs marked "no collisions" pass through each other.

\note With configure, choosing only `--with-convex-capsule=libccd`, `--with-convex-sphere=libccd` or
`--with-convex-convex=libccd` doesn't currently switch libccd on. Use `--enable-libccd` and turn off the pairs you
don't want instead.

By default the bundled copy of libccd is compiled into ODE. CMake's `ODE_WITH_LIBCCD_SYSTEM=ON` uses an installed
libccd found with `find_package(ccd)` instead. Configure looks for an installed libccd with pkg-config unless you
give `--with-libccd=internal`, and falls back to the bundled copy if it doesn't find one.

dGetConfiguration() reports which colliders use libccd, with tokens such as `ODE_CCD_COLL_cyl_cyl`.

### 2.3.4 Threading options {#building_threading}

Three options control ODE's support for threads. Their defaults suit most programs.

- The **threading interface** lets you attach a threading implementation to a world so that a step can use several
  threads (see [threading](@ref world_threading)). It is on by default. Disabling it removes that ability:
  attaching an implementation becomes an error, which debug builds report.
- The **built-in multi-threaded implementation** is ODE's own implementation of that interface, with a thread pool.
  It is included by default. If you leave it out, dThreadingAllocateMultiThreadedImplementation() returns 0 and you
  must supply your own implementation to step with several threads.
- **Thread-local storage (OU)**: ODE keeps some collision detection data in global caches. With this option the
  caches are kept per thread instead, so several threads can run collision detection at the same time, each on its
  own space; dGetConfiguration() then contains `ODE_EXT_mt_collisions`. As for any thread that calls ODE, each of
  these threads must call dAllocateODEDataForThread() first (see [initialization](@ref support_init)). The option is
  off by default.

The OU library in `ou/` provides the atomic operations and thread-local storage that these features use. It is always
compiled in, with only the parts the chosen options need.

### 2.3.5 Debug checks {#building_debug}

A debug build of ODE checks function arguments and internal consistency, and reports failures through its error
handlers (see [debugging](@ref conventions_debugging)). A release build defines `dNODEBUG` and skips most of those
checks, which makes it faster but lets a bad argument corrupt memory or crash later instead of failing with a
message. Use a debug build of ODE while you develop.

- CMake checks are on only in the `Debug` build type. If you don't give `CMAKE_BUILD_TYPE` with a single
  configuration generator (makefiles, Ninja), `CMakeLists.txt` picks `Debug` and says so.
- Autotools builds check by default; `--disable-asserts` defines `dNODEBUG` and `NDEBUG`.
- Premake's `Debug*` configurations check; its `Release*` configurations define `dNODEBUG` and `NDEBUG`.

dGetConfiguration() contains the token `ODE_EXT_no_debug` when the checks are off.

### 2.3.6 Library names {#building_names}

The name of the library file depends on the build system and the platform:

- CMake on Linux, macOS and other Unix-like systems: `libode.so` (with a version suffix) or `libode.a`.
- CMake on Windows: `ode_single` or `ode_double` by default, after the precision; set
  `ODE_WIN32_LIB_OUTPUT_NAME_BASED_ON_FLOAT_SIZE=OFF` to get plain `ode`. A shared debug build adds `d`
  (`ode_doubled.dll`); a static library adds `s`, or `sd` in debug builds (`ode_doubles.lib`).
- Autotools: `libode`, through libtool.
- Premake 4: `ode_single` or `ode_double`, with `d` added in debug configurations (`ode_doubled`), when both
  precisions are generated. With `--only-single` or `--only-double` the library is named `ode`, or `oded` in the
  configuration named `Debug`.

## 2.4 Building with CMake {#building_cmake}

From the top of the source tree, configure a build directory, build, run the tests and install:

```sh
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
cmake --install build
```

These commands use features of newer CMake versions than the 3.10 that ODE requires: `cmake -B` needs CMake 3.13,
`cmake --install` 3.15 and `ctest --test-dir` 3.20. With an older CMake, run `cmake` and `ctest` from inside the build
directory and build the `install` target to install.

Add options to the first command, for example `-DODE_WITH_LIBCCD=ON -DODE_WITH_DEMOS=OFF`. Choose a generator with
`-G` (for example `-G Ninja`, `-G "Visual Studio 17 2022"`, `-G "MSYS Makefiles"` or `-G Xcode`). With a
multi-configuration generator such as Visual Studio or Xcode, `CMAKE_BUILD_TYPE` is ignored; choose the configuration
when you build, run the tests and install instead:

```sh
cmake -B build
cmake --build build --config Release --parallel
ctest --test-dir build -C Release --output-on-failure
cmake --install build --config Release
```

`cmake --install` installs to the default prefix of your platform (`/usr/local` on Unix-like systems), which may need
administrator rights; give `--prefix /some/dir` to install elsewhere, or set `CMAKE_INSTALL_PREFIX` when you
configure. The installation contains:

- the library, in the library directory (on Windows the DLL goes to `bin/`);
- the public headers, in `include/ode/`, including the generated `precision.h` and `version.h`;
- `ode.pc` for pkg-config, in the library directory's `pkgconfig/` subdirectory;
- the `ode-config` script, in `bin/`;
- a CMake package, in the library directory's `cmake/ode-<version>/` subdirectory.

The demos and drawstuff are built in the build directory but not installed.

`CMakeLists.txt` also configures CPack, so `cpack` run in the build directory can produce binary packages for
distribution.

## 2.5 Building with autotools {#building_autotools}

A git checkout doesn't contain the `configure` script: create it first with `bootstrap`, which needs autoconf,
automake (1.11 or later) and libtool. configure itself uses pkg-config to find X11 and an installed libccd.

```sh
./bootstrap
./configure --enable-double-precision --enable-libccd
make
make check
make install
```

`./configure --help` lists all the options, and `configure` prints a summary of what it chose at the end. Some points
to keep in mind:

- configure builds a static library only, unless you add `--enable-shared`.
- configure builds single precision unless you add `--enable-double-precision`.
- The demos are built when configure finds OpenGL and GLU (and X11 where it applies); otherwise it warns and skips
  them. They stay in `ode/demo/` and are not installed.
- `make check` builds and runs the unit tests.
- `make install` installs to `/usr/local` unless you gave `--prefix`. It installs the library, the headers in
  `include/ode/`, `ode.pc` and the `ode-config` script.

## 2.6 Building with Premake 4 {#building_premake}

Premake 4 reads `build/premake4.lua` and writes project files for an IDE or for make. A Windows build of Premake 4,
`premake4.exe`, is included in `build/`. Run it from that directory, with options first and the action last:

```sh
cd build
premake4 --with-demos --with-tests --with-libccd vs2008
```

`premake4 --help` lists the actions (the kinds of project files it can write) and the options. The projects go to a
subdirectory named after the action, for example `build/vs2008/`, or to the directory given with `--to`.
`premake4 clean` removes the generated files.

By default the generated solution has one configuration for each combination of debug or release, single or double
precision, and DLL or static library, for example `DebugDoubleDLL` or `ReleaseSingleLib`. `--only-single`,
`--only-double`, `--only-shared` and `--only-static` remove the combinations you don't need. The Xcode action needs
`--only-shared` or `--only-static`, because Xcode can't mix library types in one project.

Each configuration builds into its own directory, `lib/<configuration>/` at the top of the source tree, where you also
find the demo programs and the test program; the test program runs automatically after it is built.

Premake 4 writes `ode/src/config.h`, `include/ode/precision.h` and `include/ode/version.h` into the source tree. When
it generates both precisions, `precision.h` doesn't choose one, and your own project must define the precision (see
[precision in your project](@ref building_precision_use)). Premake has no install step: point your project at
`include/` and at the `lib/<configuration>/` directory you want.

\note Premake only fills in the version string `dODE_VERSION`, as `0.16`. The numeric version macros described in
[version macros](@ref building_version) are left as unreplaced placeholders in a Premake build, so code that uses
them doesn't compile.

## 2.7 Uninstalling {#building_uninstall}

- CMake: `cmake --build build --target uninstall` removes the files listed in `build/install_manifest.txt`, which
  `cmake --install` writes. Use the same build directory you installed from. Directories are left in place.
- Autotools: `make uninstall` in the build tree removes what `make install` installed.
- Premake 4 doesn't install, so there is nothing to uninstall.

## 2.8 Using ODE in your own project {#building_using}

### 2.8.1 Headers {#building_headers}

Include one header, which pulls in the whole C API:

```c
#include <ode/ode.h>
```

Your compiler's include path must contain the directory that holds the `ode/` header directory, for example
`/usr/local/include` after an installation, or `include/` in a source tree configured by Premake. When compiled as
C++, `ode/ode.h` also includes the C++ wrapper classes (see [C and C++](@ref conventions_c_cpp)).

Your code doesn't need to define anything to link against a static rather than a shared ODE library: `ODE_DLL` and
`ODE_LIB` are set only while ODE itself is compiled.

### 2.8.2 Precision in your project {#building_precision_use}

The headers must use the same dReal type as the library, otherwise every vector and matrix passed between your code
and ODE is misread. Precision is selected with macros:

- `dSINGLE` or `dDOUBLE` select the type. The generated header `ode/precision.h` defines one of them.
- `dIDESINGLE` or `dIDEDOUBLE`, when defined, take precedence: `precision.h` then defines `dSINGLE` or `dDOUBLE` from
  them instead of using its built-in choice. They let a project file choose the precision, which is what Premake's
  configurations and CMake's `ODE::ODE` target do.

What you have to do depends on how ODE was built:

- **CMake or autotools installation**: nothing. The installed `precision.h` already defines the precision the
  library was built with. Don't define `dIDESINGLE` or `dIDEDOUBLE` yourself unless they match it.
- **CMake package** (`ODE::ODE`): nothing either; the target also passes the matching `dIDESINGLE` or `dIDEDOUBLE` to
  your code.
- **Premake with both precisions**: define `dIDESINGLE` or `dIDEDOUBLE` in your project to match the library you link
  (`ode_single*` or `ode_double*`). Without either, compilation stops with "You must #define dSINGLE or dDOUBLE".

If both `dSINGLE` and `dDOUBLE` end up defined, compilation stops with an error. A mismatch between your definition and
the library, however, is not detected when you compile: check it at run time with dCheckConfiguration(), which looks
for a token in the string returned by dGetConfiguration(). The library reports `ODE_single_precision` or
`ODE_double_precision`.

A minimal program that initializes ODE, prints the build configuration and checks the precision:

```c
#include <stdio.h>
#include <ode/ode.h>

#ifdef dDOUBLE
#define EXPECTED_PRECISION "ODE_double_precision"
#else
#define EXPECTED_PRECISION "ODE_single_precision"
#endif

int main(void)
{
    dInitODE2(0);

    printf("ODE %s: %s\n", dODE_VERSION, dGetConfiguration());
    if (!dCheckConfiguration(EXPECTED_PRECISION)) {
        fprintf(stderr, "the ODE library was built with a different precision\n");
        dCloseODE();
        return 1;
    }

    /* create the world, bodies and geoms here */

    dCloseODE();
    return 0;
}
```

dInitODE2() and dCloseODE() must surround all other use of ODE (see [initialization](@ref support_init)).

### 2.8.3 Version macros {#building_version}

The generated header `ode/version.h`, included by `ode/ode.h`, describes the version of the headers you compile
against:

- `dODE_VERSION` is the version as a string, for example `"0.16.6"`.
- `dODE_VERSION_MAJOR`, `dODE_VERSION_MINOR` and `dODE_VERSION_PATCH` are its numeric parts, usable in `#if`.
- `dODE_VERSION_NUMBER` combines them as major × 10000 + minor × 100 + patch.
- `dODE_VERSION_ATLEAST(major, minor, patch)` is non-zero when the headers are at least that version, so you can
  write code that compiles against several versions:

```c
#if dODE_VERSION_ATLEAST(0, 16, 6)
    /* use a function added in 0.16.6 */
#else
    /* fallback for older versions */
#endif
```

### 2.8.4 Linking with pkg-config or ode-config {#building_pkgconfig}

CMake and autotools installations provide a pkg-config file named `ode`:

```sh
cc -o myprog myprog.c $(pkg-config --cflags --libs ode)
```

If the installation is not in a standard place, add its `pkgconfig` directory to `PKG_CONFIG_PATH`. When you link the
static library into a C program, add `--static`: ODE is written in C++, and the static link then also needs the C++
standard library, which the file lists for that case. The file also defines a `precision` variable
(`pkg-config --variable=precision ode`) that holds `dSINGLE` or `dDOUBLE`.

The older `ode-config` script gives the same flags: `ode-config --cflags`, `ode-config --libs`, and
`ode-config --version`.

\note On Windows, CMake names the library `ode_single` or `ode_double` (see [library names](@ref building_names)), but
`ode.pc` and `ode-config` always say `-lode`. If you rely on them there, for example under MSYS2, configure ODE with
`-DODE_WIN32_LIB_OUTPUT_NAME_BASED_ON_FLOAT_SIZE=OFF`.

### 2.8.5 Linking with CMake {#building_cmake_package}

A CMake installation includes a package configuration, so a CMake project can find ODE and link to its imported
target, `ODE::ODE`, which carries the include directory, the precision definition and the library:

```cmake
find_package(ode REQUIRED)
add_executable(myprog myprog.c)
target_link_libraries(myprog PRIVATE ODE::ODE)
```

If ODE is installed in a non-standard prefix, add it to `CMAKE_PREFIX_PATH`. The package's version file only accepts
an exact version match, so either give no version to `find_package()` or give all three parts, as in
`find_package(ode 0.16.6 REQUIRED)`.

For older CMake code, the package also sets `ODE_INCLUDE_DIRS`, `ODE_LIBRARIES` and `ODE_LIBRARY_DIRS`, and records
the build options in variables of the same names as the CMake options, such as `ODE_DOUBLE_PRECISION` and
`ODE_WITH_LIBCCD`.

### 2.8.6 Without an installation {#building_noinstall}

You can also use ODE straight from its build tree: add the source tree's `include/` directory and, for CMake builds,
the build directory's `include/` (which holds the generated `precision.h` and `version.h`) to your include path, and
link the library from the build directory. A CMake project can also include ODE's source tree with
`add_subdirectory()` and link to its `ODE` target.

When you use a shared library on Windows, the ODE DLL must be in the same directory as your program or on the `PATH`
when the program runs.
