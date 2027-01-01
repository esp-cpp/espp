# ESPP Library

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [ESPP Library](#espp-library)
  - [Description](#description)
  - [Installing the python package with pip](#installing-the-python-package-with-pip)
  - [Building for PC (C++ & Python)](#building-for-pc-c--python)
  - [Updating the python bindings](#updating-the-python-bindings)
    - [Setup](#setup)
    - [Generating python bindings](#generating-python-bindings)

<!-- markdown-toc end -->

## Description

This folder contains the configuration needed to cross-compile the central
(cross-platform) components of espp for the following platforms:

* PC (Linux, MacOS, Windows)
  * C++
  * Python (through pybind 11)

Not all components of espp are cross-platform, so this library only references
the cross-platform components of espp. The cross-platform components are those
which do not depend on any specific hardware or platform.

Note: some components could be cross platform (e.g. various peripheral drivers
and such), but are not currently exposed via this library.

Some examples can be found in these folders:
- [../pc](../pc): This folder contains c++ various example code which uses the
  espp library.
- [../python](../python): This folder contains python code which uses the espp
  library.

All the examples in these folders require that the espp library is either
installed via pip or built first, as described below.

## Installing the python package with pip

The python bindings are packaged as the [`espp` package on
PyPI](https://pypi.org/project/espp/) (see
[README_PYPI.md](./README_PYPI.md)), built via scikit-build-core from the
[pyproject.toml](../pyproject.toml) at the repository root:

``` console
pip install espp
```

You can also install straight from git (requires CMake >= 3.21 and a C++23
compiler; pip clones the needed submodules automatically):

``` console
pip install git+https://github.com/esp-cpp/espp.git
```

When developing the bindings (or running the [../python](../python) example
scripts against local changes), use an editable install from the repository
root:

``` console
pip install -e .
```

Re-run it after changing C++ code to rebuild the extension (the CMake build
dir is persistent, so rebuilds are incremental); pure-python changes are
picked up automatically.

Wheels for Linux (x86_64 / aarch64), macOS (universal2), and Windows
(amd64) are built in CI by
[build_wheels.yml](../.github/workflows/build_wheels.yml) and published to
PyPI on each release.

## Building for PC (C++ & Python)

To build the library for use on PC (with C++ and Python), install it into a
staging prefix with cmake:

``` sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DESPP_INSTALL=ON -DESPP_BUILD_PYTHON=ON \
  -DCMAKE_INSTALL_PREFIX=../install
cmake --build build --config Release --target install --parallel 4
```

This is conveniently scripted up for you into [./build.sh](./build.sh) and
[./build.ps1](./build.ps1) scripts you can simply run from your terminal; they
install into `<repo>/install`.

This installs a standard, relocatable CMake package plus the python package
into the prefix:

* `<prefix>/lib/libespp_pc.a` - C++ static library.
* `<prefix>/include/` - all the header files needed to use the library from C++.
* `<prefix>/lib/cmake/espp/` - `esppConfig.cmake` + friends, so another project
  can `find_package(espp)` and link the `espp::espp` target (see below).
* `<prefix>/espp/` - the `espp` python package (pure-python files, type stubs,
  and the compiled `espp._espp` pybind11 extension) - add `<prefix>` to your
  `PYTHONPATH` / `sys.path` to `import espp` from python code.

The package version is derived from the latest git tag at configure time (a
leading `v` is stripped), and falls back to `0.0.0` for tarball / no-git builds.
The python wheel's version comes separately from `setuptools_scm`.

### Using espp from another C++ project (find_package)

Point `CMAKE_PREFIX_PATH` at the install prefix and link the `espp::espp`
target - it carries the include dirs, the C++23 requirement, and the PUBLIC
system libraries, so nothing else is needed:

``` cmake
find_package(espp REQUIRED)
target_link_libraries(my_app PRIVATE espp::espp)
# If your app relies on espp's global-ctor / registration code (e.g. the Windows
# timer-period adjustment), whole-archive it (CMake 3.24+):
#   target_link_libraries(my_app PRIVATE "$<LINK_LIBRARY:WHOLE_ARCHIVE,espp::espp>")
```

``` sh
cmake -S . -B build -DCMAKE_PREFIX_PATH=/path/to/install
```

The same `espp::espp` target is also available without installing, via
`FetchContent` or [CPM](https://github.com/cpm-cmake/CPM.cmake) (build-tree
consumers get the component headers directly). Both recurse espp's vendored
third-party submodules (fmt, magic_enum, alpaca, cli, csv2, hid-rp, cdr, ...)
for you, so no extra submodule step is needed:

``` cmake
# FetchContent
include(FetchContent)
FetchContent_Declare(espp
  GIT_REPOSITORY https://github.com/esp-cpp/espp.git
  GIT_TAG main
  SOURCE_SUBDIR lib)          # the C++ library lives in lib/
FetchContent_MakeAvailable(espp)
target_link_libraries(my_app PRIVATE espp::espp)
```

``` cmake
# CPM (https://github.com/cpm-cmake/CPM.cmake); after include(cmake/CPM.cmake)
CPMAddPackage(
  NAME espp
  GITHUB_REPOSITORY esp-cpp/espp
  GIT_TAG main
  SOURCE_SUBDIR lib)          # the C++ library lives in lib/
target_link_libraries(my_app PRIVATE espp::espp)
```

All three consumption paths (`find_package`, FetchContent, CPM) are exercised in
CI by
[cmake_consumer.yml](../.github/workflows/cmake_consumer.yml) against the
[tests/consumer](./tests/consumer) smoke project. The [../pc](../pc) example
tests consume the installed package via `find_package`.

## Updating the python bindings

You should only need to regenerate / update the python bindings if the espp code
itself changes, and only if the changed code is exposed via this cross-platform
library - meaning it's part of the [./include/espp.hpp](./include/espp.hpp) or
otherwise pointed to by [espp.cmake](./espp.cmake).

We use [litgen](https://github.com/pthom/litgen) to automatically parse specific
header files and generate python bindings for them in c++ using pybind11.

Relevant files:
- [./autogenerate_bindings.py](./autogenerate_bindings.py): This is the script
  which configures litgen and generates the appropriate code. Inside this script
  is where we tell litgen which header files to generate python bindings for.
  Note that the ordering of the header file list is important: a type used in
  a signature must be bound before it, or the signature (`help()` and the type
  stubs) shows its C++ name.
- [./python_bindings/pybind_espp.cpp](./python_bindings/pybind_espp.cpp): the
  generated pybind11 code. **Never edit it by hand**: change the headers or
  `autogenerate_bindings.py` and regenerate. CI
  (`.github/workflows/python_bindings.yml`) regenerates it and fails if the
  result differs from what is committed.
- [./generate_stubs.py](./generate_stubs.py) and the `.pyi` files under
  [./python_bindings/espp/](./python_bindings/espp/): the type stubs, generated
  from the **built** module (see [Type stubs](#type-stubs)), also never edited
  by hand.

### Setup

Create a virtual environment, and install the required packages:

``` console
python3 -m venv env
source env/bin/activate
pip install -r requirements.txt
```

`requirements.txt` pins litgen to an exact commit (its output changes between
versions) and installs `pre-commit`, which the generator uses to format its
output.

### Generating python bindings

```console
# start the environment
source env/bin/activate
python autogenerate_bindings.py
```

That writes `pybind_espp.cpp`, ready to commit: **no manual editing, and no
build/compile step is needed to fix it.** If the bound API changed, rebuild the
module and regenerate the stubs too ([Type stubs](#type-stubs)). As its last step it formats
`pybind_espp.cpp` with the repository's pinned clang-format hook
(`pre-commit run clang-format`), so the file is committed exactly as generated.

Before parsing, `autogenerate_bindings.py` rewrites the headers' text
(`_code_preprocess`) where srcmlcpp or litgen would otherwise lose something:

- resolves `#if ESPP_LOGGER_MUTABLE_TAG` to its true branch (python builds turn
  it on), since srcmlcpp drops every `#if` region (`BaseComponent.set_log_tag`,
  `Logger.set_tag`; `_RESOLVED_CONDITIONS`),
- strips C++20 `requires`-clauses (so `Vector2d` and friends parse),
- spells `std::array<std::size_t, kNumBands>` without the space, which would make
  litgen leave the member out of the struct's python constructor
  (`ThreadPool.Config`; `_TYPE_SPELLINGS`),
- joins a member's trailing comment that wraps onto more lines (`///<` lines,
  `/**< ... */`) onto one line, so litgen keeps all of it,
- drops `inline` from `static inline const` members.

It then post-processes the generated `pybind_espp.cpp` with static string/regex
passes (`_postprocess_generated`) to fix every litgen/srcmlcpp bug that used to
be fixed by hand:

- bogus implicit default constructors (`Logger`, `Task`, the RTSP packetizers, ...),
- template-class nested args (`RangeMapper<int>`, `Bezier<espp::Vector2f>`, `Vector2d<float>`),
- the 3D math (`_fix_3d_math`): the `Vector3d`, `Quaternion`, `EulerAngles`,
  `AxisAngle` and `SwingTwist` specializations (float and double) spelled out
  where litgen leaves them bare or unqualified; a `__getitem__` / `__setitem__`
  on `Vector3d` that takes python's indices and raises `IndexError` (C++'s
  `operator[]` is not range-checked), with `__len__`; reprs, copies
  (`__copy__`, `__deepcopy__`, a copy constructor) and `scalar * vector`; and
  the `SwingTwist` classes registered ahead of the `Quaternion`s, so
  `swing_twist`'s signature names the python class. Each pass fails the
  generator if it matches nothing (`_BindingFixError`),
- static/instance method duplicates (`Task::get_id`),
- base classes litgen leaves out (`UdpSocket` / `TcpSocket` from `Socket`,
  `BatteryLipo` / `BatteryLion` from `Battery`; `_BASE_CLASS_FIX`),
- overloads lost to the srcML inner-struct bug, which swallows the declaration
  after such a class's constructor (`Battery::update(reading)`;
  `_LOST_OVERLOAD_FIX`),
- `std::shared_ptr` holders + bases (the RTP packetizer hierarchy, `JpegFrame`),
- unqualified RTSP nested types / nested-struct statics in named-ctor defaults
  (`espp::RtspClient::frame_callback_t`, `espp::RtspServer::Config::default_*`, ...),
- `def_readwrite` → `def_readonly` for non-copyable members (`RtspSession::Track` sockets),
- unqualified `Job` / `QosBand` in `ThreadPool`'s `py::overload_cast`s, and
  `= {N}` defaults of `std::chrono` durations (their constructor is explicit),
- `py::call_guard<py::gil_scoped_release>()` on blocking methods (`Task::stop`,
  `Timer::cancel`, socket send/receive/accept, the RTSP request methods, ...).
  Without it, any method that joins the task thread or blocks on I/O deadlocks
  when called from python, because the blocked-on thread needs the GIL to invoke
  its python callback (see `_GIL_RELEASE_METHODS` in `autogenerate_bindings.py`;
  the hand-written `rtps` bindings apply the same guard).
- `espp::py_detail::StopOnExitHolder` as the holder of the classes whose
  **destructor** joins a thread (`Task`, `Timer`, `TrajectoryPlanner`,
  `ThreadPool`, `FtpServer`, `RtspServer`; `_STOP_ON_EXIT_CLASSES`). A call
  guard cannot cover `tp_dealloc`, so deleting a running `Task` from python
  joined its thread with the GIL held and deadlocked the moment that thread
  needed the GIL for its callback. The holder (`stop_on_exit_holder.h`) deletes
  with the GIL released, and registers every live object so the module's
  `atexit` hook (`stop_registry.h`) stops their threads before the interpreter
  finalises, when a thread could no longer re-acquire the GIL at all.
  `python/blocking_destructors_test.py` covers delete-while-running and
  exit-while-running for each class (it is part of the wheel test command).
- `espp::EventManager` is a C++ singleton python never owns, so it has no
  holder: its `remove_subscriber` / `clear` (which wait for a callback running
  on the topic's thread) release the GIL, and the module's `atexit` hook calls
  `EventManager::get().clear()` so its threads stop and its python callbacks
  are destroyed while the interpreter is still alive
  (`python/event_manager_test.py`, also in the wheel test command).

It also excludes what python cannot call usefully: `Socket::set_option(level,
name, const void *, size)`, `Socket::Info`'s raw `sockaddr` helpers
(`from_sockaddr`, `ipv4_ptr`, `ipv6_ptr`) and `color_code` (it returns an
`fmt::text_style`), and `Vector2d`'s `operator==`, which would be a second
`__eq__` next to the one litgen derives from `operator<=>`.

Enum values follow litgen's snake_case rule, like `Logger.Verbosity.debug`:
`QosBand.normal`, `Dscp.ef`.

litgen 0.20–0.22 regressed nested-scope/template generation, which is why this
automation is needed; the pin keeps its output stable.

### Type stubs

The package ships type stubs (`py.typed`) for the compiled module:
`espp/__init__.pyi` (the package's re-exports) and `espp/_espp/__init__.pyi`,
`wdi.pyi`, `stream_frame.pyi`. They are generated by
[pybind11-stubgen](https://github.com/sizmailov/pybind11-stubgen) from the
**built** `espp._espp`, so they describe what python really gets, including the
hand-written bindings (`rtps`, `socket_reactor`, `odrive_native`, `dispatcher`,
`wdi`), real inheritance and default values. The pure-python modules
(`espp.rtps`, `espp.persistent_data`) carry their own annotations.

```console
# build and install the module (any prefix), e.g.
cmake -S lib -B build-stubs -DESPP_BUILD_PYTHON=ON -DESPP_INSTALL=ON \
  -DPYBIND11_FINDPYTHON=ON -DPython_EXECUTABLE=$(which python) \
  -Dpybind11_DIR=$(python -m pybind11 --cmakedir)
cmake --build build-stubs --parallel
cmake --install build-stubs --prefix /tmp/espp-prefix

pip install -r lib/stubs-requirements.txt
PYTHONPATH=/tmp/espp-prefix python lib/generate_stubs.py          # write the stubs
PYTHONPATH=/tmp/espp-prefix python lib/generate_stubs.py --check  # or compare
```

`lib/stubs-requirements.txt` pins pybind11 (its signature text is part of the
output), pybind11-stubgen and mypy; build with that pybind11 so the stubs match
what CI generates. `generate_stubs.py` fixes up what the module cannot describe
(object default values, `Rgb` / `Hsv` naming each other, the `std::mutex` task
callback, `None` defaults of callbacks, ...; see `_FIXES`), and fails if a fix no
longer matches anything. CI builds the module, checks that the committed stubs
match, that they pass mypy, and runs mypy's `stubtest` against the module
(allowlist: `lib/stubtest_allowlist.txt`).

[`fix_generated_bindings.py`](./fix_generated_bindings.py) is kept only as an
optional diagnostic: if a future litgen version introduces *new* unqualified
names, configure the build with
`cmake -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -S . -B build` and run it — it compiles
the generated file and reports clang's `'Y'; did you mean 'espp::X::Y'?`
suggestions so you can extend the static maps in `autogenerate_bindings.py`.

### Hand-written bindings

Some components are **not** generated by litgen. They are bound by hand, and
`module.cpp` registers them after the generated module (in this order, since
they use types it registers, such as `Logger.Verbosity`, `UdpSocket` and
`QosBand`):

- [rtps_bindings.cpp](./python_bindings/rtps_bindings.cpp) (`py_init_rtps`):
  `RtpsParticipant`, whose `std::function` callbacks take `std::span` and run on
  engine threads, so they need GIL-correct wrappers.
- [socket_reactor_bindings.cpp](./python_bindings/socket_reactor_bindings.cpp)
  (`py_init_socket_reactor`): srcmlcpp cannot parse `SocketReactor`, and its TCP
  callbacks take `std::unique_ptr<TcpSocket>`.
- [odrive_native_bindings.cpp](./python_bindings/odrive_native_bindings.cpp)
  (`py_init_odrive_native`): `std::function` getters with `error_code &`
  out-parameters and a `std::span` wire API.
- [dispatcher_bindings.cpp](./python_bindings/dispatcher_bindings.cpp)
  (`py_init_dispatcher`) and [wdi_bindings.cpp](./python_bindings/wdi_bindings.cpp)
  (`py_init_wdi`): bytes-friendly APIs in their own submodules (`espp.stream_frame`,
  `espp.wdi`).
- [planar_bindings.cpp](./python_bindings/planar_bindings.cpp)
  (`py_init_planar`): the planar math (`wrap_angle` and friends, `Pose2d` /
  `Pose2f`, `Twist2d` / `Twist2f64`) and `drive_kinematics`
  (`DiffDriveKinematics`, `OmniDriveKinematics3` / `4`, `PlanarOdometry`,
  `DiffDriveOdometry`): litgen cannot specialize these templates and their nested
  structs. Points are `(x, y)` tuples.
- [control_bindings.cpp](./python_bindings/control_bindings.cpp)
  (`py_init_control`): `plant` (`Plant` and its `Model` builders), `adrc`
  (`LinearAdrcFirstOrder` / `SecondOrder`, `HanAdrcFirstOrder` / `SecondOrder`,
  `HanTrackingDifferentiator`) and `control_loop` (`ControlLoop`,
  `DifferentialDrive`): `Plant`'s span / complex builders, the `control_loop::`
  value types `ControlLoop` re-exports, and configs whose defaults are other bound
  types. Every config takes keyword arguments only; `measure` / `actuate` are
  python callables.
- [linkage_bindings.cpp](./python_bindings/linkage_bindings.cpp)
  (`py_init_linkage`): the `linkage` component's `FiveBar`, `FourBar` and
  `JointMap` in double and float (`FiveBarf`, `FourBarf`, `JointMapf`), with
  the assembly labels and angle ranges in their own submodule (`espp.linkage`:
  `Bend`, `Side`, `Link`, `AngleRange` / `AngleRangef`): litgen cannot
  specialize these templates and their nested structs. Points are `(x, y)` tuples; every config takes keyword
  arguments only.
- [workspace_bindings.cpp](./python_bindings/workspace_bindings.cpp)
  (`py_init_workspace`): the `linkage` component's `Workspace`, over a five-bar
  and a four-bar, in double and float (`FiveBarWorkspace`, `FourBarWorkspace`,
  and the same with an `f`), with its limits and the parts they compare in
  `espp.linkage`. A limit's rule may be a python function of the pose.
- [collision_bindings.cpp](./python_bindings/collision_bindings.cpp)
  (`py_init_collision`): the `collision` component, in its own submodule
  (`espp.collision`): the shapes and frames of the plane and of space in double
  (`Box2d`, `Frame3d`, ...) and float (`Box2f`, `Frame3f`, ...), `distance()`,
  `signed_distance()`, `are_apart()` and `contacts()`. Points are `(x, y)` or
  `(x, y, z)` tuples.
- [lcars_bindings.cpp](./python_bindings/lcars_bindings.cpp)
  (`py_init_lcars`) exposes `espp.lcars` pages, status and input. The display owns
  copies of the page strings and draws into the caller's `espp.render2d.Renderer`.
- [render2d_bindings.cpp](./python_bindings/render2d_bindings.cpp)
  (`py_init_render2d`): the `render2d` component, in its own submodule
  (`espp.render2d`). The C++ classes look at pixels, tiles and fonts that the caller
  owns; here they are copied, and kept alive until the next picture begins. Frames and
  shapes are those of `espp.collision` (`Frame2f`, `Box2f`, ...), and pictures are `bytes`.
- [render3d_bindings.cpp](./python_bindings/render3d_bindings.cpp)
  (`py_init_render3d`): the `render3d`, `gltf` and `png` components, each in its own
  submodule (`espp.render3d`, `espp.gltf`, `espp.png`). The C++ classes look at
  vertices, pixels and files that the caller owns; here they are copied or kept
  alive. Frames are `espp.collision.Frame3f`, and pictures are `bytes`. Pictures are
  made without the GIL, by several threads. `begin()` and `draw()` of the same
  renderer wait until they are done, and other threads go on meanwhile.

`cdr` has no python bindings: python uses a pycdr2 dataclass with the same wire
format (see components/cdr/README.md). Edit the hand-written files directly;
regeneration never touches them.

