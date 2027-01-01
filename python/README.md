# ESPP Python Library

This folder contains some test python scripts for loading the `espp` shared
objects built within the `espp/lib` folder into Python.

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [ESPP Python Library](#espp-python-library)
  - [Scripts](#scripts)
  - [Setup](#setup)
    - [Install Python Requirements](#install-python-requirements)
  - [Quick Start](#quick-start)

<!-- markdown-toc end -->

## Scripts

This section gives a brief overview of what the scripts in this folder do.

- `task.py`: This script is a simple example of how to use the `espp` library to
  create a task. It demonstrates how to create a task, run it, and handle its
  results. Note: unlike python multithreading, this task is actually run in a
  separate thread.
- `timer.py`: This script demonstrates how to use the `espp` library to create a
  timer. It shows how to create a timer, start it, and handle its expiration.
  The timer runs in a separate thread and calls a callback function when it
  expires. Note: unlike python multithreading, this timer is actually run in a
  separate thread.
- `udp_client.py` and `udp_server.py`: These scripts demonstrate how to use the
  `espp` library to create a UDP client and server. The server listens for
  incoming UDP packets and prints them to the console, while the client sends
  UDP packets to the server.
- `socket_reactor.py`: Demonstrates `espp.SocketReactor` - a single select()
  event loop plus a thread pool that services many receiver sockets instead of
  one thread per socket. It multiplexes two UDP echo receivers on one reactor and
  round-trips a datagram through each.
- `socket_reactor_test.py`: Self-checking test for the `espp.SocketReactor`
  Python binding (lifecycle, UDP receiver + echo, sender info, `None` responses,
  multiple receivers, dynamic `remove()`). Exits 0 on full pass, 1 on any
  failure. Mirrors the C++ `pc/tests/socket_reactor.cpp`.
- `typing_api_test.py`: Self-checking test that the installed package ships its
  type stubs (`py.typed`, `espp/_espp/*.pyi`) and that they cover every exported
  name, that signatures name python types rather than C++ ones (apart from a
  known few the stub generator fixes), and the bindings that change exposed:
  `FtpServer`'s root as a `str` / `os.PathLike`, `Vector2d`'s comparisons, and
  `Rgb` / `Hsv` conversion. Network-free; part of the wheel test command.
- `math_3d_test.py`: Self-checking test of the 3D math bindings
  (`Vector3d_float` / `_double`, `Quaternion_float` / `_double`, and the
  `EulerAngles`, `AxisAngle` and `SwingTwist` they return): vector operations,
  rotations and the ROS (Z-Y-X) Euler convention, the round trips through
  axis-angle, rotation vectors and rotation matrices, swing-twist, slerp, the
  bounds-checked index and the reprs. Part of the wheel test command.
- `planar_test.py`: Self-checking test of the planar math and drive kinematics
  bindings: the angle helpers, `Pose2d` / `Pose2f` (compose, inverse, between,
  transform, exp / log), `Twist2d` / `Twist2f64` arithmetic, the differential-
  and omni-drive kinematics round trips and desaturation, and the odometry (exact
  arcs, the motor-angle odometry's first update, step limit and resync). Part of
  the wheel test command.
- `control_test.py`: Self-checking test of the control bindings: a `Plant`'s
  exact zero-order-hold step response at any `dt`, the model builders agreeing
  (and raising `ValueError` on bad input), the actuator and sensor effects, each
  ADRC controller closing a loop on a simulated plant, `ControlLoop` (reference
  waveforms, PID and ADRC, a python plant behind the `measure` / `actuate`
  callbacks) and `DifferentialDrive` (straight at the speed limit, turning in
  place, the pose). Part of the wheel test command.
- `linkage_test.py`: Self-checking test of the linkage bindings: every golden
  pose in `components/linkage/test/golden_poses.json` solved both ways in double
  (`FiveBar`, `FourBar`) and float (`FiveBarf`, `FourBarf`), the assemblies
  `inverse_all()` lists and their labels, the knee stops and the crank's travel,
  the Jacobians against finite differences, the joint torques by virtual work,
  and `JointMap`'s round trips and unwrapping. Part of the wheel test command.
- `workspace_test.py`: Self-checking test of the workspace bindings
  (`FiveBarWorkspace`, `FourBarWorkspace` and their float versions): the STEM
  seat's pin rule against the same rule in python, moves and what stops them,
  getting back in from outside, every kind of limit (a python function
  included), the joint error, limits that are not usable, and that none can be
  changed behind a workspace's back. Part of the wheel test command.
- `collision_test.py`: Self-checking test of the collision bindings: distances
  worked out by hand in the plane and in space, every pair of shapes both ways
  round, frames, hints, limits, the places where two shapes touch, float against
  double, and what is not a shape. Part of the wheel test command.
- `lcars_example.py` draws a two-page console with `espp.lcars` and `espp.render2d`.
  Run it to save a portable pixmap, `console.ppm`, without a window or an attached display.
- `lcars_test.py` checks page ownership, touch and key input, colors and strip changes.
- `render2d_test.py`: Self-checking test of the bindings that draw in 2D
  (`espp.render2d`): images and their parts, tile maps, the shapes of
  `espp.collision`, lines and texts, the camera, strips against the whole picture,
  what has changed since the last one, drawing over a picture of `espp.render3d`,
  and what cannot be made. Part of the wheel test command.
- `render3d_test.py`: Self-checking test of the bindings that draw in 3D
  (`espp.render3d`, `espp.gltf`, `espp.png`): what is to be seen of simple things,
  strips against the whole picture, several threads, more vertices than a
  microcontroller can have, textures with holes, sprites, shadows and fog, the shapes of
  `espp.collision`, models from files and from bytes, pictures that a python
  function decodes, and what cannot be read. Part of the wheel test command.
- `render_model.py`: Draws a 3D model (`.glb`, `.gltf`) into a PNG file with the
  code that runs on a microcontroller, and tells what it takes:
  `python render_model.py model.glb --texture 64 --size 320x240`.
- `render3d_camp.py`: Draws a camp in the woods into two PNG files, by day and by night:
  sprites that face the camera (trees, smoke, sparks), shadows, fog and a lamp, with
  `espp.render3d`.
- `rtsp_client.py` and `rtsp_server.py`: These scripts demonstrate how to use the
  `espp` library to create an RTSP client and server. The server streams MJPEG
  video from a webcam or display capture. The camera path captures live
  microphone audio by default, while display capture keeps the simulated audio
  tone unless `--audio-source microphone` is selected. The client receives the
  stream, validates audio delivery, plays the audio in real time, and displays
  the video in a window. Note: these scripts require additional 3rd party
  libraries such as `opencv`, `mss`, `zeroconf`, and `sounddevice`.
- `rtsp_client_multitrack.py` and `rtsp_server_multitrack.py`: These scripts
  exercise the generic multitrack RTSP APIs. The multitrack server includes
  audio by default; camera mode uses live microphone capture and the other video
  sources use the simulated tone unless `--audio-source microphone` is selected.
  Pass `--no-audio` to disable the audio track. The multitrack client plays
  audio by default when running with a UI; use `--no-audio-playback` to disable
  it or `--play-audio --headless` to exercise playback without opening the video
  window.
- `rtps_host.py`: A pure-stdlib host-side RTPS harness for discovering an ESPP
  `RtpsParticipant`, printing SPDP/SEDP metadata, and optionally publishing or
  receiving standard CDR-over-RTPS `UInt32` user-data samples (routed by writer
  GUID via SEDP) without needing Python bindings. It follows endpoint-advertised
  user-data multicast locators, joining matching subscribed-topic multicast
  groups dynamically. Run `python rtps_host.py --self-test` to validate the
  wire-format encoders/decoders against the firmware with no network I/O.
- `rtps_rpc_demo.py`: the services / actions / native RPC showcase the
  dockerised interop harness (`components/rtps/interop`) runs; needs multicast
  discovery on the local interface.
- `rtps_task_configs_test.py`: the participant's task configuration
  (`Config(receive_workers=..., reactor_task=espp.Task.BaseConfig(...), ...)`) and
  an action server's execute workers (`add_action_server(..., execute_workers=2,
  execute_task=...)`) through the binding; run by the interop harness after the
  demo. `rtps_rpc_timeouts_test.py`: the RPC timeout knobs - a service
  client's `request_timeout` / `max_pending_requests` (ROS 2 and native) and
  the ROS 2 action client's `request_timeout` abandon an unanswered request
  (also at `float('inf')` = never, which must not expire at once), a ROS 2
  action server's `result_timeout` / `unknown_goal_response` - also run by the
  harness. `rtps_bindings_smoke.py` (the binding surface and its keyword arguments)
  and `rtps_bindings_misuse_test.py` (construction, validation and misuse of the
  RTPS binding without any network) are what every wheel build runs.
- `rtps_pubsub.py`, `rtps_publisher.py`, `rtps_subscriber.py`: RTPS tests that
  use the **espp Python library** (`espp.RtpsParticipant` + `espp.CdrWriter`/
  `CdrReader`) rather than the pure-stdlib harness. `rtps_pubsub.py` is
  self-contained (a publisher and subscriber in one process; exits 0 if samples
  were received). `rtps_publisher.py` / `rtps_subscriber.py` are standalone and
  interoperate with each other, with the C++ `rtps_publisher`/`rtps_subscriber`
  in `../pc`, and with `rtps_host.py`. They take an optional
  `[topic] [advertised_ipv4]` (a real interface IP is needed for cross-host
  discovery). Note: RTPS discovery is multicast, so these require a
  multicast-capable network.
- `battery_test.py`: Self-checking test for the `espp.Battery` binding (and the
  `espp.BatteryLipo` / `espp.BatteryLion` presets): the Config / Reading / State
  structs and their keyword arguments, both `update()` overloads (now, or at a
  simulated steady-clock time given as a `timedelta`), and a short charge, full,
  discharge run. The estimator itself is tested in C++
  (`pc/tests/battery.cpp`). Part of the wheel test command. Exits 0 on full
  pass, 1 on any failure.
- `cobs_demo.py`: Demonstration of ESPP COBS functionality with native Python data types.
- `persistent_data_test.py`: Self-checking test for `espp.persistent_data`, the
  pure-Python counterpart of the `persistent_data` component (versioned,
  migratable settings files shared with the firmware). Checks the dataclass
  layout fingerprint and payload encoding byte-for-byte against
  `persistent_data_vectors.txt` (generated by the C++ codec), the migration
  chain, every error path and the file operations. Runs from the source tree
  without a built wheel. Exits 0 on full pass, 1 on any failure.
  Shows ESPP encoding/decoding, cross-library compatibility with the cobs-python library,
  and practical usage examples. Includes design differences explanation and validation
  against the reference implementation.

**Important Design Differences**: The ESPP COBS implementation differs from other COBS libraries:
- **Delimiters**: ESPP automatically adds `0x00` delimiters to encoded packets, while other libraries may not
- **Empty Packets**: ESPP ignores empty packets (length = 0) for performance, while other libraries may encode them
- **Compatibility**: The demo scripts show how to handle these differences for cross-library integration
  

## Setup

All scripts need the `espp` python package installed. Released versions come
from PyPI:

```console
pip install espp
```

If you're working from this repository (e.g. developing the bindings or
running the scripts against unreleased changes), use an editable install from
the repository root instead - it builds the same package from the local
sources:

```console
pip install -e ..   # from this folder (or `pip install -e .` from the repo root)
```

Note: after changing C++ code (components or bindings), re-run the editable
install to rebuild the extension; the build is incremental. Pure-python
changes are picked up automatically.

**Note**: The COBS demo script (`cobs_demo.py`) additionally requires the
`cobs` library for cross-validation with the reference implementation.

### Install Python Requirements

Some tests (e.g. `rtsp_client.py`, `rtsp_server.py`) make use of 3rd party
libraries such as `zeroconf, opencv, mss, sounddevice` to facilitate mDNS
discovery, image display / webcam capture, display capture, and audio
playback. For these tests, you will need to install the `requirements.txt`:

```console
# create the virtual environment
python3 -m venv env
# activate it
source env/bin/activate
# install the requirements
pip install -r requirements.txt
```

Afterwards, you only need to source the environment and run the test in
question:

```console
source env/bin/activate
# now you can run the tests
python3 rtsp_server.py
```

## Quick Start

To run a test, you can use the following commands:

```console
python3 <test_name>.py
# e.g.
python3 task.py
# or 
python3 udp_client.py
# or discover / test RTPS from a host machine
python3 rtps_host.py --advertised-address <your-host-ip>
```

Note: the `udp_client.py` script requires a running instance of the
`udp_server.py` script. To run the server, use the following command from
another terminal:

```console
python3 udp_server.py
```

For the default ESP RTPS example, the host harness now defaults to the
**responder** side of the request/response test, so it will subscribe to
``espp/rtps_example/request`` and echo values back on
``espp/rtps_example/response``:

```console
python3 rtps_host.py --advertised-address 192.168.1.50
```

When the ESP RTPS example is configured for per-topic multicast, the host
harness will automatically join the discovered request-topic multicast group and
send response samples using the discovered response-reader locators.

To act as the initiator instead, swap the topics and enable periodic publishing:

```console
python3 rtps_host.py --advertised-address 192.168.1.50 \
  --subscribe-topic espp/rtps_example/response \
  --publish-topic espp/rtps_example/request \
  --publish-value 42 \
  --publish-interval 1.0 \
  --no-echo-received
```
