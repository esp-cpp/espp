# Control Loop (Control Lab) Component

[![Badge](https://components.espressif.com/components/espp/control_loop/badge.svg)](https://components.espressif.com/components/espp/control_loop)

`espp::ControlLoop` is one single-input single-output control loop -- a
reference generator, a controller and the plant it controls -- and
`espp::ControlLoopService` serves it to the **Control Lab** web app
([`control_lab.html`](https://esp-cpp.github.io/espp/apps/control_lab.html)),
so you can tune it from the browser and watch it respond:

- **Controllers**: `espp::Pid`, first- and second-order linear ADRC
  (`espp::LinearAdrcFirstOrder` / `SecondOrder`), or open loop (the output is
  the reference: identify the plant). Each type keeps its own parameters, so
  switching between them compares tunings.
- **Reference**: constant, step, square, sine or triangle, with an offset,
  amplitude, period and start delay.
- **Plant**: a simulated `espp::Plant` (any `espp.plant/1` spec -- a transfer
  function, zeros / poles / gain, a state-space model, a DC motor, a
  mass-spring-damper -- with saturation, delay, noise, ...) and a disturbance
  on its input; or the real hardware, through `measure` / `actuate` callbacks.
- **Signals**: every step returns the reference, measurement, controller
  output, error, the controller's internals (PID terms, ADRC observer states),
  the plant's true output and the disturbance; the service streams them on an
  `espp::Telemetry` module, so the Serial Plotter can plot them too.

The loop has its own clock: call `step()` once per period (from a timer task),
or as fast as you like in a simulation, where a run is deterministic.

```cpp
espp::ControlLoop loop({
    .period = 0.001f,
    .controller = {.type = espp::ControlLoop::ControllerType::Pid,
                   .pid = {.kp = 50, .ki = 150, .kd = 0, .integrator_min = -12,
                           .integrator_max = 12, .output_min = -12, .output_max = 12}},
    .reference = {.waveform = espp::ControlLoop::Waveform::Square, .amplitude = 0.5f,
                  .period = 4.0f},
    .plant = {.model = espp::Plant::Model::dc_motor(0.01f, 0.1f, 0.01f, 1.0f, 0.5f),
              .effects = {.input_min = -12, .input_max = 12}},
    .input = {"voltage", "V"},
    .output = {"speed", "rad/s"},
});
espp::ControlLoopService service(loop, {.send = send});
dispatcher.register_module(service);             // module 12: espp.control_loop
dispatcher.register_module(service.telemetry()); // module 3: the loop's signals
// every period, from the loop task:
service.on_sample(loop.step());
```

## Differential drive (Drive Lab)

`espp::DifferentialDrive` builds a differential-drive base from the same
pieces: a joystick-style target through an `espp::TrajectoryPlanner`, a
`ControlLoop` speed loop per wheel (each with its own simulated DC motor, or the
real wheel through `left_measure` / `left_actuate` / `right_measure` /
`right_actuate`), and the measured wheel speeds back to the base's linear /
angular velocity and pose (x, y, heading), through `espp::DiffDriveKinematics`
and `espp::PlanarOdometry` from the `drive_kinematics` component (`pose()` and
`kinematics()` expose them). `espp::DriveService` serves it to the
**Drive Lab** web app
([`drive_lab.html`](https://esp-cpp.github.io/espp/apps/drive_lab.html)) on
module 13 (`espp.drive` v1, `drive_protocol.hpp`), with its signals on a
telemetry module: drive it with an on-screen joystick, the keyboard or a
gamepad, watch it move top-down, and tune the planner, the wheel loops, the
wheel motors and the geometry.

```cpp
espp::DifferentialDrive drive({.geometry = {.wheel_radius = 0.05f, .track_width = 0.3f}});
espp::DriveService service(drive, {.send = send});
dispatcher.register_module(service);             // module 13: espp.drive
dispatcher.register_module(service.telemetry()); // module 3: the base's signals
// every period, from the loop task:
service.on_sample(drive.step());
```

A device serving both the Control Lab and the Drive Lab gives one of their
telemetry modules another id (`Config::telemetry_module`).

## Protocol

`control_loop_protocol.hpp` (standard library only) documents and implements
the wire protocol, `espp.control_loop` v1 on dispatcher module 12: GET_STATE,
SET_CONTROLLER, SET_REFERENCE, SET_PLANT, SET_DISTURBANCE, SET_RUNNING and
RESET, each answered with the loop's whole STATE (or an ERROR). Its golden
vectors (`test/control_loop_vectors.txt`) keep the web app's codec in step with
the C++.

## Virtual device

`virtual/` builds each example's device side (the loop around its simulated DC
motor; the base with its planner and wheel loops; with their service,
telemetry and capability discovery) into WebAssembly (`virtual/build_wasm.sh`,
Emscripten 4.0.10), which the Control Lab and the Drive Lab offer as a
"virtual device": the whole thing runs in the page, no hardware needed. The docs
build publishes them next to the apps.

## Examples

The [example](./example) runs the loop at 1 kHz on an ESP32-S3 (or -P4) and
serves it, with the standard system / monitor / OTA / core dump services, over
USB (WebUSB and Web Serial). The [drive example](./drive_example) does the same
with a differential-drive base for the Drive Lab.
