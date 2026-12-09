# Drive Lab Example

This example runs an `espp::DifferentialDrive` at 1 kHz -- an
`espp::TrajectoryPlanner` shaping a joystick target into velocity-,
acceleration- and jerk-limited motion, a PI speed loop per wheel around a
simulated DC motor behind a 12 V driver, and the wheel speeds back to the
base's velocity and pose -- and serves it to the hosted
[Drive Lab](https://esp-cpp.github.io/espp/apps/drive_lab.html) web app over USB,
on the vendor (WebUSB) or CDC (Web Serial) interface, through
`espp::DriveService` (dispatcher module 13) and its `espp::Telemetry`
(module 3). It also serves the standard system (7), monitor (8), OTA (0) and
core dump (4) services.

From the Drive Lab you can:

- drive the base with an on-screen joystick, the keyboard or a gamepad and
  watch it move top-down along its path;
- watch the target, planned and measured linear / angular velocities and both
  wheel loops (setpoint, speed, output) live;
- tune the planner (velocity, acceleration and jerk limits, the stopping
  profile, the motion envelope), the wheel speed controllers (PID / ADRC), the
  wheel motors (any `espp.plant/1` spec) and the geometry (wheel radius, track
  width), and push a disturbance on either wheel.

The wheels are simulated, so the example needs no hardware beyond the board.
For a real base, give the `DifferentialDrive` per-wheel `measure` / `actuate`
callbacks (read the wheel encoders' speed, drive the motor drivers).

## How to use example

### Hardware Required

An ESP32-S3 (or ESP32-P4) board with its native USB port connected to the
computer. The console / logs go to UART0.

### Build and Flash

Build the project and flash it to the target, then run monitor tool to view
serial output:

```
idf.py -p PORT flash monitor
```

(Replace PORT with the name of the serial port to use.)

(To exit the serial monitor, type ``Ctrl-]``.)

See the Getting Started Guide for full steps to configure and use ESP-IDF to
build projects.

Then open the [Drive Lab](https://esp-cpp.github.io/espp/apps/drive_lab.html) in
a Chromium-based browser and connect over WebUSB or Web Serial. Without a board,
the Drive Lab's **virtual device** runs this example's device side in the page.
