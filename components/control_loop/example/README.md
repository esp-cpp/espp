# Control Lab Example

This example runs an `espp::ControlLoop` at 1 kHz -- a PI speed loop around a
simulated brushed DC motor behind a 12 V driver, following a square wave --
and serves it to the hosted
[Control Lab](https://esp-cpp.github.io/espp/apps/control_lab.html) web app
over USB, on the vendor (WebUSB) or CDC (Web Serial) interface, through
`espp::ControlLoopService` (dispatcher module 12) and its `espp::Telemetry`
(module 3). It also serves the standard system (7), monitor (8), OTA (0) and
core dump (4) services, so the Device Hub and the other consoles work with it.

From the Control Lab you can:

- switch between PID, first- and second-order ADRC and open loop, and tune
  their parameters while the loop runs;
- change the reference (constant, step, square, sine, triangle);
- replace the plant with any `espp.plant/1` spec (a transfer function, a
  state-space model, a DC motor, a mass-spring-damper, with saturation, delay,
  noise, ...) and push a disturbance into it;
- watch the reference, measurement, controller output and the controller's
  internals live, with step-response metrics, and pin runs to compare them.

The plant is simulated, so the example needs no hardware beyond the board. To
tune a real loop, give the `ControlLoop` `measure` / `actuate` callbacks
instead of a plant (read your sensor, drive your actuator).

The loop's signals stream on the telemetry module, so the Serial Plotter
(`telemetry.html`) can plot them as well.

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

Then open the [Control Lab](https://esp-cpp.github.io/espp/apps/control_lab.html)
in a Chromium-based browser and connect over WebUSB or Web Serial. Without a
board, the Control Lab's **virtual device** runs this example's device side in
the page.
