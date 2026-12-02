# HID-RP Component

[![Badge](https://components.espressif.com/components/espp/hid-rp/badge.svg)](https://components.espressif.com/components/espp/hid-rp)

The `hid-rp` component provides a wrapper around
https://github.com/intergatedcircuits/hid-rp and also provides an example
implementation of a configurable HID Gamepad using hid-rp.

It also implements Switch Pro, Xbox gamepad, and 3Dconnexion SpaceMouse reports.

## Runtime report maps

`hid-rp-report-map.hpp` goes the other way: given the report descriptor of a
device found at runtime (a USB HID device, a BLE HID service), `ReportMap::parse()`
works out where every field sits. Input fields (`fields()`) feed the decoders
(`GamepadDecoder`, `KeyboardDecoder`, ...). Output fields (`output_fields()`,
host to device: rumble, LEDs) are mapped too, each with its unit.

The descriptor comes from the device, so `parse()` first checks it is well
formed (`ReportMap::well_formed()`: every item fits, collections and Push /
Pop balance, only known items, a usage page for every short usage) and returns
`std::nullopt` otherwise. hid-rp's own checks only stop the parse when
exceptions are enabled; without them (ESP-IDF's default) a truncated or
malformed descriptor made it read past the buffer.

## Descriptor inspector

The [HID Descriptor Inspector](https://esp-cpp.github.io/espp/apps/hid_descriptor_inspector.html)
web app shows a pasted report descriptor the way the firmware reads it: every
item, the fields `ReportMap` maps (bit offsets, usages, logical ranges), the
report sizes, what the decoders take it for (a gamepad and its button layout, a
keyboard, a mouse), and any input report decoded into the `GamepadState` a
remapper sees, typed in or live from a HID device through WebHID (browsers do
not hand a page the raw descriptor, so it is pasted; they also keep keyboards
and mice from WebHID). The parsing is this component's own C++
(`inspector/hid_inspector.hpp`, host-tested by `test/hid_inspector_host_test.cpp`),
compiled to WebAssembly:

```
source <emsdk>/emsdk_env.sh   # emsdk install 4.0.10 && emsdk activate 4.0.10
components/hid-rp/inspector/build_wasm.sh
```

That writes `web/hid_inspector.js` (gitignored; the docs build publishes it
with the apps). `web/test/hid_inspector_ui_test.js` runs the page in headless
Chrome; CI builds the module and requires it.

## Rumble

`hid-rp-rumble.hpp` handles rumble in both directions of a controller bridge:

- **To a controller:** `RumbleEncoder::from_report_map()` finds a Physical
  Interface Device style output report in the controller's own report map (DC
  Enable Actuators, one Magnitude per actuator, Duration, Start Delay, Loop
  Count, as the Xbox Wireless controller declares over Bluetooth LE). Any
  controller that declares one can be driven, whatever its VID/PID:

  ```cpp
  auto map = espp::hid_rp::ReportMap::parse(report_descriptor);
  auto rumble = map ? espp::hid_rp::RumbleEncoder::from_report_map(*map) : std::nullopt;
  if (rumble) {
    // strong (left) motor full, weak (right) motor half, for 200 ms
    auto payload = rumble->encode({.strong = 255, .weak = 128}, 200);
    write_output_report(rumble->report_id(), payload); // e.g. a BLE HID output report
  }
  ```

  The descriptor gives each field's position and range. Which Magnitude drives
  which motor follows the Xbox convention (left trigger, right trigger, strong,
  weak with four actuators; strong, weak with two), and `set_motor()` overrides it.
  An effect plays once, for its duration: re-send it while the rumble lasts, so a
  lost stop report cannot leave the motors running.
- **From a Switch host:** `decode_switch_rumble_report()` reads the two motor
  levels (HD rumble, both bands) from the output reports `0x01` and `0x10` a
  Switch sends a Pro Controller. `espp::SwitchPro` delivers them through
  `Config::on_rumble`.

## Example

This example shows how to use the
[`hid-rp`](https://github.com/intergatedcircuits/hid-rp) library which is
bundled into the hid-rp component within espp.

It provides an example of a somewhat configurable HID Gamepad using the
`esppp::GamepadReport<>` template class.

