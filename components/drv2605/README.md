# Drv2605 I2C Haptic Motor Driver Component

[![Badge](https://components.espressif.com/components/espp/drv2605/badge.svg)](https://components.espressif.com/components/espp/drv2605)

The `DRV2605` haptic motor driver component allows the user to configure and
play custom or preconfigured haptic feedback sequences via a serial interface
such as I2C. It supports directly driving ERM (eccentric rotating mass) and LRA
(linear resonant actuator) type haptic motors. It also supports fully custom
waveforms (e.g. via using the audio, pwm / analog functions) as well as a preset
library of 123 different haptic waveforms which can be played in sequences of up
to 8 waveforms.

The driver talks to the chip through the `write` and `read_register` functions
in its `Config`, so it is not tied to one I2C driver.

If you wire up the trigger / in line and configure it via I2C, then you can
directly drive the haptic motors with audio waveforms.

## Features

- `select_library()` selects one of the waveform libraries of the chip: five for
  ERM motors, one for LRA motors.
- `set_waveform()` fills the slots of a sequence, `start()` plays it and
  `stop()` stops it.
- `set_mode()` selects what drives the motor: `start()`, an edge or a level on
  the IN pin, a PWM / analog or audio signal on the IN pin, or real-time values.
- In the mode `REALTIME`, `set_rtp_pwm_signed()` and `set_rtp_pwm_unsigned()`
  set the amplitude over I2C.
- `calibrate()` runs the automatic calibration for an ERM or an LRA motor.
  `set_calibration_data()` writes a saved result back.
- `set_standby()` and `reset()`.
- `Drv2605Menu` (in `drv2605_menu.hpp`) is a menu for the `cli` component, to
  try waveforms and calibrate on the command line.

## Usage

```cpp
#include "drv2605.hpp"
#include "i2c.hpp"

espp::I2c i2c({
    .port = I2C_NUM_0,
    .sda_io_num = GPIO_NUM_8,
    .scl_io_num = GPIO_NUM_9,
    .sda_pullup_en = GPIO_PULLUP_ENABLE,
    .scl_pullup_en = GPIO_PULLUP_ENABLE,
});
using Driver = espp::Drv2605;
std::error_code ec;
auto device = i2c.add_device<uint8_t>({.device_address = Driver::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Failed to add the I2C device: {}\n", ec.message());
  return;
}
Driver haptics(Driver::Config{
    .device_address = Driver::DEFAULT_ADDRESS,
    .write = espp::make_i2c_addressed_write(device),
    .read_register = espp::make_i2c_addressed_read_register(device),
    .motor_type = Driver::MotorType::LRA,
});

// the library has to match the motor: LRA, or ERM_0 to ERM_4
if (!haptics.select_library(Driver::Library::LRA, ec)) {
  fmt::print("Failed to select the library: {}\n", ec.message());
  return;
}
// play two waveforms, one after the other
haptics.set_waveform(0, Driver::Waveform::STRONG_CLICK, ec);
haptics.set_waveform(1, Driver::Waveform::SOFT_BUMP, ec);
haptics.set_waveform(2, Driver::Waveform::END, ec);
haptics.start(ec);
```

`start()` does not wait for the end of the sequence. `calibrate()` moves the
motor and waits until the chip is done, for up to 1.2 seconds. It returns false
if the result did not converge, which happens if the voltages in the settings do
not fit the motor or the supply. The comment of `BaseCalibrationSettings` says how
to get them from the ratings of a motor. Now and then it happens with settings that
fit, too (3 of 84 times with the LRA this was tried with), so try it again then. `Waveform` has names for some of the waveforms only;
cast a number from 1 to 123 to it for the others.

## Example

The [example](./example) shows the use of the `drv2605` component to communicate with and
control a DRV2605 I2C haptic motor driver for linear resonant actuator (LRA) and
eccentric rotating mass (ERM) haptic motors.
