# ICM20948 9-Axis IMU Component

[![Badge](https://components.espressif.com/components/espp/icm20948/badge.svg)](https://components.espressif.com/components/espp/icm20948)

The ICM20948 is a 9-axis inertial measurement unit (IMU): a 3-axis
accelerometer, a 3-axis gyroscope and a 3-axis magnetometer, with a temperature
sensor. The `Icm20948` component configures the chip and reads all of them. It
talks to the chip through the `write` and `read` functions in its `Config`, so
it is not tied to one bus driver. Its template parameter says whether these
functions get an I2C address (`Interface::I2C`, the default) or not
(`Interface::SSI`).

## Features

* `update()` reads the acceleration (in g), the angular rate (in °/s), the
  magnetic field (in µT) and the temperature (in °C); `get_accelerometer()`,
  `get_gyroscope()`, `get_magnetometer()` and `get_temperature()` return what
  was read last
* Ranges, sample rate dividers and the magnetometer's mode, in
  `Config::imu_config` or later with `set_config()`
* Digital low pass filters: `set_accelerometer_dlpf()`, `set_gyroscope_dlpf()`,
  `set_temperature_dlpf()`
* Orientation from a filter function of yours, `Config::orientation_filter`,
  which `update()` calls with the new values: `get_orientation()`,
  `get_pitch()`, `get_roll()`, `get_yaw()` (in radians) and
  `get_gravity_vector()`
* Power: `sleep()`, `set_low_power_enabled()`,
  `set_low_power_duty_cycle_mode()`, and `enable_accelerometer()` and
  `enable_gyroscope()` to switch one sensor on or off

It does not _yet_ support enabling the chip's digital motion processor (DMP) to
compute filtered quaternions. `start_fifo()` and `stop_fifo()` do nothing yet.

## Usage

```cpp
#include "i2c.hpp"
#include "icm20948.hpp"

using Imu = espp::Icm20948<espp::icm20948::Interface::I2C>;

// make the I2C bus that the chip is on
espp::I2c i2c({.port = I2C_NUM_0,
               .sda_io_num = GPIO_NUM_8,
               .scl_io_num = GPIO_NUM_9,
               .sda_pullup_en = GPIO_PULLUP_ENABLE,
               .scl_pullup_en = GPIO_PULLUP_ENABLE});
std::error_code ec;
auto device = i2c.add_device<uint8_t>({.device_address = Imu::DEFAULT_ADDRESS}, ec);
if (!device) {
  fmt::print("Could not add the I2C device: {}\n", ec.message());
  return;
}

Imu imu({.write = espp::make_i2c_addressed_write(device),
         .read = espp::make_i2c_addressed_read(device),
         .imu_config = {.accelerometer_range = Imu::AccelerometerRange::RANGE_2G,
                        .gyroscope_range = Imu::GyroscopeRange::RANGE_250DPS,
                        .accelerometer_sample_rate_divider = 9, // 1 kHz / (1 + 9) = 100 Hz
                        .gyroscope_sample_rate_divider = 9,
                        .magnetometer_mode = Imu::MagnetometerMode::CONTINUOUS_MODE_100_HZ}});

while (true) {
  // the time since the last update, in seconds, is for the orientation filter
  if (imu.update(0.015f, ec)) {
    auto accel = imu.get_accelerometer();
    auto mag = imu.get_magnetometer();
    fmt::print("accel: {:.2f} {:.2f} {:.2f} g, ", accel.x, accel.y, accel.z);
    fmt::print("mag: {:.1f} {:.1f} {:.1f} uT\n", mag.x, mag.y, mag.z);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(15));
}
```

The component does not run a task of its own: call `update()` regularly. Without
an `orientation_filter` the orientation and the gravity vector stay 0.

## Example

The [example](./example) shows how to use the `espp::Icm20948` component to
initialize and communicate with an ICM20948 9-axis IMU. It computes the
orientation with a Kalman filter and with a Madgwick filter.
