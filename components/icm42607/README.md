# ICM42607 6-Axis IMU Component

[![Badge](https://components.espressif.com/components/espp/icm42607/badge.svg)](https://components.espressif.com/components/espp/icm42607)

The ICM42607 and the ICM42670 are 6-axis inertial measurement units (IMUs): a
3-axis accelerometer and a 3-axis gyroscope, with a temperature sensor. The
`Icm42607` component configures either of them and reads all three. It talks to
the chip through the `write` and `read` functions in its `Config`, so it is not
tied to one bus driver. Its template parameter says whether these functions get
an I2C address (`Interface::I2C`, the default) or not (`Interface::SSI`).

## Features

* `update()` reads the acceleration (in g), the angular rate (in °/s) and the
  temperature (in °C); `get_accelerometer()`, `get_gyroscope()` and
  `get_temperature()` return what was read last
* Range and output data rate of both sensors, in `Config::imu_config` or later
  with `set_config()`
* Filter bandwidth and power mode of each sensor: `set_accelerometer_filter()`,
  `set_gyroscope_filter()`, `set_accelerometer_power_mode()`,
  `set_gyroscope_power_mode()`
* Orientation from a filter function of yours, `Config::orientation_filter`,
  which `update()` calls with the new values: `get_orientation()` (in radians)
  and `get_gravity_vector()`
* `is_data_ready()`, and the two interrupt pins: `configure_interrupt_1()`,
  `configure_interrupt_2()`
* `dmp_initialize()`, `set_dmp_power_save()` and `set_dmp_odr()` for the chip's
  digital motion processor (DMP)

If the sensor is mounted another way round than the device that it is in, set
`Config::axis_remap` to a function that turns the values, and both are along the
device's axes, as is the orientation that a filter makes of them.

It does not _yet_ support enabling the DMP to compute any advanced orientations
or other data.

## Usage

```cpp
#include "i2c.hpp"
#include "icm42607.hpp"

using Imu = espp::Icm42607<espp::icm42607::Interface::I2C>;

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
                        .accelerometer_odr = Imu::AccelerometerODR::ODR_400_HZ,
                        .gyroscope_range = Imu::GyroscopeRange::RANGE_2000DPS,
                        .gyroscope_odr = Imu::GyroscopeODR::ODR_400_HZ}});

while (true) {
  // the time since the last update, in seconds, is for the orientation filter
  if (imu.update(0.01f, ec)) {
    auto accel = imu.get_accelerometer();
    auto gyro = imu.get_gyroscope();
    fmt::print("accel: {:.2f} {:.2f} {:.2f} g, ", accel.x, accel.y, accel.z);
    fmt::print("gyro: {:.1f} {:.1f} {:.1f} deg/s\n", gyro.x, gyro.y, gyro.z);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(10));
}
```

The component does not run a task of its own: call `update()` regularly. Without
an `orientation_filter` the orientation and the gravity vector stay 0.

## Example

The [example](./example) shows how to use the `espp::Icm42607` component to
initialize and communicate with an ICM42607 / ICM42670 6-axis IMU. It computes
the orientation with a Kalman filter and with a Madgwick filter.
