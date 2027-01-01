# QMI8658 6-Axis IMU Component

[![Badge](https://components.espressif.com/components/espp/qmi8658/badge.svg)](https://components.espressif.com/components/espp/qmi8658)

The QMI8658 is a 6-axis inertial measurement unit (IMU): a 3-axis accelerometer
and a 3-axis gyroscope, with a temperature sensor. The `Qmi8658` component
configures the chip and reads all three. It talks to the chip through the
`write` and `read` functions in its `Config`, so it is not tied to one bus
driver. Its template parameter says whether these functions get an I2C address
(`Interface::I2C`, the default) or not (`Interface::SSI`).

## Features

* `update()` reads the acceleration (in g), the angular rate (in °/s) and the
  temperature (in °C); `get_accelerometer()`, `get_gyroscope()` and
  `get_temperature()` return what was read last
* `read_accelerometer()`, `read_gyroscope()` and `read_temperature()` read only
  one of them
* Range and output data rate of both sensors, in `Config::imu_config` or later
  with `set_config()`
* Orientation from a filter function of yours, `Config::orientation_filter`,
  which `update()` calls with the new values: `get_orientation()` (in radians)
  and `get_gravity_vector()`
* Switch each sensor on or off: `set_accelerometer_enabled()`,
  `set_gyroscope_enabled()`

## Usage

```cpp
#include "i2c.hpp"
#include "qmi8658.hpp"

using Imu = espp::Qmi8658<espp::qmi8658::Interface::I2C>;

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
         .imu_config = {.accelerometer_range = Imu::AccelerometerRange::RANGE_8G,
                        .accelerometer_odr = Imu::ODR::ODR_250_HZ,
                        .gyroscope_range = Imu::GyroscopeRange::RANGE_512_DPS,
                        .gyroscope_odr = Imu::ODR::ODR_250_HZ}});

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

The [example](./example) shows how to use the `espp::Qmi8658` component to
initialize and communicate with a QMI8658 6-axis IMU. It computes the
orientation with a Kalman filter and with a Madgwick filter.
