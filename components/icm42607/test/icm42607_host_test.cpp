// Host tests for espp::Icm42607 against a fake I2C bus (test/include/
// fake_i2c_bus.hpp): what it makes of the sensor's numbers, and turning them
// to the axes of the device that the sensor is mounted in.
//
//   ./run_host_tests.sh icm42607
#include <array>
#include <cmath>
#include <system_error>

#include <doctest/doctest.h>

#include "fake_i2c_bus.hpp"
#include "icm42607.hpp"

using espp::test::FakeI2cBus;
using espp::test::FakeI2cDevice;
using Imu = espp::Icm42607<espp::icm42607::Interface::I2C>;
using Value = Imu::Value;

namespace {
constexpr uint8_t kTemperature = 0x09, kAccelerometer = 0x0B, kGyroscope = 0x11, kWhoAmI = 0x75;
constexpr float kPerG = 16384, kPerDegree = 16.4f; // with the ranges below

struct Rig {
  FakeI2cBus bus;
  FakeI2cDevice &dev = bus.add_device(Imu::DEFAULT_ADDRESS);
  Rig() {
    dev.set_u8(kWhoAmI, 0x60);
    dev.set_u16(kTemperature, 0);
    measure({0, 0, 1}, {0, 0, 0});
  }
  /// Put into the registers what the sensor measures along its own axes.
  void measure(const std::array<float, 3> &g, const std::array<float, 3> &degrees_per_s) {
    for (uint8_t i = 0; i < 3; i++) {
      set(static_cast<uint8_t>(kAccelerometer + 2 * i), g[i] * kPerG);
      set(static_cast<uint8_t>(kGyroscope + 2 * i), degrees_per_s[i] * kPerDegree);
    }
  }
  Imu::Config config() {
    return {.write = bus.write_fn(),
            .read = bus.read_fn(),
            .imu_config = {.accelerometer_range = Imu::AccelerometerRange::RANGE_2G,
                           .accelerometer_odr = Imu::AccelerometerODR::ODR_400_HZ,
                           .gyroscope_range = Imu::GyroscopeRange::RANGE_2000DPS,
                           .gyroscope_odr = Imu::GyroscopeODR::ODR_400_HZ},
            .log_level = espp::Logger::Verbosity::NONE};
  }

private:
  void set(uint8_t reg, float value) {
    const auto bits = static_cast<uint16_t>(static_cast<int16_t>(std::lround(value)));
    dev.set_u8(reg, static_cast<uint8_t>(bits >> 8));
    dev.set_u8(static_cast<uint8_t>(reg + 1), static_cast<uint8_t>(bits & 0xff));
  }
};

bool is(const Value &value, float x, float y, float z, float within) {
  return std::abs(value.x - x) < within && std::abs(value.y - y) < within &&
         std::abs(value.z - z) < within;
}
/// Roll and pitch from the accelerometer alone.
Value tilt(float, const Value &accel, const Value &) {
  return {std::atan2(accel.y, accel.z), std::atan2(-accel.x, std::hypot(accel.y, accel.z)), 0.0f};
}
/// As it is on the ESP32-S3-BOX: a quarter turn about z.
Value quarter_turn(const Value &v) { return {v.y, -v.x, v.z}; }
} // namespace

TEST_CASE("the values are along the sensor's own axes") {
  Rig rig;
  Imu imu(rig.config());
  rig.measure({0.25f, -0.5f, 1}, {100, -200, 300});
  std::error_code ec;
  REQUIRE(imu.update(0.01f, ec));
  CHECK(is(imu.get_accelerometer(), 0.25f, -0.5f, 1, 1e-3f));
  CHECK(is(imu.get_gyroscope(), 100, -200, 300, 0.1f));
}

TEST_CASE("or along others, in all that it tells") {
  Rig rig;
  auto config = rig.config();
  config.axis_remap = quarter_turn;
  Value filtered_accel{}, filtered_gyro{};
  config.orientation_filter = [&](float dt, const Value &accel, const Value &gyro) {
    filtered_accel = accel;
    filtered_gyro = gyro;
    return tilt(dt, accel, gyro);
  };
  Imu imu(config);
  rig.measure({0.25f, -0.5f, 1}, {100, -200, 300});
  std::error_code ec;
  CHECK(is(imu.read_accelerometer(ec), -0.5f, -0.25f, 1, 1e-3f));
  CHECK(is(imu.read_gyroscope(ec), -200, -100, 300, 0.1f));
  REQUIRE(imu.update(0.01f, ec));
  CHECK(is(imu.get_accelerometer(), -0.5f, -0.25f, 1, 1e-3f));
  CHECK(is(imu.get_gyroscope(), -200, -100, 300, 0.1f));
  CHECK(is(filtered_accel, -0.5f, -0.25f, 1, 1e-3f));
  CHECK(is(filtered_gyro, -200, -100, 300, 0.1f));

  // What an ESP32-S3-BOX measures when it stands upright: down is y in the display
  rig.measure({1, 0, 0}, {0, 0, 0});
  REQUIRE(imu.update(0.01f, ec));
  CHECK(is(imu.get_accelerometer(), 0, -1, 0, 1e-3f));
  CHECK(is(imu.get_gravity_vector(), 0, 1, 0, 1e-3f));
  // and when it lies on one side, on the other, and on its back
  rig.measure({0, 1, 0}, {0, 0, 0});
  REQUIRE(imu.update(0.01f, ec));
  CHECK(is(imu.get_gravity_vector(), -1, 0, 0, 1e-3f));
  rig.measure({0, -1, 0}, {0, 0, 0});
  REQUIRE(imu.update(0.01f, ec));
  CHECK(is(imu.get_gravity_vector(), 1, 0, 0, 1e-3f));
  rig.measure({0, 0, -1}, {0, 0, 0});
  REQUIRE(imu.update(0.01f, ec));
  CHECK(is(imu.get_gravity_vector(), 0, 0, 1, 1e-3f));
}
