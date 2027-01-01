// Host tests for espp::Icm20948 against a fake I2C bus: the temperature.
//
//   ./run_host_tests.sh icm20948

#include <cmath>
#include <system_error>

#include <doctest/doctest.h>

#include "fake_i2c_bus.hpp"
#include "icm20948.hpp"

using Imu = espp::Icm20948<espp::icm20948::Interface::I2C>;

TEST_CASE("the temperature can be below 21 degrees, and below 0") {
  constexpr uint8_t TEMP_OUT_H = 0x39;
  espp::test::FakeI2cBus bus;
  auto &chip = bus.add_device(Imu::DEFAULT_ADDRESS);
  Imu imu({.write = bus.write_fn(),
           .read = bus.read_fn(),
           .imu_config = {},
           .auto_init = false,
           .log_level = espp::Logger::Verbosity::NONE});
  std::error_code ec;
  for (float celsius : {60.0f, 21.0f, 20.5f, 0.0f, -20.0f}) {
    const auto raw = static_cast<int16_t>(std::lround((celsius - 21) * 333.87f));
    chip.set_u8(TEMP_OUT_H, static_cast<uint16_t>(raw) >> 8);
    chip.set_u8(TEMP_OUT_H + 1, raw & 0xFF);
    CHECK(imu.read_temperature(ec) == doctest::Approx(celsius).epsilon(0.001));
    CHECK(!ec);
  }
}
