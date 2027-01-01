// Host tests for espp::Qmi8658 against a fake I2C bus: the reset.
//
//   ./run_host_tests.sh qmi8658

#include <system_error>

#include <doctest/doctest.h>

#include "fake_i2c_bus.hpp"
#include "qmi8658.hpp"

using Imu = espp::Qmi8658<espp::qmi8658::Interface::I2C>;

TEST_CASE("reset() resets the chip, and init() sets it up again") {
  constexpr uint8_t WHO_AM_I = 0x00, CTRL1 = 0x02, CTRL7 = 0x08, RESET = 0x60;
  espp::test::FakeI2cBus bus;
  auto &chip = bus.add_device(Imu::DEFAULT_ADDRESS);
  chip.set_u8(WHO_AM_I, 0x05);
  int resets = 0;
  chip.on_write = [&](espp::test::FakeI2cDevice &device, uint32_t address,
                      std::span<const uint8_t> data) {
    if (address == RESET && data[0] == 0xB0) { // data sheet, 5.9
      resets++;
      for (uint32_t i = CTRL1; i <= 0x0A; i++)
        device.set_u8(i, 0);
      device.set_u8(CTRL1, 0x20);
    }
  };
  Imu imu({.write = bus.write_fn(),
           .read = bus.read_fn(),
           .imu_config = {},
           .log_level = espp::Logger::Verbosity::NONE});
  const int settings = chip.u8(CTRL1), sensors = chip.u8(CTRL7);
  CHECK((sensors & 0b11) == 0b11); // both are on
  std::error_code ec;
  CHECK(imu.reset(ec));
  CHECK(resets == 1);
  CHECK(chip.u8(CTRL7) == 0);
  CHECK(imu.init(ec));
  CHECK(chip.u8(CTRL1) == settings);
  CHECK(chip.u8(CTRL7) == sensors);
}
