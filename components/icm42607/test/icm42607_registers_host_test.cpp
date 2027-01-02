// Host tests for espp::Icm42607 against a fake I2C bus: the temperature, the
// FIFO, the interrupt pins, and what happens after an error on the bus.
// icm42607_host_test.cpp has the ones for the accelerometer and the gyroscope.
//
//   ./run_host_tests.sh icm42607

#include <cmath>
#include <numeric>
#include <system_error>
#include <vector>

#include <doctest/doctest.h>

#include "fake_i2c_bus.hpp"
#include "icm42607.hpp"

using Imu = espp::Icm42607<espp::icm42607::Interface::I2C>;
using espp::test::FakeI2cBus;

namespace {
constexpr uint8_t INT_CONFIG = 0x06, TEMP_DATA = 0x09, ACCEL_DATA = 0x0B, FIFO_COUNTH = 0x3D,
                  FIFO_DATA = 0x3F;
Imu::Config config_for(FakeI2cBus &bus) {
  return {.write = bus.write_fn(),
          .read = bus.read_fn(),
          .imu_config = {},
          .auto_init = false,
          .log_level = espp::Logger::Verbosity::NONE};
}
} // namespace

TEST_CASE("the temperature can be below 25 degrees, and below 0") {
  FakeI2cBus bus;
  auto &chip = bus.add_device(Imu::DEFAULT_ADDRESS);
  Imu imu(config_for(bus));
  std::error_code ec;
  for (float celsius : {60.0f, 25.0f, 24.5f, 0.0f, -20.0f}) {
    const auto raw = static_cast<int16_t>(std::lround((celsius - 25) * 128));
    chip.set_u16(TEMP_DATA, static_cast<uint16_t>(raw));
    CHECK(imu.read_temperature(ec) == doctest::Approx(celsius));
  }
}

TEST_CASE("fifo_data() returns what is in the FIFO") {
  FakeI2cBus bus;
  auto &chip = bus.add_device(Imu::DEFAULT_ADDRESS);
  std::vector<uint8_t> packet(16);
  std::iota(packet.begin(), packet.end(), 1);
  chip.set_u8(FIFO_COUNTH, 0);
  chip.set_u8(FIFO_COUNTH + 1, packet.size());
  chip.set_bytes(FIFO_DATA, packet);
  Imu imu(config_for(bus));
  std::error_code ec;
  CHECK(imu.fifo_data(ec) == packet);
  CHECK(!ec);
}

TEST_CASE("the interrupt pins are driven as asked for") {
  using Drive = espp::icm42607::InterruptDriveMode;
  using Polarity = espp::icm42607::InterruptPolarity;
  using Mode = espp::icm42607::InterruptMode;
  FakeI2cBus bus;
  auto &chip = bus.add_device(Imu::DEFAULT_ADDRESS);
  chip.set_u8(INT_CONFIG, 0);
  Imu imu(config_for(bus));
  std::error_code ec;
  // INT1: bit 2 mode, 1 drive (1 = push-pull), 0 polarity (1 = active high)
  imu.configure_interrupt_1({Drive::PUSH_PULL, Polarity::ACTIVE_LOW, Mode::PULSED}, ec);
  CHECK(chip.u8(INT_CONFIG) == 0b010);
  imu.configure_interrupt_1({Drive::OPEN_DRAIN, Polarity::ACTIVE_HIGH, Mode::PULSED}, ec);
  CHECK(chip.u8(INT_CONFIG) == 0b001);
  // INT2: the same in bits 5 - 3
  imu.configure_interrupt_2({Drive::PUSH_PULL, Polarity::ACTIVE_LOW, Mode::PULSED}, ec);
  CHECK(chip.u8(INT_CONFIG) == 0b010'001);
}

TEST_CASE("one error on the bus does not make the next updates fail") {
  // BasePeripheral has to clear the error code, also if it writes and reads with
  // two functions
  FakeI2cBus bus;
  auto &chip = bus.add_device(Imu::DEFAULT_ADDRESS);
  for (uint8_t i = 0; i < 12; i++)
    chip.set_u8(ACCEL_DATA + i, 0);
  chip.set_u16(TEMP_DATA, 0);
  Imu imu(config_for(bus));
  std::error_code ec; // one for all calls
  CHECK(imu.update(0.01f, ec));
  bus.fail_next();
  CHECK(!imu.update(0.01f, ec));
  CHECK(ec);
  CHECK(imu.update(0.01f, ec));
  CHECK(!ec);
}
