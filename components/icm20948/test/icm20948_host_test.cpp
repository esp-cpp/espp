// Host tests for espp::Icm20948 against a fake I2C bus: the temperature, and that
// init() tells each error on the bus.
//
//   ./run_host_tests.sh icm20948

#include <cmath>
#include <cstdint>
#include <map>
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

namespace {
// Its registers, in four banks, and the magnetometer that it talks to
struct Chip {
  std::map<int, uint8_t> registers, magnetometer;
  int address{0};
  int transfers{0};
  int failing{-1}; ///< the number of the transfer that fails

  static constexpr int BANK = 0x7F, WHO_AM_I = 0x00;
  static constexpr int SLV4 = 0x313; ///< in bank 3: address, register, control, output, input

  Chip() {
    registers[WHO_AM_I] = 0xEA;
    magnetometer[0] = 0x48;
    magnetometer[1] = 0x09;
  }
  int key(int a) { return a == BANK ? a : (registers[BANK] >> 4 & 3) << 8 | a; }
  bool write(const uint8_t *data, size_t size) {
    if (transfers++ == failing)
      return false;
    address = data[0];
    for (size_t i = 1; i < size; i++, address++) {
      registers[key(address)] = data[i];
      if (key(address) == SLV4 + 2 && (data[i] & 0x80)) {
        const int which = registers[SLV4 + 1];
        if (registers[SLV4] & 0x80)
          registers[SLV4 + 4] = magnetometer[which];
        else
          magnetometer[which] = registers[SLV4 + 3];
        registers[SLV4 + 2] &= 0x7F; // done
      }
    }
    return true;
  }
  bool read(uint8_t *data, size_t size) {
    if (transfers++ == failing)
      return false;
    for (size_t i = 0; i < size; i++)
      data[i] = registers[key(address + static_cast<int>(i))];
    return true;
  }
  bool init() {
    Imu imu(
        {.write = [this](uint8_t, const uint8_t *data, size_t size) { return write(data, size); },
         .read = [this](uint8_t, uint8_t *data, size_t size) { return read(data, size); },
         .imu_config = {.magnetometer_mode =
                            espp::icm20948::MagnetometerMode::CONTINUOUS_MODE_100_HZ},
         .auto_init = false,
         .log_level = espp::Logger::Verbosity::NONE});
    std::error_code ec;
    return imu.init(ec) && !ec;
  }
};
} // namespace

TEST_CASE("init() fails if a transfer fails, whichever it is") {
  Chip good;
  CHECK(good.init());
  CHECK(good.magnetometer[0x31] == 8); // its mode
  CHECK(good.transfers > 50);
  for (int i = 0; i < good.transfers; i++) {
    Chip chip;
    chip.failing = i;
    const bool success = chip.init();
    CAPTURE(i);
    // either it is an error, or the transfer did not matter
    CHECK(
        (!success || (chip.registers == good.registers && chip.magnetometer == good.magnetometer)));
  }
}
