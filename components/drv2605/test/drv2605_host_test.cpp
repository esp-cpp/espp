// Host tests for espp::Drv2605 against a fake I2C bus: the calibration and the
// slots for waveforms.
//
//   ./run_host_tests.sh drv2605

#include <chrono>
#include <cstdint>
#include <system_error>

#include <doctest/doctest.h>

#include "drv2605.hpp"
#include "fake_i2c_bus.hpp"

using Driver = espp::Drv2605;

namespace {
constexpr uint8_t STATUS = 0x00, MODE = 0x01, WAVESEQ1 = 0x04, GO = 0x0C;
constexpr uint8_t RATED_VOLTAGE = 0x16, COMPENSATION = 0x18, BACK_EMF = 0x19, FEEDBACK = 0x1A,
                  CONTROL2 = 0x1C;
constexpr uint8_t AUTOCAL = 7, REALTIME = 5;
constexpr uint8_t FAILED = 0x08; // DIAG_RESULT in STATUS (data sheet, 7.6.1)

// A DRV2605 which calibrates when GO is set in the mode for it
struct Chip {
  espp::test::FakeI2cBus bus;
  espp::test::FakeI2cDevice &registers{bus.add_device(Driver::DEFAULT_ADDRESS)};
  bool converges{true};
  int polls{3}; // GO is read as 1 that often, or for ever if it is negative
  int calibrations{0};

  Chip() {
    registers.set_u8(STATUS, 0xE0);
    registers.set_u8(MODE, 0x40);
    registers.set_u8(FEEDBACK, 0x36);
    registers.set_u8(CONTROL2, 0xF5);
    registers.on_read = [this, left = 0](espp::test::FakeI2cDevice &chip,
                                         uint32_t address) mutable {
      if (address != GO || chip.u8(GO) == 0)
        return;
      if (left == 0)
        left = polls + 1;
      if (--left != 0)
        return;
      chip.set_u8(GO, 0);
      if ((chip.u8(MODE) & 0x07) != AUTOCAL)
        return;
      calibrations++;
      chip.set_u8(STATUS, converges ? 0xE0 : 0xE0 | FAILED);
      chip.set_u8(COMPENSATION, 0x0D);
      chip.set_u8(BACK_EMF, 0x6E);
      chip.set_u8(FEEDBACK, static_cast<uint8_t>((chip.u8(FEEDBACK) & ~0x03) | 0x02));
    };
  }

  Driver make(Driver::MotorType type) {
    return Driver({.write = bus.write_fn(),
                   .read_register = bus.read_register_fn(),
                   .motor_type = type,
                   .log_level = espp::Logger::Verbosity::NONE});
  }
  int mode() const { return registers.u8(MODE) & 0x07; }
};

Driver::LraCalibrationSettings lra_settings() {
  Driver::LraCalibrationSettings settings{};
  settings.rated_voltage = 0x53;
  settings.overdrive_clamp = 0x89;
  settings.drive_time = Driver::lra_freq_to_drive_time(200.0f);
  return settings;
}
} // namespace

TEST_CASE("a calibration that converges gives its result, and the mode from before") {
  Chip chip;
  auto driver = chip.make(Driver::MotorType::LRA);
  std::error_code ec;
  REQUIRE(driver.set_mode(Driver::Mode::REALTIME, ec));
  Driver::CalibratedData result{};
  CHECK(driver.calibrate(lra_settings(), result, ec));
  CHECK_FALSE(ec);
  CHECK(chip.calibrations == 1);
  CHECK(int(result.bemf_gain) == 2);
  CHECK(int(result.a_cal_comp) == 0x0D);
  CHECK(int(result.a_cal_bemf) == 0x6E);
  CHECK(chip.registers.u8(RATED_VOLTAGE) == 0x53);
  CHECK(chip.registers.u8(CONTROL2) == 0xF5); // 3, 1 and 1: the times of the settings
  CHECK(chip.mode() == REALTIME);
}

TEST_CASE("the same for an ERM motor") {
  Chip chip;
  auto driver = chip.make(Driver::MotorType::ERM);
  std::error_code ec;
  Driver::ErmCalibrationSettings settings{};
  settings.rated_voltage = 0x8D;
  settings.drive_time = 0x13;
  Driver::CalibratedData result{};
  CHECK(driver.calibrate(settings, result, ec));
  CHECK_FALSE(ec);
  CHECK(chip.calibrations == 1);
  CHECK(int(result.a_cal_bemf) == 0x6E);
  CHECK(chip.mode() == 0);
}

TEST_CASE("one that does not converge is an error") {
  Chip chip;
  chip.converges = false;
  auto driver = chip.make(Driver::MotorType::LRA);
  std::error_code ec;
  REQUIRE(driver.set_mode(Driver::Mode::REALTIME, ec));
  Driver::CalibratedData result{};
  CHECK_FALSE(driver.calibrate(lra_settings(), result, ec));
  CHECK(ec == std::errc::result_out_of_range);
  CHECK(chip.calibrations == 1);
  CHECK(int(result.a_cal_bemf) == 0); // not touched
  CHECK(chip.mode() == REALTIME);
}

TEST_CASE("an error on the bus while it waits does not matter, if it is the only one") {
  Chip chip;
  auto driver = chip.make(Driver::MotorType::LRA);
  // the third read of GO fails
  int reads = 0;
  chip.registers.on_write = [&](espp::test::FakeI2cDevice &, uint32_t address,
                                std::span<const uint8_t> data) {
    if (address == GO && data[0] == 1)
      reads = 0;
  };
  const auto count = chip.registers.on_read;
  chip.registers.on_read = [&](espp::test::FakeI2cDevice &device, uint32_t address) {
    count(device, address);
    if (address == GO && ++reads == 2)
      chip.bus.fail_next();
  };
  std::error_code ec;
  Driver::CalibratedData result{};
  CHECK(driver.calibrate(lra_settings(), result, ec));
  CHECK_FALSE(ec);
  CHECK(chip.calibrations == 1);
}

TEST_CASE("a chip that does not come to an end, or is gone, does not block for good") {
  Chip chip;
  chip.polls = -1;
  auto driver = chip.make(Driver::MotorType::LRA);
  std::error_code ec;
  Driver::CalibratedData result{};
  const auto start = std::chrono::steady_clock::now();
  SUBCASE("busy for ever") {
    CHECK_FALSE(driver.calibrate(lra_settings(), result, ec));
    CHECK(ec == std::errc::timed_out);
    CHECK(chip.registers.u8(GO) == 0); // stopped
    CHECK(chip.mode() == 0);
  }
  SUBCASE("gone") {
    chip.registers.on_write = [&](espp::test::FakeI2cDevice &, uint32_t address,
                                  std::span<const uint8_t> data) {
      if (address == GO && data[0] == 1)
        chip.bus.fail_next(1000000);
    };
    CHECK_FALSE(driver.calibrate(lra_settings(), result, ec));
    CHECK(ec);
  }
  CHECK(std::chrono::steady_clock::now() - start < std::chrono::seconds(20));
}

TEST_CASE("the mode from before comes back with the next calibration, if the bus failed") {
  Chip chip;
  auto driver = chip.make(Driver::MotorType::LRA);
  std::error_code ec;
  REQUIRE(driver.set_mode(Driver::Mode::REALTIME, ec));
  // the chip is gone once it is calibrating, and then comes back
  auto on_write = chip.registers.on_write;
  chip.registers.on_write = [&](espp::test::FakeI2cDevice &, uint32_t address,
                                std::span<const uint8_t> data) {
    if (address == GO && data[0] == 1)
      chip.bus.fail_next(1000000);
  };
  Driver::CalibratedData result{};
  CHECK_FALSE(driver.calibrate(lra_settings(), result, ec));
  CHECK(chip.mode() == AUTOCAL);
  chip.registers.on_write = on_write;
  while (!chip.bus.probe(Driver::DEFAULT_ADDRESS)) {
  }
  chip.registers.set_u8(GO, 0);
  CHECK(driver.calibrate(lra_settings(), result, ec));
  CHECK(chip.mode() == REALTIME);
}

TEST_CASE("there are eight slots for waveforms, and the register behind them starts to play") {
  Chip chip;
  auto driver = chip.make(Driver::MotorType::LRA);
  std::error_code ec;
  for (uint8_t slot = 0; slot < Driver::NUM_WAVEFORM_SLOTS; slot++) {
    CHECK(driver.set_waveform(slot, static_cast<Driver::Waveform>(slot + 1), ec));
    CHECK(chip.registers.u8(WAVESEQ1 + slot) == slot + 1);
  }
  CHECK_FALSE(driver.set_waveform(8, Driver::Waveform::STRONG_CLICK, ec));
  CHECK(ec == std::errc::invalid_argument);
  CHECK(chip.registers.u8(GO) == 0);
}
