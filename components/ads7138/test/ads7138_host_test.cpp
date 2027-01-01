// Host tests for espp::Ads7138 against a fake I2C bus: the thresholds and the
// ALERT pin. Register addresses and bits are those of the data sheet (SBAS929).
//
//   ./run_host_tests.sh ads7138

#include <map>
#include <system_error>

#include <doctest/doctest.h>

#include "ads7138.hpp"

using espp::Ads7138;
using Channel = Ads7138::Channel;

namespace {
// The chip takes commands: 0x10 reads a register, 0x08 writes, 0x18 sets bits,
// 0x20 clears bits, 0x30 reads and 0x28 writes a block.
struct Chip {
  std::map<uint8_t, uint8_t> registers;
  uint8_t pointer{0};
  void write(const uint8_t *data, size_t length) {
    const uint8_t command = data[0];
    pointer = data[1];
    for (size_t i = 2; i < length; i++) {
      const auto address = static_cast<uint8_t>(pointer + (command == 0x28 ? i - 2 : 0));
      if (command == 0x18)
        registers[address] |= data[i];
      else if (command == 0x20)
        registers[address] &= ~data[i];
      else
        registers[address] = data[i];
    }
  }
  void read(uint8_t *data, size_t length) {
    for (size_t i = 0; i < length; i++)
      data[i] = registers[static_cast<uint8_t>(pointer + i)];
  }
  // as the chip reads them: 12 bits, in two registers of each channel
  int high_threshold(int channel) { // HIGH_TH_CHx and HYSTERESIS_CHx[7:4]
    return registers[0x21 + 4 * channel] << 4 | registers[0x20 + 4 * channel] >> 4;
  }
  int low_threshold(int channel) { // LOW_TH_CHx and EVENT_COUNT_CHx[7:4]
    return registers[0x23 + 4 * channel] << 4 | registers[0x22 + 4 * channel] >> 4;
  }
};

Ads7138::Config config_for(Chip &chip) {
  return {.avdd_volts = 3.3f,
          .mode = Ads7138::Mode::AUTONOMOUS,
          .analog_inputs = {Channel::CH1, Channel::CH3},
          .write =
              [&chip](uint8_t, const uint8_t *d, size_t n) {
                chip.write(d, n);
                return true;
              },
          .read =
              [&chip](uint8_t, uint8_t *d, size_t n) {
                chip.read(d, n);
                return true;
              },
          .log_level = espp::Logger::Verbosity::NONE};
}
} // namespace

TEST_CASE("the thresholds of an alert reach the chip as what they are") {
  Chip chip;
  for (auto average : {Ads7138::OversamplingRatio::OSR_2, Ads7138::OversamplingRatio::OSR_32}) {
    auto config = config_for(chip);
    config.oversampling_ratio = average;
    Ads7138 adc(config);
    std::error_code ec;
    adc.set_analog_alert(Channel::CH3, 2000, 1000, Ads7138::AnalogEvent::OUTSIDE, 1, ec);
    CHECK(!ec);
    CHECK(chip.high_threshold(3) == int(2000 / 3300.0f * 4096));
    CHECK(chip.low_threshold(3) == int(1000 / 3300.0f * 4096));
    CHECK((chip.registers[0x22 + 4 * 3] & 0x0F) == 1); // the event count beside it
    // at and beyond the ends
    adc.set_analog_alert(Channel::CH3, 3300, 0, Ads7138::AnalogEvent::OUTSIDE, 1, ec);
    CHECK(chip.high_threshold(3) == 4095);
    CHECK(chip.low_threshold(3) == 0);
    adc.set_analog_alert(Channel::CH3, 5000, -1, Ads7138::AnalogEvent::OUTSIDE, 1, ec);
    CHECK(chip.high_threshold(3) == 4095);
    CHECK(chip.low_threshold(3) == 0);
  }
}

TEST_CASE("the ALERT pin is driven as asked for") {
  Chip chip;
  Ads7138 adc(config_for(chip));
  std::error_code ec;
  constexpr uint8_t ALERT_PIN_CFG = 0x17;
  adc.configure_alert(Ads7138::OutputMode::PUSH_PULL, Ads7138::AlertLogic::ACTIVE_LOW, ec);
  CHECK((chip.registers[ALERT_PIN_CFG] & 0b100) == 0b100); // 1 = push-pull
  adc.configure_alert(Ads7138::OutputMode::OPEN_DRAIN, Ads7138::AlertLogic::ACTIVE_LOW, ec);
  CHECK((chip.registers[ALERT_PIN_CFG] & 0b100) == 0);
}
