// Host tests for espp::Tla2528 against a simulated chip: which value belongs to
// which channel.
//
//   ./run_host_tests.sh tla2528

#include <map>
#include <system_error>

#include <doctest/doctest.h>

#include "tla2528.hpp"

using espp::Tla2528;
using Channel = Tla2528::Channel;

namespace {
// In auto sequence mode the chip converts the channels of AUTO_SEQ_CH_SEL (0x12)
// in the order of their numbers. Channel n has n + 1 eighths of the supply here.
struct Chip {
  std::map<uint8_t, uint8_t> registers;
  void write(const uint8_t *data, size_t length) {
    for (size_t i = 2; i < length; i++) {
      if (data[0] == 0x18)
        registers[data[1]] |= data[i];
      else if (data[0] == 0x20)
        registers[data[1]] &= ~data[i];
      else
        registers[data[1]] = data[i];
    }
  }
  void read(uint8_t *data, size_t length) {
    size_t at = 0;
    for (int channel = 0; channel < 8; channel++) {
      if (!(registers[0x12] & (1 << channel)))
        continue;
      const int value = (channel + 1) * 0x2000 - 1; // 16 bits, averaged
      for (uint8_t byte : {value >> 8, value & 0xFF, channel << 4}) {
        if (at < length)
          data[at++] = byte;
      }
    }
  }
};
} // namespace

TEST_CASE("each channel gets its own value, in whatever order they are listed") {
  using Channels = std::vector<Channel>;
  for (const auto &inputs : {Channels{Channel::CH1, Channel::CH3, Channel::CH6},
                             Channels{Channel::CH6, Channel::CH1, Channel::CH3}}) {
    Chip chip;
    Tla2528 adc(Tla2528::Config{.avdd_volts = 8.0f,
                                .mode = Tla2528::Mode::AUTO_SEQ,
                                .analog_inputs = inputs,
                                .oversampling_ratio = Tla2528::OversamplingRatio::OSR_32,
                                .append = Tla2528::Append::CHANNEL_ID,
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
                                .log_level = espp::Logger::Verbosity::NONE});
    std::error_code ec;
    auto values = adc.get_all_mv_map(ec);
    CHECK(!ec);
    REQUIRE(values.size() == 3);
    CHECK(values[Channel::CH1] == doctest::Approx(2000).epsilon(0.01));
    CHECK(values[Channel::CH3] == doctest::Approx(4000).epsilon(0.01));
    CHECK(values[Channel::CH6] == doctest::Approx(7000).epsilon(0.01));
  }
}
