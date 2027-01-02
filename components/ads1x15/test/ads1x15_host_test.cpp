// Host tests for espp::Ads1x15 against a fake I2C bus: the channels.
//
//   ./run_host_tests.sh ads1x15

#include <system_error>

#include <doctest/doctest.h>

#include "ads1x15.hpp"
#include "fake_i2c_bus.hpp"

using espp::Ads1x15;

TEST_CASE("only the channels that there are can be sampled") {
  constexpr uint8_t CONVERSION = 0x00, CONFIG = 0x01;
  espp::test::FakeI2cBus bus;
  auto &chip = bus.add_device(Ads1x15::DEFAULT_ADDRESS);
  chip.set_u16(CONVERSION, 16384);
  chip.set_u16(CONFIG, 0x8000); // the conversion is complete
  int input = -1;
  chip.on_write = [&](espp::test::FakeI2cDevice &device, uint32_t address,
                      std::span<const uint8_t>) {
    if (address == CONFIG)
      input = device.u16(CONFIG) >> 12 & 0b111;
  };
  Ads1x15 adc(Ads1x15::Ads1115Config{.write = bus.write_fn(),
                                     .read = bus.read_fn(),
                                     .gain = Ads1x15::Gain::ONE,
                                     .log_level = espp::Logger::Verbosity::NONE});
  std::error_code ec;
  for (int channel = 0; channel < 4; channel++) {
    CHECK(adc.sample_mv(channel, ec) == doctest::Approx(2048).epsilon(0.001)); // half of 4.096 V
    CHECK(!ec);
    CHECK(input == 0b100 + channel); // against ground
  }
  bus.clear_transactions();
  for (int channel : {-1, 4, 100}) {
    ec.clear();
    CHECK(adc.sample_mv(channel, ec) == 0);
    CHECK(ec == std::errc::invalid_argument);
  }
  CHECK(bus.transactions().empty());
}
