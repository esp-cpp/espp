// Host tests for espp::Kts1622 against a fake I2C bus: which pin gets which type
// of interrupt (data sheet, tables 26 - 30).
//
//   ./run_host_tests.sh kts1622

#include <system_error>

#include <doctest/doctest.h>

#include "fake_i2c_bus.hpp"
#include "kts1622.hpp"

using espp::Kts1622;
using Port = Kts1622::Port;
using Type = Kts1622::InterruptType;

TEST_CASE("the type of an interrupt is set for the pin that was asked for") {
  espp::test::FakeI2cBus bus;
  auto &chip = bus.add_device(Kts1622::DEFAULT_ADDRESS);
  for (uint8_t address = 0x50; address <= 0x53; address++)
    chip.set_u8(address, 0);
  Kts1622 expander({.write = bus.write_fn(),
                    .write_then_read = bus.write_then_read_fn(),
                    .auto_init = false,
                    .log_level = espp::Logger::Verbosity::NONE});
  std::error_code ec;
  // two bits for a pin: 0x50 has P0_0 - P0_3, 0x51 P0_4 - P0_7, and 0x52 and 0x53
  // the same of port 1
  for (int port = 0; port < 2; port++) {
    for (int pin = 0; pin < 8; pin++) {
      for (auto type : {Type::RISING, Type::FALLING, Type::CHANGE, Type::LEVEL}) {
        CHECK(expander.configure_interrupt(port == 0 ? Port::PORT0 : Port::PORT1, 1 << pin, type,
                                           ec));
        const uint8_t first = 0x50 + 2 * port;
        const int bits = chip.u8(first) | chip.u8(first + 1) << 8;
        CHECK(bits == static_cast<int>(type) << (2 * pin));
      }
    }
  }
  CHECK(expander.configure_interrupt(0b00000001, 0b10000000, Type::RISING, ec));
  CHECK(chip.u8(0x50) == 0b00000001);
  CHECK(chip.u8(0x51) == 0);
  CHECK(chip.u8(0x52) == 0);
  CHECK(chip.u8(0x53) == 0b01000000);
}
