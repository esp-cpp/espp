// Host tests for espp::Mcp23x17 against a fake I2C bus: what the pins are
// compared with for an interrupt.
//
//   ./run_host_tests.sh mcp23x17

#include <system_error>

#include <doctest/doctest.h>

#include "fake_i2c_bus.hpp"
#include "mcp23x17.hpp"

using espp::Mcp23x17;
using Port = Mcp23x17::Port;

TEST_CASE("an interrupt on change compares a pin with what it was, also after one on a value") {
  constexpr uint8_t GPINTENA = 0x04, DEFVALA = 0x06, INTCONA = 0x08; // port B comes after each
  for (int port = 0; port < 2; port++) {
    const auto which = port == 0 ? Port::PORT0 : Port::PORT1;
    espp::test::FakeI2cBus bus;
    auto &chip = bus.add_device(Mcp23x17::DEFAULT_ADDRESS);
    for (uint8_t address = 0; address < 0x16; address++)
      chip.set_u8(address, 0);
    Mcp23x17 expander({.write = bus.write_fn(),
                       .read_register = bus.read_register_fn(),
                       .log_level = espp::Logger::Verbosity::NONE});
    std::error_code ec;
    expander.set_interrupt_on_value(which, 0b0110, 0b0010, ec);
    CHECK(chip.u8(GPINTENA + port) == 0b0110);
    CHECK(chip.u8(INTCONA + port) == 0b0110); // compared with the value
    CHECK(chip.u8(DEFVALA + port) == 0b0010);
    expander.set_interrupt_on_change(which, 0b0101, ec);
    CHECK(chip.u8(GPINTENA + port) == 0b0101);
    CHECK((chip.u8(INTCONA + port) & 0b0101) == 0); // compared with what it was before
    CHECK(!ec);
  }
}

TEST_CASE("it can be set up without a function to read, if all pins are outputs") {
  espp::test::FakeI2cBus bus;
  auto &chip = bus.add_device(Mcp23x17::DEFAULT_ADDRESS);
  Mcp23x17 expander({.port_0_direction_mask = 0,
                     .port_1_direction_mask = 0,
                     .write = bus.write_fn(),
                     .read_register = nullptr,
                     .auto_init = false,
                     .log_level = espp::Logger::Verbosity::NONE});
  std::error_code ec;
  expander.initialize(ec);
  CHECK(!ec);
  CHECK(chip.u8(0x00) == 0); // IODIRA
}
