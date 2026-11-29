// Host tests for espp::Ina226 against a fake I2C bus (test/include/
// fake_i2c_bus.hpp): the start-up sequence, the register layout and scaling
// from the TI datasheet, calibration, the conversion-ready flag and error
// handling. Each TEST_CASE documents one behaviour of the driver.
//
//   ./run_host_tests.sh ina226

#include <cmath>
#include <system_error>
#include <vector>

#include <doctest/doctest.h>

#include "fake_i2c_bus.hpp"
#include "ina226.hpp"

using espp::Ina226;
using espp::test::FakeI2cBus;
using espp::test::FakeI2cDevice;
using Kind = FakeI2cBus::Transaction::Kind;

namespace {
// Register addresses (datasheet), as the device sees them.
constexpr uint8_t CONFIG = 0x00;
constexpr uint8_t SHUNT_VOLTAGE = 0x01;
constexpr uint8_t BUS_VOLTAGE = 0x02;
constexpr uint8_t POWER = 0x03;
constexpr uint8_t CURRENT = 0x04;
constexpr uint8_t CALIBRATION = 0x05;
constexpr uint8_t MASK_ENABLE = 0x06;
constexpr uint8_t MANUFACTURER_ID = 0xFE;
constexpr uint8_t DIE_ID = 0xFF;

// A fake INA226 at its default address, with the IDs a real one reports.
FakeI2cDevice &add_ina226(FakeI2cBus &bus, uint8_t address = Ina226::DEFAULT_ADDRESS) {
  auto &dev = bus.add_device(address);
  dev.set_u16(MANUFACTURER_ID, Ina226::MANUFACTURER_ID_TI);
  dev.set_u16(DIE_ID, Ina226::DIE_ID_INA226);
  return dev;
}

Ina226::Config config_for(FakeI2cBus &bus) {
  return {.probe = bus.probe_fn(),
          .write = bus.write_fn(),
          .read_register = bus.read_register_fn(),
          .write_then_read = bus.write_then_read_fn(),
          .log_level = espp::Logger::Verbosity::NONE};
}

std::vector<uint8_t> written(const FakeI2cBus::Transaction &t) { return t.written; }
} // namespace

TEST_CASE("initialize checks both IDs, then resets, configures and calibrates") {
  FakeI2cBus bus;
  const auto &dev = add_ina226(bus);
  Ina226 ina(config_for(bus)); // auto_init

  const auto log = bus.transactions();
  REQUIRE(log.size() == 5);
  // identification: the two ID registers
  CHECK(log[0].kind == Kind::ReadRegister);
  CHECK(written(log[0]) == std::vector<uint8_t>{MANUFACTURER_ID});
  CHECK(written(log[1]) == std::vector<uint8_t>{DIE_ID});
  // reset: CONFIG bit 15
  CHECK(log[2].kind == Kind::Write);
  CHECK(written(log[2]) == std::vector<uint8_t>{CONFIG, 0x80, 0x00});
  // configuration (defaults: AVG_16, 1.1 ms bus and shunt, shunt+bus continuous):
  // AVG in bits 11..9, VBUSCT 8..6, VSHCT 5..3, MODE 2..0
  CHECK(written(log[3]) == std::vector<uint8_t>{CONFIG, 0x05, 0x27});
  // calibration: 0.00512 / (1 mA/LSB * 0.1 ohm) = 51.2 -> 51
  CHECK(written(log[4]) == std::vector<uint8_t>{CALIBRATION, 0x00, 51});

  CHECK(dev.u16(CONFIG) == 0x0527);
  CHECK(dev.u16(CALIBRATION) == 51);
}

TEST_CASE("the CONFIG word follows the datasheet's field layout") {
  FakeI2cBus bus;
  const auto &dev = add_ina226(bus);
  Ina226 ina(config_for(bus));
  std::error_code ec;
  REQUIRE(ina.configure(Ina226::Avg::AVG_1024, Ina226::ConvTime::US_140, Ina226::ConvTime::MS_8_244,
                        Ina226::Mode::BUS_TRIG, ec));
  CHECK_FALSE(ec);
  // AVG=7 << 9 | VBUSCT=0 << 6 (so no bits) | VSHCT=7 << 3 | MODE=2
  CHECK(dev.u16(CONFIG) == ((7 << 9) | (7 << 3) | 2));
}

TEST_CASE("a device that is not an INA226 is rejected and left alone") {
  FakeI2cBus bus;
  auto &dev = add_ina226(bus);
  std::error_code ec;

  SUBCASE("wrong manufacturer id") { dev.set_u16(MANUFACTURER_ID, 0x1234); }
  SUBCASE("wrong die id") { dev.set_u16(DIE_ID, 0x2270); }

  auto config = config_for(bus);
  config.auto_init = false;
  Ina226 ina(config);
  CHECK_FALSE(ina.initialize(ec));
  CHECK(ec == std::errc::no_such_device);
  for (const auto &t : bus.transactions()) {
    CHECK(t.kind != Kind::Write); // never reset or configured
  }
}

TEST_CASE("initialize fails when nothing answers at the address") {
  FakeI2cBus bus; // no device
  auto config = config_for(bus);
  config.auto_init = false;
  Ina226 ina(config);
  std::error_code ec;
  CHECK_FALSE(ina.initialize(ec));
  CHECK(ec);
}

TEST_CASE("readings are scaled per the datasheet") {
  FakeI2cBus bus;
  auto &dev = add_ina226(bus);
  Ina226 ina(config_for(bus)); // current_lsb 1 mA/LSB
  std::error_code ec;

  SUBCASE("shunt voltage: signed, 2.5 uV/LSB") {
    dev.set_u16(SHUNT_VOLTAGE, 4000);
    CHECK(ina.shunt_voltage_volts(ec) == doctest::Approx(0.010f));
    dev.set_u16(SHUNT_VOLTAGE, static_cast<uint16_t>(-4000));
    CHECK(ina.shunt_voltage_volts(ec) == doctest::Approx(-0.010f));
  }
  SUBCASE("bus voltage: unsigned, 1.25 mV/LSB") {
    dev.set_u16(BUS_VOLTAGE, 9600);
    CHECK(ina.bus_voltage_volts(ec) == doctest::Approx(12.0f));
    dev.set_u16(BUS_VOLTAGE, 0xFFFF); // never negative
    CHECK(ina.bus_voltage_volts(ec) == doctest::Approx(0xFFFF * 1.25e-3f));
  }
  SUBCASE("current: signed, current_lsb per LSB") {
    dev.set_u16(CURRENT, 500);
    CHECK(ina.current_amps(ec) == doctest::Approx(0.5f));
    dev.set_u16(CURRENT, static_cast<uint16_t>(-250));
    CHECK(ina.current_amps(ec) == doctest::Approx(-0.25f));
  }
  SUBCASE("power: unsigned, 25 x current_lsb per LSB") {
    dev.set_u16(POWER, 100);
    CHECK(ina.power_watts(ec) == doctest::Approx(2.5f));
  }
  CHECK_FALSE(ec);
}

TEST_CASE("calibrate programs CAL = 0.00512 / (current_lsb x R) and rescales current") {
  FakeI2cBus bus;
  auto &dev = add_ina226(bus);
  Ina226 ina(config_for(bus));
  std::error_code ec;

  REQUIRE(ina.calibrate(0.0001f, 0.01f, ec)); // 100 uA/LSB, 10 mohm
  CHECK(dev.u16(CALIBRATION) == 5120);
  dev.set_u16(CURRENT, 1000);
  CHECK(ina.current_amps(ec) == doctest::Approx(0.1f));
  dev.set_u16(POWER, 1000);
  CHECK(ina.power_watts(ec) == doctest::Approx(2.5f)); // 25 x 100 uA x 1000

  // a CAL that would round to 0 is programmed as 1
  REQUIRE(ina.calibrate(1.0f, 1.0f, ec));
  CHECK(dev.u16(CALIBRATION) == 1);
  CHECK_FALSE(ec);
}

TEST_CASE("conversion_ready reports the conversion-ready flag, which reading clears") {
  FakeI2cBus bus;
  auto &dev = add_ina226(bus);
  constexpr uint16_t CVRF = 1 << 3;
  // the chip clears CVRF when MASK_ENABLE is read
  bool converted = false;
  dev.on_read = [&](FakeI2cDevice &d, uint32_t reg) {
    if (reg == MASK_ENABLE) {
      d.set_u16(MASK_ENABLE, converted ? CVRF : 0);
      converted = false;
    }
  };
  Ina226 ina(config_for(bus));
  std::error_code ec;

  CHECK_FALSE(ina.conversion_ready(ec)); // nothing converted yet
  converted = true;                      // a conversion completes
  CHECK(ina.conversion_ready(ec));
  CHECK_FALSE(ina.conversion_ready(ec)); // the read cleared it
  CHECK_FALSE(ec);
}

TEST_CASE("conversion_time_us is averaging x (bus + shunt conversion time)") {
  using A = Ina226::Avg;
  using T = Ina226::ConvTime;
  static_assert(Ina226::conversion_time_us(A::AVG_16, T::MS_1_1, T::MS_1_1) == 35'200);
  CHECK(Ina226::conversion_time_us(A::AVG_1, T::US_140, T::US_140) == 280);
  CHECK(Ina226::conversion_time_us(A::AVG_1024, T::MS_8_244, T::MS_8_244) == 1024u * 2 * 8244);
}

TEST_CASE("a failed bus transfer is reported through the error code") {
  FakeI2cBus bus;
  auto &dev = add_ina226(bus);
  dev.set_u16(BUS_VOLTAGE, 9600);
  Ina226 ina(config_for(bus));
  std::error_code ec;

  bus.fail_next();
  CHECK(ina.bus_voltage_volts(ec) == 0.0f);
  CHECK(ec);

  ec.clear();
  CHECK(ina.bus_voltage_volts(ec) == doctest::Approx(12.0f)); // the next one works
  CHECK_FALSE(ec);
}

TEST_CASE("without a read_register hook, reads go through write_then_read") {
  FakeI2cBus bus;
  auto &dev = add_ina226(bus);
  dev.set_u16(BUS_VOLTAGE, 9600);
  auto config = config_for(bus);
  config.read_register = nullptr;
  Ina226 ina(config);
  std::error_code ec;

  bus.clear_transactions();
  CHECK(ina.bus_voltage_volts(ec) == doctest::Approx(12.0f));
  const auto log = bus.transactions();
  REQUIRE(log.size() == 1);
  CHECK(log[0].kind == Kind::WriteThenRead);
  CHECK(written(log[0]) == std::vector<uint8_t>{BUS_VOLTAGE});
  CHECK(log[0].read_length == 2);
}
