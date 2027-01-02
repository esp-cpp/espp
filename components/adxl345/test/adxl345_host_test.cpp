// Host tests for espp::Adxl345 against a fake I2C bus: the scale of the values.
//
//   ./run_host_tests.sh adxl345

#include <system_error>

#include <doctest/doctest.h>

#include "adxl345.hpp"
#include "fake_i2c_bus.hpp"

using espp::Adxl345;

TEST_CASE("1 g is 1 g in every range") {
  constexpr uint8_t DATA_FORMAT = 0x31, DATAZ0 = 0x36;
  for (auto range : {Adxl345::RANGE_2G, Adxl345::RANGE_4G, Adxl345::RANGE_8G, Adxl345::RANGE_16G}) {
    espp::test::FakeI2cBus bus;
    auto &chip = bus.add_device(Adxl345::DEFAULT_ADDRESS);
    chip.set_u8(0x00, 0xE5); // the device id
    Adxl345 accelerometer(Adxl345::Config{.range = range,
                                          .write = bus.write_fn(),
                                          .read = bus.read_fn(),
                                          .log_level = espp::Logger::Verbosity::NONE});
    const int format = chip.u8(DATA_FORMAT);
    CHECK((format & 0b11) == static_cast<int>(range));
    // data sheet, table 1: 256 LSB/g with full resolution, and without it less in
    // the larger ranges
    const int lsb_per_g = format & 0b1000 ? 256 : 256 >> (format & 0b11);
    for (uint8_t i = 0; i < 6; i++)
      chip.set_u8(0x32 + i, 0);
    chip.set_u8(DATAZ0, lsb_per_g & 0xFF);
    chip.set_u8(DATAZ0 + 1, lsb_per_g >> 8);
    std::error_code ec;
    CHECK(accelerometer.read(ec).z == doctest::Approx(1).epsilon(0.01));
    CHECK(!ec);
  }
}
