// Host tests for espp::Mt6701 through the shared magnetic encoder base: the
// 14-bit angle over I2C (a fake I2C bus, test/include/fake_i2c_bus.hpp) and
// over SSI (a 3-byte frame: angle, status, CRC), the accumulator across zero,
// the status fields, and the SSI CRC-6 against its polynomial. Updated by hand
// (run_task = false); on a host the encoder's timer is always espp::Timer.
//
//   ./run_host_tests.sh mt6701
#include <cstdint>
#include <fstream>
#include <regex>
#include <sstream>
#include <string>
#include <system_error>

#include <doctest/doctest.h>

#include "fake_i2c_bus.hpp"
#include "mt6701.hpp"

using espp::Mt6701;
using espp::Mt6701Interface;
using espp::test::FakeI2cBus;
using espp::test::FakeI2cDevice;
using Mt6701I2c = Mt6701<Mt6701Interface::I2C>;
using Mt6701Ssi = Mt6701<Mt6701Interface::SSI>;

namespace {
constexpr uint8_t ANGLE_H = 0x03, ANGLE_L = 0x04;

// ANGLE_H = angle[13:6], ANGLE_L = angle[5:0] in bits 7-2 (bits 1-0: `junk`)
void set_angle(FakeI2cDevice &dev, int count, uint8_t junk = 0) {
  dev.set_u8(ANGLE_H, static_cast<uint8_t>(count >> 6));
  dev.set_u8(ANGLE_L, static_cast<uint8_t>(((count & 0x3F) << 2) | (junk & 0x03)));
}

int kconfig_default(const char *path, const std::string &option) {
  std::ifstream in(path);
  std::stringstream text;
  text << in.rdbuf();
  std::smatch m;
  const std::string s = text.str();
  const std::regex re("config " + option + "\\b[\\s\\S]*?\\n\\s*default\\s+(\\S+)");
  REQUIRE_MESSAGE(std::regex_search(s, m, re), "no default for ", option, " in ", path);
  return std::stoi(m[1]);
}

// CRC-6, polynomial x^6 + x + 1, MSB first, initial value 0: the definition
// the driver's table-driven crc6() implements.
uint8_t crc6_bitwise(uint32_t data18) {
  uint8_t crc = 0;
  for (int bit = 17; bit >= 0; bit--) {
    const bool in = (data18 >> bit) & 1;
    const bool top = (crc >> 5) & 1;
    crc = static_cast<uint8_t>((crc << 1) & 0x3F);
    if (in != top)
      crc ^= 0x03; // x + 1 (x^6 is the bit shifted out)
  }
  return crc;
}

// The 3 SSI bytes for an angle and status, with a correct CRC.
struct SsiFrame {
  uint8_t bytes[3];
};
SsiFrame ssi_frame(int count, uint8_t status, uint8_t crc) {
  SsiFrame f{};
  f.bytes[0] = static_cast<uint8_t>(count >> 6);
  f.bytes[1] = static_cast<uint8_t>(((count & 0x3F) << 2) | ((status >> 2) & 0x03));
  f.bytes[2] = static_cast<uint8_t>(((status & 0x03) << 6) | (crc & 0x3F));
  return f;
}

// Exposes the driver's crc6() for the check against its polynomial.
struct Mt6701SsiProbe : Mt6701Ssi {
  using Mt6701Ssi::crc6;
};
} // namespace

TEST_CASE("the host sdkconfig.h shim carries the Kconfig default of MT6701_MIN_DIFF") {
  CHECK(CONFIG_MT6701_MIN_DIFF == kconfig_default("../Kconfig", "MT6701_MIN_DIFF"));
  CHECK(Mt6701I2c::MIN_DIFF == CONFIG_MT6701_MIN_DIFF);
  CHECK(Mt6701I2c::COUNTS_PER_REVOLUTION == 16384);
}

TEST_CASE("over I2C the angle is ANGLE_H:ANGLE_L[7:2], 14 bits") {
  FakeI2cBus bus;
  auto &dev = bus.add_device(Mt6701I2c::DEFAULT_ADDRESS);
  set_angle(dev, 0x2ABC, /*junk=*/0x03);
  Mt6701I2c enc({.write = bus.write_fn(),
                 .read = bus.read_fn(),
                 .run_task = false,
                 .log_level = espp::Logger::Verbosity::NONE});
  CHECK(enc.get_count() == 0x2ABC);
  CHECK(enc.get_accumulator() == 0x2ABC);
  CHECK(enc.get_mechanical_degrees() == doctest::Approx(0x2ABC * 360.0 / 16384));
}

TEST_CASE("over I2C the accumulator crosses zero both ways and a failed read changes nothing") {
  FakeI2cBus bus;
  auto &dev = bus.add_device(Mt6701I2c::DEFAULT_ADDRESS);
  set_angle(dev, 16380);
  Mt6701I2c enc({.write = bus.write_fn(),
                 .read = bus.read_fn(),
                 .run_task = false,
                 .log_level = espp::Logger::Verbosity::NONE});
  std::error_code ec;
  set_angle(dev, 10); // forward across zero: +14
  enc.update(ec);
  REQUIRE_FALSE(ec);
  CHECK(enc.get_accumulator() == 16394);
  set_angle(dev, 16000); // back across zero: -394
  enc.update(ec);
  REQUIRE_FALSE(ec);
  CHECK(enc.get_accumulator() == 16000);
  set_angle(dev, 100);
  bus.fail_next();
  enc.update(ec);
  CHECK(ec);
  CHECK(enc.get_count() == 16000);
  CHECK(enc.get_accumulator() == 16000);
}

TEST_CASE("the SSI CRC-6 table implements x^6 + x + 1 for every 18-bit payload") {
  int mismatches = 0;
  for (uint32_t d = 0; d < (1u << 18); d++)
    mismatches += Mt6701SsiProbe::crc6(d) != crc6_bitwise(d) ? 1 : 0;
  CHECK(mismatches == 0);
}

TEST_CASE("over SSI the frame gives the angle and the status fields") {
  SsiFrame frame = ssi_frame(0x1234, 0, 0);
  auto read = [&](uint8_t *data, size_t len) {
    REQUIRE(len == 3);
    std::copy(frame.bytes, frame.bytes + 3, data);
    return true;
  };
  Mt6701Ssi enc({.read = read, .run_task = false, .log_level = espp::Logger::Verbosity::NONE});
  CHECK(enc.get_count() == 0x1234);
  CHECK(enc.get_magnetic_field_strength() == Mt6701Ssi::MagneticFieldStrength::NORMAL);
  CHECK_FALSE(enc.get_push_button());
  CHECK(enc.get_tracking_status() == Mt6701Ssi::TrackingStatus::NORMAL);

  struct Case {
    uint8_t status;
    Mt6701Ssi::MagneticFieldStrength field;
    bool button;
    Mt6701Ssi::TrackingStatus tracking;
  };
  const Case cases[] = {
      {0b0001, Mt6701Ssi::MagneticFieldStrength::TOO_STRONG, false,
       Mt6701Ssi::TrackingStatus::NORMAL},
      {0b0010, Mt6701Ssi::MagneticFieldStrength::TOO_WEAK, false,
       Mt6701Ssi::TrackingStatus::NORMAL},
      {0b0100, Mt6701Ssi::MagneticFieldStrength::NORMAL, true, Mt6701Ssi::TrackingStatus::NORMAL},
      {0b1000, Mt6701Ssi::MagneticFieldStrength::NORMAL, false, Mt6701Ssi::TrackingStatus::LOST},
  };
  for (const auto &c : cases) {
    CAPTURE(int(c.status));
    const int count = 0x3FFF - c.status;
    frame = ssi_frame(count, c.status, crc6_bitwise((uint32_t(count) << 4) | c.status));
    std::error_code ec;
    enc.update(ec);
    REQUIRE_FALSE(ec);
    CHECK(enc.get_count() == count);
    CHECK(enc.get_magnetic_field_strength() == c.field);
    CHECK(enc.get_push_button() == c.button);
    CHECK(enc.get_tracking_status() == c.tracking);
  }
}

TEST_CASE("over SSI a failed read keeps the last sample") {
  SsiFrame frame = ssi_frame(500, 0, 0);
  bool fail = false;
  auto read = [&](uint8_t *data, size_t) {
    if (fail)
      return false;
    std::copy(frame.bytes, frame.bytes + 3, data);
    return true;
  };
  Mt6701Ssi enc({.read = read, .run_task = false, .log_level = espp::Logger::Verbosity::NONE});
  fail = true;
  frame = ssi_frame(900, 0, 0);
  std::error_code ec;
  enc.update(ec);
  CHECK(ec);
  CHECK(enc.get_count() == 500);
  CHECK(enc.get_accumulator() == 500);
}
