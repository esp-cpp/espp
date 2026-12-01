// Host tests for espp::As5600 against a fake I2C bus (test/include/
// fake_i2c_bus.hpp), through the shared magnetic encoder base: the 12-bit
// angle read, the accumulator across zero crossings and many revolutions, the
// velocity's sign and dead band, the conversions, and error handling. The
// encoder is updated by hand (run_task = false) except in the last case,
// which runs its timer. (On a host the timer is always espp::Timer: there is
// no esp_timer; see test/include/sdkconfig.h.)
//
//   ./run_host_tests.sh as5600
#include <chrono>
#include <cmath>
#include <fstream>
#include <regex>
#include <sstream>
#include <string>
#include <system_error>
#include <thread>

#include <doctest/doctest.h>

#include "as5600.hpp"
#include "fake_i2c_bus.hpp"

using espp::As5600;
using espp::test::FakeI2cBus;
using espp::test::FakeI2cDevice;

namespace {
constexpr uint8_t ANGLE_H = 0x0E, ANGLE_L = 0x0F;

// Put a 12-bit angle in the registers; `junk` fills ANGLE_H's unused high nibble.
void set_angle(FakeI2cDevice &dev, int count, uint8_t junk = 0) {
  dev.set_u8(ANGLE_H, static_cast<uint8_t>((junk & 0xF0) | ((count >> 8) & 0x0F)));
  dev.set_u8(ANGLE_L, static_cast<uint8_t>(count & 0xFF));
}

struct Rig {
  FakeI2cBus bus;
  FakeI2cDevice &dev = bus.add_device(As5600::DEFAULT_ADDRESS);
  explicit Rig(int start = 0) { set_angle(dev, start); }
  As5600::Config config() {
    return {.write_then_read = bus.write_then_read_fn(),
            .run_task = false,
            .log_level = espp::Logger::Verbosity::NONE};
  }
};

// Step the encoder to `count`, one update.
void move_to(Rig &rig, As5600 &enc, int count) {
  set_angle(rig.dev, count);
  std::error_code ec;
  enc.update(ec);
  REQUIRE_FALSE(ec);
}

// The `default` of `option` in a component's Kconfig (the test runs from its
// own directory).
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
} // namespace

TEST_CASE("the host sdkconfig.h shim carries the Kconfig default of AS5600_MIN_DIFF") {
  CHECK(CONFIG_AS5600_MIN_DIFF == kconfig_default("../Kconfig", "AS5600_MIN_DIFF"));
  CHECK(As5600::MIN_DIFF == CONFIG_AS5600_MIN_DIFF);
}

TEST_CASE("the angle is the low 12 bits of ANGLE_H:ANGLE_L") {
  Rig rig;
  set_angle(rig.dev, 0xABC, /*junk=*/0xF0);
  As5600 enc(rig.config());
  CHECK(enc.get_count() == 0xABC);
  CHECK(enc.get_accumulator() == 0xABC); // auto_init seeds the accumulator with the angle
  CHECK(As5600::COUNTS_PER_REVOLUTION == 4096);
  CHECK(enc.get_mechanical_degrees() == doctest::Approx(0xABC * 360.0 / 4096));
  CHECK(enc.get_mechanical_radians() == doctest::Approx(0xABC * 2 * M_PI / 4096));
}

TEST_CASE("the accumulator follows the shortest way round, across zero in both directions") {
  Rig rig(4090);
  As5600 enc(rig.config());
  CHECK(enc.get_accumulator() == 4090);
  move_to(rig, enc, 5); // forward across zero: +11
  CHECK(enc.get_accumulator() == 4101);
  CHECK(enc.get_count() == 5);
  move_to(rig, enc, 4090); // back across zero: -11
  CHECK(enc.get_accumulator() == 4090);
  move_to(rig, enc, 4090 - 2047); // just under half a turn back: taken as backwards
  CHECK(enc.get_accumulator() == 4090 - 2047);
  enc.reset_accumulator();
  CHECK(enc.get_accumulator() == 0);
  CHECK(enc.get_count() == 4090 - 2047);
}

TEST_CASE("the accumulator is 64-bit: it keeps counting past 2^31 counts") {
  Rig rig;
  As5600 enc(rig.config());
  int count = 0;
  const int64_t steps = (int64_t{1} << 31) / 2000 + 10;
  int failed_reads = 0;
  for (int64_t i = 0; i < steps; i++) {
    count = (count + 2000) % 4096;
    set_angle(rig.dev, count);
    std::error_code ec;
    enc.update(ec);
    failed_reads += ec ? 1 : 0;
    if (i % 10000 == 0)
      rig.bus.clear_transactions(); // the bus logs every transfer; keep that bounded
  }
  REQUIRE(failed_reads == 0);
  CHECK(enc.get_accumulator() == steps * 2000);
  CHECK(enc.get_accumulator() > INT32_MAX);
  CHECK(enc.get_degrees() == doctest::Approx(steps * 2000 * 360.0 / 4096).epsilon(1e-6));
}

TEST_CASE("the velocity has the motion's sign, and is 0 within MIN_DIFF counts") {
  Rig rig(1000);
  As5600 enc(rig.config());
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  move_to(rig, enc, 1100);
  CHECK(enc.get_rpm() > 0.0f);
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  move_to(rig, enc, 900);
  CHECK(enc.get_rpm() < 0.0f);
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  move_to(rig, enc, 900 + As5600::MIN_DIFF); // a movement of MIN_DIFF counts is noise
  CHECK(enc.get_rpm() == 0.0f);
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  move_to(rig, enc, 900 + As5600::MIN_DIFF - (As5600::MIN_DIFF + 1)); // MIN_DIFF + 1 back is not
  CHECK(enc.get_rpm() < 0.0f);
}

TEST_CASE("the velocity filter sees every raw velocity") {
  Rig rig(0);
  int calls = 0;
  auto config = rig.config();
  config.velocity_filter = [&](float raw) {
    calls++;
    return raw * 0.5f + 1.0f;
  };
  As5600 enc(config);
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  move_to(rig, enc, 0); // no motion: raw 0 -> filtered 1
  CHECK(calls == 1);
  CHECK(enc.get_rpm() == 1.0f);
}

TEST_CASE("a failed read leaves the count and accumulator, and reports the error") {
  Rig rig(100);
  As5600 enc(rig.config());
  set_angle(rig.dev, 200);
  rig.bus.fail_next();
  std::error_code ec;
  enc.update(ec);
  CHECK(ec);
  CHECK(enc.get_count() == 100);
  CHECK(enc.get_accumulator() == 100);
  enc.update(ec = {}); // the next good read takes the whole movement
  CHECK_FALSE(ec);
  CHECK(enc.get_accumulator() == 200);
}

TEST_CASE("with run_task the encoder's own timer keeps it updated") {
  Rig rig(10);
  auto config = rig.config();
  config.run_task = true;
  config.update_period = std::chrono::milliseconds(1);
  As5600 enc(config);
  set_angle(rig.dev, 30);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (enc.get_count() != 30 && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  CHECK(enc.get_count() == 30);
  CHECK(enc.get_accumulator() == 30);
}
