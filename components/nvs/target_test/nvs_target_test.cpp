// Target tests for espp::Nvs: they need the ESP-IDF NVS on a real flash
// partition, so they run on an ESP32 in QEMU (or on hardware), not on the host.
// See test/target/README.md:
//   test/target/run_in_qemu.sh nvs

#include <cstdint>
#include <string>
#include <system_error>

#include <doctest/doctest.h>

#include "nvs.hpp"

namespace {
constexpr const char *kNs = "espp_test";

espp::Nvs &test_nvs() {
  static espp::Nvs instance;
  static bool initialized = false;
  if (!initialized) {
    std::error_code ec;
    instance.init(ec);
    REQUIRE_FALSE(ec);
    initialized = true;
  }
  return instance;
}
} // namespace

TEST_CASE("integers, floats and bools round-trip through NVS") {
  std::error_code ec;
  auto &n = test_nvs();
  n.set_var(kNs, "u8", uint8_t{200}, ec);
  REQUIRE_FALSE(ec);
  n.set_var(kNs, "i32", int32_t{-123456}, ec);
  REQUIRE_FALSE(ec);
  n.set_var(kNs, "f", 1.5f, ec);
  REQUIRE_FALSE(ec);
  n.set_var(kNs, "b", true, ec);
  REQUIRE_FALSE(ec);

  uint8_t u8 = 0;
  int32_t i32 = 0;
  float f = 0;
  bool b = false;
  n.get_var(kNs, "u8", u8, ec);
  CHECK_FALSE(ec);
  n.get_var(kNs, "i32", i32, ec);
  CHECK_FALSE(ec);
  n.get_var(kNs, "f", f, ec);
  CHECK_FALSE(ec);
  n.get_var(kNs, "b", b, ec);
  CHECK_FALSE(ec);
  CHECK(u8 == 200);
  CHECK(i32 == -123456);
  CHECK(f == 1.5f);
  CHECK(b);
}

TEST_CASE("a string reads back exactly, with no trailing NUL (issue #854)") {
  std::error_code ec;
  auto &n = test_nvs();
  n.set_var(kNs, "s", std::string("hello"), ec);
  REQUIRE_FALSE(ec);
  std::string s;
  n.get_var(kNs, "s", s, ec);
  CHECK_FALSE(ec);
  CHECK(s == "hello");
  CHECK(s.size() == 5);
}

TEST_CASE("a shorter string overwrites a longer one completely") {
  std::error_code ec;
  auto &n = test_nvs();
  n.set_var(kNs, "s2", std::string("a much longer value"), ec);
  REQUIRE_FALSE(ec);
  n.set_var(kNs, "s2", std::string("short"), ec);
  REQUIRE_FALSE(ec);
  std::string s;
  n.get_var(kNs, "s2", s, ec);
  CHECK_FALSE(ec);
  CHECK(s == "short");
}

TEST_CASE("get_or_set_var stores the default when the key is missing, then keeps the value") {
  std::error_code ec;
  auto &n = test_nvs();
  n.erase(kNs, "gos", ec); // may not exist yet
  ec.clear();
  uint16_t v = 0;
  n.get_or_set_var(kNs, "gos", v, uint16_t{42}, ec);
  CHECK_FALSE(ec);
  CHECK(v == 42);
  n.set_var(kNs, "gos", uint16_t{7}, ec);
  REQUIRE_FALSE(ec);
  n.get_or_set_var(kNs, "gos", v, uint16_t{42}, ec);
  CHECK_FALSE(ec);
  CHECK(v == 7); // the stored value wins over the default
}

TEST_CASE("an erased key reads as an error, not a stale value") {
  std::error_code ec;
  auto &n = test_nvs();
  n.set_var(kNs, "gone", uint32_t{99}, ec);
  REQUIRE_FALSE(ec);
  CHECK(n.erase(kNs, "gone", ec));
  CHECK_FALSE(ec);
  uint32_t v = 0;
  n.get_var(kNs, "gone", v, ec);
  CHECK(ec); // missing
}
