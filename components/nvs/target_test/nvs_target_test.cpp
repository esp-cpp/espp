// Target tests for espp::Nvs: they need the ESP-IDF NVS on a real flash
// partition, so they run on an ESP32 in QEMU (or on hardware), not on the host.
// See test/target/README.md:
//   test/target/run_in_qemu.sh nvs

#include <cstdint>
#include <string>
#include <string_view>
#include <system_error>

#include <doctest/doctest.h>

#include "nvs_handle_espp.hpp" // first, as it has to compile without the other one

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

TEST_CASE("a key that is missing is reported as such, whatever its type") {
  auto &n = test_nvs();
  const int missing = static_cast<int>(NvsErrc::Key_Not_Found);
  std::error_code ec;
  int32_t number = 0;
  n.get_var(kNs, "missing", number, ec);
  CHECK(ec.value() == missing);
  ec.clear();
  std::string text = "before";
  n.get_var(kNs, "missing", text, ec);
  CHECK(ec.value() == missing);
  CHECK(text == "before");
}

TEST_CASE("a std::string_view key or namespace need not be NUL-terminated") {
  std::error_code ec;
  auto &n = test_nvs();
  // views into larger buffers: their data() is not followed by a zero byte, so
  // passing data() to NVS would open "espp_testXXXX" / write "keyXXXX"
  const std::string_view ns("espp_testXXXX", 9);
  const std::string_view key("keyXXXX", 3);
  n.erase(kNs, "keyXXXX", ec); // may not exist
  ec.clear();
  n.set_var(ns, key, uint32_t{1234}, ec);
  REQUIRE_FALSE(ec);

  // it landed in namespace "espp_test" under key "key"
  uint32_t v = 0;
  n.get_var(kNs, "key", v, ec);
  CHECK_FALSE(ec);
  CHECK(v == 1234);
  n.get_var(kNs, "keyXXXX", v, ec);
  CHECK(ec); // nothing was written under the bytes past the view
  ec.clear();

  // NvsHandle's std::string_view overloads, too
  auto handle = n.get_handle(ns, ec);
  REQUIRE_FALSE(ec);
  handle.set(std::string_view("strZZ", 3), std::string("view"), ec);
  REQUIRE_FALSE(ec);
  handle.commit(ec);
  REQUIRE_FALSE(ec);
  std::string s;
  n.get_var(kNs, "str", s, ec);
  CHECK_FALSE(ec);
  CHECK(s == "view");
  v = 0;
  handle.get(key, v, ec);
  CHECK_FALSE(ec);
  CHECK(v == 1234);
  CHECK(handle.erase(key, ec));
  CHECK_FALSE(ec);
}

TEST_CASE("std::string_view keys and namespaces longer than 15 characters are rejected") {
  std::error_code ec;
  auto &n = test_nvs();
  const std::string_view key15("fifteen_chars_k"); // exactly 15: fine
  n.set_var(std::string_view(kNs), key15, uint8_t{15}, ec);
  CHECK_FALSE(ec);

  n.set_var(std::string_view(kNs), std::string_view("sixteen_chars_ky"), uint8_t{16}, ec);
  CHECK(ec);
  ec.clear();
  n.set_var(std::string_view("namespace_is_16c"), std::string_view("k"), uint8_t{16}, ec);
  CHECK(ec);
  ec.clear();

  auto handle = n.get_handle(std::string_view("namespace_is_16c"), ec);
  CHECK(ec);
}

TEST_CASE("erasing through a handle that is not open sets the error code") {
  std::error_code ec;
  espp::NvsHandle handle; // no namespace opened
  CHECK_FALSE(handle.erase("key", ec));
  CHECK(ec); // before: false, but ec left clear
  ec.clear();
  CHECK_FALSE(handle.erase(std::string_view("key"), ec));
  CHECK(ec);
  ec.clear();
  CHECK_FALSE(handle.erase(ec));
  CHECK(ec);
}

TEST_CASE("Nvs::erase of a namespace removes all of its keys, as a new handle sees") {
  std::error_code ec;
  auto &n = test_nvs();
  constexpr const char *kOtherNs = "espp_test_ns";
  n.set_var(kOtherNs, "a", uint8_t{1}, ec);
  n.set_var(kOtherNs, "b", std::string("bee"), ec);
  REQUIRE_FALSE(ec);
  n.set_var(kNs, "kept", uint8_t{3}, ec); // another namespace is left alone
  REQUIRE_FALSE(ec);

  CHECK(n.erase(kOtherNs, ec));
  CHECK_FALSE(ec);

  espp::NvsHandle handle(kOtherNs, ec);
  REQUIRE_FALSE(ec);
  uint8_t a = 0;
  handle.get("a", a, ec);
  CHECK(ec);
  ec.clear();
  std::string b;
  handle.get("b", b, ec);
  CHECK(ec);
  ec.clear();
  uint8_t kept = 0;
  n.get_var(kNs, "kept", kept, ec);
  CHECK_FALSE(ec);
  CHECK(kept == 3);
}

TEST_CASE("erasing a key that does not exist fails with an error code") {
  std::error_code ec;
  auto &n = test_nvs();
  n.erase(kNs, "never_set", ec);
  ec.clear();
  CHECK_FALSE(n.erase(kNs, "never_set", ec));
  CHECK(ec);
}

TEST_CASE("NvsHandle::get with a default stores the default for the next handle") {
  std::error_code ec;
  auto &n = test_nvs();
  n.erase(kNs, "dflt", ec); // may not exist yet
  ec.clear();
  {
    espp::NvsHandle handle(kNs, ec);
    REQUIRE_FALSE(ec);
    int32_t v = 0;
    handle.get("dflt", v, int32_t{-5}, ec);
    CHECK_FALSE(ec);
    CHECK(v == -5);
  } // closed without an explicit commit()
  int32_t v = 0;
  n.get_var(kNs, "dflt", v, ec);
  CHECK_FALSE(ec);
  CHECK(v == -5);
}
