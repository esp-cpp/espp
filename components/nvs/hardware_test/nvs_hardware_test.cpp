// Hardware tests of espp::Nvs and espp::NvsHandle on the board's real NVS flash
// partition. They write only to their own namespace (kNs) and erase it again,
// so the rest of the NVS is left as it was. The pure API logic is covered by
// the QEMU target tests (components/nvs/target_test/). See
// test/hardware/README.md.
#include <doctest/doctest.h>

#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include <esp_heap_caps.h>
#include <nvs.h>

#include "nvs.hpp"

namespace {

// this test's namespace: erased at the start and the end of every test case
constexpr const char *kNs = "espp_hw_nvs";

size_t free_heap() { return heap_caps_get_free_size(MALLOC_CAP_DEFAULT); }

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

// Erase everything in kNs (it may hold leftovers of an aborted run).
void erase_namespace() {
  std::error_code ec;
  espp::NvsHandle handle(kNs, ec);
  REQUIRE_FALSE(ec);
  CHECK(handle.erase(ec));
  handle.commit(ec);
  CHECK_FALSE(ec);
}

// Erases kNs when a test case ends, also when a REQUIRE stops it.
struct EraseOnExit {
  EraseOnExit() {
    test_nvs();
    erase_namespace();
  }
  ~EraseOnExit() {
    std::error_code ec;
    espp::NvsHandle handle(kNs, ec);
    if (!ec) {
      handle.erase(ec);
      handle.commit(ec);
    }
  }
};

nvs_stats_t stats() {
  nvs_stats_t s{};
  REQUIRE(nvs_get_stats(nullptr, &s) == ESP_OK);
  return s;
}

// Whether namespace `ns` has any entry in the NVS (read with the IDF iterator,
// not through espp).
bool namespace_has_entries(const char *ns) {
  nvs_iterator_t it = nullptr;
  esp_err_t err = nvs_entry_find(NVS_DEFAULT_PART_NAME, ns, NVS_TYPE_ANY, &it);
  nvs_release_iterator(it);
  return err == ESP_OK;
}

// Whether key `key` exists in kNs, with any type (IDF API, not espp).
bool key_exists(const char *key) {
  nvs_handle_t h;
  if (nvs_open(kNs, NVS_READONLY, &h) != ESP_OK)
    return false;
  nvs_type_t type;
  esp_err_t err = nvs_find_key(h, key, &type);
  nvs_close(h);
  return err == ESP_OK;
}

std::vector<uint8_t> pattern_blob(size_t size, uint8_t seed) {
  std::vector<uint8_t> blob(size);
  for (size_t i = 0; i < size; i++) {
    // includes zero bytes, which a string would cut off
    blob[i] = static_cast<uint8_t>((i * 31 + seed) & 0xff);
  }
  return blob;
}

} // namespace

TEST_CASE("values of every type survive closing and reopening the namespace on flash") {
  EraseOnExit cleanup;
  std::error_code ec;
  const std::string long_string(1500, 'x');
  const auto blob = pattern_blob(3000, 7); // ~95 entries: may be split across pages
  {
    espp::NvsHandle handle(kNs, ec);
    REQUIRE_FALSE(ec);
    handle.set("u8", uint8_t{0xA5}, ec);
    handle.set("i16", int16_t{-12345}, ec);
    handle.set("u32", uint32_t{0xDEADBEEF}, ec);
    handle.set("i64", int64_t{-1234567890123LL}, ec);
    handle.set("f", 3.25f, ec);
    handle.set("b", true, ec);
    handle.set("s", std::string("hello flash"), ec);
    handle.set("long", long_string, ec);
    handle.set("blob", blob, ec);
    REQUIRE_FALSE(ec);
    handle.commit(ec);
    REQUIRE_FALSE(ec);
  } // the handle is closed

  espp::NvsHandle handle(kNs, ec);
  REQUIRE_FALSE(ec);
  uint8_t u8 = 0;
  int16_t i16 = 0;
  uint32_t u32 = 0;
  int64_t i64 = 0;
  float f = 0;
  bool b = false;
  std::string s, long_read;
  std::vector<uint8_t> blob_read;
  handle.get("u8", u8, ec);
  handle.get("i16", i16, ec);
  handle.get("u32", u32, ec);
  handle.get("i64", i64, ec);
  handle.get("f", f, ec);
  handle.get("b", b, ec);
  handle.get("s", s, ec);
  handle.get("long", long_read, ec);
  handle.get("blob", blob_read, ec);
  CHECK_FALSE(ec);
  CHECK(u8 == 0xA5);
  CHECK(i16 == -12345);
  CHECK(u32 == 0xDEADBEEF);
  CHECK(i64 == -1234567890123LL);
  CHECK(f == 3.25f);
  CHECK(b);
  CHECK(s == "hello flash");
  CHECK(long_read == long_string);
  CHECK(blob_read == blob);

  // and through espp::Nvs, which opens its own handle per call
  uint32_t via_nvs = 0;
  test_nvs().get_var(kNs, "u32", via_nvs, ec);
  CHECK_FALSE(ec);
  CHECK(via_nvs == 0xDEADBEEF);
}

TEST_CASE(
    "string_view names sliced out of a larger buffer reach flash as exactly the slice (#996)") {
  EraseOnExit cleanup;
  std::error_code ec;
  // Heap buffers whose views are followed by more name characters and no zero
  // byte: passing a view's data() straight to NVS (as before #996) opens the
  // namespace "espp_hw_nvsXYZ" and writes keys "alphabetagammad..." instead.
  const std::string ns_buffer = std::string(kNs) + "XYZ";
  const std::string_view ns_view(ns_buffer.data(), std::string_view(kNs).size());
  const std::string key_buffer = "alphabetagammadelta";
  const std::string_view keys[] = {
      std::string_view(key_buffer).substr(0, 5),  // "alpha"
      std::string_view(key_buffer).substr(5, 4),  // "beta"
      std::string_view(key_buffer).substr(9, 5),  // "gamma"
      std::string_view(key_buffer).substr(14, 5), // "delta" (the only one followed by a NUL)
  };
  const char *expected[] = {"alpha", "beta", "gamma", "delta"};
  REQUIRE_FALSE(namespace_has_entries(ns_buffer.c_str()));

  // espp::Nvs::set_var(string_view, string_view, ...)
  for (size_t i = 0; i < 4; i++) {
    test_nvs().set_var(ns_view, keys[i], static_cast<uint32_t>(100 + i), ec);
    REQUIRE_FALSE(ec);
  }
  // NvsHandle's string_view overloads: strings and blobs too
  {
    auto handle = test_nvs().get_handle(ns_view, ec);
    REQUIRE_FALSE(ec);
    const std::string str_keys = "strkeyblobkey";
    handle.set(std::string_view(str_keys).substr(0, 6), std::string("via view"), ec); // "strkey"
    handle.set(std::string_view(str_keys).substr(6, 4), pattern_blob(64, 1), ec);     // "blob"
    REQUIRE_FALSE(ec);
    handle.commit(ec);
    REQUIRE_FALSE(ec);
  }

  // read back with NUL-terminated names through the IDF API: they are exactly the slices
  nvs_handle_t raw;
  REQUIRE(nvs_open(kNs, NVS_READONLY, &raw) == ESP_OK);
  for (size_t i = 0; i < 4; i++) {
    uint32_t v = 0;
    CHECK(nvs_get_u32(raw, expected[i], &v) == ESP_OK);
    CHECK(v == 100 + i);
  }
  size_t len = 0;
  CHECK(nvs_get_str(raw, "strkey", nullptr, &len) == ESP_OK);
  CHECK(len == sizeof("via view"));
  CHECK(nvs_get_blob(raw, "blob", nullptr, &len) == ESP_OK);
  CHECK(len == 64);
  nvs_close(raw);

  // nothing landed under the bytes past the views
  CHECK_FALSE(namespace_has_entries(ns_buffer.c_str()));
  CHECK_FALSE(key_exists("alphabetagammad"));
  CHECK_FALSE(key_exists("strkeyblobkey"));

  // and the views read back, and erase, the same entries
  for (size_t i = 0; i < 4; i++) {
    uint32_t v = 0;
    test_nvs().get_var(ns_view, keys[i], v, ec);
    CHECK_FALSE(ec);
    CHECK(v == 100 + i);
    CHECK(test_nvs().erase(ns_view, keys[i], ec));
    CHECK_FALSE(key_exists(expected[i]));
  }
}

TEST_CASE("many keys across several flash pages, then erasing the namespace frees their entries") {
  EraseOnExit cleanup;
  std::error_code ec;
  constexpr int kKeys = 150; // more than one page holds (126 entries)
  espp::NvsHandle handle(kNs, ec);
  REQUIRE_FALSE(ec);
  const auto before = stats();

  char key[16];
  for (int i = 0; i < kKeys; i++) {
    std::snprintf(key, sizeof(key), "k%03d", i);
    handle.set(key, static_cast<uint32_t>(i * 1000 + 7), ec);
    REQUIRE_FALSE(ec);
  }
  handle.commit(ec);
  REQUIRE_FALSE(ec);
  const auto written = stats();
  MESSAGE("NVS used entries: " << before.used_entries << " before, " << written.used_entries
                               << " with " << kKeys << " keys (of " << written.total_entries
                               << ")");
  CHECK(written.used_entries >= before.used_entries + kKeys);

  int wrong = 0;
  for (int i = 0; i < kKeys; i++) {
    std::snprintf(key, sizeof(key), "k%03d", i);
    uint32_t v = 0;
    handle.get(key, v, ec);
    if (ec || v != static_cast<uint32_t>(i * 1000 + 7))
      wrong++;
    ec.clear();
  }
  CHECK(wrong == 0);

  CHECK(handle.erase(ec));
  handle.commit(ec);
  CHECK_FALSE(ec);
  const auto erased = stats();
  MESSAGE("NVS used entries after erasing the namespace: " << erased.used_entries);
  CHECK(erased.used_entries == before.used_entries);
  CHECK_FALSE(namespace_has_entries(kNs));
}

TEST_CASE("opening, writing, reading and erasing repeatedly does not leak") {
  EraseOnExit cleanup;
  const std::string names = "loopnsXkeyAkeyB"; // views into one buffer, as in #996
  const auto key_a = std::string_view(names).substr(7, 4);
  const auto key_b = std::string_view(names).substr(11, 4);
  const auto blob = pattern_blob(200, 3);
  auto cycle = [&](int i) {
    std::error_code ec;
    espp::NvsHandle handle(std::string_view(kNs), ec);
    REQUIRE_FALSE(ec);
    handle.set(key_a, std::string("value ") + std::to_string(i), ec);
    handle.set(key_b, blob, ec);
    REQUIRE_FALSE(ec);
    handle.commit(ec);
    REQUIRE_FALSE(ec);
    std::string s;
    std::vector<uint8_t> b;
    handle.get(key_a, s, ec);
    handle.get(key_b, b, ec);
    REQUIRE_FALSE(ec);
    CHECK(s == std::string("value ") + std::to_string(i));
    CHECK(b == blob);
    CHECK(handle.erase(key_a, ec));
    CHECK(handle.erase(key_b, ec));
    handle.commit(ec);
    CHECK_FALSE(ec);
  };
  // the first ones may allocate NVS cache blocks that stay
  for (int i = 0; i < 5; i++)
    cycle(i);
  const size_t before = free_heap();
  for (int i = 0; i < 50; i++)
    cycle(i);
  const size_t after = free_heap();
  MESSAGE("free heap before " << before << " B, after 50 more cycles: " << after << " B");
  CHECK(after + 512 >= before);
}

TEST_CASE("errors from the flash are reported, not hidden") {
  EraseOnExit cleanup;
  std::error_code ec;
  espp::NvsHandle handle(kNs, ec);
  REQUIRE_FALSE(ec);

  uint32_t v = 42;
  handle.get("missing", v, ec);
  CHECK(ec);
  CHECK(v == 42); // untouched
  ec.clear();

  std::vector<uint8_t> blob;
  handle.get("missing", blob, ec);
  CHECK(ec);
  ec.clear();

  // a u32 is not readable as a u8
  handle.set("typed", uint32_t{7}, ec);
  REQUIRE_FALSE(ec);
  uint8_t u8 = 0;
  handle.get("typed", u8, ec);
  CHECK(ec);
  ec.clear();

  // NVS strings are at most 4000 bytes including the terminator
  handle.set("too_long", std::string(4000, 'y'), ec);
  CHECK(ec);
  CHECK_FALSE(key_exists("too_long"));
  ec.clear();

  // erasing a key that is not there fails
  CHECK_FALSE(handle.erase("missing", ec));
  CHECK(ec);
}

TEST_CASE("erasing through a handle that is not open sets the error code") {
  std::error_code ec;
  espp::NvsHandle handle; // no namespace opened
  CHECK_FALSE(handle.erase("key", ec));
  CHECK(ec); // before the fix: false, but ec left clear
  ec.clear();
  CHECK_FALSE(handle.erase(ec));
  CHECK(ec);
}

TEST_CASE("Nvs::erase of a key or a namespace is committed: a new handle and the IDF API no "
          "longer see it") {
  EraseOnExit cleanup;
  std::error_code ec;
  auto &n = test_nvs();
  n.set_var(kNs, "one", uint32_t{1}, ec);
  n.set_var(kNs, "two", std::string("two"), ec);
  n.set_var(kNs, "three", uint8_t{3}, ec);
  REQUIRE_FALSE(ec);
  REQUIRE(key_exists("one"));
  const auto with_keys = stats();

  // a key
  CHECK(n.erase(kNs, "one", ec));
  CHECK_FALSE(ec);
  CHECK_FALSE(key_exists("one"));
  CHECK(key_exists("two"));
  {
    espp::NvsHandle handle(kNs, ec);
    REQUIRE_FALSE(ec);
    uint32_t v = 0;
    handle.get("one", v, ec);
    CHECK(ec);
    ec.clear();
  }
  // erasing it again: there is nothing to erase
  CHECK_FALSE(n.erase(kNs, "one", ec));
  CHECK(ec);
  ec.clear();

  // the whole namespace
  CHECK(n.erase(kNs, ec));
  CHECK_FALSE(ec);
  CHECK_FALSE(namespace_has_entries(kNs));
  const auto erased = stats();
  MESSAGE("NVS used entries: " << with_keys.used_entries << " with 3 keys, " << erased.used_entries
                               << " after erasing them");
  CHECK(erased.used_entries < with_keys.used_entries);
  uint8_t three = 0;
  n.get_var(kNs, "three", three, ec);
  CHECK(ec);
}

TEST_CASE("a default stored by get_or_set_var / NvsHandle::get is on flash") {
  EraseOnExit cleanup;
  std::error_code ec;
  auto &n = test_nvs();
  uint16_t v = 0;
  n.get_or_set_var(kNs, "dflt", v, uint16_t{4242}, ec);
  CHECK_FALSE(ec);
  CHECK(v == 4242);
  CHECK(key_exists("dflt"));
  {
    espp::NvsHandle handle(kNs, ec);
    REQUIRE_FALSE(ec);
    std::string s;
    handle.get("dflt_s", s, std::string("default"), ec);
    CHECK_FALSE(ec);
    CHECK(s == "default");
  } // closed without an explicit commit()
  CHECK(key_exists("dflt_s"));
  nvs_handle_t raw;
  REQUIRE(nvs_open(kNs, NVS_READONLY, &raw) == ESP_OK);
  uint16_t raw_v = 0;
  CHECK(nvs_get_u16(raw, "dflt", &raw_v) == ESP_OK);
  CHECK(raw_v == 4242);
  nvs_close(raw);
}
