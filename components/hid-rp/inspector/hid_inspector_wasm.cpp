// WebAssembly entry points of the HID descriptor inspector (hid_inspector.hpp)
// for components/hid-rp/web/hid_descriptor_inspector.html. Built by
// build_wasm.sh. Each function returns a NUL-terminated JSON string that stays
// valid until the next call.

#include <cstdint>
#include <cstdlib>
#include <span>
#include <string>

#include "hid_inspector.hpp"

namespace {
std::string result; // what the last call returned
const char *keep(std::string s) {
  result = std::move(s);
  return result.c_str();
}
std::span<const uint8_t> view(const uint8_t *p, int n) {
  return p && n > 0 ? std::span<const uint8_t>(p, static_cast<size_t>(n))
                    : std::span<const uint8_t>();
}
} // namespace

extern "C" {

uint8_t *hri_alloc(int size) { return static_cast<uint8_t *>(std::malloc(size > 0 ? size : 1)); }
void hri_free(uint8_t *p) { std::free(p); }

/// espp::hid_inspector::parse_json() of the descriptor.
const char *hri_parse(const uint8_t *descriptor, int size) {
  return keep(espp::hid_inspector::parse_json(view(descriptor, size)));
}

/// espp::hid_inspector::decode_json() of one report (combine: 0 / 1).
const char *hri_decode(const uint8_t *descriptor, int descriptor_size, const uint8_t *report,
                       int report_size, int vid, int pid, int combine) {
  return keep(espp::hid_inspector::decode_json(
      view(descriptor, descriptor_size), view(report, report_size), static_cast<uint16_t>(vid),
      static_cast<uint16_t>(pid), combine != 0));
}

/// espp::hid_inspector::presets_json().
const char *hri_presets() { return keep(espp::hid_inspector::presets_json()); }

} // extern "C"
