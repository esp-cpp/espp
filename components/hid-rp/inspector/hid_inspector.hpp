#pragma once

// The HID descriptor inspector's C++ side: what the hid_descriptor_inspector
// web app shows, computed by the same code the firmware runs
// (espp::hid_rp::ReportMap and the gamepad / keyboard / mouse decoders, on
// hid-rp's descriptor parser), as JSON strings the page renders. Built into
// WebAssembly by build_wasm.sh (hid_inspector_wasm.cpp), host-tested by
// test/hid_inspector_host_test.cpp.
//
//   parse_json(descriptor)  -> the items, the Input / Output fields, the report
//                              sizes, and what the descriptor looks like (a
//                              gamepad and its button layout, a keyboard, a mouse)
//   decode_json(descriptor, report, vid, pid, combine)
//                           -> one report decoded as each kind it looks like, and
//                              the GamepadState a remapper (gamepad_map) sees
//   presets()               -> descriptors to start from: hid-rp's generated
//                              ones and a real controller's

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

#include "gamepad_state.hpp"
#include "gamepad_state_hid_rp.hpp"
#include "hid-rp-3dconnexion.hpp"
#include "hid-rp-playstation.hpp"
#include "hid-rp-report-map.hpp"
#include "hid-rp-xbox.hpp"

namespace espp::hid_inspector {

namespace detail {

/// A minimal JSON writer (objects, arrays, strings, numbers, booleans).
class Json {
public:
  Json &begin_object() { return open('{'); }
  Json &end_object() { return close('}'); }
  Json &begin_array() { return open('['); }
  Json &end_array() { return close(']'); }
  Json &key(std::string_view k) {
    comma();
    string_literal(k);
    out_ += ':';
    after_key_ = true;
    return *this;
  }
  Json &value(std::string_view s) {
    comma();
    string_literal(s);
    return *this;
  }
  Json &value(const char *s) { return value(std::string_view(s)); }
  Json &value(bool b) {
    comma();
    out_ += b ? "true" : "false";
    return *this;
  }
  template <typename T>
  requires std::is_integral_v<T> Json &value(T n) {
    comma();
    out_ += std::to_string(n);
    return *this;
  }
  Json &null() {
    comma();
    out_ += "null";
    return *this;
  }
  template <typename T> Json &field(std::string_view k, const T &v) { return key(k).value(v); }
  const std::string &str() const { return out_; }

private:
  Json &open(char c) {
    comma();
    out_ += c;
    first_ = true;
    return *this;
  }
  Json &close(char c) {
    out_ += c;
    first_ = false;
    return *this;
  }
  void comma() {
    if (after_key_) {
      after_key_ = false;
      return;
    }
    if (!first_ && !out_.empty())
      out_ += ',';
    first_ = false;
  }
  void string_literal(std::string_view s) {
    out_ += '"';
    for (char c : s) {
      if (c == '"' || c == '\\') {
        out_ += '\\';
        out_ += c;
      } else if (static_cast<unsigned char>(c) < 0x20) {
        char buf[8];
        std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned char>(c));
        out_ += buf;
      } else {
        out_ += c;
      }
    }
    out_ += '"';
  }
  std::string out_;
  bool first_{true};
  bool after_key_{false};
};

/// The HID short item's name (HID 1.11, 6.2.2.4-6.2.2.8), by type and tag.
inline const char *item_name(unsigned type, unsigned tag) {
  static const char *const main_names[16] = {
      nullptr, nullptr,  nullptr,      nullptr,   nullptr,          nullptr, nullptr, nullptr,
      "Input", "Output", "Collection", "Feature", "End Collection", nullptr, nullptr, nullptr};
  static const char *const global_names[16] = {"Usage Page",
                                               "Logical Minimum",
                                               "Logical Maximum",
                                               "Physical Minimum",
                                               "Physical Maximum",
                                               "Unit Exponent",
                                               "Unit",
                                               "Report Size",
                                               "Report ID",
                                               "Report Count",
                                               "Push",
                                               "Pop",
                                               nullptr,
                                               nullptr,
                                               nullptr,
                                               nullptr};
  static const char *const local_names[16] = {"Usage",
                                              "Usage Minimum",
                                              "Usage Maximum",
                                              "Designator Index",
                                              "Designator Minimum",
                                              "Designator Maximum",
                                              nullptr,
                                              "String Index",
                                              "String Minimum",
                                              "String Maximum",
                                              "Delimiter",
                                              nullptr,
                                              nullptr,
                                              nullptr,
                                              nullptr,
                                              nullptr};
  const char *name = nullptr;
  if (tag < 16) {
    if (type == 0)
      name = main_names[tag];
    else if (type == 1)
      name = global_names[tag];
    else if (type == 2)
      name = local_names[tag];
  }
  return name ? name : "(reserved)";
}

inline const char *item_type_name(unsigned type) {
  switch (type) {
  case 0:
    return "main";
  case 1:
    return "global";
  case 2:
    return "local";
  default:
    return "reserved";
  }
}

inline void write_field(Json &j, const hid_rp::ReportField &f) {
  j.begin_object()
      .field("report_id", f.report_id)
      .field("bit_offset", f.bit_offset)
      .field("bit_size", f.bit_size)
      .field("usage_page", f.usage_page)
      .field("usage", f.usage)
      .field("usage_max", f.usage_max)
      .field("logical_min", f.logical_min)
      .field("logical_max", f.logical_max)
      .field("array", f.array)
      .field("relative", f.relative)
      .field("unit", f.unit)
      .field("unit_exponent", f.unit_exponent)
      .end_object();
}

/// The report IDs a descriptor's fields use, in order of first appearance.
inline std::vector<uint8_t> report_ids(const std::vector<hid_rp::ReportField> &fields) {
  std::vector<uint8_t> ids;
  for (const auto &f : fields)
    if (std::find(ids.begin(), ids.end(), f.report_id) == ids.end())
      ids.push_back(f.report_id);
  return ids;
}

/// Parse with hid-rp's parser, catching what it throws for a malformed descriptor.
inline std::optional<hid_rp::ReportMap> parse_map(std::span<const uint8_t> descriptor) {
#if defined(__cpp_exceptions) || defined(__EXCEPTIONS) || defined(_CPPUNWIND)
  try {
    return hid_rp::ReportMap::parse(descriptor);
  } catch (const ::hid::rdf::exception &) {
    return std::nullopt;
  }
#else
  return hid_rp::ReportMap::parse(descriptor);
#endif
}

} // namespace detail

/// The descriptor's items, fields, report sizes and classification, as JSON:
///
///   {"ok": bool, "error": "...", "items": [{"offset","size","type","tag","name",
///    "data": "hex", "value", "signed"}...], "uses_report_ids", "fields": [...],
///    "output_fields": [...], "reports": [{"id", "bytes"}], "output_reports": [...],
///    "kind": {"gamepad", "keyboard", "mouse"}, "gamepad_layout": "..."}
///
/// The item list is walked byte by byte (an item whose data runs past the end
/// stops it, with an error); "ok" is whether hid-rp's ReportMap accepts the
/// descriptor (it needs at least one Input field).
inline std::string parse_json(std::span<const uint8_t> descriptor) {
  using detail::Json;
  Json j;
  j.begin_object();
  // the items, by the HID short / long item format (6.2.2.2, 6.2.2.3)
  std::string item_error;
  j.key("items").begin_array();
  size_t i = 0;
  while (i < descriptor.size()) {
    const uint8_t prefix = descriptor[i];
    size_t header = 1, data_size = 0;
    unsigned type = (prefix >> 2) & 0x3, tag = prefix >> 4;
    bool long_item = prefix == 0xFE;
    if (long_item) {
      if (i + 2 >= descriptor.size()) {
        item_error = "a long item at byte " + std::to_string(i) + " is cut off";
        break;
      }
      data_size = descriptor[i + 1];
      tag = descriptor[i + 2];
      header = 3;
    } else {
      static constexpr size_t sizes[4] = {0, 1, 2, 4};
      data_size = sizes[prefix & 0x3];
    }
    if (i + header + data_size > descriptor.size()) {
      item_error = "the item at byte " + std::to_string(i) + " needs " +
                   std::to_string(header + data_size) + " bytes, " +
                   std::to_string(descriptor.size() - i) + " are left";
      break;
    }
    const auto data = descriptor.subspan(i + header, data_size);
    uint32_t u = 0;
    for (size_t b = 0; b < data.size() && b < 4; b++)
      u |= static_cast<uint32_t>(data[b]) << (8 * b);
    int32_t s = static_cast<int32_t>(u);
    if (!long_item && data_size > 0 && data_size < 4) {
      const uint32_t sign = 1u << (8 * data_size - 1);
      s = static_cast<int32_t>((u ^ sign) - sign); // sign-extend
    }
    std::string hex;
    char buf[3];
    for (uint8_t b : descriptor.subspan(i, header + data_size)) {
      std::snprintf(buf, sizeof(buf), "%02x", b);
      hex += buf;
    }
    j.begin_object()
        .field("offset", i)
        .field("size", header + data_size)
        .field("type", long_item ? "long" : detail::item_type_name(type))
        .field("tag", tag)
        .field("name", long_item ? "(long item)" : detail::item_name(type, tag))
        .field("bytes", hex)
        .field("value", u)
        .field("signed", s)
        .end_object();
    i += header + data_size;
  }
  j.end_array();
  const auto map = detail::parse_map(descriptor);
  j.field("ok", map.has_value());
  const bool well_formed = hid_rp::ReportMap::well_formed(descriptor);
  j.field("well_formed", well_formed);
  if (!map) {
    std::string why = item_error;
    if (why.empty())
      why = well_formed ? "it has no Input field, or a report longer than " +
                              std::to_string(hid_rp::ReportMap::kMaxReportBytes) + " bytes"
                        : "it is not well formed (an unbalanced collection or Push / Pop, a data "
                          "item outside a collection, an unknown or long item, Report ID 0, or a "
                          "usage with no usage page)";
    j.field("error", "ReportMap::parse() refuses the descriptor: " + why);
  }
  if (map) {
    j.field("uses_report_ids", map->uses_report_ids());
    j.key("fields").begin_array();
    for (const auto &f : map->fields())
      detail::write_field(j, f);
    j.end_array();
    j.key("output_fields").begin_array();
    for (const auto &f : map->output_fields())
      detail::write_field(j, f);
    j.end_array();
    j.key("reports").begin_array();
    for (uint8_t id : detail::report_ids(map->fields()))
      j.begin_object().field("id", id).field("bytes", map->report_bytes(id)).end_object();
    j.end_array();
    j.key("output_reports").begin_array();
    for (uint8_t id : detail::report_ids(map->output_fields()))
      j.begin_object().field("id", id).field("bytes", map->output_report_bytes(id)).end_object();
    j.end_array();
    const bool gamepad = hid_rp::GamepadDecoder::looks_like_gamepad(*map);
    j.key("kind")
        .begin_object()
        .field("gamepad", gamepad)
        .field("keyboard", hid_rp::KeyboardDecoder::looks_like_keyboard(*map))
        .field("mouse", hid_rp::MouseDecoder::looks_like_mouse(*map))
        .end_object();
    if (gamepad) {
      hid_rp::GamepadDecoder decoder(*map);
      j.field("gamepad_layout", hid_rp::GamepadDecoder::layout_name(decoder.quirks().layout));
    }
  }
  j.end_object();
  return j.str();
}

/// One input report (with its report ID byte first when the descriptor uses
/// IDs) decoded as each kind the descriptor looks like, as JSON:
///
///   {"ok", "error", "report_id", "gamepad": {...GamepadReport..., "state":
///    {"buttons": [names pressed], "axes": {name: value}}}, "keyboard":
///    {"usages": [...]}, "mouse": {...}}
///
/// `vid` / `pid` select the decoder's per-device quirks; `combine` is
/// GamepadDecoder::set_combine_controls() (the emulator-friendly default) -
/// off is what a pass-through such as gamepad_map sees.
inline std::string decode_json(std::span<const uint8_t> descriptor, std::span<const uint8_t> report,
                               uint16_t vid = 0, uint16_t pid = 0, bool combine = true) {
  using detail::Json;
  Json j;
  j.begin_object();
  const auto map = detail::parse_map(descriptor);
  if (!map) {
    j.field("ok", false).field("error", "the descriptor does not parse").end_object();
    return j.str();
  }
  if (report.empty()) {
    j.field("ok", false).field("error", "no report bytes").end_object();
    return j.str();
  }
  const uint8_t id = map->uses_report_ids() ? report[0] : 0;
  const auto payload = map->uses_report_ids() ? report.subspan(1) : report;
  const size_t expected = map->report_bytes(id);
  bool any = false;
  j.field("report_id", id).field("expected_bytes", expected).field("payload_bytes", payload.size());
  if (hid_rp::GamepadDecoder::looks_like_gamepad(*map)) {
    hid_rp::GamepadDecoder decoder(*map);
    decoder.apply_quirks(vid, pid);
    decoder.set_combine_controls(combine);
    hid_rp::GamepadReport r;
    if (decoder.decode(id, payload, r)) {
      any = true;
      j.key("gamepad")
          .begin_object()
          .field("layout", hid_rp::GamepadDecoder::layout_name(decoder.quirks().layout))
          .field("lx", r.lx)
          .field("ly", r.ly)
          .field("rx", r.rx)
          .field("ry", r.ry)
          .field("lt", r.lt)
          .field("rt", r.rt)
          .field("hat", r.hat)
          .field("raw_buttons", r.buttons);
      const auto s = to_gamepad_state(r);
      j.key("state").begin_object().key("buttons").begin_array();
      for (size_t b = 0; b < GamepadState::BUTTON_COUNT; b++)
        if (s.pressed(static_cast<GamepadState::Button>(b)))
          j.value(GamepadState::name(static_cast<GamepadState::Button>(b)));
      j.end_array().key("axes").begin_object();
      for (size_t a = 0; a < GamepadState::AXIS_COUNT; a++)
        j.field(GamepadState::name(static_cast<GamepadState::Axis>(a)),
                s.axis(static_cast<GamepadState::Axis>(a)));
      j.end_object().end_object().end_object();
    }
  }
  if (hid_rp::KeyboardDecoder::looks_like_keyboard(*map)) {
    hid_rp::KeyboardDecoder decoder(*map);
    hid_rp::KeyboardReport k;
    if (decoder.decode(report, k)) {
      any = true;
      j.key("keyboard").begin_object().key("usages").begin_array();
      for (unsigned u = 0; u < 256; u++)
        if (k.pressed(static_cast<uint8_t>(u)))
          j.value(u);
      j.end_array().end_object();
    }
  }
  if (hid_rp::MouseDecoder::looks_like_mouse(*map)) {
    hid_rp::MouseDecoder decoder(*map);
    hid_rp::MouseReport m;
    if (decoder.decode(report, m)) {
      any = true;
      j.key("mouse")
          .begin_object()
          .field("dx", m.dx)
          .field("dy", m.dy)
          .field("wheel", m.wheel)
          .field("buttons", m.buttons)
          .end_object();
    }
  }
  j.field("ok", any);
  if (!any)
    j.field("error", payload.size() < expected
                         ? "the report is shorter than report " + std::to_string(id) + " (" +
                               std::to_string(expected) + " bytes)"
                         : "no decoder took the report (not a gamepad, keyboard or mouse, or "
                           "a report ID the descriptor does not have)");
  j.end_object();
  return j.str();
}

/// A descriptor to start from.
struct Preset {
  std::string name;
  std::vector<uint8_t> descriptor;
  std::vector<uint8_t> sample_report; ///< an input report to decode (empty: none)
};

/// hid-rp's generated descriptors and a real controller's, as JSON
/// [{"name", "descriptor": "hex", "report": "hex"}].
inline std::vector<Preset> presets() {
  auto bytes = [](const auto &d) { return std::vector<uint8_t>(d.begin(), d.end()); };
  auto from_hex = [](std::string_view hex) {
    std::vector<uint8_t> out;
    for (size_t i = 0; i + 1 < hex.size(); i += 2)
      out.push_back(static_cast<uint8_t>(std::stoi(std::string(hex.substr(i, 2)), nullptr, 16)));
    return out;
  };
  std::vector<Preset> p;
  p.push_back({"Xbox gamepad (hid-rp's xbox_descriptor)", bytes(espp::xbox_descriptor()), {}});
  p.push_back({"DualSense over BLE (hid-rp's playstation_dualsense_ble_descriptor)",
               bytes(espp::playstation_dualsense_ble_descriptor()),
               {}});
  p.push_back(
      {"SpaceMouse (hid-rp's spacemouse_descriptor)", bytes(espp::spacemouse_descriptor()), {}});
  // a real controller, as it reported itself over BLE (gamepad_map's host test): A pressed,
  // hat up, right trigger full, left stick full right
  p.push_back({"ShanWan BM-769 (BSP-D8), Android mode over BLE",
               from_hex("050c0901a1018503751095011501269c0219012a9c028100c005010905a10185040901a1"
                        "000930093109320935150026ff00750895048102c00939150025073500463b01651475"
                        "0495018142750495018101050919012910150025017501951081020502150026ff0009"
                        "c409c5950275088102750895018101c0"),
               from_hex("04ff808080000100ff0000")});
  return p;
}

inline std::string presets_json() {
  detail::Json j;
  j.begin_array();
  for (const auto &p : presets()) {
    std::string d, r;
    char buf[3];
    for (uint8_t b : p.descriptor) {
      std::snprintf(buf, sizeof(buf), "%02x", b);
      d += buf;
    }
    for (uint8_t b : p.sample_report) {
      std::snprintf(buf, sizeof(buf), "%02x", b);
      r += buf;
    }
    j.begin_object().field("name", p.name).field("descriptor", d).field("report", r).end_object();
  }
  j.end_array();
  return j.str();
}

} // namespace espp::hid_inspector
