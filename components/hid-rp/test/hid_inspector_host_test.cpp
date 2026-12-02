// The HID descriptor inspector's C++ side (inspector/hid_inspector.hpp): the
// item walk, the fields and classification from hid-rp's ReportMap, decoding a
// report into a GamepadState, malformed descriptors, and the presets. (The web
// app's own test, web/test/hid_inspector_ui_test.js, parses every JSON string.)

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

#include <doctest/doctest.h>

#include "hid_inspector.hpp"

using espp::hid_inspector::decode_json;
using espp::hid_inspector::parse_json;
using espp::hid_inspector::presets;
using espp::hid_inspector::presets_json;

namespace {
bool has(const std::string &s, const std::string &part) {
  return s.find(part) != std::string::npos;
}

const espp::hid_inspector::Preset &preset(const std::string &prefix) {
  static const auto all = presets();
  static const espp::hid_inspector::Preset none{}; // returned (empty) when the check fails
  const auto it = std::find_if(all.begin(), all.end(),
                               [&prefix](const auto &p) { return p.name.rfind(prefix, 0) == 0; });
  REQUIRE_MESSAGE(it != all.end(), "no preset " << prefix);
  return it != all.end() ? *it : none;
}
} // namespace

TEST_CASE("every preset parses") {
  for (const auto &p : presets()) {
    CAPTURE(p.name);
    const auto j = parse_json(p.descriptor);
    CHECK(has(j, "\"ok\":true"));
    CHECK_FALSE(has(j, "\"error\""));
  }
}

// hid-rp's Xbox descriptor is the Xbox Wireless controller's over BLE, which
// reports its triggers on the Simulation page: the decoder reads it with the
// Android layout, as it does for that controller.
TEST_CASE("the Xbox descriptor: items, fields, a gamepad with the Android layout") {
  const auto j = parse_json(preset("Xbox").descriptor);
  // the first item: Usage Page (Generic Desktop)
  CHECK(has(
      j,
      R"({"offset":0,"size":2,"type":"global","tag":0,"name":"Usage Page","bytes":"0501","value":1,"signed":1})"));
  CHECK(has(j, R"("name":"Collection")"));
  CHECK(has(j, R"("name":"End Collection")"));
  CHECK(has(j, R"("kind":{"gamepad":true,"keyboard":false,"mouse":false})"));
  CHECK(has(j, R"("gamepad_layout":"Android")"));
  CHECK(has(j, R"("output_fields":[{)")); // the rumble output report
}

// What the decoders conclude, not what the device is: the SpaceMouse's
// relative axes read as pointer motion (a mouse), not as a gamepad's sticks.
TEST_CASE("the SpaceMouse, as the decoders classify it") {
  const auto j = parse_json(preset("SpaceMouse").descriptor);
  CHECK(has(j, "\"ok\":true"));
  CHECK(has(j, R"("kind":{"gamepad":false,"keyboard":false,"mouse":true})"));
}

TEST_CASE("a real controller's report, as a pass-through sees it") {
  const auto p = preset("ShanWan"); // a copy: g++ -Wdangling-reference cannot see it is a static
  const auto j = decode_json(p.descriptor, p.sample_report, 0, 0, /*combine=*/false);
  CHECK(has(j, "\"ok\":true"));
  CHECK(has(j, "\"report_id\":4"));
  CHECK(has(j, R"("layout":"Android")"));
  CHECK(has(j, R"("buttons":["south","up"])")); // A and the hat, nothing combined
  CHECK(has(j, R"("left_x":32767)"));
  CHECK(has(j, R"("right_trigger":32767)"));
  // combined (the emulator default): the full trigger also presses R2
  CHECK(has(decode_json(p.descriptor, p.sample_report, 0, 0, true), R"("r2")"));
}

TEST_CASE("signed item values are sign-extended") {
  // Logical Minimum -127 (0x15 0x81), Logical Maximum 127
  const std::vector<uint8_t> d{0x15, 0x81, 0x25, 0x7f};
  const auto j = parse_json(d);
  CHECK(has(j, R"("name":"Logical Minimum","bytes":"1581","value":129,"signed":-127)"));
  CHECK(has(j, "\"ok\":false")); // no Input field
}

TEST_CASE("malformed descriptors are reported, not crashed on") {
  // an item whose data runs past the end
  const std::vector<uint8_t> cut{0x05, 0x01, 0x26, 0xff};
  auto j = parse_json(cut);
  CHECK(has(j, "\"ok\":false"));
  CHECK(has(j, "needs 3 bytes, 2 are left"));
  CHECK(has(j, "\"well_formed\":false"));
  // an End Collection with no Collection
  const std::vector<uint8_t> unbalanced{0x05, 0x01, 0x09, 0x05, 0xc0};
  j = parse_json(unbalanced);
  CHECK(has(j, "\"ok\":false"));
  CHECK(has(j, "\"error\""));
  CHECK(has(parse_json({}), "\"ok\":false"));
  // decoding against a descriptor that does not parse, or no report
  CHECK(has(decode_json(unbalanced, std::vector<uint8_t>{1, 2}), "does not parse"));
  CHECK(has(decode_json(preset("Xbox").descriptor, {}), "no report bytes"));
}

TEST_CASE("strings are escaped in the JSON") {
  espp::hid_inspector::detail::Json j;
  j.begin_object().field("s", std::string_view("a\"b\\c\n")).end_object();
  CHECK(j.str() == R"({"s":"a\"b\\c\u000a"})");
}

TEST_CASE("presets_json lists every preset") {
  const auto j = presets_json();
  for (const auto &p : presets())
    CHECK(has(j, "\"name\":\"" + p.name + "\""));
  CHECK(has(j, R"("report":"04ff808080000100ff0000")"));
}
