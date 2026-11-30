// Host-buildable unit tests for the gamepad map wire protocol
// (include/detail/gamepad_map_protocol.hpp): golden encodings of every message
// plus decode round trips and rejection of malformed payloads. From the
// repository root:
//
//   ./run_host_tests.sh gamepad_map_protocol_host_test
//
// No ESP-IDF headers required.

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <doctest/doctest.h>

#include "detail/gamepad_map_protocol.hpp"

namespace proto = espp::detail::gamepad_map_protocol;
using espp::GamepadMap;
using espp::GamepadMapRule;
using espp::GamepadState;
using espp::RumbleOptions;
using B = GamepadState::Button;
using A = GamepadState::Axis;

using Bytes = std::vector<uint8_t>;

TEST_CASE("map encoding") {
  GamepadMap m;
  m.left_deadzone_percent = 10;
  m.right_deadzone_percent = 5;
  m.add(GamepadMapRule::button(B::South, B::East))
      .add(GamepadMapRule::axis_to_button(A::LeftY, -16384, B::Up, true));
  const proto::Target t{.profile = true, .vid = 0x1949, .pid = 0x0402, .name = "BSP"};
  const Bytes p = proto::encode_set_map(t, m);
  const Bytes golden{
      0x01, 0x49, 0x19, 0x02, 0x04, 0x03, 'B', 'S', 'P', // target: profile 1949:0402 "BSP"
      10,   5,    2,                                     // dead zones, 2 rules
      0x00, 0x00, 0x01, 0x00, 0x00, 0x00,                // south -> east
      0x01, 0x01, 0x0e, 0x01, 0x00, 0xc0,                // left_y <= -16384 -> up, keep
  };
  CHECK(p == golden);
  const auto back = proto::decode_set_map(p);
  CHECK(back.has_value());
  if (back) {
    CHECK(back->target == t);
    CHECK(back->map == m);
    CHECK(!back->rumble); // the v1 form: the device keeps the stored rumble options
  }
  // the default target is one byte
  const Bytes def = proto::encode_get_map({});
  CHECK(def == Bytes{0x00});
  CHECK((proto::decode_get_map(def).has_value() && !proto::decode_get_map(def)->profile));
  // malformed: unknown target kind, truncated rule, trailing bytes
  CHECK(!proto::decode_get_map(Bytes{0x02}));
  Bytes truncated = golden;
  truncated.pop_back();
  CHECK(!proto::decode_set_map(truncated));
  Bytes trailing = golden;
  trailing.push_back(0);
  CHECK(!proto::decode_set_map(trailing));
  // the layout decodes even when the content is invalid: valid() is the
  // service's job
  const Bytes bad_rule{0x00, 0, 0, 1, 0x07, 0x40, 0x00, 0x00, 0x00, 0x00};
  const auto invalid = proto::decode_set_map(bad_rule);
  CHECK((invalid.has_value() && !invalid->map.valid()));

  // MAP: the target, the exists flag, the map; a host ignores appended fields
  Bytes reply = proto::encode_map_reply(t, false, m);
  CHECK(reply.size() == golden.size() + 1);
  CHECK(reply[9] == 0x00); // after the 9-byte target: exists = 0
  auto decoded = proto::decode_map_reply(reply);
  CHECK((decoded.has_value() && decoded->target == t && !decoded->exists && decoded->map == m));
  reply = proto::encode_map_reply({}, true, GamepadMap{});
  CHECK(reply == (Bytes{0x00, 0x01, 0, 0, 0}));
  reply.push_back(0xAA); // a later version's field
  decoded = proto::decode_map_reply(reply);
  CHECK((decoded.has_value() && decoded->exists && !decoded->target.profile));
}

// Rumble options (still protocol v1): SET_MAP's optional trailing block, MAP's
// flags bit1 + block, INFO's capability bit.
TEST_CASE("rumble wire") {
  GamepadMap m;
  m.left_deadzone_percent = 10;
  m.right_deadzone_percent = 5;
  m.add(GamepadMapRule::button(B::South, B::East))
      .add(GamepadMapRule::axis_to_button(A::LeftY, -16384, B::Up, true));
  const proto::Target t{.profile = true, .vid = 0x1949, .pid = 0x0402, .name = "BSP"};
  const Bytes v1 = proto::encode_set_map(t, m);

  // SET_MAP: the v1 form is unchanged; with a block, [flags][strength] follows
  const RumbleOptions off80{.flags = RumbleOptions::RUMBLE_OFF, .strength_percent = 80};
  Bytes with = proto::encode_set_map(t, m, off80);
  Bytes expected = v1;
  expected.insert(expected.end(), {0x01, 0x50});
  CHECK(with == expected);
  auto back = proto::decode_set_map(with);
  CHECK((back.has_value() && back->target == t && back->map == m && back->rumble == off80));
  // default target, empty map, neutral options
  CHECK(proto::encode_set_map({}, GamepadMap{}, RumbleOptions{}) ==
        (Bytes{0x00, 0x00, 0x00, 0x00, 0x00, 0x64}));
  // exactly 0 or 2 bytes may follow the map
  Bytes one = v1;
  one.push_back(0x01);
  CHECK(!proto::decode_set_map(one));
  Bytes three = with;
  three.push_back(0x00);
  CHECK(!proto::decode_set_map(three));
  // the layout decodes even when the options are invalid: valid() is the service's job
  Bytes bad = v1;
  bad.insert(bad.end(), {0xFF, 250});
  back = proto::decode_set_map(bad);
  CHECK((back.has_value() && back->rumble.has_value() && !back->rumble->valid()));

  // MAP: flags bit1 + the block after the map
  const RumbleOptions swap150{.flags = RumbleOptions::SWAP_MOTORS, .strength_percent = 150};
  Bytes reply = proto::encode_map_reply({}, true, GamepadMap{}, swap150);
  CHECK(reply == (Bytes{0x00, 0x03, 0x00, 0x00, 0x00, 0x02, 0x96}));
  auto decoded = proto::decode_map_reply(reply);
  CHECK((decoded.has_value() && decoded->exists && decoded->rumble == swap150));
  // bytes after the block are ignored (a later field)
  Bytes longer = reply;
  longer.push_back(0xAA);
  decoded = proto::decode_map_reply(longer);
  CHECK((decoded.has_value() && decoded->rumble == swap150));
  // bit1 with no block, or a 1-byte block, is truncated
  CHECK(!proto::decode_map_reply(Bytes{0x00, 0x03, 0x00, 0x00, 0x00}));
  CHECK(!proto::decode_map_reply(Bytes{0x00, 0x03, 0x00, 0x00, 0x00, 0x02}));
  // without bit1 there is no rumble, whatever follows the map
  decoded = proto::decode_map_reply(Bytes{0x00, 0x01, 0x00, 0x00, 0x00, 0xAA, 0xBB});
  CHECK((decoded.has_value() && !decoded->rumble));
  // a missing profile: exists 0 plus the default options
  reply = proto::encode_map_reply(t, false, GamepadMap{}, RumbleOptions{});
  CHECK((reply.size() == 9 + 1 + 3 + 2 && reply[9] == 0x02 && reply[13] == 0x00 &&
         reply[14] == 0x64));
}

TEST_CASE("info") {
  proto::Info info{
      .button_count = 22, .axis_count = 6, .max_rules = 64, .max_profiles = 16, .profile_count = 1};
  Bytes p = proto::encode_info(info);
  CHECK(p == (Bytes{22, 6, 64, 16, 1, 0x00}));
  auto back = proto::decode_info(p);
  CHECK((back.has_value() && *back == info));

  info.controller =
      proto::Controller{.vid = 0x045e, .pid = 0x0b13, .name = "Xbox", .has_profile = true};
  p = proto::encode_info(info);
  CHECK(p == (Bytes{22, 6, 64, 16, 1, 0x01, 0x5e, 0x04, 0x13, 0x0b, 4, 'X', 'b', 'o', 'x', 1}));
  back = proto::decode_info(p);
  CHECK((back.has_value() && *back == info));
  CHECK(!back->rumble_options); // flags bit1 clear: an older device
  Bytes longer = p;
  longer.push_back(0x55); // device -> host: appended fields are ignored
  CHECK((proto::decode_info(longer).has_value() && *proto::decode_info(longer) == info));
  p.pop_back();
  CHECK(!proto::decode_info(p));

  // flags bit1: the device stores rumble options per map (adds no bytes)
  proto::Info rumble_info{.button_count = 22,
                          .axis_count = 6,
                          .max_rules = 64,
                          .max_profiles = 16,
                          .profile_count = 1,
                          .rumble_options = true};
  p = proto::encode_info(rumble_info);
  CHECK(p == (Bytes{22, 6, 64, 16, 1, 0x02}));
  back = proto::decode_info(p);
  CHECK((back.has_value() && *back == rumble_info));
  rumble_info.controller = info.controller;
  p = proto::encode_info(rumble_info);
  CHECK(p == (Bytes{22, 6, 64, 16, 1, 0x03, 0x5e, 0x04, 0x13, 0x0b, 4, 'X', 'b', 'o', 'x', 1}));
  back = proto::decode_info(p);
  CHECK((back.has_value() && *back == rumble_info));

  // flags bit2: the device takes TEST_RUMBLE (adds no bytes)
  rumble_info.controller.reset();
  rumble_info.test_rumble = true;
  p = proto::encode_info(rumble_info);
  CHECK(p == (Bytes{22, 6, 64, 16, 1, 0x06}));
  back = proto::decode_info(p);
  CHECK((back.has_value() && back->test_rumble && back->rumble_options));
}

TEST_CASE("test rumble") {
  const RumbleOptions swap150{.flags = RumbleOptions::SWAP_MOTORS, .strength_percent = 150};
  const Bytes p = proto::encode_test_rumble(swap150);
  CHECK(p == (Bytes{0x02, 0x96}));
  CHECK(proto::decode_test_rumble(p) == swap150);
  CHECK(!proto::decode_test_rumble(Bytes{0x02}));             // short
  CHECK(!proto::decode_test_rumble(Bytes{0x02, 0x96, 0x00})); // trailing
  CHECK(!proto::decode_test_rumble(Bytes{}));
  // layout only: valid() is the service's job
  const auto bad = proto::decode_test_rumble(Bytes{0xFF, 250});
  CHECK((bad.has_value() && !bad->valid()));
  const Bytes frame = proto::build_frame(proto::Type::TestRumble, p, proto::kModule, 7);
  CHECK(!frame.empty());
}

TEST_CASE("profiles") {
  const std::vector<proto::ProfileSummary> list{{0x1949, 0x0402, "BSP-D8", 4}, {0, 0, "NoPnP", 0}};
  const Bytes p = proto::encode_profiles(list);
  const Bytes golden{2, 0x49, 0x19, 0x02, 0x04, 6, 'B', 'S', 'P', '-', 'D', '8',
                     4, 0x00, 0x00, 0x00, 0x00, 5, 'N', 'o', 'P', 'n', 'P', 0};
  CHECK(p == golden);
  const auto back = proto::decode_profiles(p);
  CHECK((back.has_value() && *back == list));
  // capped: only what fits
  size_t encoded = 0;
  const Bytes capped = proto::encode_profiles(list, 1 + 12, &encoded);
  CHECK((encoded == 1 && capped.size() == 13 && capped[0] == 1));
}

TEST_CASE("input and stream") {
  proto::Input in;
  in.connected = true;
  in.changed = true;
  in.raw.set(B::South, true);
  in.raw.set(A::LeftX, -32767);
  in.mapped.set(B::East, true);
  in.mapped.set(A::RightTrigger, 32767);
  const Bytes p = proto::encode_input(in);
  CHECK(p.size() == 1 + 2 * proto::kStateSize);
  CHECK(p[0] == 0x03);
  CHECK((p[1] == 0x01 && p[2] == 0 && p[3] == 0 && p[4] == 0)); // raw buttons: south
  CHECK((p[5] == 0x01 && p[6] == 0x80));                        // raw left_x = -32767
  CHECK(p[17] == 0x02);                                         // mapped buttons: east
  CHECK((p[31] == 0xff && p[32] == 0x7f));                      // mapped right_trigger
  const auto back = proto::decode_input(p);
  CHECK(back.has_value());
  if (back) {
    CHECK((back->connected && back->changed));
    CHECK((back->raw == in.raw && back->mapped == in.mapped));
  }

  const Bytes s = proto::encode_set_stream(true, 50);
  CHECK(s == (Bytes{1, 50, 0}));
  const auto req = proto::decode_set_stream(s);
  CHECK((req.has_value() && req->enable && req->period_ms == 50));
  CHECK(!proto::decode_set_stream(Bytes{2, 50, 0})); // enable must be 0 / 1
  CHECK(!proto::decode_set_stream(Bytes{1, 50}));
}

TEST_CASE("erase error frame") {
  const Bytes e = proto::encode_erase_profile(0x1949, 0x0402, "BSP");
  CHECK(e == (Bytes{0x49, 0x19, 0x02, 0x04, 3, 'B', 'S', 'P'}));
  const auto t = proto::decode_erase_profile(e);
  CHECK((t.has_value() && t->profile && t->vid == 0x1949 && t->name == "BSP"));

  const Bytes err = proto::encode_error(0x03, 22, "bad");
  CHECK(err == (Bytes{0x03, 22, 0, 0, 0, 'b', 'a', 'd'}));

  // replies carry the reply flag, requests do not; the frame decodes back
  const auto frame = proto::build_frame(proto::Type::Ok, proto::encode_ok(0x03), proto::kModule, 7);
  espp::stream_frame::StreamParser parser;
  const auto frames = parser.feed(frame);
  CHECK(frames.size() == 1);
  if (frames.size() == 1) {
    CHECK(frames[0].is_reply());
    CHECK(frames[0].module == 11);
    CHECK(frames[0].type == 0x83);
    CHECK(frames[0].correlation == std::optional<uint16_t>(7));
  }
  CHECK((!proto::is_reply(proto::Type::SetMap) && proto::is_reply(proto::Type::Input)));
}

// ---- golden vectors shared with the web console ---------------------------------
// gamepad_map_vectors.txt (next to this file) holds every message of the
// protocol in both directions: the payload bytes this codec produces, and the
// value as the console's JS codec represents it (JSON). This test checks the
// committed file matches the codec; components/gamepad_map/web/test/
// gamepad_map_codec_test.js checks the JS codec decodes each device -> host
// payload to that JSON and encodes each host -> device JSON to that payload.
// After a deliberate protocol change, regenerate it from
// components/gamepad_map/test (where ctest runs this test):
//   gamepad_map_protocol_host_test --no-skip -tc="generate the vectors file"
namespace {
constexpr const char *kVectorsFile = "gamepad_map_vectors.txt";

std::string jnum(long long v) { return std::to_string(v); }
std::string jbool(bool v) { return v ? "true" : "false"; }
std::string jstr(std::string_view s) {
  std::string out = "\"";
  for (const char c : s) {
    if (c == '"' || c == '\\')
      out += '\\';
    out += c;
  }
  return out + "\"";
}
std::string jtarget(const proto::Target &t) {
  if (!t.profile)
    return "{\"profile\":false}";
  return "{\"profile\":true,\"vid\":" + jnum(t.vid) + ",\"pid\":" + jnum(t.pid) +
         ",\"name\":" + jstr(t.name) + "}";
}
std::string jmap(const GamepadMap &m) {
  std::string rules;
  for (const auto &r : m.rules)
    rules += std::string(rules.empty() ? "" : ",") + "{\"kind\":" + jnum(static_cast<int>(r.kind)) +
             ",\"source\":" + jnum(r.source) + ",\"target\":" + jnum(r.target) +
             ",\"flags\":" + jnum(r.flags) + ",\"param\":" + jnum(r.param) + "}";
  return "{\"leftDeadzone\":" + jnum(m.left_deadzone_percent) +
         ",\"rightDeadzone\":" + jnum(m.right_deadzone_percent) + ",\"rules\":[" + rules + "]}";
}
std::string jrumble(const RumbleOptions &o) {
  return "{\"flags\":" + jnum(o.flags) + ",\"strength\":" + jnum(o.strength_percent) + "}";
}
std::string jstate(const GamepadState &s) {
  std::string axes;
  for (const int16_t a : s.axes)
    axes += std::string(axes.empty() ? "" : ",") + jnum(a);
  return "{\"buttons\":" + jnum(s.buttons) + ",\"axes\":[" + axes + "]}";
}

struct Vector {
  std::string name;
  bool d2h;
  proto::Type type;
  Bytes payload;
  std::string json;
  bool round_trips; // the C++ decoder gives back the value that was encoded
};

std::string hex(const Bytes &b) {
  std::string out;
  char buf[3];
  for (const uint8_t v : b) {
    std::snprintf(buf, sizeof(buf), "%02x", v);
    out += buf;
  }
  return out;
}

std::vector<Vector> vectors() {
  using T = proto::Type;
  std::vector<Vector> v;
  const proto::Target def{};
  const proto::Target xbox{
      .profile = true, .vid = 0x045E, .pid = 0x0B13, .name = "Xbox \"Series\" pad"};
  const proto::Target by_name{.profile = true, .vid = 0, .pid = 0, .name = "8BitDo"};
  GamepadMap map;
  map.left_deadzone_percent = 10;
  map.right_deadzone_percent = 5;
  map.add(GamepadMapRule::button(B::South, B::East))
      .add(GamepadMapRule::axis_to_button(A::LeftY, -16384, B::Up, true))
      .add(GamepadMapRule::button_to_axis(B::West, A::RightX, -32767))
      .add(GamepadMapRule::axis(A::LeftX, A::RightY, -400, true));
  const GamepadMap empty_map{};
  const RumbleOptions rumble{.flags = RumbleOptions::SWAP_MOTORS, .strength_percent = 150};
  const RumbleOptions reserved_bits{.flags = 0xF1, .strength_percent = 0};

  // host -> device
  for (const auto &[name, type] :
       {std::pair{"get_info", T::GetInfo}, std::pair{"list_profiles", T::ListProfiles},
        std::pair{"reset_all", T::ResetAll}})
    v.push_back({name, false, type, {}, "{}", true});
  v.push_back({"get_map default", false, T::GetMap, proto::encode_get_map(def), jtarget(def),
               proto::decode_get_map(proto::encode_get_map(def)) == def});
  v.push_back({"get_map profile", false, T::GetMap, proto::encode_get_map(xbox), jtarget(xbox),
               proto::decode_get_map(proto::encode_get_map(xbox)) == xbox});
  {
    const auto p = proto::encode_set_map(xbox, map);
    const auto d = proto::decode_set_map(p);
    v.push_back({"set_map v1", false, T::SetMap, p,
                 "{\"target\":" + jtarget(xbox) + ",\"map\":" + jmap(map) + "}",
                 d && d->target == xbox && d->map == map && !d->rumble});
  }
  {
    const auto p = proto::encode_set_map(by_name, empty_map, rumble);
    const auto d = proto::decode_set_map(p);
    v.push_back({"set_map with rumble", false, T::SetMap, p,
                 "{\"target\":" + jtarget(by_name) + ",\"map\":" + jmap(empty_map) +
                     ",\"rumble\":" + jrumble(rumble) + "}",
                 d && d->target == by_name && d->map == empty_map && d->rumble == rumble});
  }
  {
    const auto p = proto::encode_erase_profile(xbox.vid, xbox.pid, xbox.name);
    v.push_back({"erase_profile", false, T::EraseProfile, p,
                 "{\"vid\":" + jnum(xbox.vid) + ",\"pid\":" + jnum(xbox.pid) +
                     ",\"name\":" + jstr(xbox.name) + "}",
                 proto::decode_erase_profile(p) == xbox});
  }
  for (const auto &[name, enable, period] : {std::tuple{"set_stream on", true, uint16_t{20}},
                                             std::tuple{"set_stream off", false, uint16_t{0}}}) {
    const auto p = proto::encode_set_stream(enable, period);
    const auto d = proto::decode_set_stream(p);
    v.push_back({name, false, T::SetStream, p,
                 "{\"enable\":" + jbool(enable) + ",\"periodMs\":" + jnum(period) + "}",
                 d && d->enable == enable && d->period_ms == period});
  }
  for (const auto &[name, o] :
       {std::pair{"test_rumble", rumble}, std::pair{"test_rumble reserved flags", reserved_bits}}) {
    const auto p = proto::encode_test_rumble(o);
    v.push_back({name, false, T::TestRumble, p, jrumble(o), proto::decode_test_rumble(p) == o});
  }

  // device -> host
  {
    const proto::Info info{.button_count = 17,
                           .axis_count = 6,
                           .max_rules = 32,
                           .max_profiles = 8,
                           .profile_count = 0};
    const auto p = proto::encode_info(info);
    v.push_back({"info, nothing connected", true, T::Info, p,
                 "{\"buttonCount\":17,\"axisCount\":6,\"maxRules\":32,\"maxProfiles\":8,"
                 "\"profileCount\":0,\"controller\":null}",
                 proto::decode_info(p) == info});
  }
  {
    const proto::Info info{
        .button_count = 17,
        .axis_count = 6,
        .max_rules = 32,
        .max_profiles = 8,
        .profile_count = 3,
        .rumble_options = true,
        .test_rumble = true,
        .controller = proto::Controller{
            .vid = xbox.vid, .pid = xbox.pid, .name = xbox.name, .has_profile = true}};
    const auto p = proto::encode_info(info);
    v.push_back({"info, controller and rumble", true, T::Info, p,
                 "{\"buttonCount\":17,\"axisCount\":6,\"maxRules\":32,\"maxProfiles\":8,"
                 "\"profileCount\":3,\"controller\":{\"vid\":" +
                     jnum(xbox.vid) + ",\"pid\":" + jnum(xbox.pid) +
                     ",\"name\":" + jstr(xbox.name) +
                     ",\"hasProfile\":true},\"rumbleOptions\":true,\"testRumble\":true}",
                 proto::decode_info(p) == info});
  }
  {
    const auto p = proto::encode_map_reply(xbox, true, map);
    const auto d = proto::decode_map_reply(p);
    v.push_back({"map, stored profile", true, T::Map, p,
                 "{\"target\":" + jtarget(xbox) + ",\"exists\":true,\"map\":" + jmap(map) + "}",
                 d && d->target == xbox && d->exists && d->map == map && !d->rumble});
  }
  {
    const auto p = proto::encode_map_reply(by_name, false, empty_map, RumbleOptions{});
    const auto d = proto::decode_map_reply(p);
    v.push_back({"map, missing profile with rumble", true, T::Map, p,
                 "{\"target\":" + jtarget(by_name) + ",\"exists\":false,\"map\":" +
                     jmap(empty_map) + ",\"rumble\":" + jrumble(RumbleOptions{}) + "}",
                 d && d->target == by_name && !d->exists && d->map == empty_map &&
                     d->rumble == RumbleOptions{}});
  }
  {
    const auto p = proto::encode_map_reply(def, true, map, rumble);
    const auto d = proto::decode_map_reply(p);
    v.push_back({"map, default map", true, T::Map, p,
                 "{\"target\":" + jtarget(def) + ",\"exists\":true,\"map\":" + jmap(map) +
                     ",\"rumble\":" + jrumble(rumble) + "}",
                 d && d->target == def && d->exists && d->map == map && d->rumble == rumble});
  }
  v.push_back({"ok", true, T::Ok, proto::encode_ok(static_cast<uint8_t>(T::SetMap)),
               "{\"requestType\":3}", true});
  v.push_back({"error", true, T::Error,
               proto::encode_error(static_cast<uint8_t>(T::SetMap), 7, "too many rules"),
               "{\"requestType\":3,\"code\":7,\"message\":\"too many rules\"}", true});
  v.push_back(
      {"profiles, none", true, T::Profiles, proto::encode_profiles({}), "[]",
       proto::decode_profiles(proto::encode_profiles({})) == std::vector<proto::ProfileSummary>{}});
  {
    const std::vector<proto::ProfileSummary> list{{xbox.vid, xbox.pid, xbox.name, 4},
                                                  {0, 0, by_name.name, 0}};
    const auto p = proto::encode_profiles(list);
    v.push_back({"profiles", true, T::Profiles, p,
                 "[{\"vid\":" + jnum(xbox.vid) + ",\"pid\":" + jnum(xbox.pid) +
                     ",\"name\":" + jstr(xbox.name) +
                     ",\"ruleCount\":4},{\"vid\":0,\"pid\":0,\"name\":" + jstr(by_name.name) +
                     ",\"ruleCount\":0}]",
                 proto::decode_profiles(p) == list});
  }
  {
    proto::Input in{.connected = true, .changed = true};
    in.raw.buttons = 0x0001'0005;
    in.raw.axes = {-32767, 32767, 0, 1, -1, 16384};
    in.mapped.buttons = 0x0000'0002;
    in.mapped.axes = {0, 0, -32767, 32767, 0, 0};
    const auto p = proto::encode_input(in);
    const auto d = proto::decode_input(p);
    v.push_back({"input", true, T::Input, p,
                 "{\"connected\":true,\"changed\":true,\"raw\":" + jstate(in.raw) +
                     ",\"mapped\":" + jstate(in.mapped) + "}",
                 d && d->connected && d->changed && d->raw == in.raw && d->mapped == in.mapped});
  }
  {
    const proto::Input in{};
    const auto p = proto::encode_input(in);
    v.push_back({"input, disconnected", true, T::Input, p,
                 "{\"connected\":false,\"changed\":false,\"raw\":" + jstate(in.raw) +
                     ",\"mapped\":" + jstate(in.mapped) + "}",
                 proto::decode_input(p).has_value()});
  }
  return v;
}

// name \t h2d|d2h \t type (hex) \t payload (hex) \t value (JSON)
std::string vector_line(const Vector &v) {
  char type[3];
  std::snprintf(type, sizeof(type), "%02x", static_cast<unsigned>(v.type));
  return v.name + "\t" + (v.d2h ? "d2h" : "h2d") + "\t" + type + "\t" + hex(v.payload) + "\t" +
         v.json;
}
} // namespace

TEST_CASE("every vector decodes back to the value it encodes") {
  for (const auto &v : vectors()) {
    CAPTURE(v.name);
    CHECK(v.round_trips);
  }
}

TEST_CASE("the vectors cover every message type") {
  const auto all = vectors();
  for (const auto t :
       {proto::Type::GetInfo, proto::Type::GetMap, proto::Type::SetMap, proto::Type::EraseProfile,
        proto::Type::ListProfiles, proto::Type::SetStream, proto::Type::ResetAll,
        proto::Type::TestRumble, proto::Type::Info, proto::Type::Map, proto::Type::Ok,
        proto::Type::Error, proto::Type::Profiles, proto::Type::Input}) {
    CAPTURE(static_cast<int>(t));
    CHECK(std::ranges::any_of(all, [t](const Vector &v) { return v.type == t; }));
  }
}

TEST_CASE("the committed vectors file matches this codec") {
  std::ifstream in(kVectorsFile);
  REQUIRE_MESSAGE(in.good(), "run from components/gamepad_map/test (ctest does)");
  std::vector<std::string> lines;
  for (std::string line; std::getline(in, line);)
    if (!line.empty() && line[0] != '#')
      lines.push_back(line);
  const auto all = vectors();
  REQUIRE(lines.size() == all.size());
  for (size_t i = 0; i < all.size(); i++) {
    CAPTURE(all[i].name);
    CHECK(lines[i] == vector_line(all[i]));
  }
}

TEST_CASE("generate the vectors file" * doctest::skip()) {
  std::ofstream out(kVectorsFile);
  REQUIRE(out.good());
  out << "# espp.gamepad_map v1 golden vectors, written by gamepad_map_protocol_host_test\n"
         "# (\"generate the vectors file\"); edit the catalogue there, not this file. The C++\n"
         "# test checks this file matches the codec; the web console's node test decodes each\n"
         "# d2h payload to its JSON and encodes each h2d JSON to its payload.\n"
         "# name\tdirection\ttype\tpayload\tvalue (JSON)\n";
  for (const auto &v : vectors())
    out << vector_line(v) << "\n";
}
