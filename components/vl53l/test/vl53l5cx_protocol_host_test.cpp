// Host-buildable unit tests for the VL53L5CX console wire protocol
// (include/vl53l5cx_protocol.hpp -- standard library only). From the repository root:
//   ./run_host_tests.sh vl53l5cx_protocol_host_test

#include <cstdio>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include <doctest/doctest.h>

#include "golden_vectors.hpp"
#include "vl53l5cx_protocol.hpp"

namespace proto = espp::vl53l5cx_protocol;

TEST_CASE("direction convention") {
  CHECK(!proto::is_reply(static_cast<uint8_t>(proto::Request::GetStatus)));
  CHECK(!proto::is_reply(static_cast<uint8_t>(proto::Request::SetI2cAddress)));
  CHECK(proto::is_reply(static_cast<uint8_t>(proto::Reply::Status)));
  CHECK(proto::is_reply(static_cast<uint8_t>(proto::Reply::Frame)));
  static_assert(proto::kModuleId == 10, "10 is the published default the console falls back to");
  static_assert(std::string_view(proto::kProtocol) == "espp.vl53l5cx",
                "the VL53L5CX console web app locates the module by this protocol id");
  static_assert(proto::kProtocolVersion == 1);
}

TEST_CASE("request payloads") {
  CHECK(!proto::ByteArg::parse({}).has_value());
  const uint8_t one[] = {64};
  CHECK(proto::ByteArg::parse(one)->value == 64);
  CHECK(proto::ByteArg{16}.serialize() == std::vector<uint8_t>{16});

  const proto::SetIntegrationTime t{0x01020304};
  const auto tb = t.serialize();
  CHECK(tb.size() == proto::SetIntegrationTime::kSize);
  CHECK((tb == std::vector<uint8_t>{0x04, 0x03, 0x02, 0x01})); // little-endian
  CHECK(proto::SetIntegrationTime::parse(tb)->time_ms == 0x01020304);
  CHECK(!proto::SetIntegrationTime::parse(std::span<const uint8_t>(tb).first(3)).has_value());

  const proto::EnableMotionIndicator m{400, 1500};
  const auto mb = m.serialize();
  CHECK(mb.size() == proto::EnableMotionIndicator::kSize);
  const auto mr = proto::EnableMotionIndicator::parse(mb);
  CHECK((mr && mr->min_mm == 400 && mr->max_mm == 1500));

  const proto::SetFrameStream s{true, 3};
  const auto sb = s.serialize();
  CHECK(sb.size() == proto::SetFrameStream::kSize);
  CHECK((proto::SetFrameStream::parse(sb)->enabled &&
         proto::SetFrameStream::parse(sb)->divider == 3));
  CHECK(!proto::SetFrameStream::parse(std::span<const uint8_t>(sb).first(1)).has_value());
}

TEST_CASE("STATUS round trip + exact size + flag bits") {
  proto::Status s;
  s.initialized = true;
  s.ranging = true;
  s.motion_enabled = false;
  s.stream_enabled = true;
  s.variant = 1;
  s.address = 0x2A;
  s.zones = 64;
  s.frequency_hz = 15;
  s.integration_ms = 20;
  s.sharpener = 7;
  s.target_order = 1;
  s.ranging_mode = 1;
  s.power_mode = 1;
  s.motion_min_mm = 400;
  s.motion_max_mm = 1500;
  s.frame_count = 123456;
  s.frame_rate_chz = 1498;
  s.stream_divider = 2;
  const auto b = s.serialize();
  CHECK(b.size() == proto::Status::kSize);
  CHECK(b[0] == (proto::Status::kFlagInitialized | proto::Status::kFlagRanging |
                 proto::Status::kFlagStreamEnabled));
  const auto r = proto::Status::parse(b);
  CHECK((r && *r == s));
  CHECK(!proto::Status::parse(std::span<const uint8_t>(b).first(proto::Status::kSize - 1))
             .has_value());
}

TEST_CASE("FRAME: 4x4 without motion, 8x8 with motion, truncation") {
  proto::Frame f;
  f.sequence = 42;
  f.timestamp_ms = 1000;
  f.zones = 16;
  for (size_t i = 0; i < 16; i++) {
    f.zone[i] = proto::Zone{.distance_mm = static_cast<int16_t>(100 * i),
                            .status = static_cast<uint8_t>(i == 3 ? 255 : 5),
                            .nb_targets = 1,
                            .reflectance_pct = static_cast<uint8_t>(i),
                            .sigma_mm = static_cast<uint16_t>(2 + i),
                            .signal_kcps = static_cast<uint32_t>(1000 + i),
                            .ambient_kcps = static_cast<uint32_t>(10 + i),
                            .spads = static_cast<uint32_t>(256 + i)};
  }
  const auto b = f.serialize();
  CHECK(b.size() == proto::Frame::kHeaderSize + 16 * proto::Zone::kSize);
  CHECK((b[8] == 16 && b[9] == 0));
  const auto r = proto::Frame::parse(b);
  CHECK(
      (r && r->sequence == 42 && r->timestamp_ms == 1000 && r->zones == 16 && !r->motion_present));
  CHECK((r && r->width() == 4));
  bool zones_equal = r.has_value();
  for (size_t i = 0; zones_equal && i < 16; i++)
    zones_equal = r->zone[i] == f.zone[i];
  CHECK(zones_equal);
  CHECK(!proto::Frame::parse(std::span<const uint8_t>(b).first(b.size() - 1)).has_value());

  proto::Frame g = f;
  g.zones = 64;
  g.motion_present = true;
  g.motion.global_indicator_1 = 7;
  g.motion.nb_of_aggregates = 16;
  g.motion.motion[9] = 180;
  const auto gb = g.serialize();
  CHECK(gb.size() == proto::Frame::kMaxSize);
  CHECK(gb.size() == 1366);
  const auto gr = proto::Frame::parse(gb);
  CHECK(
      (gr && gr->zones == 64 && gr->width() == 8 && gr->motion_present && gr->motion == g.motion));
  // a bad zone count is rejected
  std::vector<uint8_t> bad = gb;
  bad[8] = 32;
  CHECK(!proto::Frame::parse(bad).has_value());
}

TEST_CASE("OK / ERROR payloads") {
  {
    CHECK((proto::make_ok_payload(0x19) == std::vector<uint8_t>{0x19}));
    const auto e = proto::make_error_payload(0x11, 16, "busy");
    const auto r = proto::parse_error_payload(e);
    CHECK((r && r->request_type == 0x11 && r->code == 16 && r->message == "busy"));
    CHECK(!proto::parse_error_payload(std::span<const uint8_t>(e).first(4)).has_value());
  }
}

// ---- golden vectors shared with the VL53L5CX console ---------------------------
// vl53l5cx_vectors.txt (next to this file) holds every message, as payload bytes
// and as the console's JS codec represents it (JSON);
// components/vl53l/web/test/vl53l5cx_codec_test.js checks the console against
// it. Regenerate after a deliberate protocol change, from components/vl53l/test:
//   vl53l5cx_protocol_host_test --no-skip -tc="generate the vectors file"
namespace {
using espp::test::GoldenVector;
using espp::test::json_bool;
using espp::test::json_num;
using espp::test::json_str;
using Req = proto::Request;
using Rep = proto::Reply;

constexpr const char *kVectorsFile = "vl53l5cx_vectors.txt";

GoldenVector req(const std::string &name, Req type, std::vector<uint8_t> payload,
                 std::string json) {
  return {name, false, static_cast<uint8_t>(type), std::move(payload), std::move(json)};
}
GoldenVector rep(const std::string &name, Rep type, std::vector<uint8_t> payload,
                 std::string json) {
  return {name, true, static_cast<uint8_t>(type), std::move(payload), std::move(json)};
}

// STATUS as the console reads it (frameRateHz: the centi-Hz value / 100)
std::string status_json(const proto::Status &s) {
  char rate[16];
  std::snprintf(rate, sizeof(rate), "%u.%02u", s.frame_rate_chz / 100u, s.frame_rate_chz % 100u);
  return "{\"initialized\":" + json_bool(s.initialized) + ",\"ranging\":" + json_bool(s.ranging) +
         ",\"motionEnabled\":" + json_bool(s.motion_enabled) +
         ",\"streamEnabled\":" + json_bool(s.stream_enabled) +
         ",\"variant\":" + json_num(s.variant) + ",\"address\":" + json_num(s.address) +
         ",\"zones\":" + json_num(s.zones) + ",\"frequencyHz\":" + json_num(s.frequency_hz) +
         ",\"integrationMs\":" + json_num(s.integration_ms) +
         ",\"sharpener\":" + json_num(s.sharpener) +
         ",\"targetOrder\":" + json_num(s.target_order) +
         ",\"rangingMode\":" + json_num(s.ranging_mode) +
         ",\"powerMode\":" + json_num(s.power_mode) +
         ",\"motionMin\":" + json_num(s.motion_min_mm) +
         ",\"motionMax\":" + json_num(s.motion_max_mm) +
         ",\"frameCount\":" + json_num(s.frame_count) + ",\"frameRateHz\":" + rate +
         ",\"streamDivider\":" + json_num(s.stream_divider) + "}";
}

template <typename F> std::string json_array(size_t n, F value) {
  std::string out = "[";
  for (size_t i = 0; i < n; i++)
    out += std::string(i ? "," : "") + json_num(value(i));
  return out + "]";
}

// FRAME as the console reads it: one array per zone field, the motion block or null
std::string frame_json(const proto::Frame &f) {
  const size_t n = f.zones == 64 ? 64 : 16;
  const auto &z = f.zone;
  std::string motion = "null";
  if (f.motion_present) {
    const auto &m = f.motion;
    motion = "{\"global1\":" + json_num(m.global_indicator_1) +
             ",\"global2\":" + json_num(m.global_indicator_2) +
             ",\"status\":" + json_num(m.status) +
             ",\"detected\":" + json_num(m.nb_of_detected_aggregates) +
             ",\"aggregates\":" + json_num(m.nb_of_aggregates) +
             ",\"motion\":" + json_array(32, [&](size_t i) { return m.motion[i]; }) + "}";
  }
  return "{\"seq\":" + json_num(f.sequence) + ",\"timeMs\":" + json_num(f.timestamp_ms) +
         ",\"zones\":" + json_num(n) + ",\"width\":" + json_num(f.width()) +
         ",\"distance\":" + json_array(n, [&](size_t i) { return z[i].distance_mm; }) +
         ",\"status\":" + json_array(n, [&](size_t i) { return z[i].status; }) +
         ",\"targets\":" + json_array(n, [&](size_t i) { return z[i].nb_targets; }) +
         ",\"reflectance\":" + json_array(n, [&](size_t i) { return z[i].reflectance_pct; }) +
         ",\"sigma\":" + json_array(n, [&](size_t i) { return z[i].sigma_mm; }) +
         ",\"signal\":" + json_array(n, [&](size_t i) { return z[i].signal_kcps; }) +
         ",\"ambient\":" + json_array(n, [&](size_t i) { return z[i].ambient_kcps; }) +
         ",\"spads\":" + json_array(n, [&](size_t i) { return z[i].spads; }) +
         ",\"motion\":" + motion + "}";
}

proto::Frame make_frame(uint8_t zones, bool motion) {
  proto::Frame f;
  f.sequence = 0xFFFF'FFF0u;
  f.timestamp_ms = 123'456;
  f.zones = zones;
  f.motion_present = motion;
  for (size_t i = 0; i < zones; i++) {
    auto &z = f.zone[i];
    z.distance_mm = static_cast<int16_t>(i % 5 == 0 ? -static_cast<int>(i) : 100 * i + 7);
    z.status = i % 3 == 0 ? 255 : 5;
    z.nb_targets = static_cast<uint8_t>(i % 2);
    z.reflectance_pct = static_cast<uint8_t>(i);
    z.sigma_mm = static_cast<uint16_t>(i * 1000);
    z.signal_kcps = 0xFFFF'FFFFu - static_cast<uint32_t>(i);
    z.ambient_kcps = static_cast<uint32_t>(i * 70'000);
    z.spads = static_cast<uint32_t>(i * 13);
  }
  if (motion) {
    f.motion.global_indicator_1 = 0x8000'0001u;
    f.motion.global_indicator_2 = 42;
    f.motion.status = 2;
    f.motion.nb_of_detected_aggregates = 3;
    f.motion.nb_of_aggregates = 16;
    for (size_t i = 0; i < 32; i++)
      f.motion.motion[i] = static_cast<uint32_t>(i * 1'000'003u);
  }
  return f;
}

std::vector<GoldenVector> vl53l5cx_vectors() {
  std::vector<GoldenVector> v;
  for (const auto &[name, type] :
       {std::pair{"get_status", Req::GetStatus}, std::pair{"start_ranging", Req::StartRanging},
        std::pair{"stop_ranging", Req::StopRanging}, std::pair{"initialize", Req::Initialize},
        std::pair{"get_frame", Req::GetFrame}})
    v.push_back(req(name, type, {}, "{}"));
  for (const auto &[name, type, value] :
       {std::tuple{"set_resolution 8x8", Req::SetResolution, uint8_t{64}},
        std::tuple{"set_ranging_frequency", Req::SetRangingFrequency, uint8_t{15}},
        std::tuple{"set_sharpener", Req::SetSharpener, uint8_t{99}},
        std::tuple{"set_target_order", Req::SetTargetOrder, uint8_t{1}},
        std::tuple{"set_ranging_mode", Req::SetRangingMode, uint8_t{3}},
        std::tuple{"set_power_mode", Req::SetPowerMode, uint8_t{0}},
        std::tuple{"set_i2c_address", Req::SetI2cAddress, uint8_t{0x2A}}})
    v.push_back(
        req(name, type, proto::ByteArg{value}.serialize(), "{\"value\":" + json_num(value) + "}"));
  v.push_back(req("set_integration_time", Req::SetIntegrationTime,
                  proto::SetIntegrationTime{1000}.serialize(), "{\"timeMs\":1000}"));
  v.push_back(req("enable_motion_indicator", Req::EnableMotionIndicator,
                  proto::EnableMotionIndicator{400, 4000}.serialize(),
                  "{\"min\":400,\"max\":4000}"));
  for (const auto &[name, enabled, divider] :
       {std::tuple{"set_frame_stream on", true, uint8_t{3}},
        std::tuple{"set_frame_stream off", false, uint8_t{1}}})
    v.push_back(
        req(name, Req::SetFrameStream, proto::SetFrameStream{enabled, divider}.serialize(),
            "{\"enable\":" + json_bool(enabled) + ",\"divider\":" + json_num(divider) + "}"));

  {
    proto::Status s;
    s.initialized = true;
    s.ranging = true;
    s.motion_enabled = true;
    s.stream_enabled = true;
    s.variant = 1;
    s.address = 0x2A;
    s.zones = 64;
    s.frequency_hz = 15;
    s.integration_ms = 1000;
    s.sharpener = 20;
    s.target_order = 1;
    s.ranging_mode = 1;
    s.power_mode = 1;
    s.motion_min_mm = 400;
    s.motion_max_mm = 4000;
    s.frame_count = 0xFFFF'FFFFu;
    s.frame_rate_chz = 1499;
    s.stream_divider = 3;
    v.push_back(rep("status, ranging", Rep::Status, s.serialize(), status_json(s)));
  }
  {
    const proto::Status s{};
    v.push_back(rep("status, defaults", Rep::Status, s.serialize(), status_json(s)));
  }
  {
    const auto f = make_frame(16, false);
    v.push_back(rep("frame 4x4", Rep::Frame, f.serialize(), frame_json(f)));
  }
  {
    const auto f = make_frame(64, true);
    v.push_back(rep("frame 8x8 with motion", Rep::Frame, f.serialize(), frame_json(f)));
  }
  v.push_back(rep("ok", Rep::Ok, proto::make_ok_payload(uint8_t(Req::SetResolution)),
                  "{\"requestType\":17}"));
  v.push_back(rep("error", Rep::Error,
                  proto::make_error_payload(uint8_t(Req::GetFrame), 61, "no frame read yet"),
                  "{\"requestType\":29,\"code\":61,\"message\":\"no frame read yet\"}"));
  return v;
}
} // namespace

TEST_CASE("the vectors decode with the C++ codec") {
  for (const auto &v : vl53l5cx_vectors()) {
    CAPTURE(v.name);
    if (v.type == uint8_t(Rep::Status))
      CHECK(proto::Status::parse(v.payload).has_value());
    if (v.type == uint8_t(Rep::Frame))
      CHECK(proto::Frame::parse(v.payload).has_value());
  }
}

TEST_CASE("the committed vectors file matches this codec") {
  espp::test::check_vectors_file(kVectorsFile, vl53l5cx_vectors());
}

TEST_CASE("generate the vectors file" * doctest::skip()) {
  espp::test::write_vectors_file(
      kVectorsFile,
      "espp VL53L5CX protocol golden vectors, written by vl53l5cx_protocol_host_test\n"
      "(\"generate the vectors file\"); edit the catalogue there, not this file. Checked by\n"
      "that test and by components/vl53l/web/test/vl53l5cx_codec_test.js.",
      vl53l5cx_vectors());
}
