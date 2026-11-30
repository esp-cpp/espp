// Host-buildable unit tests for the MCP266 console wire protocol
// (include/mcp266_protocol.hpp -- standard library only). From the repository root:
//   ./run_host_tests.sh mcp266_protocol_host_test

#include <cstdio>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <doctest/doctest.h>

#include "golden_vectors.hpp"
#include "mcp266_protocol.hpp"

namespace proto = espp::mcp266_protocol;

TEST_CASE("direction convention") {
  CHECK(!proto::is_reply(static_cast<uint8_t>(proto::Request::Start)));
  CHECK(proto::is_reply(static_cast<uint8_t>(proto::Reply::Status)));
  static_assert(proto::kModuleId == 6, "6 is the published default the console falls back to");
  static_assert(std::string_view(proto::kProtocol) == "espp.mcp266",
                "the MCP266 console web app locates the module by this protocol id");
  static_assert(proto::kProtocolVersion == 1);
}

TEST_CASE("axis selector: only 0 / 1 are valid") {
  CHECK((proto::parse_axis(0) == proto::Axis::M1 && proto::parse_axis(1) == proto::Axis::M2));
  CHECK((!proto::parse_axis(2).has_value() && !proto::parse_axis(0xFF).has_value()));
}

TEST_CASE("request payload round trips + exact sizes") {
  {
    const proto::ConfigurePositionLoop c{proto::Axis::M2, -1000, 1000, 42};
    const auto b = c.serialize();
    CHECK(b.size() == proto::ConfigurePositionLoop::kSize);
    const auto r = proto::ConfigurePositionLoop::parse(b);
    CHECK((r && r->axis == proto::Axis::M2 && r->min == -1000 && r->max == 1000 &&
           r->fallback_p == 42));
    CHECK(!proto::ConfigurePositionLoop::parse(std::vector<uint8_t>(b.begin(), b.end() - 1)));
    auto bad_axis = b;
    bad_axis[0] = 7;
    CHECK(!proto::ConfigurePositionLoop::parse(bad_axis)); // never falls through to M1
  }
  {
    const proto::SetPositionLimits l{proto::Axis::M1, -5, 5};
    const auto b = l.serialize();
    CHECK(b.size() == proto::SetPositionLimits::kSize);
    const auto r = proto::SetPositionLimits::parse(b);
    CHECK((r && r->axis == proto::Axis::M1 && r->min == -5 && r->max == 5));
  }
  {
    const proto::MoveToPosition m{proto::Axis::M2, -123456, 5000, 10000, 20000};
    const auto b = m.serialize();
    CHECK(b.size() == proto::MoveToPosition::kSize);
    CHECK((b[0] == 1 && b[1] == 0xC0 && b[2] == 0x1D && b[3] == 0xFE && b[4] == 0xFF)); // LE i32
    const auto r = proto::MoveToPosition::parse(b);
    CHECK((r && r->target == -123456 && r->velocity == 5000 && r->accel == 10000 &&
           r->decel == 20000));
  }
  {
    const auto b = proto::DriveSpeed{proto::Axis::M1, -77}.serialize();
    CHECK(b.size() == proto::DriveSpeed::kSize);
    const auto r = proto::DriveSpeed::parse(b);
    CHECK((r && r->qpps == -77));
    const auto d = proto::DriveDuty{proto::Axis::M2, -32000}.serialize();
    CHECK(d.size() == proto::DriveDuty::kSize);
    const auto rd = proto::DriveDuty::parse(d);
    CHECK((rd && rd->axis == proto::Axis::M2 && rd->duty == -32000));
  }
  {
    const auto b = proto::SetStatusStream{true, 250}.serialize();
    CHECK((b.size() == proto::SetStatusStream::kSize && b[0] == 1 && b[1] == 0xFA && b[2] == 0));
    const auto r = proto::SetStatusStream::parse(b);
    CHECK((r && r->enabled && r->period_ms == 250));
    CHECK(!proto::SetStatusStream::parse(std::vector<uint8_t>{1, 2}));
  }
}

TEST_CASE("STATUS: 25-byte layout round trip") {
  proto::Status s;
  s.m1 = {1000, -20, 0x1237};
  s.m2 = {-1, 3, 0x0040};
  s.battery_decivolts = 245; // 24.5 V
  s.temp_decidegrees = 312;  // 31.2 C
  s.online = true;
  const auto b = s.serialize();
  CHECK((b.size() == proto::Status::kSize && proto::Status::kSize == 25));
  CHECK(b[24] == proto::Status::kFlagOnline);
  CHECK((b[8] == 0x37 && b[9] == 0x12)); // M1 statusword LE at offset 8
  const auto r = proto::Status::parse(b);
  CHECK((r && *r == s));
  CHECK(!proto::Status::parse(std::vector<uint8_t>(b.begin(), b.end() - 1)));
}

TEST_CASE("DEVICE_INFO / OK / ERROR") {
  const proto::DeviceInfo i{0x00020192, "MCP266"};
  const auto b = i.serialize();
  CHECK(b.size() == 4 + 6);
  const auto r = proto::DeviceInfo::parse(b);
  CHECK((r && *r == i));
  CHECK(!proto::DeviceInfo::parse(std::vector<uint8_t>{1, 2, 3}));

  CHECK(proto::make_ok_payload(0x65) == std::vector<uint8_t>{0x65});
  const auto e = proto::make_error_payload(0x63, 22, "configure failed: Invalid argument");
  const auto pe = proto::parse_error_payload(e);
  CHECK((pe && pe->request_type == 0x63 && pe->code == 22 &&
         pe->message == "configure failed: Invalid argument"));
  CHECK(!proto::parse_error_payload(std::vector<uint8_t>{0x63, 1, 2}));
}

// ---- golden vectors shared with the MCP266 console ---------------------------
// mcp266_vectors.txt (next to this file) holds every message, as payload bytes
// and as the console's JS codec represents it (JSON);
// components/mcp266/web/test/mcp266_codec_test.js checks the console against
// it. Regenerate after a deliberate protocol change, from components/mcp266/test:
//   mcp266_protocol_host_test --no-skip -tc="generate the vectors file"
namespace {
using espp::test::GoldenVector;
using espp::test::json_num;
using espp::test::json_str;
using Req = proto::Request;
using Rep = proto::Reply;
using proto::Axis;

constexpr const char *kVectorsFile = "mcp266_vectors.txt";

GoldenVector req(const std::string &name, Req type, std::vector<uint8_t> payload,
                 std::string json) {
  return {name, false, static_cast<uint8_t>(type), std::move(payload), std::move(json)};
}
GoldenVector rep(const std::string &name, Rep type, std::vector<uint8_t> payload,
                 std::string json) {
  return {name, true, static_cast<uint8_t>(type), std::move(payload), std::move(json)};
}
std::string axis_json(const proto::AxisStatus &a) {
  return "{\"position\":" + json_num(a.position) + ",\"velocity\":" + json_num(a.velocity) +
         ",\"statusword\":" + json_num(a.statusword) + "}";
}

std::vector<GoldenVector> mcp266_vectors() {
  std::vector<GoldenVector> v;
  for (const auto &[name, type] :
       {std::pair{"start", Req::Start}, std::pair{"reset_faults", Req::ResetFaults},
        std::pair{"reset_estop", Req::ResetEstop}, std::pair{"get_status", Req::GetStatus},
        std::pair{"get_device_info", Req::GetDeviceInfo}})
    v.push_back(req(name, type, {}, "{}"));
  {
    const proto::ConfigurePositionLoop r{Axis::M2, -100'000, 2'000'000'000, 1500};
    v.push_back(req("configure_position_loop", Req::ConfigurePositionLoop, r.serialize(),
                    "{\"axis\":1,\"min\":-100000,\"max\":2000000000,\"fallbackP\":1500}"));
  }
  {
    const proto::SetPositionLimits r{Axis::M1, -2'147'483'647 - 1, 2'147'483'647};
    v.push_back(req("set_position_limits", Req::SetPositionLimits, r.serialize(),
                    "{\"axis\":0,\"min\":-2147483648,\"max\":2147483647}"));
  }
  {
    const proto::MoveToPosition r{Axis::M2, -12'345, 4'000'000'000u, 50'000, 1};
    v.push_back(
        req("move_to_position", Req::MoveToPosition, r.serialize(),
            "{\"axis\":1,\"target\":-12345,\"velocity\":4000000000,\"accel\":50000,\"decel\":1}"));
  }
  {
    const proto::DriveSpeed r{Axis::M1, -3000};
    v.push_back(req("drive_speed", Req::DriveSpeed, r.serialize(), "{\"axis\":0,\"qpps\":-3000}"));
  }
  {
    const proto::DriveDuty r{Axis::M2, -32767};
    v.push_back(req("drive_duty", Req::DriveDuty, r.serialize(), "{\"axis\":1,\"duty\":-32767}"));
  }
  for (const auto &[name, enabled, period] :
       {std::tuple{"set_status_stream on", true, uint16_t{250}},
        std::tuple{"set_status_stream off", false, uint16_t{250}}}) {
    const proto::SetStatusStream r{enabled, period};
    v.push_back(req(name, Req::SetStatusStream, r.serialize(),
                    "{\"enable\":" + espp::test::json_bool(enabled) +
                        ",\"periodMs\":" + json_num(period) + "}"));
  }

  {
    proto::Status s;
    s.m1 = {123'456, -789, 0x0637};
    s.m2 = {-2'147'483'647 - 1, 2'147'483'647, 0xFFFF};
    s.battery_decivolts = 243;
    s.temp_decidegrees = 315;
    s.online = true;
    v.push_back(rep("status", Rep::Status, s.serialize(),
                    "{\"m1\":" + axis_json(s.m1) + ",\"m2\":" + axis_json(s.m2) +
                        ",\"batteryDecivolts\":243,\"tempDecidegrees\":315,\"online\":true}"));
  }
  {
    const proto::Status s{};
    v.push_back(rep("status, offline", Rep::Status, s.serialize(),
                    "{\"m1\":" + axis_json(s.m1) + ",\"m2\":" + axis_json(s.m2) +
                        ",\"batteryDecivolts\":0,\"tempDecidegrees\":0,\"online\":false}"));
  }
  v.push_back(rep("ok", Rep::Ok, proto::make_ok_payload(uint8_t(Req::MoveToPosition)),
                  "{\"requestType\":101}"));
  v.push_back(
      rep("error", Rep::Error,
          proto::make_error_payload(uint8_t(Req::ResetEstop), 0x0800'0000, "e-stop \"latched\""),
          "{\"requestType\":98,\"code\":134217728,\"message\":\"e-stop \\\"latched\\\"\"}"));
  {
    const proto::DeviceInfo d{0x0002'0192, "MCP266 Dual 60A"};
    v.push_back(
        rep("device_info", Rep::DeviceInfo, d.serialize(),
            "{\"deviceType\":" + json_num(d.device_type) + ",\"name\":" + json_str(d.name) + "}"));
  }
  return v;
}
} // namespace

TEST_CASE("the vectors decode with the C++ codec") {
  for (const auto &v : mcp266_vectors()) {
    CAPTURE(v.name);
    switch (v.type) {
    case uint8_t(Rep::Status):
      CHECK(proto::Status::parse(v.payload).has_value());
      break;
    case uint8_t(Rep::Error):
      CHECK(proto::parse_error_payload(v.payload).has_value());
      break;
    case uint8_t(Rep::DeviceInfo):
      CHECK(proto::DeviceInfo::parse(v.payload).has_value());
      break;
    case uint8_t(Req::MoveToPosition):
      CHECK(proto::MoveToPosition::parse(v.payload).has_value());
      break;
    default:
      break;
    }
  }
}

TEST_CASE("the committed vectors file matches this codec") {
  espp::test::check_vectors_file(kVectorsFile, mcp266_vectors());
}

TEST_CASE("generate the vectors file" * doctest::skip()) {
  espp::test::write_vectors_file(
      kVectorsFile,
      "espp MCP266 protocol golden vectors, written by mcp266_protocol_host_test (\"generate\n"
      "the vectors file\"); edit the catalogue there, not this file. Checked by that test and\n"
      "by components/mcp266/web/test/mcp266_codec_test.js.",
      mcp266_vectors());
}
