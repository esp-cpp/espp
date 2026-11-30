// Host-buildable unit tests for the espp OTA stream protocol helpers. The raw
// frame codec (magic/flags/module/type/len/crc, StreamParser resync, ...) is
// tested by components/stream_frame/test; this file exercises the OTA-specific
// make_*/parse_* helpers layered on top. From the repository root:
//   ./run_host_tests.sh ota_protocol_host_test
//
// No ESP-IDF headers required.

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <span>
#include <string>
#include <vector>

#include <doctest/doctest.h>

#include "detail/ota_stream_protocol.hpp"
#include "golden_vectors.hpp"

namespace ota = espp::detail::ota_stream;
using ota::MessageType;

// Parse a single OTA frame out of an encoded buffer.
static bool parse_one(const std::vector<uint8_t> &encoded, ota::Frame &out) {
  ota::StreamParser parser;
  auto frames = parser.feed(encoded);
  if (frames.size() != 1)
    return false;
  out = frames[0];
  return true;
}

TEST_CASE("requests are module0 requests") {
  struct Case {
    std::vector<uint8_t> frame;
    MessageType type;
  };
  const uint8_t img[] = {0xE9, 0x06, 0x02};
  const Case cases[] = {
      {ota::make_begin(1234567u), MessageType::Begin},
      {ota::make_data(img), MessageType::Data},
      {ota::make_finish(), MessageType::Finish},
      {ota::make_abort(), MessageType::Abort},
      {ota::make_get_status(), MessageType::GetStatus},
      {ota::make_mark_valid(), MessageType::MarkValid},
      {ota::make_mark_invalid(), MessageType::MarkInvalid},
  };
  for (const auto &c : cases) {
    ota::Frame f{};
    CHECK(parse_one(c.frame, f));
    CHECK(f.module == ota::kModule);
    CHECK(f.type == static_cast<uint8_t>(c.type));
    CHECK(!f.is_reply()); // requests are host -> device
  }
  // BEGIN payload round-trips as a u32 image size.
  ota::Frame begin{};
  CHECK(parse_one(ota::make_begin(1234567u), begin));
  CHECK(ota::parse_u32_payload(begin).value_or(0) == 1234567u);
  // DATA payload is the raw image bytes.
  ota::Frame data{};
  CHECK(parse_one(ota::make_data(img), data));
  CHECK((data.payload.size() == sizeof(img) &&
         std::memcmp(data.payload.data(), img, sizeof(img)) == 0));
}

TEST_CASE("replies carry reply flag") {
  ota::Frame ok{}, err{}, prog{};
  CHECK(parse_one(ota::make_ok(6u), ok));
  CHECK((ok.module == ota::kModule && ok.type == static_cast<uint8_t>(MessageType::Ok)));
  CHECK(ok.is_reply()); // replies are device -> host
  CHECK(ota::parse_u32_payload(ok).value_or(0) == 6u);

  CHECK(parse_one(ota::make_error(5u, "flash write failed"), err));
  CHECK((err.is_reply() && err.type == static_cast<uint8_t>(MessageType::Error)));
  const auto info = ota::parse_error(err);
  CHECK(info.has_value());
  if (info.has_value()) {
    CHECK(info->code == 5u);
    CHECK(info->message == "flash write failed");
  }

  CHECK(parse_one(ota::make_progress(4096u, 8192u), prog));
  CHECK((prog.is_reply() && prog.type == static_cast<uint8_t>(MessageType::Progress)));
  const auto p = ota::parse_progress(prog);
  CHECK(p.has_value());
  if (p.has_value()) {
    CHECK((p->written == 4096u && p->total == 8192u));
  }
}

TEST_CASE("status reply") {
  // Full STATUS: both flags set + version + project round-trip.
  ota::Frame s{};
  CHECK(parse_one(ota::make_status(ota::kStatusPendingVerify | ota::kStatusRollbackSupported,
                                   "v1.2.3", "ota_example"),
                  s));
  CHECK((s.is_reply() && s.type == static_cast<uint8_t>(MessageType::Status)));
  auto info = ota::parse_status(s);
  CHECK(info.has_value());
  if (info.has_value()) {
    CHECK(info->pending_verify());
    CHECK(info->rollback_supported());
    CHECK(info->version == "v1.2.3");
    CHECK(info->project_name == "ota_example");
  }

  // Flags-only STATUS (older device: no strings) still parses; strings empty.
  ota::Frame s2{};
  CHECK(parse_one(ota::make_status(0), s2));
  auto info2 = ota::parse_status(s2);
  CHECK(info2.has_value());
  if (info2.has_value()) {
    CHECK(!info2->pending_verify());
    CHECK(!info2->rollback_supported());
    CHECK((info2->version.empty() && info2->project_name.empty()));
  }

  // Only the rollback-supported flag set (a confirmed image on a rollback build).
  ota::Frame s3{};
  CHECK(parse_one(ota::make_status(ota::kStatusRollbackSupported, "v2", "p"), s3));
  auto info3 = ota::parse_status(s3);
  CHECK(info3.has_value());
  if (info3.has_value()) {
    CHECK((!info3->pending_verify() && info3->rollback_supported()));
  }
}

TEST_CASE("malformed status payloads") {
  // Empty payload -> nullopt (no flags byte).
  ota::Frame empty{};
  CHECK(!ota::parse_status(empty).has_value());

  // Flags byte only -> valid, empty strings.
  ota::Frame flags_only{};
  flags_only.payload = {ota::kStatusPendingVerify};
  auto a = ota::parse_status(flags_only);
  CHECK(a.has_value());
  if (a.has_value()) {
    CHECK((a->pending_verify() && a->version.empty() && a->project_name.empty()));
  }

  // Truncated version string (declares len 5, only 2 bytes present): clamp, don't
  // over-read, and leave the project empty.
  ota::Frame trunc{};
  trunc.payload = {0x02 /*flags*/, 0x05 /*version len*/, 'v', '2'};
  auto b = ota::parse_status(trunc);
  CHECK(b.has_value());
  if (b.has_value()) {
    CHECK(b->rollback_supported());
    CHECK(b->version == "v2"); // clamped to the available bytes
    CHECK(b->project_name.empty());
  }

  // Version present, project length declared but zero bytes follow.
  ota::Frame missing_proj{};
  missing_proj.payload = {0x00, 0x01, 'x', 0x04 /*project len, no bytes*/};
  auto c = ota::parse_status(missing_proj);
  CHECK(c.has_value());
  if (c.has_value()) {
    CHECK((c->version == "x" && c->project_name.empty()));
  }
}

TEST_CASE("malformed reply payloads") {
  ota::Frame f{};
  f.payload = {0x01, 0x02};
  CHECK(!ota::parse_u32_payload(f).has_value()); // needs exactly 4 bytes
  ota::Frame e{};
  e.payload = {0x01, 0x02, 0x03};
  CHECK(!ota::parse_error(e).has_value()); // needs >= 4 bytes
  ota::Frame p{};
  p.payload = {0x01, 0x02, 0x03, 0x04};
  CHECK(!ota::parse_progress(p).has_value()); // needs exactly 8 bytes
  // An ERROR with just a code (no message) is valid.
  ota::Frame e2{};
  e2.payload = {0x05, 0x00, 0x00, 0x00};
  const auto info = ota::parse_error(e2);
  CHECK(info.has_value());
  if (info.has_value()) {
    CHECK((info->code == 5u && info->message.empty()));
  }
}

// Every builder takes an optional module id (default kModule) so a device that
// serves OTA on another dispatcher id (OtaService::Config::module) stamps its
// replies -- and a host driving it stamps its requests -- on that id.
TEST_CASE("builders take a module id") {
  constexpr uint8_t kOther = 0x20;
  const uint8_t img[] = {0xE9};
  const std::vector<uint8_t> frames[] = {
      ota::make_begin(1u, kOther),
      ota::make_data(img, kOther),
      ota::make_finish(kOther),
      ota::make_abort(kOther),
      ota::make_get_status(kOther),
      ota::make_mark_valid(kOther),
      ota::make_mark_invalid(kOther),
      ota::make_ok(1u, kOther),
      ota::make_error(1u, "e", kOther),
      ota::make_progress(1u, 2u, kOther),
      ota::make_status(0, "v", "p", kOther),
  };
  for (const auto &encoded : frames) {
    ota::Frame f{};
    CHECK(parse_one(encoded, f));
    CHECK(f.module == kOther);
  }
  // The default is unchanged (0 is what the console / CLI fall back to when a
  // device does not answer discovery; otherwise they locate OTA by protocol id).
  ota::Frame d{};
  CHECK(parse_one(ota::make_ok(1u), d));
  CHECK((d.module == ota::kModule && ota::kModule == 0));
}

// ---- golden vectors shared with the OTA console ---------------------------------
// ota_vectors.txt (next to this file) holds every OTA message, as payload bytes
// and as the console's JS codec represents it (JSON);
// components/ota/web/test/ota_codec_test.js checks the console against it.
// Regenerate after a deliberate protocol change, from components/ota/test:
//   ota_protocol_host_test --no-skip -tc="generate the vectors file"
namespace {
using espp::test::GoldenVector;
using espp::test::json_num;
using espp::test::json_str;

constexpr const char *kVectorsFile = "ota_vectors.txt";

// The payload of the one frame a make_*() builder produced.
std::vector<uint8_t> payload_of(const std::vector<uint8_t> &encoded) {
  ota::Frame f;
  REQUIRE(parse_one(encoded, f));
  return f.payload;
}
GoldenVector vec(const std::string &name, MessageType type, std::vector<uint8_t> payload,
                 std::string json) {
  return {name, ota::is_reply(type), static_cast<uint8_t>(type), std::move(payload),
          std::move(json)};
}
// STATUS as the console reads it (flags and the two strings), from parse_status()
GoldenVector status_vec(const std::string &name, std::vector<uint8_t> payload) {
  ota::Frame f;
  f.payload = payload;
  const auto st = ota::parse_status(f);
  REQUIRE(st.has_value());
  return vec(name, MessageType::Status, std::move(payload),
             "{\"flags\":" + json_num(st->flags) + ",\"version\":" + json_str(st->version) +
                 ",\"project\":" + json_str(st->project_name) + "}");
}

std::vector<GoldenVector> ota_vectors() {
  using M = MessageType;
  std::vector<GoldenVector> v;
  for (const auto &[name, size] :
       {std::pair{"begin", uint32_t{1'234'567}}, std::pair{"begin, size unknown", uint32_t{0}},
        std::pair{"begin, largest", uint32_t{0xFFFF'FFFF}}})
    v.push_back(vec(name, M::Begin, payload_of(ota::make_begin(size)),
                    "{\"imageSize\":" + json_num(size) + "}"));
  {
    const std::vector<uint8_t> chunk{0xE9, 0x03, 0x02, 0x20, 'T', 'O', 0x00, 0xFF};
    v.push_back(vec("data", M::Data, payload_of(ota::make_data(chunk)),
                    "{\"data\":\"" + espp::test::to_hex(chunk) + "\"}"));
  }
  v.push_back(vec("finish", M::Finish, payload_of(ota::make_finish()), "{}"));
  v.push_back(vec("abort", M::Abort, payload_of(ota::make_abort()), "{}"));
  v.push_back(vec("get_status", M::GetStatus, payload_of(ota::make_get_status()), "{}"));
  v.push_back(vec("mark_valid", M::MarkValid, payload_of(ota::make_mark_valid()), "{}"));
  v.push_back(vec("mark_invalid", M::MarkInvalid, payload_of(ota::make_mark_invalid()), "{}"));

  v.push_back(vec("ok", M::Ok, payload_of(ota::make_ok(4096)), "4096"));
  v.push_back(vec("ok, nothing received", M::Ok, payload_of(ota::make_ok(0)), "0"));
  v.push_back(vec("error", M::Error, payload_of(ota::make_error(28, "image too large \"app\"")),
                  "{\"code\":28,\"message\":\"image too large \\\"app\\\"\"}"));
  v.push_back(vec("error, no message", M::Error, payload_of(ota::make_error(5, "")),
                  "{\"code\":5,\"message\":\"\"}"));
  v.push_back(vec("progress", M::Progress, payload_of(ota::make_progress(65536, 1'234'567)),
                  "{\"written\":65536,\"total\":1234567}"));
  v.push_back(vec("progress, total unknown", M::Progress,
                  payload_of(ota::make_progress(0xFFFF'FFFF, 0)),
                  "{\"written\":4294967295,\"total\":0}"));
  v.push_back(status_vec("status", payload_of(ota::make_status(ota::kStatusPendingVerify |
                                                                   ota::kStatusRollbackSupported,
                                                               "1.4.0", "ota_example"))));
  v.push_back(status_vec("status, no strings", payload_of(ota::make_status(0))));
  // parse_status() is lenient: a missing string is empty, a truncated one clamped
  v.push_back(status_vec("status, flags only", {ota::kStatusRollbackSupported}));
  v.push_back(status_vec("status, truncated version", {0x02, 0x05, 'v', '2'}));
  v.push_back(status_vec("status, project length with no bytes", {0x00, 0x01, 'x', 0x04}));
  return v;
}
} // namespace

TEST_CASE("the committed vectors file matches this codec") {
  espp::test::check_vectors_file(kVectorsFile, ota_vectors());
}

TEST_CASE("generate the vectors file" * doctest::skip()) {
  espp::test::write_vectors_file(
      kVectorsFile,
      "espp OTA stream protocol golden vectors, written by ota_protocol_host_test (\"generate\n"
      "the vectors file\"); edit the catalogue there, not this file. Checked by that test and\n"
      "by components/ota/web/test/ota_codec_test.js.",
      ota_vectors());
}
