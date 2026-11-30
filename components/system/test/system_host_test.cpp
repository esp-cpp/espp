// Host-buildable unit tests for the SystemService wire codec
// (include/detail/system_protocol.hpp). From the repository root:
//   ./run_host_tests.sh system_host_test
//
// The codec needs no ESP-IDF headers; these are golden encode/decode tests so
// the browser console and any host tool can rely on the byte layout.

#include <array>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string>
#include <tuple>
#include <vector>

#include <doctest/doctest.h>

#include "detail/system_protocol.hpp"
#include "golden_vectors.hpp"

namespace sp = espp::detail::system_protocol;
namespace sf = espp::stream_frame;

TEST_CASE("info golden") {
  sp::InfoBuilder b;
  b.str(sp::InfoTag::ChipModel, "ESP32-S3")
      .u16(sp::InfoTag::ChipRevision, 2)
      .u8(sp::InfoTag::Cores, 2);
  const auto &p = b.payload();
  // [1][8]"ESP32-S3" [2][2][0x02 0x00] [3][1][2]
  const uint8_t golden[] = {1,   8, 'E', 'S',  'P',  '3', '2', '-', 'S',
                            '3', 2, 2,   0x02, 0x00, 3,   1,   2};
  CHECK((p.size() == sizeof(golden) && std::equal(golden, golden + sizeof(golden), p.begin())));
  const auto info = sp::decode_info(p);
  CHECK((info && info->chip_model == "ESP32-S3" && info->chip_revision == 2 && info->cores == 2));
  CHECK((info && !info->idf_version && info->unknown_tags == 0));
}

TEST_CASE("info all tags") {
  std::array<uint8_t, 32> sha{};
  for (size_t i = 0; i < sha.size(); ++i)
    sha[i] = static_cast<uint8_t>(i);
  const std::array<uint8_t, 6> mac = {0x24, 0x6F, 0x28, 0x01, 0x02, 0x03};
  sp::InfoBuilder b;
  b.str(sp::InfoTag::ChipModel, "ESP32-P4")
      .u16(sp::InfoTag::ChipRevision, 100)
      .u8(sp::InfoTag::Cores, 2)
      .u32(sp::InfoTag::ChipFeatures, 0x81)
      .str(sp::InfoTag::IdfVersion, "v6.1")
      .str(sp::InfoTag::ProjectName, "system_example")
      .str(sp::InfoTag::AppVersion, "1.2.3")
      .str(sp::InfoTag::BuildDate, "Sep 30 2026")
      .str(sp::InfoTag::BuildTime, "12:34:56")
      .bytes(sp::InfoTag::ElfSha256, sha)
      .str(sp::InfoTag::RunningPartition, "ota_0")
      .str(sp::InfoTag::BootPartition, "ota_1")
      .u8(sp::InfoTag::OtaState, 2)
      .u8(sp::InfoTag::ResetReason, 3)
      .u64(sp::InfoTag::UptimeMs, 0x0000000123456789ULL)
      .bytes(sp::InfoTag::Mac, mac)
      .u32(sp::InfoTag::FlashSize, 16 * 1024 * 1024)
      .u32(sp::InfoTag::PsramSize, 8 * 1024 * 1024)
      .u32(sp::InfoTag::CpuMhz, 360)
      .u32(sp::InfoTag::FreeHeap, 123456)
      .u32(sp::InfoTag::MinFreeHeap, 100000)
      .u32(sp::InfoTag::Capabilities, sp::kCapReboot | sp::kCapBootloader);
  const auto info = sp::decode_info(b.payload());
  CHECK(info);
  if (!info)
    return;
  CHECK((info->chip_model == "ESP32-P4" && info->chip_revision == 100 && info->cores == 2 &&
         info->chip_features == 0x81u));
  CHECK((info->idf_version == "v6.1" && info->project_name == "system_example" &&
         info->app_version == "1.2.3" && info->build_date == "Sep 30 2026" &&
         info->build_time == "12:34:56"));
  CHECK((info->elf_sha256 && (*info->elf_sha256)[31] == 31));
  CHECK((info->running_partition == "ota_0" && info->boot_partition == "ota_1" &&
         info->ota_state == 2 && info->reset_reason == 3));
  CHECK(info->uptime_ms == 0x0000000123456789ULL);
  CHECK((info->mac && (*info->mac)[0] == 0x24 && (*info->mac)[5] == 0x03));
  CHECK((info->flash_size == 16u * 1024 * 1024 && info->psram_size == 8u * 1024 * 1024 &&
         info->cpu_mhz == 360));
  CHECK((info->free_heap == 123456 && info->min_free_heap == 100000));
  CHECK(info->capabilities == (sp::kCapReboot | sp::kCapBootloader));
  CHECK(info->unknown_tags == 0);
  // the u64 is little-endian on the wire: find the record and check its bytes
  const auto &p = b.payload();
  bool found = false;
  for (size_t i = 0; i + 1 < p.size();) {
    const uint8_t tag = p[i], len = p[i + 1];
    if (tag == static_cast<uint8_t>(sp::InfoTag::UptimeMs)) {
      CHECK(
          (len == 8 && p[i + 2] == 0x89 && p[i + 3] == 0x67 && p[i + 5] == 0x23 && p[i + 9] == 0));
      found = true;
    }
    i += 2 + len;
  }
  CHECK(found);
}

TEST_CASE("info unknown and truncated") {
  // an unknown tag (200) with a 3-byte value is skipped; the record after it decodes
  std::vector<uint8_t> p = {200, 3, 0xAA, 0xBB, 0xCC, 3, 1, 1};
  auto info = sp::decode_info(p);
  CHECK((info && info->cores == 1 && info->unknown_tags == 1));
  // a known fixed-size tag with the wrong length is skipped, not misdecoded
  p = {3, 2, 1, 1, 19, 4, 0x68, 0x01, 0, 0};
  info = sp::decode_info(p);
  CHECK((info && !info->cores && info->cpu_mhz == 360 && info->unknown_tags == 1));
  // a record whose length runs past the payload is rejected
  p = {1, 8, 'E', 'S', 'P'};
  CHECK(!sp::decode_info(p));
  p = {1};
  CHECK(!sp::decode_info(p));
  // an empty payload decodes to "nothing known"
  info = sp::decode_info({});
  CHECK((info && !info->chip_model && info->unknown_tags == 0));
  // a string longer than 255 bytes is truncated by the builder, not corrupted
  sp::InfoBuilder b;
  b.str(sp::InfoTag::ProjectName, std::string(300, 'p'));
  info = sp::decode_info(b.payload());
  CHECK((info && info->project_name && info->project_name->size() == 255));
}

TEST_CASE("requests and replies") {
  const auto d = sp::encode_delay(750);
  CHECK((d.size() == 2 && d[0] == 0xEE && d[1] == 0x02));
  CHECK(sp::decode_delay(d) == 750);
  CHECK(sp::decode_delay({}) == 0); // empty payload = no delay
  const uint8_t one[] = {1};
  CHECK(!sp::decode_delay(one));
  const uint8_t three[] = {1, 2, 3}; // too long is malformed too, not "the first two bytes"
  CHECK(!sp::decode_delay(three));
  CHECK(sp::encode_ok(0x02) == std::vector<uint8_t>{0x02});
  const auto e = sp::encode_error(0x03, 95, "not supported");
  CHECK((e.size() == 5 + 13 && e[0] == 3 && e[1] == 95 && e[2] == 0 && e[5] == 'n'));
  const auto de = sp::decode_error(e);
  CHECK((de && de->request_type == 3 && de->code == 95 && de->message == "not supported"));
  CHECK(!sp::decode_error(std::span<const uint8_t>(e.data(), 4)));
  // frames: replies carry the reply flag, requests do not; module is stamped
  const auto req = sp::build_frame(sp::Type::Reboot, d, 7);
  CHECK((req[2] == 0x10 && req[3] == 7 && req[4] == 0x02));
  const auto rep = sp::build_frame(sp::Type::Info, {}, 11);
  CHECK((rep[2] == 0x11 && rep[3] == 11 && rep[4] == 0x81));
  sf::StreamParser parser;
  std::vector<uint8_t> stream(req);
  stream.insert(stream.end(), rep.begin(), rep.end());
  const auto frames = parser.feed(stream);
  CHECK((frames.size() == 2 && !frames[0].is_reply() && frames[0].payload.size() == 2 &&
         frames[1].is_reply() && frames[1].module == 11));
  // correlation: a request may carry a u16 id; every reply SystemService builds
  // (INFO, OK, ERROR) passes the request's id through build_frame, so it is
  // echoed; a request without one gets a reply without one
  const auto creq = sp::build_frame(sp::Type::GetInfo, {}, 7, 0x1234);
  const auto cf = sf::StreamParser{}.feed(creq);
  CHECK((cf.size() == 1 && cf[0].correlation == std::optional<uint16_t>(0x1234) &&
         (creq[2] & 0x02) != 0 && creq.size() == 11 + 4));
  for (const auto t : {sp::Type::Info, sp::Type::Ok, sp::Type::Error}) {
    const auto crep = sp::build_frame(t, sp::encode_ok(1), 7, cf[0].correlation);
    const auto cr = sf::StreamParser{}.feed(crep);
    CHECK((cr.size() == 1 && cr[0].is_reply() &&
           cr[0].correlation == std::optional<uint16_t>(0x1234)));
  }
  const auto plain =
      sf::StreamParser{}.feed(sp::build_frame(sp::Type::Ok, sp::encode_ok(1), 7, std::nullopt));
  CHECK((plain.size() == 1 && !plain[0].has_correlation()));
}

// ---- golden vectors shared with the system console ---------------------------
// system_vectors.txt (next to this file) holds every espp.system message, as
// payload bytes and as the console's JS codec represents it (JSON);
// components/system/web/test/system_codec_test.js checks the console against
// it. Regenerate after a deliberate protocol change, from components/system/test:
//   system_host_test --no-skip -tc="generate the vectors file"
namespace {
using espp::test::GoldenVector;
using espp::test::json_num;
using espp::test::json_str;
using Tag = sp::InfoTag;

constexpr const char *kVectorsFile = "system_vectors.txt";

// INFO as the console represents it: {"rec": {tag: value}, "unknown": n}, where
// `unknown` is what the C++ decoder counts (unknown tags, and known tags whose
// length is wrong) and strings stay strings, ELF SHA-256 is plain hex and the
// MAC colon-separated hex.
GoldenVector info_vector(const std::string &name, std::vector<uint8_t> payload,
                         const std::string &records) {
  const auto decoded = sp::decode_info(payload);
  REQUIRE(decoded.has_value());
  return {name, true, static_cast<uint8_t>(sp::Type::Info), std::move(payload),
          "{\"rec\":{" + records + "},\"unknown\":" + json_num(decoded->unknown_tags) + "}"};
}

std::vector<GoldenVector> system_vectors() {
  using T = sp::Type;
  std::vector<GoldenVector> v;
  v.push_back({"get_info", false, static_cast<uint8_t>(T::GetInfo), {}, "{}"});
  for (const auto &[name, type, delay] :
       {std::tuple{"reboot now", T::Reboot, uint16_t{0}},
        std::tuple{"reboot after 250 ms", T::Reboot, uint16_t{250}},
        std::tuple{"reboot to bootloader", T::RebootToBootloader, uint16_t{0xFFFF}}})
    v.push_back({name, false, static_cast<uint8_t>(type), sp::encode_delay(delay),
                 "{\"delayMs\":" + json_num(delay) + "}"});

  {
    std::array<uint8_t, 32> sha{};
    for (size_t i = 0; i < sha.size(); i++)
      sha[i] = static_cast<uint8_t>(i * 9);
    const std::array<uint8_t, 6> mac{0x24, 0x6f, 0x28, 0xaa, 0xbb, 0x0c};
    sp::InfoBuilder b;
    b.str(Tag::ChipModel, "ESP32-S3")
        .u16(Tag::ChipRevision, 2)
        .u8(Tag::Cores, 2)
        .u32(Tag::ChipFeatures, 0x12)
        .str(Tag::IdfVersion, "v6.1")
        .str(Tag::ProjectName, "system_example")
        .str(Tag::AppVersion, "1.4.0 \"rc\"")
        .str(Tag::BuildDate, "Nov 30 2026")
        .str(Tag::BuildTime, "12:34:56")
        .bytes(Tag::ElfSha256, sha)
        .str(Tag::RunningPartition, "ota_0")
        .str(Tag::BootPartition, "ota_1")
        .u8(Tag::OtaState, 0xFE)
        .u8(Tag::ResetReason, 3)
        .u64(Tag::UptimeMs, 123'456'789'012ULL)
        .bytes(Tag::Mac, mac)
        .u32(Tag::FlashSize, 16u << 20)
        .u32(Tag::PsramSize, 8u << 20)
        .u32(Tag::CpuMhz, 240)
        .u32(Tag::FreeHeap, 4'000'000'000u)
        .u32(Tag::MinFreeHeap, 123'456)
        .u32(Tag::Capabilities, sp::kCapReboot | sp::kCapBootloader);
    v.push_back(info_vector(
        "info, every tag", b.take(),
        "\"1\":\"ESP32-S3\",\"2\":2,\"3\":2,\"4\":18,\"5\":\"v6.1\",\"6\":\"system_example\","
        "\"7\":\"1.4.0 \\\"rc\\\"\",\"8\":\"Nov 30 2026\",\"9\":\"12:34:56\",\"10\":\"" +
            espp::test::to_hex(sha) +
            "\",\"11\":\"ota_0\",\"12\":\"ota_1\",\"13\":254,\"14\":3,\"15\":123456789012,"
            "\"16\":\"24:6f:28:aa:bb:0c\",\"17\":16777216,\"18\":8388608,\"19\":240,"
            "\"20\":4000000000,\"21\":123456,\"22\":3"));
  }
  v.push_back(info_vector("info, empty", {}, ""));
  {
    sp::InfoBuilder b;
    b.str(Tag::ChipModel, "ESP32");
    auto p = b.take();
    for (const uint8_t x : {uint8_t{99}, uint8_t{3}, uint8_t{'n'}, uint8_t{'e'}, uint8_t{'w'}})
      p.push_back(x);                            // tag 99, a future string record
    p.insert(p.end(), {uint8_t(Tag::Cores), 0}); // an empty record of a known tag
    v.push_back(
        info_vector("info, unknown tag and an empty record", std::move(p), "\"1\":\"ESP32\""));
  }
  {
    // known tags whose length is wrong are counted as unknown, not decoded
    std::vector<uint8_t> p{uint8_t(Tag::Cores),        2, 1,    2,          // u8 sent as 2 bytes
                           uint8_t(Tag::ChipRevision), 1, 7,                // u16 sent as 1 byte
                           uint8_t(Tag::FreeHeap),     2, 0,    1,          // u32 sent as 2 bytes
                           uint8_t(Tag::UptimeMs),     4, 1,    0,    0, 0, // u64 sent as 4 bytes
                           uint8_t(Tag::Mac),          5, 1,    2,    3, 4, 5, // 5-byte MAC
                           uint8_t(Tag::ElfSha256),    2, 0xAB, 0xCD,          // short SHA
                           uint8_t(Tag::CpuMhz),       4, 160,  0,    0, 0}; // and one good record
    v.push_back(info_vector("info, known tags with the wrong length", std::move(p), "\"19\":160"));
  }
  v.push_back({"ok", true, static_cast<uint8_t>(T::Ok), sp::encode_ok(uint8_t(T::Reboot)),
               "{\"requestType\":2}"});
  v.push_back({"error", true, static_cast<uint8_t>(T::Error),
               sp::encode_error(uint8_t(T::RebootToBootloader), 5, "not supported on this chip"),
               "{\"requestType\":3,\"code\":5,\"message\":\"not supported on this chip\"}"});
  return v;
}
} // namespace

TEST_CASE("the vectors decode with the C++ codec") {
  for (const auto &v : system_vectors()) {
    CAPTURE(v.name);
    if (v.type == uint8_t(sp::Type::Reboot) || v.type == uint8_t(sp::Type::RebootToBootloader))
      CHECK(sp::decode_delay(v.payload).has_value());
    if (v.type == uint8_t(sp::Type::Info))
      CHECK(sp::decode_info(v.payload).has_value());
    if (v.type == uint8_t(sp::Type::Error))
      CHECK(sp::decode_error(v.payload).has_value());
  }
}

TEST_CASE("the committed vectors file matches this codec") {
  espp::test::check_vectors_file(kVectorsFile, system_vectors());
}

TEST_CASE("generate the vectors file" * doctest::skip()) {
  espp::test::write_vectors_file(
      kVectorsFile,
      "espp.system v1 golden vectors, written by system_host_test (\"generate the vectors\n"
      "file\"); edit the catalogue there, not this file. Checked by that test and by\n"
      "components/system/web/test/system_codec_test.js.",
      system_vectors());
}
