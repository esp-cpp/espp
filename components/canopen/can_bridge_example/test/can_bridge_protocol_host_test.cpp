// Host tests of the CAN bridge example's wire protocol (main/can_bridge_protocol.hpp),
// written with doctest, plus the golden vectors the web apps' shared CAN bridge
// codec (components/dispatcher/web/shared/can_bridge.js, in the CAN bridge
// console and the DS402 panel) is checked against:
// components/canopen/web/test/can_bridge_codec_test.js reads
// can_bridge_vectors.txt (next to this file). Regenerate it after a deliberate
// protocol change, from components/canopen/can_bridge_example/test:
//   can_bridge_protocol_host_test --no-skip -tc="generate the vectors file"

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include <doctest/doctest.h>

#include "can_bridge_protocol.hpp"
#include "golden_vectors.hpp"

namespace cb = can_bridge;
using espp::test::GoldenVector;
using espp::test::json_bool;
using espp::test::json_num;
using espp::test::json_str;

namespace {
constexpr const char *kVectorsFile = "can_bridge_vectors.txt";

cb::CanFrame frame(uint32_t id, bool extended, bool rtr, const std::vector<uint8_t> &data,
                   uint8_t dlc) {
  cb::CanFrame f;
  f.id = id;
  f.extended = extended;
  f.rtr = rtr;
  f.dlc = dlc;
  for (size_t i = 0; i < data.size() && i < f.data.size(); i++)
    f.data[i] = data[i];
  return f;
}
// a CAN frame as the web codec represents it (an RTR frame has a dlc but no data)
std::string frame_json(const cb::CanFrame &f) {
  std::string data = "[";
  if (!f.rtr)
    for (uint8_t i = 0; i < f.dlc; i++)
      data += std::string(i ? "," : "") + json_num(f.data[i]);
  return "{\"id\":" + json_num(f.id) + ",\"ext\":" + json_bool(f.extended) +
         ",\"rtr\":" + json_bool(f.rtr) + ",\"dlc\":" + json_num(f.dlc) + ",\"data\":" + data +
         "]}";
}

std::vector<GoldenVector> can_bridge_vectors() {
  std::vector<GoldenVector> v;
  const std::vector<std::pair<std::string, cb::CanFrame>> frames{
      {"sdo request", frame(0x601, false, false, {0x40, 0x41, 0x60, 0x00, 0, 0, 0, 0}, 8)},
      {"nmt start all", frame(0x000, false, false, {0x01, 0x00}, 2)},
      {"zero-length data", frame(0x080, false, false, {}, 0)},
      {"extended id", frame(0x1FFF'FFFF, true, false, {0xDE, 0xAD, 0xBE}, 3)},
      {"rtr with a dlc", frame(0x701, false, true, {}, 1)},
      {"extended rtr", frame(0x18DA'F110, true, true, {}, 8)}};
  for (const auto &[name, f] : frames) {
    v.push_back({"can_tx " + name, false, cb::kCanTx, cb::encode_frame(f), frame_json(f)});
    v.push_back({"can_rx " + name, true, cb::kCanRx, cb::encode_frame(f), frame_json(f)});
  }
  for (const auto &[name, config] :
       {std::pair{"set_config 1 Mbit normal", cb::Config{1'000'000, cb::kModeNormal}},
        std::pair{"set_config 125 kbit listen-only", cb::Config{125'000, cb::kModeListenOnly}}})
    v.push_back(
        {name, false, cb::kSetConfig, cb::encode_config(config),
         "{\"baud\":" + json_num(config.baudrate) + ",\"mode\":" + json_num(config.mode) + "}"});
  v.push_back({"start", false, cb::kStart, {}, "{}"});
  v.push_back({"stop", false, cb::kStop, {}, "{}"});
  v.push_back({"get_status", false, cb::kGetStatus, {}, "{}"});
  v.push_back({"ok", true, cb::kOk, {}, "{}"});
  v.push_back({"error", true, cb::kError,
               cb::encode_error(16, "start failed: Device or resource busy"),
               "{\"code\":16,\"message\":\"start failed: Device or resource busy\"}"});
  v.push_back({"error, no message", true, cb::kError, cb::encode_error(22, ""),
               "{\"code\":22,\"message\":\"\"}"});
  for (const auto &[name, s] :
       {std::pair{"status, running",
                  cb::Status{500'000, cb::kModeNormal, true, 0xFFFF'FFFFu, 12, 3}},
        std::pair{"status, stopped listen-only",
                  cb::Status{125'000, cb::kModeListenOnly, false, 0, 0, 0}}})
    v.push_back({name, true, cb::kStatus, cb::encode_status(s),
                 "{\"baud\":" + json_num(s.baudrate) + ",\"mode\":" + json_num(s.mode) +
                     ",\"running\":" + json_num(s.running ? 1 : 0) +
                     ",\"rx\":" + json_num(s.rx_count) + ",\"tx\":" + json_num(s.tx_count) +
                     ",\"err\":" + json_num(s.err_count) + "}"});
  return v;
}
} // namespace

TEST_CASE("a CAN frame round-trips; RTR frames carry a dlc but no data") {
  for (const auto &v : can_bridge_vectors()) {
    if (v.type != cb::kCanTx)
      continue;
    CAPTURE(v.name);
    cb::CanFrame f;
    REQUIRE(cb::decode_frame(v.payload, f));
    CHECK(cb::encode_frame(f) == v.payload);
    if (f.rtr)
      CHECK(v.payload.size() == 6);
  }
}

TEST_CASE("decode_frame rejects a dlc over 8 and missing data bytes") {
  cb::CanFrame f;
  const std::vector<uint8_t> dlc9{0x01, 0, 0, 0, 0, 9, 1, 2, 3, 4, 5, 6, 7, 8, 9};
  CHECK_FALSE(cb::decode_frame(dlc9, f));
  const std::vector<uint8_t> short_data{0x01, 0, 0, 0, 0, 4, 1, 2};
  CHECK_FALSE(cb::decode_frame(short_data, f));
  CHECK_FALSE(cb::decode_frame(std::vector<uint8_t>{0x01, 0, 0, 0, 0}, f));
}

TEST_CASE("config and status round-trip; short payloads are rejected") {
  const cb::Config c{250'000, cb::kModeListenOnly};
  const auto cd = cb::decode_config(cb::encode_config(c));
  REQUIRE(cd.has_value());
  CHECK(cd->baudrate == 250'000);
  CHECK(cd->mode == cb::kModeListenOnly);
  CHECK_FALSE(cb::decode_config(std::vector<uint8_t>(5)).has_value());

  const cb::Status s{1'000'000, cb::kModeNormal, true, 1, 2, 3};
  const auto sd = cb::decode_status(cb::encode_status(s));
  REQUIRE(sd.has_value());
  CHECK(sd->running);
  CHECK(sd->err_count == 3);
  CHECK_FALSE(cb::decode_status(std::vector<uint8_t>(17)).has_value());
}

TEST_CASE("the committed vectors file matches this codec") {
  espp::test::check_vectors_file(kVectorsFile, can_bridge_vectors());
}

TEST_CASE("generate the vectors file" * doctest::skip()) {
  espp::test::write_vectors_file(
      kVectorsFile,
      "espp.can-bridge v1 golden vectors, written by can_bridge_protocol_host_test (\"generate\n"
      "the vectors file\"); edit the catalogue there, not this file. Checked by that test and\n"
      "by components/canopen/web/test/can_bridge_codec_test.js.",
      can_bridge_vectors());
}
