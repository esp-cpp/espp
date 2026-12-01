// The virtual CAN bridge (virtual/virtual_can_bridge.hpp): the bridge
// firmware's protocol side on a manual simulated bus, driven byte for byte the
// way a web app drives the hardware -- discovery, SET_CONFIG / START / STOP /
// GET_STATUS, CAN_TX to the simulated DS402 node and the CAN_RX it answers
// with, its heartbeat over time, an unplugged node, and errors.

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include <doctest/doctest.h>

#include "can_bridge_protocol.hpp"
#include "dispatcher.hpp"
#include "stream_frame.hpp"
#include "virtual_can_bridge.hpp"

namespace sf = espp::stream_frame;
using namespace std::chrono_literals;
using can_bridge::VirtualCanBridge;

namespace {

// A host: sends requests, parses what the device sends back.
struct Host {
  VirtualCanBridge device{{.node_id = 1}};
  sf::StreamParser parser;

  std::vector<sf::Frame> send(uint8_t type, std::span<const uint8_t> payload = {}) {
    device.feed(sf::build_frame(false, can_bridge::kModuleId, type, payload));
    return received();
  }
  std::vector<sf::Frame> tick(std::chrono::milliseconds dt) {
    device.tick(dt);
    return received();
  }
  std::vector<sf::Frame> received() {
    const auto bytes = device.take_output();
    return parser.feed(bytes);
  }
  std::vector<sf::Frame> can_tx(uint32_t id, std::vector<uint8_t> data) {
    can_bridge::CanFrame f;
    f.id = id;
    f.dlc = static_cast<uint8_t>(data.size());
    std::copy(data.begin(), data.end(), f.data.begin());
    return send(can_bridge::kCanTx, can_bridge::encode_frame(f));
  }
};

std::optional<can_bridge::Status> status_in(const std::vector<sf::Frame> &frames) {
  const auto it = std::find_if(frames.begin(), frames.end(),
                               [](const sf::Frame &f) { return f.type == can_bridge::kStatus; });
  if (it == frames.end())
    return std::nullopt;
  return can_bridge::decode_status(it->payload);
}

bool has_type(const std::vector<sf::Frame> &frames, uint8_t type) {
  return std::any_of(frames.begin(), frames.end(),
                     [type](const sf::Frame &f) { return f.type == type; });
}

std::vector<can_bridge::CanFrame> can_rx(const std::vector<sf::Frame> &frames) {
  std::vector<can_bridge::CanFrame> out;
  for (const auto &f : frames) {
    can_bridge::CanFrame c;
    if (f.type == can_bridge::kCanRx && can_bridge::decode_frame(f.payload, c))
      out.push_back(c);
  }
  return out;
}

int count_id(const std::vector<can_bridge::CanFrame> &frames, uint32_t id) {
  return static_cast<int>(
      std::count_if(frames.begin(), frames.end(), [id](const auto &f) { return f.id == id; }));
}

std::vector<sf::Frame> start(Host &host) {
  host.send(can_bridge::kSetConfig,
            can_bridge::encode_config({.baudrate = 500000, .mode = can_bridge::kModeNormal}));
  return host.send(can_bridge::kStart);
}

} // namespace

TEST_CASE("discovery lists the CAN bridge module") {
  Host host;
  host.device.feed(sf::build_frame(false, espp::Dispatcher::kDiscoveryModule,
                                   static_cast<uint8_t>(espp::Dispatcher::Discovery::ListModules),
                                   {}));
  const auto frames = host.received();
  REQUIRE(frames.size() == 1);
  CHECK(frames[0].is_reply());
  CHECK(frames[0].module == espp::Dispatcher::kDiscoveryModule);
  const std::string payload(frames[0].payload.begin(), frames[0].payload.end());
  CHECK(payload.find("Virtual CAN bridge") != std::string::npos);
  CHECK(payload.find("CAN Bridge") != std::string::npos);
  CHECK(payload.find(can_bridge::kProtocol) != std::string::npos);
}

TEST_CASE("config, start, status and stop") {
  Host host;
  auto st = status_in(host.send(can_bridge::kGetStatus));
  REQUIRE(st);
  CHECK_FALSE(st->running);

  auto frames =
      host.send(can_bridge::kSetConfig,
                can_bridge::encode_config({.baudrate = 250000, .mode = can_bridge::kModeNormal}));
  CHECK(has_type(frames, can_bridge::kOk));
  st = status_in(frames);
  REQUIRE(st);
  CHECK(st->baudrate == 250000);

  frames = host.send(can_bridge::kStart);
  CHECK(has_type(frames, can_bridge::kOk));
  st = status_in(frames);
  REQUIRE(st);
  CHECK(st->running);
  // the node boots on start: its boot-up message (0x700 + id, data 0) on the
  // first tick, like the firmware's bus task
  CHECK(can_rx(frames).empty());
  const auto boot = can_rx(host.tick(10ms));
  REQUIRE(count_id(boot, 0x701) == 1);
  CHECK(boot[0].dlc == 1);
  CHECK(boot[0].data[0] == 0x00);

  // reconfiguring a running bus is refused with an error the console shows
  frames =
      host.send(can_bridge::kSetConfig,
                can_bridge::encode_config({.baudrate = 125000, .mode = can_bridge::kModeNormal}));
  CHECK(has_type(frames, can_bridge::kError));
  CHECK_FALSE(has_type(frames, can_bridge::kOk));

  frames = host.send(can_bridge::kStop);
  CHECK(has_type(frames, can_bridge::kOk));
  st = status_in(frames);
  REQUIRE(st);
  CHECK_FALSE(st->running);
  CHECK(st->rx_count == 1); // the boot-up message

  // a stopped bus refuses CAN_TX
  frames = host.can_tx(0x601, {0x40, 0x00, 0x10, 0x00, 0, 0, 0, 0});
  CHECK(has_type(frames, can_bridge::kError));
}

TEST_CASE("CAN_TX reaches the node; its SDO response comes back as CAN_RX after the OK") {
  Host host;
  start(host);
  host.tick(10ms); // the boot-up message
  // SDO upload request for the device type 0x1000:00 (expedited u32)
  const auto frames = host.can_tx(0x601, {0x40, 0x00, 0x10, 0x00, 0, 0, 0, 0});
  REQUIRE(frames.size() == 2);
  CHECK(frames[0].type == can_bridge::kOk);
  const auto rx = can_rx(frames);
  REQUIRE(rx.size() == 1);
  CHECK(rx[0].id == 0x581);
  CHECK(rx[0].data[0] == 0x43); // expedited upload, 4 bytes
  CHECK(rx[0].data[1] == 0x00);
  CHECK(rx[0].data[2] == 0x10);
  // DS402: device type 0x00020192 (servo drive profile 402)
  CHECK(rx[0].data[4] == 0x92);
  CHECK(rx[0].data[5] == 0x01);
  const auto st = status_in(host.send(can_bridge::kGetStatus));
  REQUIRE(st);
  CHECK(st->tx_count == 1);
  CHECK(st->rx_count == 2); // boot-up + the response
}

TEST_CASE("the heartbeat follows simulated time") {
  Host host;
  start(host);
  int boot = 0, heartbeats = 0;
  for (int i = 0; i < 300; i++) { // 3 s in 10 ms steps
    for (const auto &f : can_rx(host.tick(10ms))) {
      if (f.id != 0x701)
        continue;
      (f.data[0] == 0x00 ? boot : heartbeats)++; // boot-up, then heartbeats with the NMT state
    }
  }
  CHECK(boot == 1);
  CHECK(heartbeats == 3); // 0x1017 = 1000 ms
}

TEST_CASE("an unplugged node answers nothing; plugged back in, it boots") {
  Host host;
  start(host);
  host.device.set_node_connected(false);
  auto frames = host.can_tx(0x601, {0x40, 0x00, 0x10, 0x00, 0, 0, 0, 0});
  CHECK(has_type(frames, can_bridge::kOk)); // the bridge sent it; nobody answered
  CHECK(can_rx(frames).empty());
  int seen = 0;
  for (int i = 0; i < 300; i++)
    seen += static_cast<int>(can_rx(host.tick(10ms)).size());
  CHECK(seen == 0); // no heartbeat either

  host.device.set_node_connected(true);
  const auto boot = can_rx(host.tick(10ms));
  REQUIRE(count_id(boot, 0x701) == 1);
  CHECK(boot[0].data[0] == 0x00);

  // unplugged across a STOP / START: the new bus starts without the node
  host.device.set_node_connected(false);
  host.send(can_bridge::kStop);
  frames = host.send(can_bridge::kStart);
  CHECK(can_rx(frames).empty());
  seen = 0;
  for (int i = 0; i < 200; i++)
    seen += static_cast<int>(can_rx(host.tick(10ms)).size());
  CHECK(seen == 0); // no boot-up, no heartbeat
}

TEST_CASE("bytes in any split, and frames for other modules, are fine") {
  Host host;
  start(host);
  auto request = sf::build_frame(false, can_bridge::kModuleId, can_bridge::kGetStatus, {});
  const auto other = sf::build_frame(false, 0x42, 0x01, {});
  request.insert(request.begin(), other.begin(), other.end()); // an unknown module first
  std::vector<sf::Frame> frames;
  for (uint8_t b : request) {
    host.device.feed(std::span<const uint8_t>(&b, 1));
    const auto got = host.received();
    frames.insert(frames.end(), got.begin(), got.end());
  }
  REQUIRE(frames.size() == 1);
  CHECK(frames[0].type == can_bridge::kStatus);
}

TEST_CASE("listen-only refuses CAN_TX") {
  Host host;
  host.send(can_bridge::kSetConfig,
            can_bridge::encode_config({.baudrate = 500000, .mode = can_bridge::kModeListenOnly}));
  host.send(can_bridge::kStart);
  const auto frames = host.can_tx(0x601, {0x40, 0x00, 0x10, 0x00, 0, 0, 0, 0});
  CHECK(has_type(frames, can_bridge::kError));
}
