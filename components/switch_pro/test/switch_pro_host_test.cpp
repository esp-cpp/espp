// Host-buildable unit tests for espp::SwitchProHost: the USB handshake against
// a fake Pro controller, the stick calibration read from its SPI flash, input
// decoding, rumble and the player lights. No ESP-IDF headers required.
//
// From the repository root:
//   ./run_host_tests.sh switch_pro_host_test

#include <algorithm>
#include <cstdlib>
#include <iterator>
#include <map>
#include <vector>

#include <doctest/doctest.h>

#include "hid-rp-rumble.hpp"
#include "switch_pro_host.hpp"

using espp::GamepadState;
using espp::SwitchProHost;
using B = GamepadState::Button;
using A = GamepadState::Axis;
using Stage = SwitchProHost::Stage;

namespace {
// three 12-bit (x, y) pairs, as the SPI flash stores a calibration
std::array<uint8_t, 3> pack(uint16_t x, uint16_t y) {
  return {static_cast<uint8_t>(x & 0xFF),
          static_cast<uint8_t>(((x >> 8) & 0x0F) | ((y & 0x0F) << 4)),
          static_cast<uint8_t>(y >> 4)};
}
void put(std::vector<uint8_t> &v, std::array<uint8_t, 3> p) {
  v.insert(v.end(), p.begin(), p.end());
}

// A fake controller: answers the init commands and subcommands it is sent.
struct FakeController {
  std::vector<std::vector<uint8_t>> sent; // [report id, payload...]
  std::vector<std::vector<uint8_t>> replies;
  std::map<uint32_t, std::vector<uint8_t>> flash;
  bool answer = true;
  bool answer_device_info = true;
  bool answer_usb_only = true;

  FakeController() {
    // factory calibration at 0x603D: left (above, center, below), right (center, below, above)
    std::vector<uint8_t> factory;
    put(factory, pack(1400, 1300)); // left: travel above the center
    put(factory, pack(2000, 2100)); // left: center
    put(factory, pack(1200, 1100)); // left: travel below
    put(factory, pack(1900, 1950)); // right: center
    put(factory, pack(1000, 1000)); // right: below
    put(factory, pack(1500, 1500)); // right: above
    flash[0x603D] = factory;
    flash[0x8010] = std::vector<uint8_t>(22, 0xFF); // no user calibration
  }

  bool send(uint8_t id, std::span<const uint8_t> payload) {
    std::vector<uint8_t> report{id};
    report.insert(report.end(), payload.begin(), payload.end());
    sent.push_back(report);
    if (!answer)
      return true;
    if (id == 0x80) {
      const uint8_t cmd = payload[0];
      if ((cmd == 0x04 && !answer_usb_only) || (cmd == 0x01 && !answer_device_info))
        return true; // no reply
      std::vector<uint8_t> r{0x81, cmd};
      if (cmd == 0x01) // device type 3 (Pro controller) + MAC
        r.insert(r.end(), {0x00, 0x03, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66});
      replies.push_back(r);
    } else if (id == 0x01) {
      const uint8_t sub = payload[9];
      std::vector<uint8_t> r(15, 0);
      r[0] = 0x21;
      r[13] = 0x80; // ack
      r[14] = sub;
      if (sub == 0x10) {
        const uint32_t addr =
            payload[10] | (payload[11] << 8) | (payload[12] << 16) | (payload[13] << 24);
        const uint8_t len = payload[14];
        r[13] = 0x90;
        r.insert(r.end(), payload.begin() + 10, payload.begin() + 15); // address + length
        auto bytes = flash.count(addr) ? flash[addr] : std::vector<uint8_t>(len, 0xFF);
        bytes.resize(len, 0xFF);
        r.insert(r.end(), bytes.begin(), bytes.end());
      }
      replies.push_back(r);
    }
    return true;
  }
  void deliver(SwitchProHost &host) {
    std::vector<std::vector<uint8_t>> pending;
    pending.swap(replies);
    for (auto &r : pending)
      host.on_input_report(r);
  }
};

// a full input report: buttons (right, shared, left) and raw 12-bit sticks
std::vector<uint8_t> input_report(uint8_t right, uint8_t shared, uint8_t left, uint16_t lx,
                                  uint16_t ly, uint16_t rx, uint16_t ry) {
  std::vector<uint8_t> r{0x30, 0x00, 0x8E, right, shared, left};
  put(r, pack(lx, ly));
  put(r, pack(rx, ry));
  r.push_back(0x00); // vibrator
  r.resize(49, 0);   // + IMU
  return r;
}
} // namespace

TEST_CASE("the USB handshake runs to the end against a controller that answers") {
  FakeController pad;
  int ready = 0;
  SwitchProHost host(
      {.send_report = [&](uint8_t id, std::span<const uint8_t> p) { return pad.send(id, p); },
       .on_ready = [&] { ready++; },
       .player = 2,
       .reply_timeout = std::chrono::seconds(10)});
  CHECK(host.stage() == Stage::Idle);
  host.start();
  for (int i = 0; i < 40 && !host.running(); i++) {
    pad.deliver(host);
    host.update();
  }
  REQUIRE(host.running());
  CHECK(ready == 1);

  // what was sent, in order: the init commands, then the subcommands
  std::vector<std::pair<uint8_t, uint8_t>> steps; // (report id, command / subcommand)
  std::transform(pad.sent.begin(), pad.sent.end(), std::back_inserter(steps), [](const auto &r) {
    return std::pair<uint8_t, uint8_t>(r[0], r[0] == 0x80 ? r[1] : r[10]);
  });
  const std::vector<std::pair<uint8_t, uint8_t>> expected = {
      {0x80, 0x01}, {0x80, 0x02}, {0x80, 0x03}, {0x80, 0x02}, {0x80, 0x04},
      {0x01, 0x03}, {0x01, 0x10}, {0x01, 0x10}, {0x01, 0x48}, {0x01, 0x30}};
  CHECK(steps == expected);
  CHECK(pad.sent[5][11] == 0x30);     // input mode: the full report
  CHECK(pad.sent.back()[11] == 0x02); // player 2's light
  for (const auto &r : pad.sent)
    CHECK(r.size() == 1 + SwitchProHost::output_report_size);

  // the factory calibration, read from the SPI flash
  const auto [left, right] = host.calibration();
  CHECK((left.x.center == 2000 && left.x.above == 1400 && left.x.below == 1200));
  CHECK((left.y.center == 2100 && left.y.above == 1300 && left.y.below == 1100));
  CHECK((right.x.center == 1900 && right.x.below == 1000 && right.x.above == 1500));
}

TEST_CASE("a step that is never answered is skipped after its tries") {
  FakeController pad;
  pad.answer_device_info = false; // e.g. a third-party controller
  pad.answer_usb_only = false;
  SwitchProHost host(
      {.send_report = [&](uint8_t id, std::span<const uint8_t> p) { return pad.send(id, p); },
       .reply_timeout = std::chrono::milliseconds(0),
       .max_tries = 3});
  host.start();
  for (int i = 0; i < 40 && !host.running(); i++) {
    pad.deliver(host);
    host.update();
  }
  CHECK(host.running());
  const auto device_info_sends = std::count_if(
      pad.sent.begin(), pad.sent.end(), [](const auto &r) { return r[0] == 0x80 && r[1] == 0x01; });
  CHECK(device_info_sends == 3);
}

TEST_CASE("input reports decode with the calibration") {
  SwitchProHost::StickCalibration left, right; // center 2048, travel 1500
  left.x = {2000, 1400, 1200};
  left.y = {2100, 1300, 1100};
  // B (south) + ZR, Home + Minus, d-pad up + ZL; left stick full right / full up
  const auto r = input_report(0x04 | 0x80, 0x10 | 0x01, 0x02 | 0x80, 2000 + 1400, 2100 + 1300, 2048,
                              2048 - 1500);
  const auto s = SwitchProHost::decode_input(r, left, right);
  REQUIRE(s.has_value());
  CHECK(
      (s->pressed(B::South) && s->pressed(B::R2) && s->pressed(B::Home) && s->pressed(B::Select)));
  CHECK((s->pressed(B::Up) && s->pressed(B::L2) && !s->pressed(B::East) && !s->pressed(B::L1)));
  CHECK((s->axis(A::LeftTrigger) == GamepadState::AXIS_MAX &&
         s->axis(A::RightTrigger) == GamepadState::AXIS_MAX));
  CHECK(s->axis(A::LeftX) == GamepadState::AXIS_MAX);
  CHECK(s->axis(A::LeftY) == -GamepadState::AXIS_MAX); // up: negative
  CHECK(s->axis(A::RightX) == 0);
  CHECK(s->axis(A::RightY) == GamepadState::AXIS_MAX); // down: positive

  // A (east), X (north), Y (west) and the shoulders
  const auto r2 =
      input_report(0x08 | 0x02 | 0x01 | 0x40, 0x02 | 0x20, 0x40, 2000, 2100, 2048, 2048);
  const auto s2 = SwitchProHost::decode_input(r2, left, right);
  CHECK((s2->pressed(B::East) && s2->pressed(B::North) && s2->pressed(B::West)));
  CHECK((s2->pressed(B::R1) && s2->pressed(B::L1) && s2->pressed(B::Start) &&
         s2->pressed(B::Capture)));
  CHECK((s2->axis(A::LeftX) == 0 && s2->axis(A::LeftY) == 0));

  // not an input report
  const uint8_t reply[2] = {0x81, 0x02};
  CHECK(!SwitchProHost::decode_input(reply, left, right).has_value());
}

TEST_CASE("a stick reading past its calibrated travel is full deflection") {
  const SwitchProHost::StickCalibration::Axis a{2000, 1400, 1200}; // center, above, below
  CHECK(SwitchProHost::normalize_axis(2000, a) == 0);
  CHECK(SwitchProHost::normalize_axis(2000 + 700, a) == GamepadState::AXIS_MAX / 2);
  CHECK(SwitchProHost::normalize_axis(2000 + 1400, a) == GamepadState::AXIS_MAX);
  CHECK(SwitchProHost::normalize_axis(4095, a) == GamepadState::AXIS_MAX); // past the travel
  CHECK(SwitchProHost::normalize_axis(2000 - 1200, a) == -GamepadState::AXIS_MAX);
  CHECK(SwitchProHost::normalize_axis(0, a) == -GamepadState::AXIS_MAX); // past the travel
  const SwitchProHost::StickCalibration::Axis none{2048, 0, 0};
  CHECK(SwitchProHost::normalize_axis(4095, none) == 0); // no travel: no deflection
}

TEST_CASE("an unprogrammed calibration block is ignored") {
  std::array<uint8_t, 9> blank;
  blank.fill(0xFF);
  CHECK(!SwitchProHost::parse_calibration(blank, true).has_value());
}

TEST_CASE("state, rumble and player lights once it runs") {
  FakeController pad;
  std::vector<GamepadState> states;
  SwitchProHost host(
      {.send_report = [&](uint8_t id, std::span<const uint8_t> p) { return pad.send(id, p); },
       .on_state = [&](const GamepadState &s) { states.push_back(s); },
       .reply_timeout = std::chrono::seconds(10)});
  espp::RumbleState rumble;
  rumble.set(espp::RumbleState::Motor::Strong, 200);
  CHECK(!host.set_rumble(rumble)); // not before the handshake
  host.start();
  for (int i = 0; i < 40 && !host.running(); i++) {
    pad.deliver(host);
    host.update();
  }
  REQUIRE(host.running());
  states.clear();

  const auto r = input_report(0x08, 0, 0, 2000, 2100, 1900, 1950);
  host.on_input_report(r);
  host.on_input_report(r); // the same state again: not published twice
  REQUIRE(states.size() == 1);
  CHECK(states[0].pressed(B::East));
  CHECK(host.state().pressed(B::East));

  pad.sent.clear();
  CHECK(host.set_rumble(rumble));
  REQUIRE(pad.sent.size() == 1);
  CHECK(pad.sent[0][0] == 0x10);
  const auto levels =
      espp::hid_rp::decode_switch_rumble(std::span<const uint8_t, 8>(&pad.sent[0][2], 8));
  CHECK(std::abs(levels.left - 200) <= 12);
  CHECK(levels.right == 0);

  pad.sent.clear();
  CHECK(host.set_player(3));
  REQUIRE(pad.sent.size() == 1);
  CHECK((pad.sent[0][0] == 0x01 && pad.sent[0][10] == 0x30 && pad.sent[0][11] == 0x04));
}

TEST_CASE("a full-range calibration (some third-party controllers) is not used") {
  FakeController pad;
  // exactly what a third-party "Pro Controller" returned for 0x603D
  pad.flash[0x603D] = {0xff, 0xf7, 0x7f, 0x00, 0x08, 0x80, 0x00, 0x08, 0x80,
                       0x00, 0x08, 0x80, 0x00, 0x08, 0x80, 0xff, 0xf7, 0x7f};
  SwitchProHost host(
      {.send_report = [&](uint8_t id, std::span<const uint8_t> p) { return pad.send(id, p); },
       .reply_timeout = std::chrono::seconds(10)});
  host.start();
  for (int i = 0; i < 40 && !host.running(); i++) {
    pad.deliver(host);
    host.update();
  }
  REQUIRE(host.running());
  const auto [left, right] = host.calibration();
  const SwitchProHost::StickCalibration typical{};
  CHECK((left.x.above == typical.x.above && left.x.center == typical.x.center));
  CHECK((right.y.below == typical.y.below));
  // (parse_calibration itself still reads it as stored)
  const auto parsed = SwitchProHost::parse_calibration(
      std::span<const uint8_t, 9>(pad.flash[0x603D].data(), 9), true);
  REQUIRE(parsed.has_value());
  CHECK(parsed->x.above == 2047);
}
