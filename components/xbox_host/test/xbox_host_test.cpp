// Host-buildable unit tests for xbox_host's wire formats: the GIP (Xbox One /
// Series) packets a host parses and sends (gip.hpp), and the conversions of
// both controller families to and from gamepad_map's GamepadState /
// RumbleState (xbox_gamepad_state.hpp). No ESP-IDF headers required.
//
// From the repository root:
//   ./run_host_tests.sh xbox_host_test

#include <vector>

#include <doctest/doctest.h>

#include "gip.hpp"
#include "xbox_gamepad_state.hpp"

using namespace espp;
using B = GamepadState::Button;
using A = GamepadState::Axis;

namespace {
// An Xbox One input packet: header + 14 payload bytes (+ @p extra).
std::vector<uint8_t> input_packet(uint16_t buttons, uint16_t lt, uint16_t rt, int16_t lx,
                                  int16_t ly, int16_t rx, int16_t ry, size_t extra = 0) {
  std::vector<uint8_t> p = {0x20, 0x00, 0x07, static_cast<uint8_t>(14 + extra)};
  auto put16 = [&](uint16_t v) {
    p.push_back(static_cast<uint8_t>(v & 0xFF));
    p.push_back(static_cast<uint8_t>(v >> 8));
  };
  put16(buttons);
  put16(lt);
  put16(rt);
  put16(static_cast<uint16_t>(lx));
  put16(static_cast<uint16_t>(ly));
  put16(static_cast<uint16_t>(rx));
  put16(static_cast<uint16_t>(ry));
  p.resize(p.size() + extra, 0);
  return p;
}
} // namespace

TEST_CASE("GIP: an input packet's controls") {
  using G = gip::Button;
  const uint16_t buttons = static_cast<uint16_t>(G::A) | static_cast<uint16_t>(G::Menu) |
                           static_cast<uint16_t>(G::DpadRight) |
                           static_cast<uint16_t>(G::RightStick);
  const auto p = input_packet(buttons, 1023, 512, -32768, 32767, 100, -100);
  const auto in = gip::parse_input(p);
  REQUIRE(in.has_value());
  CHECK((in->get(G::A) && in->get(G::Menu) && in->get(G::DpadRight) && in->get(G::RightStick)));
  CHECK((!in->get(G::B) && !in->get(G::View)));
  CHECK((in->left_trigger == 1023 && in->right_trigger == 512));
  CHECK((in->lx == -32768 && in->ly == 32767 && in->rx == 100 && in->ry == -100));
  CHECK(!in->share);

  // other packets, and a short one, are not input packets
  const uint8_t announce[8] = {0x02, 0x20, 0x01, 0x1c, 0, 0, 0, 0};
  CHECK(!gip::parse_input(announce).has_value());
  CHECK(!gip::parse_input(std::span(p).first(10)).has_value());
}

TEST_CASE("GIP: the Share button of a Series controller") {
  auto p = input_packet(0, 0, 0, 0, 0, 0, 0, /*extra=*/16);
  p[gip::kShareByte] = 0x01;
  CHECK(gip::parse_input(p, /*has_share=*/true)->share);
  CHECK(!gip::parse_input(p, /*has_share=*/false)->share); // an Xbox One: not read
  // an Xbox One's shorter packet has no Share byte at all
  CHECK(!gip::parse_input(input_packet(0, 0, 0, 0, 0, 0, 0), true)->share);
}

TEST_CASE("GIP: the Xbox button and its acknowledgement") {
  const uint8_t down[6] = {0x07, 0x30, 0x2a, 0x02, 0x01, 0x5b}; // internal + wants an ack
  const uint8_t up[6] = {0x07, 0x20, 0x2b, 0x02, 0x00, 0x5b};
  CHECK(gip::parse_guide(down) == true);
  CHECK(gip::parse_guide(up) == false);
  CHECK(!gip::parse_guide(input_packet(0, 0, 0, 0, 0, 0, 0)).has_value());

  const auto h = gip::parse_header(down);
  REQUIRE(h.has_value());
  CHECK(h->wants_ack());
  CHECK(!gip::parse_header(up)->wants_ack());
  const auto ack = gip::acknowledge(*h);
  // ack command, internal, the packet's sequence, 9 bytes: names the packet
  CHECK((ack[0] == 0x01 && ack[1] == 0x20 && ack[2] == 0x2a && ack[3] == 0x09));
  CHECK((ack[5] == 0x07 && ack[6] == 0x20 && ack[7] == 0x02));
}

TEST_CASE("GIP: the packets a host sends") {
  CHECK(gip::power_on(1) == std::array<uint8_t, 5>{0x05, 0x20, 0x01, 0x01, 0x00});
  CHECK(gip::power_on_extra(2) == std::array<uint8_t, 5>{0x05, 0x20, 0x02, 0x0f, 0x06});
  CHECK(gip::led(3) == std::array<uint8_t, 7>{0x0a, 0x20, 0x03, 0x03, 0x00, 0x01, 0x14});
  const auto r = gip::rumble(4, 10, 20, 100, 250 /* clamped to 100 */);
  CHECK(r == std::array<uint8_t, 13>{0x09, 0x00, 0x04, 0x09, 0x00, 0x0f, 10, 20, 100, 100, 0xff,
                                     0x00, 0xeb});

  gip::Sequence seq;
  CHECK(seq.next() == 1);
  for (int i = 0; i < 253; i++)
    seq.next();
  CHECK(seq.next() == 255);
  CHECK(seq.next() == 1); // 0 is skipped
}

TEST_CASE("X-Input report -> GamepadState") {
  xinput::GamepadState in;
  in.set(xinput::Button::A, true); // south
  in.set(xinput::Button::Y, true); // north
  in.set(xinput::Button::Back, true);
  in.set(xinput::Button::Guide, true);
  in.set(xinput::Button::DpadDown, true);
  in.left_trigger = 255;
  in.right_trigger = 20; // under the button threshold
  in.lx = 32767;
  in.ly = 32767; // up
  in.rx = -32768;
  in.ry = -32768; // down
  const auto s = xbox::to_gamepad_state(in);
  CHECK((s.pressed(B::South) && s.pressed(B::North) && !s.pressed(B::East) && !s.pressed(B::West)));
  CHECK((s.pressed(B::Select) && s.pressed(B::Home) && s.pressed(B::Down)));
  CHECK(s.axis(A::LeftTrigger) == GamepadState::AXIS_MAX);
  CHECK(s.pressed(B::L2));
  CHECK((s.axis(A::RightTrigger) > 0 && !s.pressed(B::R2)));
  CHECK(s.axis(A::LeftX) == 32767);
  CHECK(s.axis(A::LeftY) == -32767);  // up: negative in GamepadState
  CHECK(s.axis(A::RightX) == -32767); // clamped to the axis range
  CHECK(s.axis(A::RightY) == 32767);  // down: positive
}

TEST_CASE("GIP input -> GamepadState") {
  using G = gip::Button;
  gip::InputState in;
  in.buttons = static_cast<uint16_t>(G::B) | static_cast<uint16_t>(G::View) |
               static_cast<uint16_t>(G::LeftBumper);
  in.left_trigger = 0;
  in.right_trigger = 1023;
  in.ly = -32768;
  in.share = true;
  const auto s = xbox::to_gamepad_state(in, /*guide=*/true);
  CHECK((s.pressed(B::East) && s.pressed(B::Select) && s.pressed(B::L1)));
  CHECK((s.pressed(B::Home) && s.pressed(B::Capture)));
  CHECK((s.axis(A::RightTrigger) == GamepadState::AXIS_MAX && s.pressed(B::R2)));
  CHECK((s.axis(A::LeftTrigger) == 0 && !s.pressed(B::L2)));
  CHECK(s.axis(A::LeftY) == 32767); // stick down
  CHECK(!xbox::to_gamepad_state(in, false).pressed(B::Home));
}

TEST_CASE("the conversions stay in the axis range at the extremes") {
  using xbox::detail::flip_y;
  using xbox::detail::stick;
  using xbox::detail::trigger;
  CHECK(stick(-32768) == -GamepadState::AXIS_MAX);
  CHECK(stick(32767) == GamepadState::AXIS_MAX);
  CHECK(flip_y(-32768) == GamepadState::AXIS_MAX); // -(-32768) would be 32768
  CHECK(flip_y(32767) == -GamepadState::AXIS_MAX);
  CHECK(trigger(0, gip::kTriggerMax) == 0);
  CHECK(trigger(gip::kTriggerMax, gip::kTriggerMax) == GamepadState::AXIS_MAX);
  CHECK(trigger(0xFFFF, gip::kTriggerMax) == GamepadState::AXIS_MAX); // past a full press
  CHECK(trigger(255, 255) == GamepadState::AXIS_MAX);
  // a GIP packet whose trigger field is past 1023 is a full press, not more
  gip::InputState in;
  in.left_trigger = 0xFFFF;
  const auto s = xbox::to_gamepad_state(in, false);
  CHECK((s.axis(A::LeftTrigger) == GamepadState::AXIS_MAX && s.pressed(B::L2)));
}

TEST_CASE("RumbleState -> the controllers' rumble levels") {
  using M = RumbleState::Motor;
  RumbleState r;
  r.set(M::Strong, 255);
  r.set(M::Weak, 128);
  r.set(M::LeftTrigger, 51);
  const auto x = xbox::to_xinput_rumble(r);
  CHECK((x.left == 255 && x.right == 128));
  CHECK(xbox::to_gip_rumble(r) == xbox::GipRumble{20, 0, 100, 50});
  CHECK(xbox::to_gip_rumble(RumbleState{}) == xbox::GipRumble{});
}
