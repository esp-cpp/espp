// Host-buildable unit tests for the gamepad_map decoders of PC controller
// APIs: Linux evdev (gamepad_state_evdev.hpp) and Windows XInput / WinMM
// (gamepad_state_xinput.hpp). Platform-free: no linux/input.h or windows.h.
//
// From the repository root:
//   ./run_host_tests.sh gamepad_state_host_decoders_host_test

#include <cstdlib>

#include <doctest/doctest.h>

#include "gamepad_state_evdev.hpp"
#include "gamepad_state_xinput.hpp"

using espp::EvdevGamepadDecoder;
using espp::GamepadState;
using espp::WinmmJoystick;
using espp::XInputGamepad;
using A = GamepadState::Axis;
using B = GamepadState::Button;
using Ev = EvdevGamepadDecoder::Ev;
using Abs = EvdevGamepadDecoder::Abs;
using Btn = EvdevGamepadDecoder::Btn;
using Syn = EvdevGamepadDecoder::Syn;

TEST_CASE("evdev: the layout from what a device reports") {
  std::array<bool, Abs::COUNT> has{};
  has[Abs::X] = has[Abs::Y] = true;
  CHECK(EvdevGamepadDecoder::detect_layout(has, false) == EvdevGamepadDecoder::Layout::Joystick);
  has[Abs::Z] = has[Abs::RZ] = true;
  CHECK(EvdevGamepadDecoder::detect_layout(has, true) == EvdevGamepadDecoder::Layout::Generic);
  has[Abs::RX] = has[Abs::RY] = true;
  CHECK(EvdevGamepadDecoder::detect_layout(has, true) == EvdevGamepadDecoder::Layout::Gamepad);
}

TEST_CASE("evdev: an Xbox-style pad (Gamepad layout)") {
  EvdevGamepadDecoder d(EvdevGamepadDecoder::Layout::Gamepad);
  // xpad's ranges: sticks -32768..32767, triggers 0..1023 (Series) or 0..255
  for (uint16_t a : {Abs::X, Abs::Y, Abs::RX, Abs::RY}) {
    d.set_axis_range(a, -32768, 32767);
  }
  d.set_axis_range(Abs::Z, 0, 1023);
  d.set_axis_range(Abs::RZ, 0, 1023);
  d.set_axis_range(Abs::HAT0X, -1, 1);
  d.set_axis_range(Abs::HAT0Y, -1, 1);

  CHECK_FALSE(d.handle(Ev::KEY, Btn::SOUTH, 1));
  d.handle(Ev::KEY, Btn::TR, 1);
  d.handle(Ev::KEY, Btn::MODE, 1);
  d.handle(Ev::ABS, Abs::X, 32767);  // full right
  d.handle(Ev::ABS, Abs::Y, -32768); // full up
  d.handle(Ev::ABS, Abs::RY, 0);
  d.handle(Ev::ABS, Abs::Z, 1023); // left trigger full
  d.handle(Ev::ABS, Abs::HAT0X, -1);
  d.handle(Ev::ABS, Abs::HAT0Y, 1);
  CHECK(d.handle(Ev::SYN, Syn::REPORT, 0));

  const GamepadState &s = d.state();
  CHECK(s.pressed(B::South));
  CHECK(s.pressed(B::R1));
  CHECK(s.pressed(B::Home));
  CHECK_FALSE(s.pressed(B::East));
  CHECK(s.axis(A::LeftX) == 32767);
  CHECK(s.axis(A::LeftY) == -32767); // clamped from -32768, up is negative
  CHECK(std::abs(s.axis(A::RightY)) <= 1); // the middle of -32768..32767
  CHECK(s.axis(A::LeftTrigger) == 32767);
  CHECK(s.axis(A::RightTrigger) == 0);
  CHECK(s.pressed(B::Left));
  CHECK(s.pressed(B::Down));
  CHECK_FALSE(s.pressed(B::Up));

  // release
  d.handle(Ev::KEY, Btn::SOUTH, 0);
  d.handle(Ev::ABS, Abs::HAT0X, 0);
  d.handle(Ev::SYN, Syn::REPORT, 0);
  CHECK_FALSE(d.state().pressed(B::South));
  CHECK_FALSE(d.state().pressed(B::Left));
  // SYN_DROPPED is not a complete state
  CHECK_FALSE(d.handle(Ev::SYN, Syn::DROPPED, 0));
}

TEST_CASE("evdev: a generic HID pad (Generic layout) and asymmetric ranges") {
  EvdevGamepadDecoder d(EvdevGamepadDecoder::Layout::Generic);
  for (uint16_t a : {Abs::X, Abs::Y, Abs::Z, Abs::RZ}) {
    d.set_axis_range(a, 0, 255);
  }
  d.set_axis_range(Abs::GAS, 0, 255);
  d.handle(Ev::ABS, Abs::Z, 255);  // right stick full right
  d.handle(Ev::ABS, Abs::RZ, 0);   // right stick full up
  d.handle(Ev::ABS, Abs::X, 128);  // left stick about centred (0..255 has no middle value)
  d.handle(Ev::ABS, Abs::GAS, 255); // right trigger
  d.handle(Ev::SYN, Syn::REPORT, 0);
  CHECK(d.state().axis(A::RightX) == 32767);
  CHECK(d.state().axis(A::RightY) == -32767);
  CHECK(std::abs(d.state().axis(A::LeftX)) < 200);
  CHECK(d.state().axis(A::RightTrigger) == 32767);
  CHECK(d.scale(Abs::X, 0, false) == -32767);
  CHECK(d.scale(Abs::X, 255, false) == 32767);
  CHECK(d.scale(Abs::X, 255, true) == 32767);
  CHECK(d.scale(Abs::X, 0, true) == 0);
  // an axis with no range is taken as it is
  CHECK(d.scale(Abs::RUDDER, 1234, false) == 1234);
}

TEST_CASE("evdev: an assistive joystick (Joystick layout)") {
  EvdevGamepadDecoder d(EvdevGamepadDecoder::Layout::Joystick);
  d.set_axis_range(Abs::X, 0, 1023);
  d.set_axis_range(Abs::Y, 0, 1023);
  d.set_axis_range(Abs::RZ, -127, 127);
  d.set_axis_range(Abs::THROTTLE, 0, 255);
  d.handle(Ev::ABS, Abs::Y, 0);      // pushed forward (up)
  d.handle(Ev::ABS, Abs::RZ, 127);   // twisted right
  d.handle(Ev::ABS, Abs::THROTTLE, 255);
  d.handle(Ev::KEY, Btn::JOYSTICK, 1);     // trigger -> south
  d.handle(Ev::KEY, Btn::JOYSTICK + 4, 1); // top2 -> L1
  d.handle(Ev::KEY, Btn::JOYSTICK + 11, 1); // base6 -> R3
  d.handle(Ev::SYN, Syn::REPORT, 0);
  const auto &s = d.state();
  CHECK(s.axis(A::LeftY) == -32767);
  CHECK(s.axis(A::RightX) == 32767);
  CHECK(s.axis(A::RightY) == 32767);
  CHECK(s.pressed(B::South));
  CHECK(s.pressed(B::L1));
  CHECK(s.pressed(B::R3));
  // extra buttons are paddles
  d.handle(Ev::KEY, Btn::TRIGGER_HAPPY1 + 2, 1);
  CHECK(d.state().pressed(B::Paddle3));
  // an unknown key or event type changes nothing
  GamepadState before = d.state();
  d.handle(Ev::KEY, 0x2ff, 1);
  d.handle(0x04 /* EV_MSC */, 4, 0x90001);
  CHECK(d.state() == before);
  d.set_state(GamepadState{});
  CHECK(d.state() == GamepadState{});
}

TEST_CASE("XInput: Y flipped, triggers scaled, buttons by position") {
  XInputGamepad g;
  g.buttons = XInputGamepad::A | XInputGamepad::Y | XInputGamepad::BACK |
              XInputGamepad::LEFT_SHOULDER | XInputGamepad::DPAD_RIGHT | XInputGamepad::GUIDE;
  g.left_trigger = 255;
  g.right_trigger = 128;
  g.thumb_lx = -32768;
  g.thumb_ly = 32767; // up in XInput
  g.thumb_rx = 1000;
  g.thumb_ry = -32768; // down in XInput
  GamepadState s = espp::to_gamepad_state(g);
  CHECK(s.pressed(B::South));
  CHECK(s.pressed(B::North));
  CHECK_FALSE(s.pressed(B::East));
  CHECK(s.pressed(B::Select));
  CHECK(s.pressed(B::L1));
  CHECK(s.pressed(B::Right));
  CHECK(s.pressed(B::Home));
  CHECK_FALSE(s.pressed(B::L2)); // XInput has no trigger buttons
  CHECK(s.axis(A::LeftX) == -32767);
  CHECK(s.axis(A::LeftY) == -32767); // up is negative in GamepadState
  CHECK(s.axis(A::RightX) == 1000);
  CHECK(s.axis(A::RightY) == 32767);
  CHECK(s.axis(A::LeftTrigger) == 32767);
  CHECK(s.axis(A::RightTrigger) == 128 * 32767 / 255);
  CHECK(espp::to_gamepad_state(XInputGamepad{}) == GamepadState{});
}

TEST_CASE("WinMM: ranges, buttons and the POV hat") {
  WinmmJoystick j; // centred: every axis at 32767 of 0..65535
  GamepadState s = espp::to_gamepad_state(j);
  CHECK(std::abs(s.axis(A::LeftX)) <= 1);
  CHECK(std::abs(s.axis(A::RightY)) <= 1);
  CHECK(s.axis(A::LeftTrigger) == 32767 * 32767 / 65535);
  j.x = 0;
  j.y = 65535;
  j.u = 0;
  j.buttons = 0b1000'0000'0001; // buttons 1 and 12
  j.pov = 4500;                 // up-right
  s = espp::to_gamepad_state(j);
  CHECK(s.axis(A::LeftX) == -32767);
  CHECK(s.axis(A::LeftY) == 32767); // down
  CHECK(s.axis(A::LeftTrigger) == 0);
  CHECK(s.pressed(B::South));
  CHECK(s.pressed(B::R3));
  CHECK(s.pressed(B::Up));
  CHECK(s.pressed(B::Right));
  CHECK_FALSE(s.pressed(B::Down));
  j.pov = 18000; // down only
  s = espp::to_gamepad_state(j);
  CHECK(s.pressed(B::Down));
  CHECK_FALSE(s.pressed(B::Left));
  CHECK_FALSE(s.pressed(B::Right));
  j.pov = WinmmJoystick::POV_CENTERED;
  s = espp::to_gamepad_state(j);
  CHECK_FALSE(s.pressed(B::Up));
  // a device reporting 0..1023
  WinmmJoystick small;
  small.range_max = 1023;
  small.x = 1023;
  small.y = 0;
  CHECK(espp::to_gamepad_state(small).axis(A::LeftX) == 32767);
  CHECK(espp::to_gamepad_state(small).axis(A::LeftY) == -32767);
}
