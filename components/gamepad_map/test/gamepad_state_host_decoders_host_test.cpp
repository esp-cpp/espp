// Host-buildable unit tests for the gamepad_map decoders of PC controller
// APIs: Linux evdev (gamepad_state_evdev.hpp) and Windows XInput / WinMM
// (gamepad_state_xinput.hpp). Platform-free: no linux/input.h or windows.h.
//
// From the repository root:
//   ./run_host_tests.sh gamepad_state_host_decoders_host_test

#include <cstdlib>
#include <optional>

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

using Layout = EvdevGamepadDecoder::Layout;
using AxisInfo = EvdevGamepadDecoder::AxisInfo;

TEST_CASE("evdev: the layout from what a device reports") {
  std::array<AxisInfo, Abs::COUNT> axes{};
  const AxisInfo stick{true, -32768, 32767, 0}; // resting mid-range
  const AxisInfo trigger{true, 0, 255, 0};      // resting at its minimum
  const AxisInfo stick_u8{true, 0, 255, 128};   // a 0..255 stick, centred
  axes[Abs::X] = axes[Abs::Y] = stick;
  CHECK(EvdevGamepadDecoder::detect_layout(axes, false) == Layout::Joystick);
  // Z / RZ, no RX / RY: a generic pad's right stick
  axes[Abs::Z] = axes[Abs::RZ] = stick_u8;
  CHECK(EvdevGamepadDecoder::detect_layout(axes, true) == Layout::Generic);
  // all six, the triggers on Z / RZ: the kernel's gamepad mapping (xpad, hid-playstation)
  axes[Abs::Z] = axes[Abs::RZ] = trigger;
  axes[Abs::RX] = axes[Abs::RY] = stick;
  CHECK(EvdevGamepadDecoder::detect_layout(axes, true) == Layout::Gamepad);
  // all six, the triggers on RX / RY: a DualShock-style pad on hid-generic
  axes[Abs::Z] = axes[Abs::RZ] = stick_u8;
  axes[Abs::RX] = axes[Abs::RY] = trigger;
  CHECK(EvdevGamepadDecoder::detect_layout(axes, true) == Layout::Generic);
  // nothing to go by (every one mid-range): the kernel's mapping
  axes[Abs::RX] = axes[Abs::RY] = stick_u8;
  CHECK(EvdevGamepadDecoder::detect_layout(axes, true) == Layout::Gamepad);
  // both pairs resting low (the kernel's values before a first report are
  // zeros): nothing to go by, so the kernel's mapping
  axes[Abs::Z] = axes[Abs::RZ] = trigger;
  axes[Abs::RX] = axes[Abs::RY] = trigger;
  CHECK(EvdevGamepadDecoder::detect_layout(axes, true) == Layout::Gamepad);
  // RX / RY without Z / RZ: a right stick
  axes[Abs::Z] = axes[Abs::RZ] = AxisInfo{};
  CHECK(EvdevGamepadDecoder::detect_layout(axes, true) == Layout::Gamepad);
}

TEST_CASE("evdev: a DualShock-style pad on hid-generic (Generic layout)") {
  EvdevGamepadDecoder d(Layout::Generic);
  for (uint16_t a : {Abs::X, Abs::Y, Abs::Z, Abs::RZ, Abs::RX, Abs::RY}) {
    d.set_axis_range(a, 0, 255);
  }
  // at rest: sticks centred, triggers released
  d.handle(Ev::ABS, Abs::Z, 128);
  d.handle(Ev::ABS, Abs::RZ, 128);
  d.handle(Ev::ABS, Abs::RX, 0);
  d.handle(Ev::ABS, Abs::RY, 0);
  d.handle(Ev::SYN, Syn::REPORT, 0);
  CHECK(std::abs(d.state().axis(A::RightX)) < 200);
  CHECK(std::abs(d.state().axis(A::RightY)) < 200);
  CHECK(d.state().axis(A::LeftTrigger) == 0);
  CHECK(d.state().axis(A::RightTrigger) == 0);
  d.handle(Ev::ABS, Abs::RX, 255);
  d.handle(Ev::ABS, Abs::Z, 255);
  d.handle(Ev::SYN, Syn::REPORT, 0);
  CHECK(d.state().axis(A::LeftTrigger) == 32767);
  CHECK(d.state().axis(A::RightX) == 32767);
}

TEST_CASE("evdev: a twin-stick pad with no gamepad buttons (Joystick layout)") {
  // cheap "USB Joystick" pads: BTN_TRIGGER and up, the right stick on Z (X) and RZ (Y)
  EvdevGamepadDecoder d(Layout::Joystick);
  for (uint16_t a : {Abs::X, Abs::Y, Abs::Z, Abs::RZ}) {
    d.set_axis_range(a, 0, 255);
  }
  d.handle(Ev::ABS, Abs::Z, 255);
  d.handle(Ev::ABS, Abs::RZ, 128);
  d.handle(Ev::SYN, Syn::REPORT, 0);
  CHECK(d.state().axis(A::RightX) == 32767);
  CHECK(std::abs(d.state().axis(A::RightY)) < 200);
  // as WinMM decodes the same pad (Z, R)
  WinmmJoystick j;
  j.z = 65535;
  CHECK(espp::to_gamepad_state(j).axis(A::RightX) == 32767);
}

TEST_CASE("evdev: resync reads only the axes the device has") {
  // a twist (RZ) and the d-pad as buttons; no rudder, no hat
  EvdevGamepadDecoder d(Layout::Joystick);
  d.set_axis_range(Abs::X, -127, 127);
  d.set_axis_range(Abs::Y, -127, 127);
  d.set_axis_range(Abs::RZ, -127, 127);
  CHECK(d.has_axis(Abs::RZ));
  CHECK_FALSE(d.has_axis(Abs::RUDDER));
  CHECK_FALSE(d.has_axis(Abs::HAT0Y));
  int asked_absent = 0;
  d.resync([](uint16_t code) { return code == Btn::DPAD_UP || code == Btn::JOYSTICK; },
           [&](uint16_t code) -> std::optional<int32_t> {
             if (code == Abs::RZ)
               return 127;
             if (code == Abs::X || code == Abs::Y)
               return 0;
             ++asked_absent; // the kernel would answer with 0
             return 0;
           });
  CHECK(asked_absent == 0);
  CHECK(d.state().axis(A::RightY) == 32767); // RZ, not cleared by an absent rudder
  CHECK(d.state().pressed(B::Up));           // not cleared by an absent hat
  CHECK(d.state().pressed(B::South));
  CHECK_FALSE(d.state().pressed(B::Down));
  // a fresh snapshot: what is no longer down is released
  d.resync([](uint16_t) { return false; }, [](uint16_t) -> std::optional<int32_t> { return 0; });
  CHECK_FALSE(d.state().pressed(B::Up));
  CHECK(d.state().axis(A::RightY) == 0);
}

TEST_CASE("evdev: resync gives the starting state (a throttle at full, a button held)") {
  EvdevGamepadDecoder d(Layout::Joystick);
  d.set_axis_range(Abs::X, 0, 1023);
  d.set_axis_range(Abs::Y, 0, 1023);
  d.set_axis_range(Abs::THROTTLE, 0, 255);
  d.resync(
      [](uint16_t code) { return code == Btn::JOYSTICK + 1; },
      [](uint16_t code) -> std::optional<int32_t> { return code == Abs::THROTTLE ? 255 : 512; });
  CHECK(d.state().axis(A::RightX) == 32767); // a throttle (no Z) is the right stick's X
  CHECK(d.state().pressed(B::East));
  CHECK(std::abs(d.state().axis(A::LeftX)) < 100);
  // an axis that can't be read is left alone
  d.resync([](uint16_t) { return false; },
           [](uint16_t code) -> std::optional<int32_t> {
             if (code == Abs::THROTTLE)
               return std::nullopt;
             return 512;
           });
  CHECK(d.state().axis(A::RightX) == 0);
}

TEST_CASE("evdev: buttons with no position of their own") {
  // xpad with no other d-pad: its d-pad as buttons, then its paddles; the Share button
  EvdevGamepadDecoder g(Layout::Gamepad);
  g.set_trigger_happy_dpad(true);
  g.handle(Ev::KEY, Btn::TRIGGER_HAPPY1, 1);
  g.handle(Ev::KEY, Btn::TRIGGER_HAPPY1 + 3, 1);
  g.handle(Ev::KEY, Btn::TRIGGER_HAPPY1 + 4, 1);
  g.handle(Ev::KEY, Btn::RECORD, 1);
  CHECK(g.state().pressed(B::Left));
  CHECK(g.state().pressed(B::Down));
  CHECK(g.state().pressed(B::Paddle1));
  CHECK(g.state().pressed(B::Capture));
  CHECK_FALSE(g.state().pressed(B::Paddle4));
  // a generic pad's 3rd and 16th buttons; extra buttons on the paddles
  EvdevGamepadDecoder p(Layout::Generic);
  p.handle(Ev::KEY, Btn::C, 1);
  p.handle(Ev::KEY, Btn::GAMEPAD + 0x0f, 1);
  p.handle(Ev::KEY, Btn::TRIGGER_HAPPY1 + 3, 1);
  CHECK(p.state().pressed(B::Paddle1));
  CHECK(p.state().pressed(B::Paddle2));
  CHECK(p.state().pressed(B::Paddle4));
  CHECK_FALSE(p.state().pressed(B::Down));
  // a joystick's 13th to 16th buttons
  EvdevGamepadDecoder j(Layout::Joystick);
  j.handle(Ev::KEY, Btn::JOYSTICK + 12, 1);
  j.handle(Ev::KEY, Btn::JOYSTICK + 15, 1);
  CHECK(j.state().pressed(B::Paddle1));
  CHECK(j.state().pressed(B::Paddle4));
}

TEST_CASE("evdev: a Steam Deck's back grips are paddles, its triggers the spec's HAT2") {
  // hid-steam before kernel 6.17: the back buttons on TRIGGER_HAPPY1..4 (not the
  // d-pad: that is BTN_DPAD_*), the left trackpad on ABS_HAT0X / Y
  EvdevGamepadDecoder d(Layout::Gamepad);
  d.set_axis_range(Abs::HAT2X, 0, 32767);
  d.set_axis_range(Abs::HAT2Y, 0, 32767);
  d.handle(Ev::KEY, Btn::TRIGGER_HAPPY1, 1); // L4
  CHECK(d.state().pressed(B::Paddle1));
  CHECK_FALSE(d.state().pressed(B::Left));
  d.handle(Ev::ABS, Abs::HAT2Y, 32767);
  d.handle(Ev::ABS, Abs::HAT2X, 0);
  CHECK(d.state().axis(A::LeftTrigger) == 32767);
  CHECK(d.state().axis(A::RightTrigger) == 0);
  // a joystick's HAT2 is not a trigger
  EvdevGamepadDecoder j(Layout::Joystick);
  j.handle(Ev::ABS, Abs::HAT2Y, 100);
  CHECK(j.state().axis(A::LeftTrigger) == 0);
}

TEST_CASE("evdev: what real drivers send") {
  // xpad and hid-steam send BTN_X (BTN_NORTH's code) for X, on the west, and
  // BTN_Y (BTN_WEST's) for Y, on the north
  EvdevGamepadDecoder x(Layout::Gamepad);
  x.set_xbox_labels(true);
  x.handle(Ev::KEY, Btn::NORTH, 1); // BTN_X: the X button
  CHECK(x.state().pressed(B::West));
  CHECK_FALSE(x.state().pressed(B::North));
  x.handle(Ev::KEY, Btn::NORTH, 0);
  x.handle(Ev::KEY, Btn::WEST, 1); // BTN_Y: the Y button
  CHECK(x.state().pressed(B::North));
  // hid-playstation and hid-nintendo follow the spec: by position
  EvdevGamepadDecoder ps(Layout::Gamepad);
  ps.handle(Ev::KEY, Btn::NORTH, 1); // triangle
  CHECK(ps.state().pressed(B::North));

  // the Steam Deck: its trackpad on ABS_HAT0X / Y (+-32767) is not a d-pad,
  // and its trackpad clicks and quick-access button (BTN_THUMB, BTN_THUMB2,
  // BTN_BASE) press nothing on a gamepad
  EvdevGamepadDecoder deck(Layout::Gamepad);
  deck.set_axis_range(Abs::HAT0X, -32767, 32767);
  deck.set_axis_range(Abs::HAT0Y, -32767, 32767);
  deck.handle(Ev::ABS, Abs::HAT0X, 3000);
  deck.handle(Ev::ABS, Abs::HAT0Y, -2000);
  deck.handle(Ev::KEY, Btn::JOYSTICK + 1, 1); // BTN_THUMB
  deck.handle(Ev::KEY, Btn::JOYSTICK + 2, 1); // BTN_THUMB2
  deck.handle(Ev::KEY, Btn::JOYSTICK + 6, 1); // BTN_BASE
  CHECK(deck.state() == GamepadState{});
  deck.handle(Ev::KEY, Btn::DPAD_UP, 1);
  CHECK(deck.state().pressed(B::Up));
  // a hat with a hat's range is the d-pad
  EvdevGamepadDecoder hat(Layout::Gamepad);
  hat.set_axis_range(Abs::HAT0X, -1, 1);
  hat.handle(Ev::ABS, Abs::HAT0X, 1);
  CHECK(hat.state().pressed(B::Right));

  // kernel 6.17 on: grip buttons (the Elite's P1..P4, the Deck's back buttons)
  EvdevGamepadDecoder elite(Layout::Gamepad);
  elite.handle(Ev::KEY, Btn::GRIPR, 1);
  elite.handle(Ev::KEY, Btn::GRIPR2, 1);
  elite.handle(Ev::KEY, Btn::GRIPL, 1);
  elite.handle(Ev::KEY, Btn::GRIPL2, 1);
  CHECK(elite.state().pressed(B::Paddle1));
  CHECK(elite.state().pressed(B::Paddle2));
  CHECK(elite.state().pressed(B::Paddle3));
  CHECK(elite.state().pressed(B::Paddle4));
  // and before: xpad's Elite paddles on TRIGGER_HAPPY5..8, in the same order
  EvdevGamepadDecoder old_elite(Layout::Gamepad);
  old_elite.handle(Ev::KEY, Btn::TRIGGER_HAPPY1 + 4, 1);
  old_elite.handle(Ev::KEY, Btn::TRIGGER_HAPPY1 + 7, 1);
  CHECK(old_elite.state().pressed(B::Paddle1));
  CHECK(old_elite.state().pressed(B::Paddle4));
  // resync reads the grips too
  EvdevGamepadDecoder r(Layout::Gamepad);
  r.resync([](uint16_t code) { return code == Btn::GRIPL2; },
           [](uint16_t) -> std::optional<int32_t> { return 0; });
  CHECK(r.state().pressed(B::Paddle4));

  // xpad's Xbox 360 wireless receiver (before 6.17): the d-pad on both the hat
  // and TRIGGER_HAPPY1..4, which are then the d-pad, not paddles
  EvdevGamepadDecoder w(Layout::Gamepad);
  w.set_trigger_happy_dpad(true);
  w.set_axis_range(Abs::HAT0X, -1, 1);
  w.handle(Ev::ABS, Abs::HAT0X, -1);
  w.handle(Ev::KEY, Btn::TRIGGER_HAPPY1, 1); // left
  w.handle(Ev::SYN, Syn::REPORT, 0);
  CHECK(w.state().pressed(B::Left));
  CHECK_FALSE(w.state().pressed(B::Paddle1));
  w.handle(Ev::ABS, Abs::HAT0X, 0);
  CHECK(w.state().pressed(B::Left)); // the button still holds it
  w.handle(Ev::KEY, Btn::TRIGGER_HAPPY1, 0);
  CHECK_FALSE(w.state().pressed(B::Left));
}

TEST_CASE("evdev: the joystick layout's right stick, and HAT2 off a joystick") {
  // with both Z and a throttle, Z is the right stick's X
  EvdevGamepadDecoder j(Layout::Joystick);
  j.set_axis_range(Abs::Z, 0, 255);
  j.set_axis_range(Abs::THROTTLE, 0, 255);
  j.handle(Ev::ABS, Abs::Z, 255);
  j.handle(Ev::ABS, Abs::THROTTLE, 0);
  CHECK(j.state().axis(A::RightX) == 32767);
  // HAT2X is not a trigger on a joystick
  j.handle(Ev::ABS, Abs::HAT2X, 100);
  CHECK(j.state().axis(A::RightTrigger) == 0);
}

TEST_CASE("evdev: set_state forgets a hat direction") {
  EvdevGamepadDecoder d(Layout::Gamepad);
  d.handle(Ev::ABS, Abs::HAT0Y, -1);
  CHECK(d.state().pressed(B::Up));
  d.set_state(GamepadState{});
  d.handle(Ev::KEY, Btn::DPAD_UP, 1);
  d.handle(Ev::KEY, Btn::DPAD_UP, 0);
  CHECK_FALSE(d.state().pressed(B::Up));
}

TEST_CASE("evdev: codes that share a button hold it until all are released") {
  // a joystick's 13th button and its 17th (TRIGGER_HAPPY1) both land on Paddle1
  EvdevGamepadDecoder j(Layout::Joystick);
  j.handle(Ev::KEY, Btn::JOYSTICK + 12, 1);
  j.handle(Ev::KEY, Btn::TRIGGER_HAPPY1, 1);
  j.handle(Ev::KEY, Btn::TRIGGER_HAPPY1, 0);
  CHECK(j.state().pressed(B::Paddle1));
  j.handle(Ev::KEY, Btn::JOYSTICK + 12, 0);
  CHECK_FALSE(j.state().pressed(B::Paddle1));
  // BTN_Z and KEY_RECORD on Capture
  EvdevGamepadDecoder g(Layout::Gamepad);
  g.handle(Ev::KEY, Btn::Z, 1);
  g.handle(Ev::KEY, Btn::RECORD, 1);
  g.handle(Ev::KEY, Btn::RECORD, 0);
  CHECK(g.state().pressed(B::Capture));
  // a d-pad button and the hat: releasing the hat leaves the held button pressed
  g.handle(Ev::KEY, Btn::DPAD_UP, 1);
  g.handle(Ev::ABS, Abs::HAT0Y, -1);
  g.handle(Ev::ABS, Abs::HAT0Y, 0);
  CHECK(g.state().pressed(B::Up));
  g.handle(Ev::KEY, Btn::DPAD_UP, 0);
  CHECK_FALSE(g.state().pressed(B::Up));
  g.handle(Ev::ABS, Abs::HAT0Y, 1);
  CHECK(g.state().pressed(B::Down));
  // a fresh state forgets what was held
  g.set_state(GamepadState{});
  g.handle(Ev::KEY, Btn::Z, 0);
  CHECK_FALSE(g.state().pressed(B::Capture));
}

TEST_CASE("evdev: values outside an axis' range clamp, never wrap") {
  EvdevGamepadDecoder d(Layout::Gamepad);
  d.set_axis_range(Abs::X, 0, 1);
  d.set_axis_range(Abs::Z, 0, 1);
  CHECK(d.scale(Abs::X, 100000, false) == 32767);
  CHECK(d.scale(Abs::X, -100000, false) == -32767);
  CHECK(d.scale(Abs::Z, 100000, true) == 32767);
  CHECK(d.scale(Abs::Z, -5, true) == 0);
  d.set_axis_range(Abs::Y, INT32_MIN, INT32_MAX);
  CHECK(d.scale(Abs::Y, INT32_MAX, false) == 32767);
  CHECK(d.scale(Abs::Y, INT32_MIN, false) == -32767);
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
  d.handle(Ev::ABS, Abs::RZ, 127);   // twisted right: the right stick's Y (WinMM's R)
  d.handle(Ev::ABS, Abs::THROTTLE, 0);     // throttle back: its X (WinMM's Z, as there is no Z)
  d.handle(Ev::KEY, Btn::JOYSTICK, 1);     // trigger -> south
  d.handle(Ev::KEY, Btn::JOYSTICK + 4, 1); // top2 -> L1
  d.handle(Ev::KEY, Btn::JOYSTICK + 11, 1); // base6 -> R3
  d.handle(Ev::SYN, Syn::REPORT, 0);
  const auto &s = d.state();
  CHECK(s.axis(A::LeftY) == -32767);
  CHECK(s.axis(A::RightX) == -32767);
  CHECK(s.axis(A::RightY) == 32767);
  CHECK(s.pressed(B::South));
  CHECK(s.pressed(B::L1));
  CHECK(s.pressed(B::R3));
  // extra buttons are paddles
  d.handle(Ev::KEY, Btn::TRIGGER_HAPPY1 + 2, 1);
  CHECK(d.state().pressed(B::Paddle3));
  // a rudder is used only with no RZ: this one has RZ
  d.set_axis_range(Abs::RUDDER, -127, 127);
  d.handle(Ev::ABS, Abs::RUDDER, -127);
  CHECK(d.state().axis(A::RightY) == 32767);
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
  j.pov = 4500;                 // up-right (only with JOY_RETURNPOVCTS)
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
  small.ranges.fill({0, 1023});
  small.x = 1023;
  small.y = 0;
  CHECK(espp::to_gamepad_state(small).axis(A::LeftX) == 32767);
  CHECK(espp::to_gamepad_state(small).axis(A::LeftY) == -32767);
}

TEST_CASE("WinMM: each axis its own range; what the device lacks stays centred") {
  WinmmJoystick j;
  j.ranges[WinmmJoystick::X] = {0, 1023};
  j.ranges[WinmmJoystick::Z] = {0, 255};
  j.x = 1023;
  j.z = 255;
  j.y = 32767;
  GamepadState s = espp::to_gamepad_state(j);
  CHECK(s.axis(A::LeftX) == 32767);
  CHECK(s.axis(A::RightX) == 32767);
  // a two-axis stick with no hat: absent axes read 0, and dwPOV 0 is not "up"
  WinmmJoystick two;
  two.has = {true, true, false, false, false, false};
  two.has_pov = false;
  two.z = two.r = two.u = two.v = 0;
  two.pov = 0;
  s = espp::to_gamepad_state(two);
  CHECK(s.axis(A::RightX) == 0);
  CHECK(s.axis(A::RightY) == 0);
  CHECK(s.axis(A::LeftTrigger) == 0);
  CHECK_FALSE(s.pressed(B::Up));
  // the triggers: U left, V right
  WinmmJoystick tr;
  tr.u = 0;
  tr.v = 65535;
  s = espp::to_gamepad_state(tr);
  CHECK(s.axis(A::LeftTrigger) == 0);
  CHECK(s.axis(A::RightTrigger) == 32767);
  // buttons 13..16 on the paddles, as an evdev joystick's
  WinmmJoystick many;
  many.buttons = (1u << 12) | (1u << 15);
  s = espp::to_gamepad_state(many);
  CHECK(s.pressed(B::Paddle1));
  CHECK(s.pressed(B::Paddle4));
  // an axis with an empty range (min == max) stays centred
  WinmmJoystick flat;
  flat.ranges[WinmmJoystick::Z] = {0, 0};
  flat.ranges[WinmmJoystick::U] = {5, 5};
  flat.z = 0;
  flat.u = 5;
  s = espp::to_gamepad_state(flat);
  CHECK(s.axis(A::RightX) == 0);
  CHECK(s.axis(A::LeftTrigger) == 0);
  // out of range clamps
  WinmmJoystick wild;
  wild.ranges[WinmmJoystick::X] = {100, 200};
  wild.x = 65535;
  CHECK(espp::to_gamepad_state(wild).axis(A::LeftX) == 32767);
}

TEST_CASE("WinMM: a hat reporting continuous angles") {
  auto pressed = [](uint32_t pov) {
    WinmmJoystick j;
    j.pov = pov;
    GamepadState s = espp::to_gamepad_state(j);
    return std::array<bool, 4>{s.pressed(B::Up), s.pressed(B::Right), s.pressed(B::Down),
                               s.pressed(B::Left)};
  };
  using P = std::array<bool, 4>;
  CHECK(pressed(0) == P{true, false, false, false});
  CHECK(pressed(1500) == P{true, false, false, false}); // 15 degrees: still up
  CHECK(pressed(4400) == P{true, true, false, false});  // near the diagonal
  CHECK(pressed(9000) == P{false, true, false, false});
  CHECK(pressed(13500) == P{false, true, true, false});
  CHECK(pressed(18000) == P{false, false, true, false});
  CHECK(pressed(31500) == P{true, false, false, true});
  CHECK(pressed(35900) == P{true, false, false, false});
  CHECK(pressed(WinmmJoystick::POV_CENTERED) == P{false, false, false, false});
}
