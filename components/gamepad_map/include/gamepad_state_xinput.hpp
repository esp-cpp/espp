#pragma once

#include <algorithm>
#include <array>
#include <cstdint>

#include "gamepad_state.hpp"

namespace espp {

/**
 * @brief Windows XInput's gamepad report (XINPUT_GAMEPAD), field for field.
 *
 * @details Platform-free, so decoding builds and is tested anywhere;
 *          espp::HostGamepad (espp's host library) fills it from
 *          XInputGetState on Windows.
 */
struct XInputGamepad {
  /// @name wButtons bits (XINPUT_GAMEPAD_*)
  /// @{
  static constexpr uint16_t DPAD_UP = 0x0001;
  static constexpr uint16_t DPAD_DOWN = 0x0002;
  static constexpr uint16_t DPAD_LEFT = 0x0004;
  static constexpr uint16_t DPAD_RIGHT = 0x0008;
  static constexpr uint16_t START = 0x0010;
  static constexpr uint16_t BACK = 0x0020;
  static constexpr uint16_t LEFT_THUMB = 0x0040;
  static constexpr uint16_t RIGHT_THUMB = 0x0080;
  static constexpr uint16_t LEFT_SHOULDER = 0x0100;
  static constexpr uint16_t RIGHT_SHOULDER = 0x0200;
  static constexpr uint16_t GUIDE = 0x0400; ///< only through XInputGetStateEx
  static constexpr uint16_t A = 0x1000;
  static constexpr uint16_t B = 0x2000;
  static constexpr uint16_t X = 0x4000;
  static constexpr uint16_t Y = 0x8000;
  /// @}

  uint16_t buttons{0};      ///< wButtons
  uint8_t left_trigger{0};  ///< bLeftTrigger, 0..255
  uint8_t right_trigger{0}; ///< bRightTrigger, 0..255
  int16_t thumb_lx{0};      ///< sThumbLX, -32768..32767, right positive
  int16_t thumb_ly{0};      ///< sThumbLY, -32768..32767, UP positive
  int16_t thumb_rx{0};      ///< sThumbRX
  int16_t thumb_ry{0};      ///< sThumbRY, up positive
};

/**
 * @brief A GamepadState from an XInput report.
 *
 * @details XInput's sticks grow upwards and GamepadState's downwards, so Y is
 *          negated (and -32768 clamped to -32767); the triggers are scaled
 *          from 0..255 to 0..32767. XInput has no trigger buttons: L2 / R2 are
 *          left unpressed. XInput's own dead zones are not applied: leave that
 *          to espp::Joystick.
 * @param g The report.
 * @return The state.
 */
inline GamepadState to_gamepad_state(const XInputGamepad &g) {
  using B = GamepadState::Button;
  using A = GamepadState::Axis;
  GamepadState s;
  auto on = [&](uint16_t bit) { return (g.buttons & bit) != 0; };
  s.set(B::South, on(XInputGamepad::A));
  s.set(B::East, on(XInputGamepad::B));
  s.set(B::West, on(XInputGamepad::X));
  s.set(B::North, on(XInputGamepad::Y));
  s.set(B::L1, on(XInputGamepad::LEFT_SHOULDER));
  s.set(B::R1, on(XInputGamepad::RIGHT_SHOULDER));
  s.set(B::L3, on(XInputGamepad::LEFT_THUMB));
  s.set(B::R3, on(XInputGamepad::RIGHT_THUMB));
  s.set(B::Select, on(XInputGamepad::BACK));
  s.set(B::Start, on(XInputGamepad::START));
  s.set(B::Home, on(XInputGamepad::GUIDE));
  s.set(B::Up, on(XInputGamepad::DPAD_UP));
  s.set(B::Down, on(XInputGamepad::DPAD_DOWN));
  s.set(B::Left, on(XInputGamepad::DPAD_LEFT));
  s.set(B::Right, on(XInputGamepad::DPAD_RIGHT));
  s.set(A::LeftX, g.thumb_lx);
  s.set(A::LeftY, -static_cast<int32_t>(g.thumb_ly));
  s.set(A::RightX, g.thumb_rx);
  s.set(A::RightY, -static_cast<int32_t>(g.thumb_ry));
  s.set(A::LeftTrigger, g.left_trigger * GamepadState::AXIS_MAX / 255);
  s.set(A::RightTrigger, g.right_trigger * GamepadState::AXIS_MAX / 255);
  return s;
}

/**
 * @brief A Windows multimedia (WinMM) joystick's position (JOYINFOEX), field
 *        for field: what generic HID joysticks and gamepads report on Windows
 *        when they are not XInput devices.
 *
 * @details Platform-free; espp::HostGamepad fills it from joyGetPosEx and the
 *          device's capabilities (joyGetDevCaps).
 */
struct WinmmJoystick {
  static constexpr uint32_t POV_CENTERED = 0xFFFF; ///< JOY_POVCENTERED

  /// @brief One axis' range (JOYCAPS wXmin / wXmax, wYmin / wYmax, ...).
  struct Range {
    uint32_t minimum{0};     ///< usually 0
    uint32_t maximum{65535}; ///< usually 65535
  };
  /// @brief The axes, in JOYINFOEX's order.
  enum Axis : uint8_t { X, Y, Z, R, U, V, AXIS_COUNT };

  uint32_t x{32767};          ///< dwXpos, left to right
  uint32_t y{32767};          ///< dwYpos, top to bottom
  uint32_t z{32767};          ///< dwZpos (a throttle on a flight stick)
  uint32_t r{32767};          ///< dwRpos (rudder / twist)
  uint32_t u{32767};          ///< dwUpos
  uint32_t v{32767};          ///< dwVpos
  uint32_t buttons{0};        ///< dwButtons: bit n = button n + 1
  uint32_t pov{POV_CENTERED}; ///< dwPOV: hundredths of a degree clockwise from up
  /// Each axis' range, by Axis.
  std::array<Range, AXIS_COUNT> ranges{};
  /// Which axes the device has (JOYCAPS_HASZ, _HASR, _HASU, _HASV; it always
  /// has X and Y), by Axis. An axis it lacks is left centred (or released).
  std::array<bool, AXIS_COUNT> has{true, true, true, true, true, true};
  /// Whether it has a POV hat (JOYCAPS_HASPOV). Without one, pov is ignored.
  bool has_pov{true};
};

/**
 * @brief A GamepadState from a WinMM joystick.
 *
 * @details Generic devices number their buttons and axes in no standard
 *          order. The axes follow the usual one: X / Y the left stick, Z / R
 *          the right stick (Z a flight stick's throttle, R its twist), U / V
 *          the triggers. The buttons go in the same order as on Linux (an
 *          evdev joystick's, EvdevGamepadDecoder's Joystick layout), so a
 *          device decodes alike on both: 1..12 on South, East, West, North, the
 *          bumpers, the trigger buttons, Select / Start and the stick clicks,
 *          13..16 on the paddles. Many pads number their face buttons
 *          otherwise (a DualShock 4 or a Logitech F310 in DirectInput mode:
 *          West, South, East, North); rearrange those with an
 *          espp::GamepadMap. The POV hat is the d-pad in eight directions: each
 *          of up, right, down and left covers 67.5 degrees either side of it,
 *          so a hat reporting continuous angles (JOY_RETURNPOVCTS) gives a
 *          diagonal in the 45 degrees around one. Axes and a hat the device
 *          lacks, and an axis whose range is empty, are left centred and
 *          released.
 * @param j The position.
 * @return The state.
 */
inline GamepadState to_gamepad_state(const WinmmJoystick &j) {
  using B = GamepadState::Button;
  using A = GamepadState::Axis;
  GamepadState s;
  // (GamepadState::set clamps; the arithmetic is 64-bit, so nothing wraps first)
  auto from_min = [&](WinmmJoystick::Axis a, uint32_t v, int64_t &span) {
    const int64_t lo = j.ranges[a].minimum;
    span = static_cast<int64_t>(j.ranges[a].maximum) - lo;
    return static_cast<int64_t>(v) - lo;
  };
  // an axis the device lacks, or one with an empty range, stays centred (released)
  auto usable = [&](WinmmJoystick::Axis a) {
    return j.has[a] && j.ranges[a].maximum > j.ranges[a].minimum;
  };
  auto stick = [&](A axis, WinmmJoystick::Axis a, uint32_t v) {
    if (usable(a)) {
      int64_t span = 1;
      const int64_t d = from_min(a, v, span);
      s.set(axis, static_cast<int32_t>(
                      std::clamp<int64_t>((2 * d - span) * GamepadState::AXIS_MAX / span,
                                          -GamepadState::AXIS_MAX, GamepadState::AXIS_MAX)));
    }
  };
  auto trigger = [&](A axis, WinmmJoystick::Axis a, uint32_t v) {
    if (usable(a)) {
      int64_t span = 1;
      const int64_t d = from_min(a, v, span);
      s.set(axis, static_cast<int32_t>(std::clamp<int64_t>(d * GamepadState::AXIS_MAX / span, 0,
                                                           GamepadState::AXIS_MAX)));
    }
  };
  stick(A::LeftX, WinmmJoystick::X, j.x);
  stick(A::LeftY, WinmmJoystick::Y, j.y);
  stick(A::RightX, WinmmJoystick::Z, j.z);
  stick(A::RightY, WinmmJoystick::R, j.r);
  trigger(A::LeftTrigger, WinmmJoystick::U, j.u);
  trigger(A::RightTrigger, WinmmJoystick::V, j.v);
  constexpr B order[] = {B::South,   B::East,    B::West,    B::North,  B::L1, B::R1,
                         B::L2,      B::R2,      B::Select,  B::Start,  B::L3, B::R3,
                         B::Paddle1, B::Paddle2, B::Paddle3, B::Paddle4};
  for (uint32_t i = 0; i < sizeof(order) / sizeof(order[0]); i++) {
    s.set(order[i], (j.buttons >> i) & 1u);
  }
  if (j.has_pov && j.pov != WinmmJoystick::POV_CENTERED && j.pov < 36000) {
    // eight directions: up is 0, clockwise; each of the four covers 67.5
    // degrees either side, so the 45 degrees around a diagonal press two
    const uint32_t d = j.pov;
    s.set(B::Up, d < 6750 || d > 29250);
    s.set(B::Right, d > 2250 && d < 15750);
    s.set(B::Down, d > 11250 && d < 24750);
    s.set(B::Left, d > 20250 && d < 33750);
  }
  return s;
}

} // namespace espp
