#pragma once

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
 * @details Platform-free; espp::HostGamepad fills it from joyGetPosEx.
 */
struct WinmmJoystick {
  static constexpr uint32_t POV_CENTERED = 0xFFFF; ///< JOY_POVCENTERED

  uint32_t x{32767}; ///< dwXpos, 0..65535 (Config::range_max), left to right
  uint32_t y{32767}; ///< dwYpos, top to bottom
  uint32_t z{32767}; ///< dwZpos
  uint32_t r{32767}; ///< dwRpos (rudder / twist)
  uint32_t u{32767}; ///< dwUpos
  uint32_t v{32767}; ///< dwVpos
  uint32_t buttons{0};          ///< dwButtons: bit n = button n + 1
  uint32_t pov{POV_CENTERED};   ///< dwPOV: hundredths of a degree clockwise from up
  uint32_t range_min{0};        ///< the axes' minimum (JOYCAPS wXmin...), usually 0
  uint32_t range_max{65535};    ///< the axes' maximum (JOYCAPS wXmax...), usually 65535
};

/**
 * @brief A GamepadState from a WinMM joystick.
 *
 * @details Generic devices number their buttons and axes in no standard
 *          order; this follows the most common one (DirectInput's): X / Y the
 *          left stick, Z / R the right stick (R twists a flight-style
 *          joystick), U / V the triggers, and buttons 1..12 on the face
 *          buttons, the bumpers, the trigger buttons, Select / Start and the
 *          stick clicks. The POV hat is the d-pad. Use an espp::GamepadMap to
 *          rearrange a device that differs.
 * @param j The position.
 * @return The state.
 */
inline GamepadState to_gamepad_state(const WinmmJoystick &j) {
  using B = GamepadState::Button;
  using A = GamepadState::Axis;
  GamepadState s;
  const int64_t lo = j.range_min, hi = j.range_max > j.range_min ? j.range_max : j.range_min + 1;
  auto stick = [&](uint32_t v) {
    return static_cast<int32_t>((2 * static_cast<int64_t>(v) - lo - hi) * GamepadState::AXIS_MAX /
                                (hi - lo));
  };
  auto trigger = [&](uint32_t v) {
    return static_cast<int32_t>((static_cast<int64_t>(v) - lo) * GamepadState::AXIS_MAX / (hi - lo));
  };
  s.set(A::LeftX, stick(j.x));
  s.set(A::LeftY, stick(j.y));
  s.set(A::RightX, stick(j.z));
  s.set(A::RightY, stick(j.r));
  s.set(A::LeftTrigger, trigger(j.u));
  s.set(A::RightTrigger, trigger(j.v));
  constexpr B order[] = {B::South, B::East, B::West,   B::North, B::L1, B::R1,
                         B::L2,    B::R2,   B::Select, B::Start, B::L3, B::R3};
  for (uint32_t i = 0; i < sizeof(order) / sizeof(order[0]); i++) {
    s.set(order[i], (j.buttons >> i) & 1u);
  }
  if (j.pov != WinmmJoystick::POV_CENTERED && j.pov < 36000) {
    // eight directions: up is 0, clockwise; a diagonal presses two
    const uint32_t d = j.pov;
    s.set(B::Up, d >= 31500 || d <= 4500);
    s.set(B::Right, d >= 4500 && d <= 13500);
    s.set(B::Down, d >= 13500 && d <= 22500);
    s.set(B::Left, d >= 22500 && d <= 31500);
  }
  return s;
}

} // namespace espp
