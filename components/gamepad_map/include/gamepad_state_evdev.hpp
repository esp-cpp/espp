#pragma once

#include <array>
#include <cstdint>

#include "gamepad_state.hpp"

namespace espp {

/**
 * @brief Decodes a Linux input device's events (evdev) into a GamepadState.
 *
 * @details Platform-free: it takes the (type, code, value) of each
 *          `struct input_event` and the axes' ranges (`EVIOCGABS`), using the
 *          kernel's event codes (linux/input-event-codes.h) as plain numbers,
 *          so it builds and is tested anywhere. espp::HostGamepad (espp's host
 *          library) reads the device and feeds it.
 *
 *          The kernel's gamepad API (Documentation/input/gamepad.rst) names
 *          face buttons by position (BTN_SOUTH, BTN_EAST, ...), as GamepadState
 *          does, so most controllers decode as they are. Their analog axes
 *          differ by family; Layout picks how:
 *          - Gamepad: the right stick on ABS_RX / ABS_RY and the triggers on
 *            ABS_Z / ABS_RZ (Xbox, PlayStation, Switch Pro and most pads the
 *            kernel has a driver for).
 *          - Generic: the right stick on ABS_Z / ABS_RZ and the triggers on
 *            ABS_BRAKE / ABS_GAS (generic HID gamepads).
 *          - Joystick: a flight-style or assistive joystick: the stick on
 *            ABS_X / ABS_Y, a twist on ABS_RZ as the right stick's X, a
 *            throttle (ABS_THROTTLE or ABS_Z) as the right stick's Y, and its
 *            buttons (BTN_TRIGGER, BTN_THUMB, ...) on the face buttons, the
 *            bumpers and the triggers in order.
 *
 *          Each axis is scaled from its reported range to GamepadState's
 *          (-32767..32767 for sticks, Y down as evdev reports it; 0..32767 for
 *          triggers). The axis' own dead zone (absinfo.flat) is not applied:
 *          leave that to espp::Joystick, where it is tuned per user.
 *
 *          A state is complete at each EV_SYN / SYN_REPORT; handle() says so.
 *          SYN_DROPPED means events were lost: re-read the device's state
 *          (HostGamepad does) and call set_state().
 */
class EvdevGamepadDecoder {
public:
  /// @brief Event types (linux/input-event-codes.h EV_*).
  /// @note Nested, not EV_KEY etc.: those are macros once linux/input.h is included.
  struct Ev {
    static constexpr uint16_t SYN = 0x00; ///< EV_SYN
    static constexpr uint16_t KEY = 0x01; ///< EV_KEY
    static constexpr uint16_t ABS = 0x03; ///< EV_ABS
  };
  /// @brief EV_SYN codes.
  struct Syn {
    static constexpr uint16_t REPORT = 0;  ///< SYN_REPORT: a state is complete
    static constexpr uint16_t DROPPED = 3; ///< SYN_DROPPED: events were lost
  };
  /// @brief Absolute axis codes (ABS_*).
  struct Abs {
    static constexpr uint16_t X = 0x00;
    static constexpr uint16_t Y = 0x01;
    static constexpr uint16_t Z = 0x02;
    static constexpr uint16_t RX = 0x03;
    static constexpr uint16_t RY = 0x04;
    static constexpr uint16_t RZ = 0x05;
    static constexpr uint16_t THROTTLE = 0x06;
    static constexpr uint16_t RUDDER = 0x07;
    static constexpr uint16_t GAS = 0x09;
    static constexpr uint16_t BRAKE = 0x0a;
    static constexpr uint16_t HAT0X = 0x10;
    static constexpr uint16_t HAT0Y = 0x11;
    static constexpr uint16_t COUNT = 0x40; ///< ABS_CNT: number of axis codes
  };
  /// @brief Button codes (BTN_*).
  struct Btn {
    static constexpr uint16_t JOYSTICK = 0x120; ///< BTN_TRIGGER: a joystick's first button
    static constexpr uint16_t GAMEPAD = 0x130;  ///< BTN_SOUTH: a gamepad's first button
    static constexpr uint16_t SOUTH = 0x130;
    static constexpr uint16_t EAST = 0x131;
    static constexpr uint16_t C = 0x132;
    static constexpr uint16_t NORTH = 0x133;
    static constexpr uint16_t WEST = 0x134;
    static constexpr uint16_t Z = 0x135;
    static constexpr uint16_t TL = 0x136;
    static constexpr uint16_t TR = 0x137;
    static constexpr uint16_t TL2 = 0x138;
    static constexpr uint16_t TR2 = 0x139;
    static constexpr uint16_t SELECT = 0x13a;
    static constexpr uint16_t START = 0x13b;
    static constexpr uint16_t MODE = 0x13c;
    static constexpr uint16_t THUMBL = 0x13d;
    static constexpr uint16_t THUMBR = 0x13e;
    static constexpr uint16_t DPAD_UP = 0x220;
    static constexpr uint16_t DPAD_DOWN = 0x221;
    static constexpr uint16_t DPAD_LEFT = 0x222;
    static constexpr uint16_t DPAD_RIGHT = 0x223;
    static constexpr uint16_t TRIGGER_HAPPY1 = 0x2c0; ///< extra buttons (paddles)
  };

  /// How the device's analog axes map to GamepadState (see the class notes).
  enum class Layout : uint8_t {
    Gamepad,  ///< right stick Abs::RX / Abs::RY, triggers Abs::Z / Abs::RZ
    Generic,  ///< right stick Abs::Z / Abs::RZ, triggers Abs::BRAKE / Abs::GAS
    Joystick, ///< stick Abs::X / Abs::Y, twist Abs::RZ, throttle Abs::THROTTLE or Abs::Z
  };

  /**
   * @brief The layout a device most likely uses, from what it reports.
   * @param has_abs Whether the device reports each absolute axis (EVIOCGBIT(Ev::ABS)).
   * @param has_gamepad_buttons Whether it reports Btn::GAMEPAD (Btn::SOUTH).
   * @return Joystick without gamepad buttons; Gamepad with Abs::RX and Abs::RY;
   *         Generic otherwise.
   */
  static constexpr Layout detect_layout(const std::array<bool, Abs::COUNT> &has_abs,
                                        bool has_gamepad_buttons) {
    if (!has_gamepad_buttons) {
      return Layout::Joystick;
    }
    if (has_abs[Abs::RX] && has_abs[Abs::RY]) {
      return Layout::Gamepad;
    }
    return Layout::Generic;
  }

  /// @brief A decoder for a layout; set each axis' range before its events arrive.
  explicit constexpr EvdevGamepadDecoder(Layout layout = Layout::Gamepad)
      : layout_(layout) {}

  /// @brief The layout.
  constexpr Layout layout() const { return layout_; }

  /**
   * @brief Set an axis' range (EVIOCGABS: absinfo.minimum / maximum).
   * @param code The ABS_ code.
   * @param minimum The smallest value it reports.
   * @param maximum The largest value it reports.
   * @note Without a range (or with maximum <= minimum) the axis' values are
   *       taken as already in GamepadState's range.
   */
  constexpr void set_axis_range(uint16_t code, int32_t minimum, int32_t maximum) {
    if (code < Abs::COUNT) {
      ranges_[code] = {minimum, maximum};
    }
  }

  /**
   * @brief Take one event.
   * @param type The event's type (Ev::KEY, Ev::ABS, Ev::SYN...).
   * @param code The event's code.
   * @param value The event's value.
   * @return True at Syn::REPORT: the state is complete.
   */
  constexpr bool handle(uint16_t type, uint16_t code, int32_t value) {
    switch (type) {
    case Ev::KEY:
      on_key(code, value != 0);
      return false;
    case Ev::ABS:
      on_abs(code, value);
      return false;
    case Ev::SYN:
      return code == Syn::REPORT;
    default:
      return false;
    }
  }

  /// @brief The state so far.
  constexpr const GamepadState &state() const { return state_; }

  /// @brief Replace the state (after Syn::DROPPED, from a fresh read of the device).
  constexpr void set_state(const GamepadState &s) { state_ = s; }

  /**
   * @brief An axis value scaled to GamepadState's range.
   * @param code The ABS_ code (for its range).
   * @param value The raw value.
   * @param trigger True for a 0..32767 trigger, false for a -32767..32767 stick axis.
   * @return The scaled value.
   */
  constexpr int32_t scale(uint16_t code, int32_t value, bool trigger) const {
    if (code >= Abs::COUNT || ranges_[code].maximum <= ranges_[code].minimum) {
      return value;
    }
    const int64_t lo = ranges_[code].minimum, hi = ranges_[code].maximum;
    const int64_t m = GamepadState::AXIS_MAX;
    if (trigger) {
      return static_cast<int32_t>((static_cast<int64_t>(value) - lo) * m / (hi - lo));
    }
    // centre at the middle of the range: (2v - lo - hi) / (hi - lo) in -1..1
    return static_cast<int32_t>((2 * static_cast<int64_t>(value) - lo - hi) * m / (hi - lo));
  }

protected:
  struct Range {
    int32_t minimum{0};
    int32_t maximum{0};
  };

  constexpr void set_axis(GamepadState::Axis a, uint16_t code, int32_t value) {
    state_.set(a, scale(code, value, GamepadState::is_trigger(a)));
  }

  constexpr void on_abs(uint16_t code, int32_t value) {
    using A = GamepadState::Axis;
    using B = GamepadState::Button;
    switch (code) {
    case Abs::X:
      set_axis(A::LeftX, code, value);
      return;
    case Abs::Y:
      set_axis(A::LeftY, code, value);
      return;
    case Abs::HAT0X:
      state_.set(B::Left, value < 0);
      state_.set(B::Right, value > 0);
      return;
    case Abs::HAT0Y:
      state_.set(B::Up, value < 0);
      state_.set(B::Down, value > 0);
      return;
    default:
      break;
    }
    switch (layout_) {
    case Layout::Gamepad:
      if (code == Abs::RX)
        set_axis(A::RightX, code, value);
      else if (code == Abs::RY)
        set_axis(A::RightY, code, value);
      else if (code == Abs::Z)
        set_axis(A::LeftTrigger, code, value);
      else if (code == Abs::RZ)
        set_axis(A::RightTrigger, code, value);
      break;
    case Layout::Generic:
      if (code == Abs::Z)
        set_axis(A::RightX, code, value);
      else if (code == Abs::RZ)
        set_axis(A::RightY, code, value);
      else if (code == Abs::BRAKE)
        set_axis(A::LeftTrigger, code, value);
      else if (code == Abs::GAS)
        set_axis(A::RightTrigger, code, value);
      break;
    case Layout::Joystick:
      if (code == Abs::RZ || code == Abs::RUDDER)
        set_axis(A::RightX, code, value);
      else if (code == Abs::THROTTLE || code == Abs::Z)
        set_axis(A::RightY, code, value);
      break;
    }
  }

  constexpr void on_key(uint16_t code, bool down) {
    using B = GamepadState::Button;
    // a joystick's buttons, in order: trigger, thumb, thumb2, top, top2,
    // pinkie, base..base6
    if (code >= Btn::JOYSTICK && code < Btn::JOYSTICK + 12) {
      constexpr B order[] = {B::South, B::East, B::West, B::North, B::L1,     B::R1,
                             B::L2,    B::R2,   B::Select, B::Start, B::L3, B::R3};
      state_.set(order[code - Btn::JOYSTICK], down);
      return;
    }
    if (code >= Btn::TRIGGER_HAPPY1 && code < Btn::TRIGGER_HAPPY1 + 4) {
      state_.set(static_cast<B>(static_cast<uint8_t>(B::Paddle1) + (code - Btn::TRIGGER_HAPPY1)),
                 down);
      return;
    }
    switch (code) {
    case Btn::SOUTH:
      state_.set(B::South, down);
      break;
    case Btn::EAST:
      state_.set(B::East, down);
      break;
    case Btn::NORTH:
      state_.set(B::North, down);
      break;
    case Btn::WEST:
      state_.set(B::West, down);
      break;
    case Btn::TL:
      state_.set(B::L1, down);
      break;
    case Btn::TR:
      state_.set(B::R1, down);
      break;
    case Btn::TL2:
      state_.set(B::L2, down);
      break;
    case Btn::TR2:
      state_.set(B::R2, down);
      break;
    case Btn::SELECT:
      state_.set(B::Select, down);
      break;
    case Btn::START:
      state_.set(B::Start, down);
      break;
    case Btn::MODE:
      state_.set(B::Home, down);
      break;
    case Btn::THUMBL:
      state_.set(B::L3, down);
      break;
    case Btn::THUMBR:
      state_.set(B::R3, down);
      break;
    case Btn::DPAD_UP:
      state_.set(B::Up, down);
      break;
    case Btn::DPAD_DOWN:
      state_.set(B::Down, down);
      break;
    case Btn::DPAD_LEFT:
      state_.set(B::Left, down);
      break;
    case Btn::DPAD_RIGHT:
      state_.set(B::Right, down);
      break;
    case Btn::Z:
      state_.set(B::Capture, down);
      break;
    default:
      break;
    }
  }

  Layout layout_;
  std::array<Range, Abs::COUNT> ranges_{};
  GamepadState state_{};
};

} // namespace espp
