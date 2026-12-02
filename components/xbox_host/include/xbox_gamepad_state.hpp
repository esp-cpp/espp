#pragma once

// Between the Xbox controllers' wire formats (xinput.hpp, gip.hpp) and the
// gamepad_map component's GamepadState / RumbleState. Dependency-free and
// host-testable, like the formats themselves.

#include <cstdint>

#include "gamepad_state.hpp"
#include "gip.hpp"
#include "rumble_state.hpp"
#include "xinput.hpp"

namespace espp {
namespace xbox {

/// How far a trigger goes down before it also counts as the L2 / R2 button:
/// XInput's own threshold, 30 of 255.
inline constexpr int32_t kTriggerButtonThreshold = 30 * GamepadState::AXIS_MAX / 255;

namespace detail {
/// A stick's Y with up positive (the controllers) to down positive (GamepadState).
constexpr int32_t flip_y(int16_t y) { return -static_cast<int32_t>(y); }
} // namespace detail

/// The GamepadState of an X-Input (Xbox 360) controller's input report.
inline GamepadState to_gamepad_state(const xinput::GamepadState &in) {
  using B = GamepadState::Button;
  using A = GamepadState::Axis;
  using X = xinput::Button;
  GamepadState s;
  s.set(B::South, in.get(X::A));
  s.set(B::East, in.get(X::B));
  s.set(B::West, in.get(X::X));
  s.set(B::North, in.get(X::Y));
  s.set(B::L1, in.get(X::LeftBumper));
  s.set(B::R1, in.get(X::RightBumper));
  s.set(B::L3, in.get(X::LeftStick));
  s.set(B::R3, in.get(X::RightStick));
  s.set(B::Select, in.get(X::Back));
  s.set(B::Start, in.get(X::Start));
  s.set(B::Home, in.get(X::Guide));
  s.set(B::Up, in.get(X::DpadUp));
  s.set(B::Down, in.get(X::DpadDown));
  s.set(B::Left, in.get(X::DpadLeft));
  s.set(B::Right, in.get(X::DpadRight));
  s.set(A::LeftX, in.lx);
  s.set(A::LeftY, detail::flip_y(in.ly));
  s.set(A::RightX, in.rx);
  s.set(A::RightY, detail::flip_y(in.ry));
  s.set(A::LeftTrigger, in.left_trigger * GamepadState::AXIS_MAX / 255);
  s.set(A::RightTrigger, in.right_trigger * GamepadState::AXIS_MAX / 255);
  s.set(B::L2, s.axis(A::LeftTrigger) > kTriggerButtonThreshold);
  s.set(B::R2, s.axis(A::RightTrigger) > kTriggerButtonThreshold);
  return s;
}

/// The GamepadState of a GIP (Xbox One / Series) controller's input packet,
/// with the Xbox button (reported in packets of its own) as @p guide.
inline GamepadState to_gamepad_state(const gip::InputState &in, bool guide) {
  using B = GamepadState::Button;
  using A = GamepadState::Axis;
  using G = gip::Button;
  GamepadState s;
  s.set(B::South, in.get(G::A));
  s.set(B::East, in.get(G::B));
  s.set(B::West, in.get(G::X));
  s.set(B::North, in.get(G::Y));
  s.set(B::L1, in.get(G::LeftBumper));
  s.set(B::R1, in.get(G::RightBumper));
  s.set(B::L3, in.get(G::LeftStick));
  s.set(B::R3, in.get(G::RightStick));
  s.set(B::Select, in.get(G::View));
  s.set(B::Start, in.get(G::Menu));
  s.set(B::Home, guide);
  s.set(B::Capture, in.share);
  s.set(B::Up, in.get(G::DpadUp));
  s.set(B::Down, in.get(G::DpadDown));
  s.set(B::Left, in.get(G::DpadLeft));
  s.set(B::Right, in.get(G::DpadRight));
  s.set(A::LeftX, in.lx);
  s.set(A::LeftY, detail::flip_y(in.ly));
  s.set(A::RightX, in.rx);
  s.set(A::RightY, detail::flip_y(in.ry));
  s.set(A::LeftTrigger, in.left_trigger * GamepadState::AXIS_MAX / gip::kTriggerMax);
  s.set(A::RightTrigger, in.right_trigger * GamepadState::AXIS_MAX / gip::kTriggerMax);
  s.set(B::L2, s.axis(A::LeftTrigger) > kTriggerButtonThreshold);
  s.set(B::R2, s.axis(A::RightTrigger) > kTriggerButtonThreshold);
  return s;
}

/// The X-Input rumble report levels for a RumbleState: the strong (left) and
/// weak (right) motors (an Xbox 360 controller has no trigger motors).
inline xinput::Rumble to_xinput_rumble(const RumbleState &r) {
  using M = RumbleState::Motor;
  return {r.level(M::Strong), r.level(M::Weak)};
}

/// A GIP rumble packet's four motor levels (0..100).
struct GipRumble {
  uint8_t left_trigger{0};
  uint8_t right_trigger{0};
  uint8_t strong{0};
  uint8_t weak{0};
  constexpr bool operator==(const GipRumble &) const = default;
};

/// The GIP rumble levels for a RumbleState (0..255 -> 0..100, rounded).
inline GipRumble to_gip_rumble(const RumbleState &r) {
  using M = RumbleState::Motor;
  auto lvl = [&](M m) {
    return static_cast<uint8_t>((r.level(m) * gip::kRumbleMax + RumbleState::LEVEL_MAX / 2) /
                                RumbleState::LEVEL_MAX);
  };
  return {lvl(M::LeftTrigger), lvl(M::RightTrigger), lvl(M::Strong), lvl(M::Weak)};
}

} // namespace xbox
} // namespace espp
