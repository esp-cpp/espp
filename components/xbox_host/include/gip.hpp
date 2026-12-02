#pragma once

// Xbox One / Series controller (GIP, "Gaming Input Protocol") wire format, as a
// USB host sees it.
//
// This header is dependency-free and host-testable (no ESP-IDF headers): it
// parses the packets a wired Xbox One / Xbox Series controller sends on its
// interrupt IN endpoint and builds the ones a host sends on the OUT endpoint.
// `espp::XboxHost` (xbox_host.hpp) drives a controller with it.
//
// A GIP controller presents a vendor-specific interface (bInterfaceClass 0xFF /
// bInterfaceSubClass 0x47 / bInterfaceProtocol 0xD0) with an interrupt IN and
// an interrupt OUT endpoint. Every packet starts with a 4-byte header:
//   [0] command, [1] options (GIP_OPT_*), [2] sequence, [3] payload length
// The controller sends nothing but its announcement until the host powers it on
// (power_on()); then it streams input packets (command 0x20) and reports the
// Xbox button on its own (command 0x07), asking the host to acknowledge that.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace espp {
namespace gip {

/// Vendor-specific interface class triple that identifies GIP.
inline constexpr uint8_t kInterfaceClass = 0xFF;
inline constexpr uint8_t kInterfaceSubClass = 0x47;
inline constexpr uint8_t kInterfaceProtocol = 0xD0;

/// Packet commands (header byte 0).
enum class Command : uint8_t {
  Acknowledge = 0x01,
  Announce = 0x02, ///< controller -> host when it connects
  Status = 0x03,   ///< controller -> host (battery / keep-alive)
  Identify = 0x04,
  Power = 0x05, ///< host -> controller: power on / off
  Authenticate = 0x06,
  VirtualKey = 0x07, ///< controller -> host: the Xbox (guide) button
  Rumble = 0x09,     ///< host -> controller
  Led = 0x0A,        ///< host -> controller: the Xbox button's light
  Input = 0x20,      ///< controller -> host: buttons, triggers, sticks
};

/// Header option bits (header byte 1).
inline constexpr uint8_t kOptionAcknowledge = 0x10; ///< the sender wants an acknowledgement
inline constexpr uint8_t kOptionInternal = 0x20;    ///< a system message (not device-specific)

inline constexpr std::size_t kHeaderSize = 4;

/// A packet's header.
struct Header {
  uint8_t command{0};
  uint8_t options{0};
  uint8_t sequence{0};
  uint8_t length{0}; ///< payload bytes after the header
  constexpr bool wants_ack() const { return (options & kOptionAcknowledge) != 0; }
};

/// The header of a packet, or nullopt if it is shorter than a header.
inline std::optional<Header> parse_header(std::span<const uint8_t> p) {
  if (p.size() < kHeaderSize)
    return std::nullopt;
  return Header{p[0], p[1], p[2], p[3]};
}

/// Button bits of an input packet (payload bytes 0 (low) and 1 (high)).
enum class Button : uint16_t {
  Sync = 1u << 0, ///< the pairing button (wired: rarely reported)
  Menu = 1u << 2, ///< ≡ (Start)
  View = 1u << 3, ///< ⧉ (Back / Select)
  A = 1u << 4,
  B = 1u << 5,
  X = 1u << 6,
  Y = 1u << 7,
  DpadUp = 1u << 8,
  DpadDown = 1u << 9,
  DpadLeft = 1u << 10,
  DpadRight = 1u << 11,
  LeftBumper = 1u << 12,
  RightBumper = 1u << 13,
  LeftStick = 1u << 14,  ///< L3
  RightStick = 1u << 15, ///< R3
};

inline constexpr uint16_t kTriggerMax = 1023; ///< a trigger's full press

/// The controls in an input packet.
struct InputState {
  uint16_t buttons{0};       ///< OR of Button values
  uint16_t left_trigger{0};  ///< 0..1023
  uint16_t right_trigger{0}; ///< 0..1023
  int16_t lx{0};             ///< left stick X, -32768..32767 (right positive)
  int16_t ly{0};             ///< left stick Y, -32768..32767 (up positive)
  int16_t rx{0};             ///< right stick X
  int16_t ry{0};             ///< right stick Y
  bool share{false};         ///< the Share button (Xbox Series controllers)
  bool get(Button b) const { return (buttons & static_cast<uint16_t>(b)) != 0; }
};

/// Where an Xbox Series controller reports its Share button: bit 0 of this
/// packet byte (the payload of a Series controller's input packet runs past it;
/// an Xbox One controller's ends before it).
inline constexpr std::size_t kShareByte = 18;

/// The controls in an input packet (command 0x20), or nullopt for any other
/// packet. @p has_share: read the Share button (only Xbox Series controllers
/// have one; other controllers may put something else at that byte).
inline std::optional<InputState> parse_input(std::span<const uint8_t> p, bool has_share = false) {
  // header + buttons (2) + triggers (2 x 2) + sticks (4 x 2) = 4 + 14
  if (p.size() < kHeaderSize + 14 || p[0] != static_cast<uint8_t>(Command::Input))
    return std::nullopt;
  auto get16 = [&](std::size_t i) { return static_cast<uint16_t>(p[i] | (p[i + 1] << 8)); };
  InputState s;
  s.buttons = get16(4);
  s.left_trigger = get16(6);
  s.right_trigger = get16(8);
  s.lx = static_cast<int16_t>(get16(10));
  s.ly = static_cast<int16_t>(get16(12));
  s.rx = static_cast<int16_t>(get16(14));
  s.ry = static_cast<int16_t>(get16(16));
  if (has_share && p.size() > kShareByte)
    s.share = (p[kShareByte] & 0x01) != 0;
  return s;
}

/// Whether the Xbox (guide) button is down in a virtual-key packet (command
/// 0x07), or nullopt for any other packet.
inline std::optional<bool> parse_guide(std::span<const uint8_t> p) {
  if (p.size() < kHeaderSize + 1 || p[0] != static_cast<uint8_t>(Command::VirtualKey))
    return std::nullopt;
  return (p[4] & 0x01) != 0;
}

/// Power the controller on, so it starts sending input: `05 20 <seq> 01 00`.
inline std::array<uint8_t, 5> power_on(uint8_t sequence) {
  return {static_cast<uint8_t>(Command::Power), kOptionInternal, sequence, 0x01, 0x00};
}

/// The extra power packet some controllers need to start (the Xbox One S and
/// Elite Series 2 after they were last used over Bluetooth): `05 20 <seq> 0f 06`.
inline std::array<uint8_t, 5> power_on_extra(uint8_t sequence) {
  return {static_cast<uint8_t>(Command::Power), kOptionInternal, sequence, 0x0F, 0x06};
}

/// The acknowledgement of a packet whose header asked for one (wants_ack()):
/// it names the packet's command, options and sequence. A controller repeats a
/// guide-button packet until it is acknowledged.
inline std::array<uint8_t, 13> acknowledge(const Header &packet) {
  return {static_cast<uint8_t>(Command::Acknowledge),
          kOptionInternal,
          packet.sequence,
          0x09,
          0x00,
          packet.command,
          static_cast<uint8_t>(packet.options & ~kOptionAcknowledge),
          packet.length,
          0x00,
          0x00,
          0x00,
          0x00,
          0x00};
}

inline constexpr uint8_t kRumbleMax = 100; ///< a motor's full strength in a rumble packet

/// A rumble packet: the four motors (the two grips and the two impulse
/// triggers), each 0..100, played until the next rumble packet:
/// `09 00 <seq> 09 00 0f <LT> <RT> <strong> <weak> ff 00 eb`.
inline std::array<uint8_t, 13> rumble(uint8_t sequence, uint8_t left_trigger, uint8_t right_trigger,
                                      uint8_t strong, uint8_t weak) {
  auto lim = [](uint8_t v) { return v > kRumbleMax ? kRumbleMax : v; };
  return {static_cast<uint8_t>(Command::Rumble),
          0x00,
          sequence,
          0x09,
          0x00,
          0x0F, // all four motors
          lim(left_trigger),
          lim(right_trigger),
          lim(strong),
          lim(weak),
          0xFF,  // duration (with the repeat below: until replaced)
          0x00,  // delay
          0xEB}; // repeat
}

/// The Xbox button's light: `0a 20 <seq> 03 00 <mode> <brightness>` (mode 1 =
/// on; brightness 0..47ish, 0x14 is the default).
inline std::array<uint8_t, 7> led(uint8_t sequence, uint8_t mode = 0x01,
                                  uint8_t brightness = 0x14) {
  return {
      static_cast<uint8_t>(Command::Led), kOptionInternal, sequence, 0x03, 0x00, mode, brightness};
}

/// The host's packet sequence numbers: 1..255, then around again (0 is not used).
class Sequence {
public:
  uint8_t next() {
    value_ = static_cast<uint8_t>(value_ % 255 + 1); // 1, 2, ... 255, 1, ...
    return value_;
  }

private:
  uint8_t value_{0};
};

} // namespace gip
} // namespace espp
