#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "switch2_pro_protocol.hpp"

/// @file switch2_pro_rumble.hpp
/// @brief Decoder for the rumble data a Switch 2 console sends to a Pro
///        Controller 2.

namespace espp::switch2 {

/// Rumble strengths the console asked for, as the raw 10-bit values it sends
/// (0..1023). How strong a given value feels on a real Pro Controller 2 has not
/// been measured, so scale to taste for your actuator.
struct Pro2Rumble {
  /// One side (grip) of the controller.
  struct Side {
    uint16_t low{0};  ///< strength of the low-frequency band, 0..1023
    uint16_t high{0}; ///< strength of the high-frequency band, 0..1023
    constexpr bool operator==(const Side &) const = default;
  };
  Side left{};  ///< left grip
  Side right{}; ///< right grip
  constexpr bool operator==(const Pro2Rumble &) const = default;
};

namespace detail {
/// Size of one side's rumble data: a header byte, then up to three 5-byte groups.
inline constexpr size_t RUMBLE_SIDE_SIZE = 16;
inline constexpr size_t RUMBLE_GROUP_SIZE = 5;

/// Decode one side. The header is 0x5n / 0x6n / 0x7n when 1 / 2 / 3 groups are in
/// use (n is a counter). A group packs, from the least significant bit, a 10-bit
/// frequency and 10-bit strength for the high band, then the same for the low
/// band. Returns the strongest value of each band over the groups in use, or
/// nullopt if the header does not mark rumble data.
constexpr std::optional<Pro2Rumble::Side>
decode_rumble_side(std::span<const uint8_t, RUMBLE_SIDE_SIZE> data) {
  if ((data[0] & 0xC0) != 0x40)
    return std::nullopt;
  const size_t num_groups = (data[0] >> 4) & 0x03;
  Pro2Rumble::Side side;
  for (size_t i = 0; i < num_groups; i++) {
    const auto group = data.subspan(1 + i * RUMBLE_GROUP_SIZE, RUMBLE_GROUP_SIZE);
    const auto high = static_cast<uint16_t>((group[1] >> 2) | ((group[2] & 0x0F) << 6));
    const auto low = static_cast<uint16_t>((group[3] >> 6) | (group[4] << 2));
    side.high = std::max(side.high, high);
    side.low = std::max(side.low, low);
  }
  return side;
}
} // namespace detail

/// Decode the rumble data in a write to the vibration (0x0012) or
/// vibration+command (0x0016) characteristic. Both start with the same 33 bytes:
/// one 0x00 byte, 16 bytes for the left side and 16 for the right.
/// @param data The bytes the console wrote.
/// @return The rumble strengths (zero when the console is stopping a rumble), or
///         nullopt if the write carries no rumble data, e.g. the all-zero prefix
///         in front of a plain command.
constexpr std::optional<Pro2Rumble> decode_rumble(std::span<const uint8_t> data) {
  static_assert(VIBRATION_COMMAND_PREFIX_SIZE == 1 + 2 * detail::RUMBLE_SIDE_SIZE);
  if (data.size() < VIBRATION_COMMAND_PREFIX_SIZE)
    return std::nullopt;
  const auto left = detail::decode_rumble_side(data.subspan<1, detail::RUMBLE_SIDE_SIZE>());
  const auto right = detail::decode_rumble_side(
      data.subspan<1 + detail::RUMBLE_SIDE_SIZE, detail::RUMBLE_SIDE_SIZE>());
  if (!left && !right)
    return std::nullopt;
  return Pro2Rumble{.left = left.value_or(Pro2Rumble::Side{}),
                    .right = right.value_or(Pro2Rumble::Side{})};
}

} // namespace espp::switch2
