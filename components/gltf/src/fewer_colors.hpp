#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "gltf.hpp"

namespace espp {
namespace gltf {
namespace detail {
/// A few colors that do for all of those in a texture.
///
/// It begins with one box round all of them, and cuts one in two where that brings them the most
/// nearer to their mean, until there are as many boxes as there may be colors. Each color becomes
/// the mean of its box. If there are not more of them than that, each has a box of its own, and
/// nothing is lost.
class FewerColors {
public:
  /// @param texels The colors of all pixels, RGB565: up to 65536 of them.
  /// @param hole One that does not count, if there is any.
  /// @param most How many there may be, 1 to 256.
  /// @return Whether there was room.
  bool make(std::span<const uint16_t> texels, std::optional<uint16_t> hole, size_t most) {
    count_ = 0;
    Buffer<Some> all;
    if (!gather(texels, hole, all) || !boxes_.make(most) || !nodes_.make(2 * most) ||
        !times_.make(kValues))
      return false;
    if (all.size() == 0)
      return true;
    boxes_[count_++] = box_round({all.begin(), all.size()}, 0);
    size_t nodes = 1;
    while (count_ < most) {
      Box &box = *std::max_element(boxes_.begin(), boxes_.begin() + count_,
                                   [](const Box &a, const Box &b) { return a.gain < b.gain; });
      if (!(box.gain > 0)) // all of them have only one color
        break;
      const uint8_t channel = box.channel, limit = box.limit;
      const auto middle =
          std::partition(box.colors.begin(), box.colors.end(), [&](const Some &some) {
            return channel_of(some.color, channel) <= limit;
          });
      const auto low = std::span(box.colors.begin(), middle),
                 high = std::span(middle, box.colors.end());
      nodes_[box.node] = {.channel = channel, .limit = limit, .next = static_cast<uint16_t>(nodes)};
      box = box_round(low, nodes);
      boxes_[count_++] = box_round(high, nodes + 1);
      nodes += 2;
    }
    for (size_t i = 0; i < count_; i++)
      nodes_[boxes_[i].node] = {.channel = kNone, .next = static_cast<uint16_t>(i)};
    return true;
  }
  /// How many there are.
  size_t size() const { return count_; }
  uint16_t operator[](size_t i) const { return boxes_[i].mean; }
  /// Which of them is the one for a color that was there.
  size_t find(uint16_t color) const {
    const Node *node = nodes_.begin();
    while (node->channel != kNone)
      node = &nodes_[node->next + (channel_of(color, node->channel) <= node->limit ? 0U : 1U)];
    return node->next;
  }

private:
  static constexpr uint8_t kNone = 3;
  /// A color, and how many more than one pixel have it. (There can be as many of these as there are
  /// pixels, so they have to be small.)
  struct Some {
    uint16_t color{0};
    uint16_t more{0xffff}; ///< (0 with the first one)
    uint32_t times() const { return more + 1U; }
  };
  struct Box {
    std::span<Some> colors{};
    float gain{0};      ///< how much nearer they are to their means if it is cut,
    uint8_t channel{0}; ///< in this one,
    uint8_t limit{0};   ///< and this is the last value that goes into the lower half
    uint16_t node{0};
    uint16_t mean{0};
  };
  struct Node {
    uint8_t channel{kNone};
    uint8_t limit{0};
    uint16_t next{0}; ///< the lower one of two, with the upper one after it, or the color
  };

  /// Which colors there are, and how often. Most are there many times, so each is looked at only
  /// once after that.
  static bool gather(std::span<const uint16_t> texels, std::optional<uint16_t> hole,
                     Buffer<Some> &all) {
    // a bit for each color that there can be, and for each 32 of them how many there are before
    constexpr size_t kWords = 65536 / 32;
    Buffer<uint32_t> there;
    Buffer<uint16_t> before;
    if (!there.make(kWords) || !before.make(kWords))
      return false;
    for (const uint16_t color : texels) {
      if (color != hole)
        there[color / 32] |= 1U << color % 32;
    }
    size_t different = 0;
    for (size_t i = 0; i < kWords; i++) {
      before[i] = static_cast<uint16_t>(different);
      different += static_cast<size_t>(std::popcount(there[i]));
    }
    if (!all.make(different))
      return false;
    for (const uint16_t color : texels) {
      if (color == hole)
        continue;
      const uint32_t lower = there[color / 32] & ((1U << color % 32) - 1);
      Some &some = all[before[color / 32] + static_cast<size_t>(std::popcount(lower))];
      some.color = color;
      some.more++;
    }
    return true;
  }
  static constexpr uint8_t channel_of(uint16_t color, uint8_t channel) {
    return static_cast<uint8_t>(channel == 0   ? color >> 11
                                : channel == 1 ? color >> 5 & 63
                                               : color & 31);
  }
  Box box_round(std::span<Some> colors, size_t node) {
    // how often each value is there in each channel
    std::fill(times_.begin(), times_.end(), 0U);
    uint32_t count = 0;
    for (const Some &some : colors) {
      const uint32_t times = some.times();
      count += times;
      for (uint8_t c = 0; c < 3; c++)
        times_[kFirst[c] + channel_of(some.color, c)] += times;
    }
    Box box{.colors = colors, .node = static_cast<uint16_t>(node)};
    std::array<uint32_t, 3> mean{};
    for (uint8_t c = 0; c < 3; c++) {
      const std::span<const uint32_t> times(&times_[kFirst[c]], kFirst[c + 1U] - kFirst[c]);
      uint32_t sum = 0; // (there are up to 2^16 pixels, so all of it fits)
      for (size_t value = 0; value < times.size(); value++)
        sum += static_cast<uint32_t>(value) * times[value];
      mean[c] = (sum + count / 2) / count;
      uint32_t below = 0, sum_below = 0;
      for (size_t value = 0; value + 1 < times.size(); value++) {
        below += times[value];
        sum_below += static_cast<uint32_t>(value) * times[value];
        if (times[value] == 0 || below == count)
          continue;
        const auto low = static_cast<float>(below), high = static_cast<float>(count - below);
        const float apart =
            static_cast<float>(sum - sum_below) / high - static_cast<float>(sum_below) / low;
        const float gain = kCounts[c] * apart * apart * low * high / static_cast<float>(count);
        if (gain > box.gain) {
          box.gain = gain;
          box.channel = c;
          box.limit = static_cast<uint8_t>(value);
        }
      }
    }
    box.mean = static_cast<uint16_t>(mean[0] << 11 | mean[1] << 5 | mean[2]);
    return box;
  }

  /// How much a difference counts for the eye. (One of 32 is as much as two of 64)
  static constexpr std::array<float, 3> kCounts{4 * 2, 4, 4 * 3};
  static constexpr std::array<size_t, 4> kFirst{0, 32, 96, 128}; ///< of a channel's values
  static constexpr size_t kValues = 128;

  Buffer<Box> boxes_{};
  Buffer<Node> nodes_{};
  Buffer<uint32_t> times_{};
  size_t count_{0};
};
} // namespace detail
} // namespace gltf
} // namespace espp
