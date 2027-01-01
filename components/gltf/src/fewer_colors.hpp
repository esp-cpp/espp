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
///
/// How opaque they are can be looked at as well. Then that is cut like another channel, and a color
/// counts by how much of it is seen.
class FewerColors {
public:
  /// How opaque a pixel can be: from nothing of it to all. (render3d knows no steps in between)
  static constexpr uint8_t kAll = 32;
  static constexpr uint8_t steps_of(uint8_t opacity) {
    return static_cast<uint8_t>((opacity + 4) / 8);
  }

  /// @param texels The colors of all pixels, RGB565: up to 65536 of them.
  /// @param hole One that does not count, if there is any.
  /// @param most How many there may be, 1 to 256.
  /// @return Whether there was room.
  bool make(std::span<const uint16_t> texels, std::optional<uint16_t> hole, size_t most) {
    soft_ = false;
    Buffer<Some> all;
    return gather(texels, hole, all) && cut(all, most);
  }
  /// @param texels The colors of all pixels, RGB565: up to 65536 of them.
  /// @param opacity How opaque each of them is, 0 to 255. Those that are not to be seen do not
  ///        count.
  /// @param most How many there may be, 1 to 256.
  /// @return Whether there was room.
  bool make(std::span<const uint16_t> texels, std::span<const uint8_t> opacity, size_t most) {
    soft_ = true;
    Buffer<Some> all;
    return gather_soft(texels, opacity, all) && cut(all, most);
  }
  /// How many there are.
  size_t size() const { return count_; }
  uint16_t operator[](size_t i) const { return boxes_[i].mean; }
  /// How opaque one is, in steps.
  uint8_t opacity(size_t i) const { return boxes_[i].opacity; }
  /// Which of them is the one for a color that was there, and was that opaque.
  size_t find(uint16_t color, uint8_t steps = kAll) const {
    const Node *node = nodes_.begin();
    while (node->channel != kNone)
      node =
          &nodes_[node->next + (channel_of(color, steps, node->channel) <= node->limit ? 0U : 1U)];
    return node->next;
  }

private:
  static constexpr uint8_t kOpacity = 3, kNone = 4;
  /// A color, and how many more than one pixel have it. (There can be as many of these as there are
  /// pixels, so they have to be small.) Of a soft texture that is also how opaque it is, in the
  /// upper bits.
  struct Some {
    uint16_t color{0};
    uint16_t more{0xffff}; ///< (0 with the first one)
  };
  static constexpr int kMoreBits = 10;
  static constexpr uint16_t kMore = (1U << kMoreBits) - 1;
  struct Box {
    std::span<Some> colors{};
    float gain{0};      ///< how much nearer they are to their means if it is cut,
    uint8_t channel{0}; ///< in this one,
    uint8_t limit{0};   ///< and this is the last value that goes into the lower half
    uint16_t node{0};
    uint16_t mean{0};
    uint8_t opacity{kAll};
  };
  struct Node {
    uint8_t channel{kNone};
    uint8_t limit{0};
    uint16_t next{0}; ///< the lower one of two, with the upper one after it, or the color
  };

  uint32_t times_of(const Some &some) const { return (soft_ ? some.more & kMore : some.more) + 1U; }
  uint8_t steps_of(const Some &some) const {
    return soft_ ? static_cast<uint8_t>(some.more >> kMoreBits) : kAll;
  }

  bool cut(Buffer<Some> &all, size_t most) {
    count_ = 0;
    if (!boxes_.make(most) || !nodes_.make(2 * most) || !times_.make(kFirst.back()))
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
            return channel_of(some.color, steps_of(some), channel) <= limit;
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
  /// The same of a soft one. There are too many kinds of them for a bit for each, so it is only
  /// seen where pixels beside each other are alike. That is most of them, mostly.
  static bool gather_soft(std::span<const uint16_t> texels, std::span<const uint8_t> opacity,
                          Buffer<Some> &all) {
    const auto go_through = [&](const auto &add) {
      Some some;
      uint32_t times = 0;
      for (size_t i = 0; i < texels.size(); i++) {
        const auto steps = static_cast<uint32_t>(steps_of(opacity[i]) << kMoreBits);
        if (steps == 0)
          continue;
        if (times > 0 && times <= kMore && texels[i] == some.color &&
            steps == (some.more & ~uint32_t{kMore})) {
          times++;
          continue;
        }
        if (times > 0)
          add(some, times);
        some = {texels[i], static_cast<uint16_t>(steps)};
        times = 1;
      }
      if (times > 0)
        add(some, times);
    };
    size_t count = 0;
    go_through([&](const Some &, uint32_t) { count++; });
    if (!all.make(count))
      return false;
    count = 0;
    go_through([&](const Some &some, uint32_t times) {
      all[count++] = {some.color, static_cast<uint16_t>(some.more | (times - 1))};
    });
    return true;
  }
  static constexpr uint8_t channel_of(uint16_t color, uint8_t steps, uint8_t channel) {
    return static_cast<uint8_t>(channel == 0   ? color >> 11
                                : channel == 1 ? color >> 5 & 63
                                : channel == 2 ? color & 31
                                               : steps);
  }
  Box box_round(std::span<Some> colors, size_t node) {
    const uint8_t channels = soft_ ? 4 : 3;
    // how often each value is there in each channel
    std::fill(times_.begin(), times_.end(), 0U);
    uint32_t pixels = 0, seen = 0;
    for (const Some &some : colors) {
      const uint32_t times = times_of(some);
      const uint8_t steps = steps_of(some);
      const uint32_t counts = soft_ ? times * steps : times; // a color does as it is seen
      pixels += times;
      seen += counts;
      for (uint8_t c = 0; c < channels; c++)
        times_[kFirst[c] + channel_of(some.color, steps, c)] += c == kOpacity ? times : counts;
    }
    Box box{.colors = colors, .node = static_cast<uint16_t>(node)};
    std::array<uint32_t, 4> mean{0, 0, 0, kAll};
    for (uint8_t c = 0; c < channels; c++) {
      const std::span<const uint32_t> times(&times_[kFirst[c]], kFirst[c + 1U] - kFirst[c]);
      const uint32_t count = c == kOpacity ? pixels : seen;
      uint32_t sum = 0; // (there are up to 2^16 pixels, so all of it fits, also 32 times)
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
    box.opacity = static_cast<uint8_t>(mean[kOpacity]);
    return box;
  }

  /// How much a difference counts for the eye. (One of 32 is as much as two of 64.) How opaque it
  /// is counts as much as what that changes, before something that differs as much as colors mostly
  /// do.
  static constexpr std::array<float, 4> kCounts{4 * 2, 4, 4 * 3, 180};
  static constexpr std::array<size_t, 5> kFirst{0, 32, 96, 128, 128 + kAll + 1}; ///< of its values

  Buffer<Box> boxes_{};
  Buffer<Node> nodes_{};
  Buffer<uint32_t> times_{};
  size_t count_{0};
  bool soft_{false}; ///< whether it is also about how opaque they are
};
} // namespace detail
} // namespace gltf
} // namespace espp
