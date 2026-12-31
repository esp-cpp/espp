#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>

#if defined(__GNUC__)
#define ESPP_CHECKSUM_NOINLINE __attribute__((noinline))
#else
#define ESPP_CHECKSUM_NOINLINE
#endif

namespace espp {
namespace detail {
/// Numbers one after another, as one. What is not the same makes another one, but for 1 of 4
/// billion times. The renderers tell with it whether a strip of a picture is as it was, from what
/// they were told to draw there, and not from its pixels.
class Checksum {
public:
  constexpr Checksum() = default;
  constexpr explicit Checksum(uint64_t sum)
      : sum_(sum) {}

  /// (Not inline: it is called at many places)
  ESPP_CHECKSUM_NOINLINE constexpr void add(uint32_t v) {
    sum_ = (sum_ ^ v) * 0xd6e8feb86659fd93;
    sum_ ^= sum_ >> 32;
  }
  constexpr void add(int v) { add(static_cast<uint32_t>(v)); }
  constexpr void add(float v) { add(std::bit_cast<uint32_t>(v)); }
  /// Where something is, and not what is there.
  void add(const void *v) {
    const auto place = static_cast<uint64_t>(reinterpret_cast<uintptr_t>(v));
    add(static_cast<uint32_t>(place));
    if constexpr (sizeof(uintptr_t) > sizeof(uint32_t))
      add(static_cast<uint32_t>(place >> 32));
  }
  constexpr void add(const Checksum &other) {
    add(static_cast<uint32_t>(other.sum_));
    add(static_cast<uint32_t>(other.sum_ >> 32));
  }
  constexpr uint64_t sum() const { return sum_; }

private:
  uint64_t sum_{0x6573707020647274};
};

/// What is in the palettes of a picture, which may be other colors than in the last one. Many
/// things can have the same palette, so those that were looked at last are remembered.
class PaletteChecksums {
public:
  /// Begin a new picture: until then a palette stays as it is.
  void begin() { known_ = {}; }
  /// @return That of the colors, and of how opaque they are.
  Checksum of(std::span<const uint16_t> colors, std::span<const uint8_t> opacity) {
    const auto same = [](const auto &a, const auto &b) {
      return a.data() == b.data() && a.size() == b.size();
    };
    auto known = std::find_if(known_.begin(), known_.end(), [&](const Known &one) {
      return same(one.colors, colors) && same(one.opacity, opacity);
    });
    if (known == known_.end()) {
      Checksum all;
      for (size_t i = 0; i + 1 < colors.size(); i += 2)
        all.add(colors[i] | static_cast<uint32_t>(colors[i + 1]) << 16);
      if (colors.size() % 2 != 0)
        all.add(uint32_t{colors.back()});
      all.add(static_cast<uint32_t>(opacity.size()));
      for (const uint8_t part : opacity)
        all.add(uint32_t{part});
      known = known_.begin() + static_cast<ptrdiff_t>(next_);
      *known = {.colors = colors, .opacity = opacity, .sum = all};
      next_ = (next_ + 1) % known_.size();
    }
    return known->sum;
  }

private:
  struct Known {
    std::span<const uint16_t> colors{};
    std::span<const uint8_t> opacity{};
    Checksum sum{};
  };
  std::array<Known, 8> known_{};
  size_t next_{0};
};
} // namespace detail
} // namespace espp

#undef ESPP_CHECKSUM_NOINLINE
