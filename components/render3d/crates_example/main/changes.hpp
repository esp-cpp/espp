#pragma once

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <utility>
#include <vector>

namespace crates {
/// Finds out what is not the same in a strip as it was in the last picture, so that no more than
/// that has to be sent. There is no room for the last picture itself: it remembers a checksum for
/// every 16 pixels of width instead. Two tasks can use it at once for strips that are not the same.
class Changes {
public:
  static constexpr int kWidth = 16; ///< how many pixels next to each other have one together

  /// Columns of pixels, from the first up to the one before the last.
  struct Columns {
    int first{0}, end{0};
    int count() const { return end - first; }
  };

  /// @param width Of the picture, a multiple of kWidth.
  Changes(int width, size_t strips)
      : width_(width)
      , parts_(static_cast<size_t>(width / kWidth))
      , sums_(parts_ * strips) {}

  /// Compare a strip with what was there the last time, and remember it.
  /// @param pixels The first two of them have to be at a multiple of 4 bytes.
  /// @return What has to be sent. Nothing, when its count() is 0.
  Columns find(size_t strip, const uint16_t *pixels, int lines) {
    Columns changed{width_, 0};
    for (size_t part = 0; part < parts_; part++) {
      const int first = static_cast<int>(part) * kWidth;
      const uint32_t sum = sum_of(pixels + first, lines);
      if (std::exchange(sums_[strip * parts_ + part], sum) == sum)
        continue;
      changed.first = std::min(changed.first, first);
      changed.end = first + kWidth;
    }
    return changed.end == 0 ? Columns{} : changed;
  }

  /// Move some columns of a strip together, so that they can be sent as one piece.
  void gather(uint16_t *pixels, int lines, const Columns &columns) const {
    if (columns.count() == width_)
      return;
    const auto count = static_cast<size_t>(columns.count());
    for (int line = 0; line < lines; line++)
      std::memmove(pixels + static_cast<size_t>(line) * count,
                   pixels + line * width_ + columns.first, count * sizeof(uint16_t));
  }

private:
  /// Never 0, which is what stands for a part that was not seen yet. If one pixel changes it does
  /// too, and if more do it stays the same once in 2 billion times.
  uint32_t sum_of(const uint16_t *pixels, int lines) const {
    using TwoPixels [[gnu::may_alias]] = uint32_t;
    const auto *line = reinterpret_cast<const TwoPixels *>(pixels);
    uint32_t sum = 0;
    for (int y = 0; y < lines; y++, line += width_ / 2) {
      for (int x = 0; x < kWidth / 2; x++)
        sum = (std::rotl(sum, 5) ^ line[x]) * 0x9e3779b1U;
    }
    return sum | 1;
  }

  int width_{0};
  size_t parts_{0};
  std::vector<uint32_t> sums_;
};
} // namespace crates
