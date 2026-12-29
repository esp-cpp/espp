#include "dirty_regions.hpp"

#include <algorithm>
#include <cstring>
#include <utility>

#include "detail/swap_pixels.hpp"

#if defined(ESP_PLATFORM)
#include <sdkconfig.h>
#endif
// An ESP32-S3 has instructions that work on 8 pixels at once
#if defined(CONFIG_IDF_TARGET_ESP32S3) && CONFIG_IDF_TARGET_ESP32S3
#define ESPP_DIRTY_REGIONS_VECTORS 1
#else
#define ESPP_DIRTY_REGIONS_VECTORS 0
#endif

using namespace espp;

namespace {
constexpr int kMostPixels = 2048;                       // each way
constexpr size_t kWords = DirtyRegions::kTileWidth / 2; // two pixels each, in a line of a tile

/// Numbers that are as good as random, but always the same.
constexpr uint64_t random_after(uint64_t &state) {
  uint64_t v = (state += 0x9e3779b97f4a7c15);
  v = (v ^ (v >> 30)) * 0xbf58476d1ce4e5b9;
  v = (v ^ (v >> 27)) * 0x94d049bb133111eb;
  return v ^ (v >> 31);
}

/// Of a sum of more than 32 bits, so that all of them count. Never 0.
inline uint32_t to_checksum(uint64_t sum) {
  return std::max<uint32_t>(static_cast<uint32_t>((sum * 0xd6e8feb86659fd93) >> 32), 1);
}

#if defined(__GNUC__)
using TwoPixels = uint32_t __attribute__((may_alias));
#define ESPP_DIRTY_REGIONS_NOINLINE                                                                \
  __attribute__((noinline)) // it needs all the registers there are
#else
using TwoPixels = uint32_t;
#define ESPP_DIRTY_REGIONS_NOINLINE
#endif

/// A factor for each two pixels of a tile, so that no two changes of any kind make up for each
/// other more often than by chance.
constexpr auto kKeys = [] {
  std::array<uint32_t, kWords * DirtyRegions::kTileHeight> keys{};
  uint64_t state = 0x6573707020647274;
  for (auto &key : keys)
    key = static_cast<uint32_t>(random_after(state));
  return keys;
}();

/// The checksum of some lines of 16 pixels, `stride` of two pixels from one to the next. That of
/// others is the same in 1 of 4 billion cases.
ESPP_DIRTY_REGIONS_NOINLINE uint32_t sum_of(const TwoPixels *two, size_t stride, int lines) {
  static_assert(kWords == 8);
  uint64_t sum = 0;
  const auto product = [](uint32_t a, uint32_t b) { return static_cast<uint64_t>(a) * b; };
  for (const uint32_t *keys = kKeys.data(), *end = keys + static_cast<size_t>(lines) * kWords;
       keys != end; keys += kWords, two += stride) {
    sum += product(two[0] + keys[0], two[1] + keys[1]);
    sum += product(two[2] + keys[2], two[3] + keys[3]);
    sum += product(two[4] + keys[4], two[5] + keys[5]);
    sum += product(two[6] + keys[6], two[7] + keys[7]);
  }
  return to_checksum(sum);
}

#if ESPP_DIRTY_REGIONS_VECTORS
/// Two factors for each pixel, as the vector instructions only add up products of 16 bits. (There
/// are 8 more, which are read but not used.)
constexpr size_t kVectorKeys = 16 * DirtyRegions::kTileHeight + 8;
alignas(16) constexpr auto kKeysOf16Bits = [] {
  std::array<int16_t, 2 * kVectorKeys> keys{};
  uint64_t state = 0x6573707020647274;
  for (auto &key : keys)
    key = static_cast<int16_t>(random_after(state) | 1); // (not 0)
  return keys;
}();

/// The pixels of a tile, each times a factor of its own. Two pixels can be anywhere, as they are
/// read 16 bytes at a time from multiples of that, and put together.
inline uint64_t vector_sum_of(const uint16_t *pixels, size_t stride, int lines,
                              const int16_t *keys) {
  uint32_t low, high;
  if (reinterpret_cast<uintptr_t>(pixels) % 16 == 0 && stride % 8 == 0) {
    asm volatile("ee.zero.accx\n"
                 "ee.vld.128.ip q1, %[keys], 16\n"
                 "loopnez %[lines], 1f\n"
                 "ee.vld.128.ip q0, %[pixels], 16\n"
                 "ee.vld.128.xp q2, %[pixels], %[rest]\n"
                 "ee.vmulas.s16.accx.ld.ip q3, %[keys], 16, q0, q1\n"
                 "ee.vmulas.s16.accx.ld.ip q1, %[keys], 16, q2, q3\n"
                 "1:\n"
                 "rur.accx_0 %[low]\n"
                 "rur.accx_1 %[high]\n"
                 : [low] "=r"(low), [high] "=r"(high), [pixels] "+r"(pixels), [keys] "+r"(keys)
                 : [rest] "r"(stride * 2 - 16), [lines] "r"(lines)
                 : "memory");
  } else {
    asm volatile("ee.zero.accx\n"
                 "ee.vld.128.ip q1, %[keys], 16\n"
                 "loopnez %[lines], 1f\n"
                 "ee.ld.128.usar.ip q0, %[pixels], 16\n"
                 "ee.vld.128.ip q2, %[pixels], 16\n"
                 "ee.vld.128.xp q4, %[pixels], %[rest]\n"
                 "ee.src.q q0, q0, q2\n"
                 "ee.src.q q2, q2, q4\n"
                 "ee.vmulas.s16.accx.ld.ip q3, %[keys], 16, q0, q1\n"
                 "ee.vmulas.s16.accx.ld.ip q1, %[keys], 16, q2, q3\n"
                 "1:\n"
                 "rur.accx_0 %[low]\n"
                 "rur.accx_1 %[high]\n"
                 : [low] "=r"(low), [high] "=r"(high), [pixels] "+r"(pixels), [keys] "+r"(keys)
                 : [rest] "r"(stride * 2 - 32), [lines] "r"(lines)
                 : "memory");
  }
  return static_cast<uint64_t>(high) << 32 | low;
}
#endif

/// The checksum of a tile.
uint32_t sum_of_tile(const uint16_t *pixels, size_t stride, int width, int lines) {
  if (width == DirtyRegions::kTileWidth) {
#if ESPP_DIRTY_REGIONS_VECTORS
    return to_checksum(vector_sum_of(pixels, stride, lines, kKeysOf16Bits.data()) +
                       vector_sum_of(pixels, stride, lines, kKeysOf16Bits.data() + kVectorKeys) *
                           0x9e3779b97f4a7c15);
#else
    if (stride % 2 == 0 && reinterpret_cast<uintptr_t>(pixels) % sizeof(TwoPixels) == 0)
      return sum_of(reinterpret_cast<const TwoPixels *>(pixels), stride / 2, lines);
#endif
  }
  // At the right edge, or where two pixels can not be read as one
  std::array<uint32_t, kWords * DirtyRegions::kTileHeight> copy{};
  for (size_t line = 0; line < static_cast<size_t>(lines); line++)
    std::memcpy(copy.data() + line * kWords, pixels + line * stride,
                static_cast<size_t>(width) * sizeof(uint16_t));
  return sum_of(copy.data(), kWords, lines);
}

/// Like memmove(), for what goes toward the front or to where nothing is of it. (That of ESP-IDF
/// goes byte by byte, which takes ten times as long.)
inline void move(uint16_t *to, const uint16_t *from, size_t count) {
  if (to == from)
    return;
  if ((reinterpret_cast<uintptr_t>(to) | reinterpret_cast<uintptr_t>(from) |
       count * sizeof(uint16_t)) %
          sizeof(TwoPixels) !=
      0) {
    std::memmove(to, from, count * sizeof(uint16_t));
    return;
  }
  auto *into = reinterpret_cast<TwoPixels *>(to);
  const auto *two = reinterpret_cast<const TwoPixels *>(from);
  for (const TwoPixels *const end = two + count / 2; two != end; two++, into++)
    *into = *two;
}

/// To where the next region may begin.
constexpr size_t round_up(size_t pixels) {
  return (pixels + DirtyRegions::kTileWidth - 1) / DirtyRegions::kTileWidth *
         DirtyRegions::kTileWidth;
}
} // namespace

/// What has changed in a strip, from the left to the right: columns of tiles that belong together.
struct DirtyRegions::Found {
  /// Pixels in the strip, from the first up to the one before the last.
  struct Part {
    int16_t left{0}, right{0}, top{0}, bottom{0};
    int area() const { return (right - left) * (bottom - top); }
    /// This one, another one to the right of it, and what is between them.
    Part with(const Part &other) const {
      return {.left = left,
              .right = other.right,
              .top = std::min(top, other.top),
              .bottom = std::max(bottom, other.bottom)};
    }
  };
  /// Two neighbors, and how many pixels more there are when they are one.
  struct Pair {
    size_t first{0};
    int more{0};
  };

  std::array<Part, 32> parts{};
  size_t count{0};

  /// Those for which it is the fewest.
  Pair cheapest() const {
    Pair best{.first = 0, .more = kMostPixels * kMostPixels};
    for (size_t i = 0; i + 1 < count; i++) {
      const int more = parts[i].with(parts[i + 1]).area() - parts[i].area() - parts[i + 1].area();
      if (more < best.more)
        best = {.first = i, .more = more};
    }
    return best;
  }

  void merge(const Pair &pair) {
    parts[pair.first] = parts[pair.first].with(parts[pair.first + 1]);
    std::copy(parts.data() + pair.first + 2, parts.data() + count, parts.data() + pair.first + 1);
    count--;
  }

  void add(const Part &part) {
    if (count > 0 && parts[count - 1].right == part.left && parts[count - 1].top == part.top &&
        parts[count - 1].bottom == part.bottom) {
      parts[count - 1].right = part.right;
      return;
    }
    if (count == parts.size())
      merge(cheapest());
    parts[count++] = part;
  }

  /// Which one take() leaves where it is: the largest.
  size_t staying() const {
    const auto *const end = parts.data() + count;
    return static_cast<size_t>(
        std::max_element(parts.data(), end,
                         [](const Part &a, const Part &b) { return a.area() < b.area(); }) -
        parts.data());
  }

  /// Whether the others have room behind all of them.
  bool fits(size_t room) const {
    size_t all = 0, others = 0;
    for (size_t i = 0, stays = staying(); i < count; i++) {
      const auto area = static_cast<size_t>(parts[i].area());
      all += area;
      others += i != stays ? area : 0;
    }
    return count < 2 || round_up(all) + others <= room;
  }
};

DirtyRegions::DirtyRegions(const Config &config)
    : config_(config) {
  if (config.width < 1 || config.width > kMostPixels || config.height < 1 ||
      config.height > kMostPixels || config.strip_height < 1)
    return;
  config_.strip_height = std::min(config.strip_height, config.height);
  config_.region_cost = std::clamp(config.region_cost, 0, kMostPixels * kMostPixels);
  across_ = static_cast<size_t>((config_.width + kTileWidth - 1) / kTileWidth);
  rows_ = static_cast<size_t>((config_.strip_height + kTileHeight - 1) / kTileHeight);
  const int strips = (config_.height + config_.strip_height - 1) / config_.strip_height;
  sums_.resize(across_ * rows_ * static_cast<size_t>(strips));
}

int DirtyRegions::lines(size_t strip) const {
  return std::min(config_.height - static_cast<int>(strip) * config_.strip_height,
                  config_.strip_height);
}

bool DirtyRegions::has(size_t strip, size_t pixels) const {
  return strip < strips() &&
         pixels >= static_cast<size_t>(config_.width) * static_cast<size_t>(lines(strip));
}

DirtyRegions::Found DirtyRegions::compare(size_t strip, const uint16_t *pixels) {
  Found found;
  const int all_lines = lines(strip);
  const auto stride = static_cast<size_t>(config_.width);
  uint32_t *const sums = sums_.data() + strip * rows_ * across_;
  for (size_t column = 0; column < across_; column++) {
    const int left = static_cast<int>(column) * kTileWidth,
              right = std::min(left + kTileWidth, config_.width);
    int top = all_lines, bottom = 0;
    uint32_t *sum = sums + column;
    for (int line = 0; line < all_lines; line += kTileHeight, sum += across_) {
      const int end = std::min(line + kTileHeight, all_lines);
      const uint32_t now = sum_of_tile(pixels + static_cast<size_t>(line) * stride + left, stride,
                                       right - left, end - line);
      if (std::exchange(*sum, now) == now)
        continue;
      top = std::min(top, line);
      bottom = end;
    }
    if (bottom > 0)
      found.add({.left = static_cast<int16_t>(left),
                 .right = static_cast<int16_t>(right),
                 .top = static_cast<int16_t>(top),
                 .bottom = static_cast<int16_t>(bottom)});
  }
  while (found.count > 1) {
    const auto pair = found.cheapest();
    if (pair.more > config_.region_cost && found.count <= kMostRegions)
      break;
    found.merge(pair);
  }
  return found;
}

DirtyRegions::Regions DirtyRegions::regions_of(const Found &found, size_t strip) const {
  Regions regions;
  const int first_line = static_cast<int>(strip) * config_.strip_height;
  for (size_t i = 0; i < found.count; i++) {
    const auto &part = found.parts[i];
    regions.regions_[i] = {.x = part.left,
                           .y = first_line + part.top,
                           .width = part.right - part.left,
                           .height = part.bottom - part.top};
  }
  regions.size_ = found.count;
  return regions;
}

DirtyRegions::Regions DirtyRegions::find(size_t strip, std::span<const uint16_t> pixels) {
  return has(strip, pixels.size()) ? regions_of(compare(strip, pixels.data()), strip) : Regions{};
}

DirtyRegions::Regions DirtyRegions::take(size_t strip, std::span<uint16_t> pixels) {
  if (!has(strip, pixels.size()))
    return {};
  Found found = compare(strip, pixels.data());
  while (!found.fits(pixels.size()))
    found.merge(found.cheapest());
  Regions regions = regions_of(found, strip);
  if (regions.empty())
    return regions;

  const auto stride = static_cast<size_t>(config_.width);
  const size_t stays = found.staying();
  std::array<uint16_t *, kMostRegions> to{};
  // Goes over the pieces that the lines of the strip have of the regions, one behind the other
  const auto for_each_piece = [&](const auto &with) {
    size_t before = 0;
    for (int line = 0; line < lines(strip); line++) {
      for (size_t i = 0; i < found.count; i++) {
        const auto &part = found.parts[i];
        if (line < part.top || line >= part.bottom)
          continue;
        const auto width = static_cast<size_t>(part.right - part.left);
        with(i, line, before, width);
        before += width;
      }
    }
    return before;
  };
  const size_t first = static_cast<size_t>(found.parts[0].top) * stride;
  if (found.count == 1 && regions[0].width == config_.width && first % kTileWidth == 0) {
    to[0] = pixels.data() + first; // whole lines are together as they are
  } else if (found.count == 1) {
    to[0] = pixels.data();
    for_each_piece([&](size_t, int line, size_t before, size_t width) {
      move(to[0] + before, pixels.data() + static_cast<size_t>(line) * stride + regions[0].x,
           width);
    });
  } else {
    // What is to be sent goes to the front, line by line. Behind that there is room now for all of
    // the regions but the largest, and once they are there it can move together
    const size_t all = for_each_piece([&](size_t i, int line, size_t before, size_t width) {
      move(pixels.data() + before,
           pixels.data() + static_cast<size_t>(line) * stride + regions[i].x, width);
    });
    size_t next = round_up(all);
    for (size_t i = 0; i < found.count; i++) {
      to[i] = pixels.data();
      if (i == stays)
        continue;
      to[i] += next;
      next += regions[i].count(); // (only the last one may be of an odd width)
    }
    const auto take_out = [&](bool the_largest) {
      for_each_piece([&](size_t i, int line, size_t before, size_t width) {
        if ((i == stays) == the_largest)
          move(to[i] + static_cast<size_t>(line - found.parts[i].top) * width,
               pixels.data() + before, width);
      });
    };
    take_out(false);
    take_out(true);
  }
  for (size_t i = 0; i < found.count; i++) {
    regions.regions_[i].pixels = to[i];
    if (config_.swap_bytes)
      detail::swap_pixels(to[i], regions[i].count());
  }
  return regions;
}

void DirtyRegions::forget() { std::fill(sums_.begin(), sums_.end(), 0); }

void DirtyRegions::forget(int x, int y, int width, int height) {
  if (!is_valid())
    return;
  const auto end = [](int from, int count, int most) {
    return static_cast<int>(std::clamp<int64_t>(int64_t{from} + count, 0, most));
  };
  const int left = std::max(x, 0), right = end(x, width, config_.width),
            bottom = end(y, height, config_.height);
  if (left >= right)
    return;
  for (int line = std::max(y, 0); line < bottom; line++) {
    const auto strip = static_cast<size_t>(line / config_.strip_height),
               row = static_cast<size_t>(line % config_.strip_height / kTileHeight);
    uint32_t *const sums = sums_.data() + (strip * rows_ + row) * across_;
    std::fill(sums + left / kTileWidth, sums + (right - 1) / kTileWidth + 1, 0);
  }
}
