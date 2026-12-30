#include <sdkconfig.h>

// What an ESP32-S3 does to eight pixels at a time has to come out as one after the other does.
#if defined(CONFIG_IDF_TARGET_ESP32S3)

#include <algorithm>
#include <array>

#include <doctest/doctest.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "../src/eight_pixels.hpp"

namespace eight = espp::render3d::eight;

namespace {
constexpr size_t kPixels = 80;
constexpr uint16_t kUntouched = 0x5a3c;
template <size_t kCount> struct alignas(16) Buffer : std::array<uint16_t, kCount> {};

uint32_t g_seed = 1;
uint32_t any() {
  g_seed = g_seed * 1664525U + 1013904223U;
  return g_seed >> 8;
}
uint16_t any_color() {
  const uint32_t kind = any() % 8;
  return static_cast<uint16_t>(kind == 0 ? 0 : kind == 1 ? 0xffff : any());
}
int below(int count) { return static_cast<int>(any() % static_cast<uint32_t>(count)); }

/// What there is of red, green and blue.
template <typename F> uint16_t each(uint16_t a, uint16_t b, const F &both) {
  return static_cast<uint16_t>(both(a >> 11, b >> 11, 31) << 11 |
                               both(a >> 5 & 63, b >> 5 & 63, 63) << 5 | both(a & 31, b & 31, 31));
}
uint16_t mixed(uint16_t color, uint16_t under, int weight) {
  return each(color, under,
              [&](int a, int b, int) { return (a * weight + b * (32 - weight) + 16) / 32; });
}
uint16_t added(uint16_t color, uint16_t under, int weight) {
  return each(color, under,
              [&](int a, int b, int most) { return std::min(b + (a * weight + 16) / 32, most); });
}
uint16_t nearer(uint16_t depth) { return static_cast<uint16_t>(depth + (depth < 0xffff ? 1 : 0)); }
} // namespace

TEST_CASE("mixing and adding eight pixels at a time") {
  Buffer<kPixels> colors, to, before, own;
  Buffer<kPixels + 24> same;
  size_t wrong = 0;
  for (int run = 0; run < 4000; run++) {
    const int weight = below(33), eights = 1 + below(9), shift = 1 + below(15);
    const bool is_mixed = below(2) == 0, is_soft = below(3) == 0;
    for (size_t i = 0; i < kPixels; i++) {
      colors[i] = any_color();
      to[i] = before[i] = any_color();
      own[i] = static_cast<uint16_t>(below(33));
    }
    std::generate(same.begin(), same.end(), [] { return uint16_t(below(4) == 0 ? 0xffff : 0); });
    const uint16_t *const stays = same.data() + shift; // it may begin anywhere
    eight::Weights weights;
    weights.set(is_mixed, static_cast<uint32_t>(weight));
    if (is_soft)
      eight::put_soft(is_mixed, weights, static_cast<uint32_t>(weight), own.data(), colors.data(),
                      stays, to.data(), eights);
    else if (is_mixed)
      eight::mix(weights, colors.data(), stays, to.data(), eights);
    else
      eight::add(weights, colors.data(), stays, to.data(), eights);
    for (size_t i = 0; i < kPixels; i++) {
      const int part = is_soft ? (own[i] * weight + 16) / 32 : weight;
      const uint16_t want = i >= static_cast<size_t>(eights) * 8 || stays[i] != 0 ? before[i]
                            : is_mixed ? mixed(colors[i], before[i], part)
                                       : added(colors[i], before[i], part);
      wrong += to[i] != want ? 1 : 0;
    }
    if (run % 256 == 0)
      vTaskDelay(1); // for the idle task
  }
  CHECK(wrong == 0);
}

TEST_CASE("fog in front of eight pixels at a time") {
  Buffer<kPixels> left, to, before;
  Buffer<kPixels + 24> depths;
  std::array<uint8_t, 256> table;
  size_t wrong = 0;
  for (int run = 0; run < 4000; run++) {
    const uint16_t color = any_color();
    const size_t eights = 1 + static_cast<size_t>(below(9)), count = eights * 8;
    std::generate(table.begin(), table.end(), [] { return static_cast<uint8_t>(below(33)); });
    std::generate(depths.begin(), depths.end(), [] { return static_cast<uint16_t>(any()); });
    std::generate(to.begin(), to.end(), any_color);
    before = to;
    left.fill(kUntouched);
    const uint16_t *const far_off = depths.data() + below(8); // these may begin anywhere
    eight::look_up(table.data(), far_off, left.data(), static_cast<int>(eights));
    for (size_t i = 0; i < kPixels; i++)
      wrong += left[i] != (i < count ? table[far_off[i] >> 8] : kUntouched) ? 1 : 0;
    eight::put_fog(eight::Fog(color), left.data(), to.data(), static_cast<int>(eights));
    for (size_t i = 0; i < kPixels; i++)
      wrong += to[i] != (i < count ? mixed(before[i], color, left[i]) : before[i]) ? 1 : 0;
    if (run % 256 == 0)
      vTaskDelay(1);
  }
  CHECK(wrong == 0);
}

TEST_CASE("copying depths and finding out where they are the same, eight at a time") {
  Buffer<kPixels> depths;
  Buffer<kPixels + 24> buffer, changed;
  uint16_t *const copy = buffer.data() + 8;
  size_t wrong = 0;
  for (int run = 0; run < 4000; run++) {
    const size_t eights = 1 + static_cast<size_t>(below(10)), count = eights * 8;
    // (some are where numbers less than 0 begin, or the largest one)
    std::generate(depths.begin(), depths.end(), [] {
      return static_cast<uint16_t>(below(4) > 0 ? any() : below(2) == 0 ? 0x7fff : 0xffff);
    });
    buffer.fill(kUntouched);
    eight::copy_nearer(depths.data(), copy, static_cast<int>(eights));
    for (size_t i = 0; i < kPixels + 16; i++)
      wrong += copy[i] != (i < count ? nearer(depths[i]) : kUntouched) ? 1 : 0;
    for (size_t i = 0; i < count; i++) {
      if (below(2) == 0)
        copy[i] = static_cast<uint16_t>(copy[i] ^ 1U << below(16));
    }
    changed = buffer;
    eight::find_same(depths.data(), copy, static_cast<int>(eights));
    for (size_t i = 0; i < buffer.size(); i++) {
      const bool is_beside = i < 8 || (i >= 8 + count && i < 16 + count);
      const uint16_t want = is_beside                             ? 0xffff
                            : i >= 16 + count                     ? kUntouched
                            : changed[i] == nearer(depths[i - 8]) ? 0xffff
                                                                  : 0;
      wrong += buffer[i] != want ? 1 : 0;
    }
    if (run % 256 == 0)
      vTaskDelay(1);
  }
  CHECK(wrong == 0);
}

TEST_CASE("depths that say what is in a shadow, eight at a time") {
  Buffer<kPixels> depths, before, marked;
  Buffer<kPixels + 24> buffer, changed;
  uint16_t *const copy = buffer.data() + 8;
  size_t wrong = 0;
  for (int run = 0; run < 4000; run++) {
    const size_t eights = 1 + static_cast<size_t>(below(9)), count = eights * 8;
    // (some are where numbers less than 0 begin; there is none as large as can be)
    std::generate(depths.begin(), depths.end(), [] {
      return static_cast<uint16_t>(below(4) > 0 ? any() % 0xfff0 : 0x7ffd + below(5));
    });
    before = depths;
    eight::make_even(depths.data(), static_cast<int>(eights));
    for (size_t i = 0; i < kPixels; i++)
      wrong += depths[i] != (i < count ? (before[i] + 1) / 2 * 2 : before[i]) ? 1 : 0;
    // some are in one already
    std::transform(depths.begin(), depths.end(), depths.begin(),
                   [](uint16_t depth) { return static_cast<uint16_t>(depth | below(2)); });
    before = depths;
    buffer.fill(kUntouched);
    marked.fill(kUntouched);
    eight::copy_nearer(depths.data(), copy, static_cast<int>(eights));
    for (size_t i = 0; i < count; i++) {
      if (below(2) == 0)
        copy[i] = static_cast<uint16_t>(copy[i] ^ 1U << below(16));
    }
    changed = buffer;
    eight::find_same_or_marked(depths.data(), copy, marked.data(), static_cast<int>(eights));
    wrong += depths != before ? 1 : 0;
    for (size_t i = 0; i < buffer.size(); i++) {
      const bool is_beside = i < 8 || (i >= 8 + count && i < 16 + count);
      const bool stays =
          is_beside ||
          (i < 8 + count && (changed[i] == nearer(depths[i - 8]) || depths[i - 8] % 2 != 0));
      wrong += buffer[i] != (stays ? 0xffff : i >= 16 + count ? kUntouched : 0) ? 1 : 0;
      if (i >= 8 && i < 8 + kPixels)
        wrong += marked[i - 8] != (i >= 8 + count ? kUntouched
                                   : stays        ? depths[i - 8]
                                                  : depths[i - 8] | 1)
                     ? 1
                     : 0;
    }
    if (run % 256 == 0)
      vTaskDelay(1);
  }
  CHECK(wrong == 0);
}

TEST_CASE("light with a color on eight pixels at a time") {
  Buffer<kPixels> colors, drawn, to, before;
  size_t wrong = 0;
  for (int run = 0; run < 20000; run++) {
    const int behind = below(8), count = 1 + below(32), eights = (behind + count + 7) / 8;
    // from one brightness to another. On a line of one pixel the step can be anything
    std::array<int, 3> at_first, step;
    std::array<int16_t, 3> first;
    for (size_t i = 0; i < 3; i++) {
      at_first[i] = below(1040);
      step[i] = count > 1 ? (below(1040) - at_first[i]) / (count - 1) : below(60000) - 30000;
    }
    eight::Light light;
    light.set(step);
    for (size_t i = 0; i < 3; i++)
      first[i] = static_cast<int16_t>(at_first[i] - behind * light.steps[i]);
    drawn.fill(0);
    for (size_t i = 0; i < kPixels; i++) {
      colors[i] = any_color();
      to[i] = before[i] = any_color();
    }
    for (int i = 0; i < count; i++)
      drawn[static_cast<size_t>(behind + i)] = below(5) > 0 ? 0xffff : 0;
    eight::light_up(light, first, colors.data(), drawn.data(), to.data(), eights);
    for (size_t i = 0; i < kPixels; i++) {
      const int along = static_cast<int>(i) - behind;
      const auto lit = [&](int color, size_t which) {
        return color * (at_first[which] + (along > 0 ? along * step[which] : 0)) / 1024;
      };
      const uint16_t color = colors[i];
      const uint16_t want =
          drawn[i] == 0 ? before[i]
                        : static_cast<uint16_t>(lit(color >> 11, 0) << 11 |
                                                lit(color >> 5 & 63, 1) << 5 | lit(color & 31, 2));
      wrong += to[i] != want ? 1 : 0;
    }
    if (run % 256 == 0)
      vTaskDelay(1);
  }
  CHECK(wrong == 0);
}

#endif
