#pragma once

#include <array>
#include <cstdint>
#include <string_view>

#include "render2d.hpp"

/// The small pictures of the example. They are made when it is compiled, so they are in flash.
namespace art {
using espp::render2d::Image;
using espp::render2d::rgb565;

constexpr uint16_t kClear = rgb565(255, 0, 255); ///< a color that no picture has

/// Four tiles of 16 x 16 side by side: grass, grass with a flower, a path and water.
inline constexpr auto kTiles = [] {
  std::array<uint16_t, 64 * 16> pixels{};
  uint32_t random = 1;
  for (int y = 0; y < 16; y++) {
    for (int x = 0; x < 64; x++) {
      random = random * 1664525 + 1013904223;
      const int rough = static_cast<int>(random >> 28), tile = x / 16;
      const int from_middle = (x % 16 - 8) * (x % 16 - 8) + (y - 8) * (y - 8);
      uint16_t color =
          rgb565(static_cast<uint8_t>(60 + rough), static_cast<uint8_t>(130 + 2 * rough),
                 static_cast<uint8_t>(60 + rough));
      if (tile == 1 && from_middle < 12)
        color = from_middle < 4 ? rgb565(250, 210, 70) : rgb565(245, 245, 250);
      if (tile == 2)
        color = rgb565(static_cast<uint8_t>(190 + rough), static_cast<uint8_t>(160 + rough),
                       static_cast<uint8_t>(110 + rough));
      if (tile == 3)
        color = rgb565(50, static_cast<uint8_t>(110 + rough + (x + 2 * y) % 16 / 12 * 40), 200);
      pixels[static_cast<size_t>(y * 64 + x)] = color;
    }
  }
  return pixels;
}();

/// 20 x 15 of them.
inline constexpr std::string_view kMap = "00001000000000033333"
                                         "00000000100000003333"
                                         "01000000000010000333"
                                         "00000000000000000033"
                                         "00000100000000100000"
                                         "00000000001000000000"
                                         "22222222000000001000"
                                         "00001002200000000000"
                                         "01000000220000000100"
                                         "00000010022000000000"
                                         "00000000002222222222"
                                         "00100000000000010000"
                                         "00000001000100000000"
                                         "00001000000000100010"
                                         "00000000000000000000";
constexpr std::array<uint8_t, 20 * 15> numbers_of(std::string_view map) {
  std::array<uint8_t, 20 * 15> numbers{};
  for (size_t i = 0; i < numbers.size(); i++)
    numbers[i] = static_cast<uint8_t>(map[i] - '0');
  return numbers;
}
inline constexpr auto kMapNumbers = numbers_of(kMap);

/// A rocket of 15 x 24: r is red, w white, g gray, b blue and y yellow.
inline constexpr std::string_view kRocketText = "       r       "
                                                "      rrr      "
                                                "      rrr      "
                                                "     rrrrr     "
                                                "     wwwww     "
                                                "    wwwwwww    "
                                                "    wwwwwgg    "
                                                "    wwbbwgg    "
                                                "    wbbbbgg    "
                                                "    wbbbbgg    "
                                                "    wwbbwgg    "
                                                "    wwwwwgg    "
                                                "    wwwwwgg    "
                                                "   rwwwwwggr   "
                                                "  rrwwwwwggrr  "
                                                " rrrwwwwwggrrr "
                                                "rrrrwwwwwggrrrr"
                                                "rrr wwwwwgg rrr"
                                                "rr   wwwgg   rr"
                                                "r    yyyyy    r"
                                                "     yyryy     "
                                                "      yry      "
                                                "      yry      "
                                                "       y       ";
constexpr std::array<uint16_t, 15 * 24> pixels_of(std::string_view text) {
  std::array<uint16_t, 15 * 24> pixels{};
  for (size_t i = 0; i < pixels.size(); i++) {
    const char color = text[i];
    pixels[i] = color == 'r'   ? rgb565(215, 60, 50)
                : color == 'w' ? rgb565(240, 240, 245)
                : color == 'g' ? rgb565(170, 175, 190)
                : color == 'b' ? rgb565(70, 150, 230)
                : color == 'y' ? rgb565(255, 200, 60)
                               : kClear;
  }
  return pixels;
}
inline constexpr auto kRocket = pixels_of(kRocketText);

inline constexpr Image kTileSheet{.pixels = kTiles.data(), .width = 64, .height = 16};
inline constexpr Image kRocketImage{
    .pixels = kRocket.data(), .width = 15, .height = 24, .transparent = kClear};
} // namespace art
