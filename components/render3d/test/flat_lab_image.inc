// What the Scene Lab saves for the rocket of render2d's example, with 16 colors.
#pragma once

// Made by espp's Scene Lab

#include <array>
#include <cstdint>

#include "render2d.hpp"

// 15 x 24 pixels, 213 bytes
inline constexpr std::array<uint16_t, 16> kRocketColors{
    0, 53734, 17596, 65095, 63390, 44407, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
};
inline constexpr std::array<uint8_t, 1> kRocketOpacity{
    0,
};
inline constexpr std::array<uint8_t, 180> kRocketIndices{
    0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, 17, 0, 0, 0, 0,
    0, 0, 17, 16, 0, 0, 0, 0, 0, 17, 17, 16, 0, 0, 0, 0,
    4, 68, 68, 0, 0, 0, 0, 4, 68, 68, 68, 0, 0, 0, 0, 68,
    68, 69, 80, 0, 0, 0, 4, 66, 36, 85, 0, 0, 0, 0, 66, 34,
    37, 80, 0, 0, 0, 4, 34, 34, 85, 0, 0, 0, 0, 68, 34, 69,
    80, 0, 0, 0, 4, 68, 68, 85, 0, 0, 0, 0, 68, 68, 69, 80,
    0, 0, 0, 20, 68, 68, 85, 16, 0, 0, 17, 68, 68, 69, 81, 16,
    0, 17, 20, 68, 68, 85, 17, 16, 17, 17, 68, 68, 69, 81, 17, 17,
    17, 4, 68, 68, 85, 1, 17, 17, 0, 4, 68, 85, 0, 1, 17, 0,
    0, 51, 51, 48, 0, 1, 0, 0, 3, 49, 51, 0, 0, 0, 0, 0,
    3, 19, 0, 0, 0, 0, 0, 0, 49, 48, 0, 0, 0, 0, 0, 0,
    48, 0, 0, 0,
};
inline constexpr espp::render2d::Image kRocket{
    .width = 15,
    .height = 24,
    .indices = kRocketIndices.data(),
    .bits = 4,
    .palette = {.colors = kRocketColors, .opacity = kRocketOpacity},
};
