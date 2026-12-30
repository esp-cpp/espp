// And for an image with an edge that is half transparent.
#pragma once

// Made by espp's Scene Lab

#include <array>
#include <cstdint>

#include "render2d.hpp"

// 5 x 3 pixels, 44 bytes
inline constexpr std::array<uint16_t, 16> kSoftSpotColors{
    0, 51520, 51530, 51540, 51840, 51850, 51860, 52160, 52170, 52180, 52480, 52490, 52500, 0, 0, 0,
};
inline constexpr std::array<uint8_t, 4> kSoftSpotOpacity{
    0, 128, 128, 128,
};
inline constexpr std::array<uint8_t, 8> kSoftSpotIndices{
    1, 71, 160, 37, 139, 3, 105, 192,
};
inline constexpr espp::render2d::Image kSoftSpot{
    .width = 5,
    .height = 3,
    .indices = kSoftSpotIndices.data(),
    .bits = 4,
    .palette = {.colors = kSoftSpotColors, .opacity = kSoftSpotOpacity},
};
