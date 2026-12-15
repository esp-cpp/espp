#pragma once

// Host stand-in for ESP-IDF's esp_heap_caps.h, for the led_strip host tests:
// just what led_strip.hpp uses. On a host every allocation is plain malloc.

#include <cstddef>
#include <cstdint>
#include <cstdlib>

#define MALLOC_CAP_DMA (1 << 3)
#define MALLOC_CAP_DEFAULT (1 << 12)

inline void *heap_caps_malloc(size_t size, uint32_t /*caps*/) { return std::malloc(size); }
