#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#if defined(ESP_PLATFORM)
#include <sdkconfig.h>
#endif

namespace espp {
/// @brief Turn the two bytes of each pixel round, as most displays on SPI want them. An ESP32-S3
///        does that with its vector instructions, 16 pixels at a time.
/// @param all The pixels, RGB565.
inline void swap_bytes(std::span<uint16_t> all) {
  uint16_t *pixels = all.data();
  size_t count = all.size();
#if defined(__GNUC__)
  typedef uint32_t __attribute__((__may_alias__)) TwoPixels; // (clang takes it only like that)
#else
  using TwoPixels = uint32_t;
#endif
  const auto swap = [](uint16_t v) { return static_cast<uint16_t>(v << 8 | v >> 8); };
  if (count > 0 && reinterpret_cast<uintptr_t>(pixels) % sizeof(TwoPixels) != 0) {
    *pixels = swap(*pixels);
    pixels++;
    count--;
  }
#if defined(CONFIG_IDF_TARGET_ESP32S3) && CONFIG_IDF_TARGET_ESP32S3
  // 16 at a time: apart into the upper and the lower bytes, and together the other way round
  while (count > 0 && reinterpret_cast<uintptr_t>(pixels) % 16 != 0) {
    *pixels = swap(*pixels);
    pixels++;
    count--;
  }
  if (size_t times = count / 16; times > 0) {
    count %= 16;
    const uint16_t *from = pixels;
    asm volatile("loopnez %[times], 1f\n"
                 "ee.vld.128.ip q0, %[from], 16\n"
                 "ee.vld.128.ip q1, %[from], 16\n"
                 "ee.vunzip.8 q0, q1\n"
                 "ee.vzip.8 q1, q0\n"
                 "ee.vst.128.ip q1, %[to], 16\n"
                 "ee.vst.128.ip q0, %[to], 16\n"
                 "1:\n"
                 : [from] "+&r"(from), [to] "+&r"(pixels)
                 : [times] "r"(times)
                 : "memory");
  }
#endif
  // (memcpy() would be called for each two of them)
  auto *two = reinterpret_cast<TwoPixels *>(pixels);
  for (const TwoPixels *end = two + count / 2; two != end; two++)
    *two = ((*two & 0x00ff00ffU) << 8) | ((*two >> 8) & 0x00ff00ffU);
  if (count % 2 != 0)
    pixels[count - 1] = swap(pixels[count - 1]);
}
} // namespace espp
