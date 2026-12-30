#pragma once

#include <algorithm>
#include <array>
#include <cstdint>

/// What is done to eight pixels at a time, with the vector instructions of an ESP32-S3 ("PIE"):
/// they have eight registers of 128 bits, q0 to q7. It comes out as one pixel after the other does.
///
/// They load and store 16 bytes from where those begin at a multiple of 16. So what is made for a
/// part of a line goes into buffers in which it is as far from there as it is in the picture, and
/// what is beside it is left as it is.
///
/// GCC does not use these registers, so nothing has to be told about them. It counts on nothing in
/// the shift amount register. FreeRTOS keeps both for each task, as it does those for floats.
namespace espp::render3d::eight {
using Lanes = std::array<uint16_t, 8>;

/// How many pixels a pointer is behind a multiple of 16 bytes.
inline int behind(const uint16_t *p) {
  return static_cast<int>(reinterpret_cast<uintptr_t>(p) / sizeof(uint16_t) % 8);
}

/// What is the same for all lines of a triangle in light with a color: see Shades, of which these
/// are the three parts, with 5 bits below the whole number.
struct alignas(16) Light {
  /// What light_up() goes through for each eight: how much more red there is for the next eight,
  /// which bits are green, how much more green, which are blue, how much more blue, and which are
  /// red.
  std::array<Lanes, 6> table;
  std::array<Lanes, 3> lanes; ///< how much more there is at each of eight than at the first
  std::array<int16_t, 3> steps{};

  /// @param step How much more there is of each at the next pixel.
  void set(const std::array<int, 3> &step) {
    alignas(16) static constexpr std::array<Lanes, 4> kNumbers{
        {{0, 1, 2, 3, 4, 5, 6, 7},
         {0x07e0, 0x07e0, 0x07e0, 0x07e0, 0x07e0, 0x07e0, 0x07e0, 0x07e0},
         {0x001f, 0x001f, 0x001f, 0x001f, 0x001f, 0x001f, 0x001f, 0x001f},
         {0xf800, 0xf800, 0xf800, 0xf800, 0xf800, 0xf800, 0xf800, 0xf800}}};
    std::array<int16_t, 6> one_and_eight;
    for (size_t i = 0; i < 3; i++) {
      // (more than there can be is on a line of one pixel only, which does not need it)
      steps[i] = static_cast<int16_t>(std::clamp(step[i], -1100, 1100));
      one_and_eight[2 * i] = steps[i];
      one_and_eight[2 * i + 1] = static_cast<int16_t>(steps[i] * 8);
    }
    const Lanes *numbers = kNumbers.data();
    const int16_t *from = one_and_eight.data();
    Lanes *to = table.data(), *to_lanes = lanes.data();
    // clang-format off
#define ESPP_RENDER3D_ONE_COLOR                                                                    \
    "ee.vldbc.16.ip q0, %[from], 2\n"                                                              \
    "ee.vldbc.16.ip q1, %[from], 2\n"                                                              \
    "ee.vmul.s16    q0, q0, q7\n"                                                                  \
    "ee.vld.128.ip  q2, %[numbers], 16\n"                                                          \
    "ee.vst.128.ip  q1, %[to], 16\n"                                                               \
    "ee.vst.128.ip  q0, %[lanes], 16\n"                                                            \
    "ee.vst.128.ip  q2, %[to], 16\n"
    asm volatile("ssai 0\n"
                 "ee.vld.128.ip q7, %[numbers], 16\n"
                 ESPP_RENDER3D_ONE_COLOR ESPP_RENDER3D_ONE_COLOR ESPP_RENDER3D_ONE_COLOR
                 : [numbers] "+&r"(numbers), [from] "+&r"(from), [to] "+&r"(to),
                   [lanes] "+&r"(to_lanes)
                 :
                 : "memory");
#undef ESPP_RENDER3D_ONE_COLOR
    // clang-format on
  }
};

/// Nothing in all of them.
inline void clear(uint16_t *to, int eights) {
  asm volatile("ee.zero.q q0\n"
               "loopnez %[eights], 1f\n"
               "ee.vst.128.ip q0, %[to], 16\n"
               "1:\n"
               : [to] "+&r"(to), [eights] "+&r"(eights)
               :
               : "memory");
}

/// Pixels of a texture in light with a color, each of red, green and blue times how much of it
/// there is, over those that are in the picture.
/// @param first How much there is at the first of the eight.
/// @param colors Of the texture.
/// @param drawn 0xffff where there is one, and 0 where the picture stays as it is.
inline void light_up(const Light &light, const std::array<int16_t, 3> &first,
                     const uint16_t *colors, const uint16_t *drawn, uint16_t *to, int eights) {
  const int16_t *from = first.data();
  const Lanes *lanes = light.lanes.data(), *table = light.table.data(), *red = &light.table[5];
  // clang-format off
  asm volatile("ssai 10\n"
               "ee.vldbc.16.ip q1, %[from], 2\n"
               "ee.vld.128.ip  q4, %[lanes], 16\n"
               "ee.vldbc.16.ip q2, %[from], 2\n"
               "ee.vld.128.ip  q5, %[lanes], 16\n"
               "ee.vldbc.16.ip q3, %[from], 2\n"
               "ee.vld.128.ip  q6, %[lanes], 16\n"
               "ee.vadds.s16   q1, q1, q4\n"
               "ee.vadds.s16   q2, q2, q5\n"
               "ee.vadds.s16   q3, q3, q6\n"
               "ee.vld.128.ip  q7, %[red], 0\n"
               "loopnez %[eights], 1f\n"
               "ee.vld.128.ip  q0, %[colors], 16\n"
               // (each of these that ends in .ld.incp also loads what comes next in the table)
               "ee.andq        q5, q0, q7\n"
               "ee.vmul.u16.ld.incp  q6, %[table], q5, q5, q1\n"
               "ee.andq        q4, q5, q7\n"
               "ee.vadds.s16.ld.incp q7, %[table], q1, q1, q6\n"
               "ee.andq        q5, q0, q7\n"
               "ee.vmul.u16.ld.incp  q6, %[table], q5, q5, q2\n"
               "ee.andq        q5, q5, q7\n"
               "ee.orq         q4, q4, q5\n"
               "ee.vadds.s16.ld.incp q7, %[table], q2, q2, q6\n"
               "ee.andq        q5, q0, q7\n"
               "ee.vmul.u16.ld.incp  q6, %[table], q5, q5, q3\n"
               "ee.orq         q4, q4, q5\n"
               "ee.vadds.s16.ld.incp q7, %[table], q3, q3, q6\n"
               "ee.vld.128.ip  q6, %[drawn], 16\n"
               "ee.vld.128.ip  q5, %[to], 0\n"
               "ee.xorq        q4, q4, q5\n"
               "ee.andq        q4, q4, q6\n"
               "ee.xorq        q4, q4, q5\n"
               "addi           %[table], %[table], -96\n"
               "ee.vst.128.ip  q4, %[to], 16\n"
               "1:\n"
               : [from] "+&r"(from), [lanes] "+&r"(lanes), [table] "+&r"(table), [red] "+&r"(red),
                 [colors] "+&r"(colors), [drawn] "+&r"(drawn), [to] "+&r"(to),
                 [eights] "+&r"(eights)
               :
               : "memory");
  // clang-format on
}

/// A copy of depths, each nearer by the least that there is.
inline void copy_nearer(const uint16_t *depths, uint16_t *to, int eights) {
  static constexpr std::array<uint16_t, 2> kNumbers{0x8000, 1};
  const uint16_t *numbers = kNumbers.data();
  // clang-format off
  asm volatile("ee.vldbc.16.ip q6, %[numbers], 2\n"
               "ee.vldbc.16.ip q7, %[numbers], 0\n"
               "loopnez %[eights], 1f\n"
               "ee.vld.128.ip  q0, %[depths], 16\n"
               // (it adds numbers that can be less than 0, and stops at the largest one)
               "ee.xorq        q0, q0, q6\n"
               "ee.vadds.s16   q0, q0, q7\n"
               "ee.xorq        q0, q0, q6\n"
               "ee.vst.128.ip  q0, %[to], 16\n"
               "1:\n"
               : [depths] "+&r"(depths), [to] "+&r"(to), [numbers] "+&r"(numbers),
                 [eights] "+&r"(eights)
               :
               : "memory");
  // clang-format on
}

/// Where that copy is still what copy_nearer() made of the depths: it gets 0xffff there, and 0
/// where it is not. And also 0xffff for eight before the first and after the last.
inline void find_same(const uint16_t *depths, uint16_t *copy, int eights) {
  static constexpr std::array<uint16_t, 2> kNumbers{0x8000, 1};
  const uint16_t *numbers = kNumbers.data();
  uint16_t *before = copy - 8;
  // clang-format off
  asm volatile("ee.vldbc.16.ip q6, %[numbers], 2\n"
               "ee.vldbc.16.ip q7, %[numbers], 0\n"
               "ee.vcmp.eq.s16 q5, q7, q7\n"
               "ee.vst.128.ip  q5, %[before], 0\n"
               "loopnez %[eights], 1f\n"
               "ee.vld.128.ip  q0, %[depths], 16\n"
               "ee.vld.128.ip  q1, %[copy], 0\n"
               "ee.xorq        q0, q0, q6\n"
               "ee.vadds.s16   q0, q0, q7\n"
               "ee.xorq        q0, q0, q6\n"
               "ee.vcmp.eq.s16 q0, q0, q1\n"
               "ee.vst.128.ip  q0, %[copy], 16\n"
               "1:\n"
               "ee.vst.128.ip  q5, %[copy], 0\n"
               : [depths] "+&r"(depths), [copy] "+&r"(copy), [before] "+&r"(before),
                 [numbers] "+&r"(numbers), [eights] "+&r"(eights)
               :
               : "memory");
  // clang-format on
}

/// Each depth to the next even number.
inline void make_even(uint16_t *depths, int eights) {
  static constexpr std::array<uint16_t, 3> kNumbers{0x8000, 1, 0xfffe};
  const uint16_t *numbers = kNumbers.data();
  // clang-format off
  asm volatile("ee.vldbc.16.ip q5, %[numbers], 2\n"
               "ee.vldbc.16.ip q6, %[numbers], 2\n"
               "ee.vldbc.16.ip q7, %[numbers], 0\n"
               "loopnez %[eights], 1f\n"
               "ee.vld.128.ip  q0, %[depths], 0\n"
               "ee.xorq        q0, q0, q5\n" // (see copy_nearer())
               "ee.vadds.s16   q0, q0, q6\n"
               "ee.xorq        q0, q0, q5\n"
               "ee.andq        q0, q0, q7\n"
               "ee.vst.128.ip  q0, %[depths], 16\n"
               "1:\n"
               : [depths] "+&r"(depths), [numbers] "+&r"(numbers), [eights] "+&r"(eights)
               :
               : "memory");
  // clang-format on
}

/// What find_same() does, and also 0xffff where a depth is odd already. The others are made odd.
/// @param marked The depths after that.
inline void find_same_or_marked(const uint16_t *depths, uint16_t *copy, uint16_t *marked,
                                int eights) {
  static constexpr std::array<uint16_t, 2> kNumbers{0x8000, 1};
  const uint16_t *numbers = kNumbers.data();
  uint16_t *before = copy - 8;
  // clang-format off
  asm volatile("ee.vldbc.16.ip q6, %[numbers], 2\n"
               "ee.vldbc.16.ip q7, %[numbers], 0\n"
               "ee.vcmp.eq.s16 q5, q7, q7\n"
               "ee.vst.128.ip  q5, %[before], 0\n"
               "loopnez %[eights], 1f\n"
               "ee.vld.128.ip  q0, %[depths], 16\n"
               "ee.vld.128.ip  q1, %[copy], 0\n"
               "ee.xorq        q2, q0, q6\n"
               "ee.vadds.s16   q2, q2, q7\n"
               "ee.andq        q3, q0, q7\n"
               "ee.xorq        q2, q2, q6\n"
               "ee.vcmp.eq.s16 q3, q3, q7\n"
               "ee.vcmp.eq.s16 q2, q2, q1\n"
               "ee.orq         q2, q2, q3\n"
               "ee.notq        q3, q2\n"
               "ee.vst.128.ip  q2, %[copy], 16\n"
               "ee.andq        q3, q3, q7\n"
               "ee.orq         q0, q0, q3\n"
               "ee.vst.128.ip  q0, %[marked], 16\n"
               "1:\n"
               "ee.vst.128.ip  q5, %[copy], 0\n"
               : [depths] "+&r"(depths), [copy] "+&r"(copy), [before] "+&r"(before),
                 [marked] "+&r"(marked), [numbers] "+&r"(numbers), [eights] "+&r"(eights)
               :
               : "memory");
  // clang-format on
}

/// Each number eight times.
template <size_t kCount>
inline void fill(std::array<Lanes, kCount> &table, const std::array<uint16_t, kCount> &numbers) {
  const uint16_t *from = numbers.data();
  Lanes *to = table.data();
  int count = kCount;
  asm volatile("loopnez %[count], 1f\n"
               "ee.vldbc.16.ip q0, %[from], 2\n"
               "ee.vst.128.ip  q0, %[to], 16\n"
               "1:\n"
               : [from] "+&r"(from), [to] "+&r"(to), [count] "+&r"(count)
               :
               : "memory");
}

/// What put_fog() goes through for each eight.
struct alignas(16) Fog {
  std::array<Lanes, 14> table;

  /// @param color Its color.
  explicit Fog(uint16_t color) {
    const auto of = [](uint32_t v) { return static_cast<uint16_t>(v); };
    const uint32_t red = color >> 11, green = color >> 5 & 63, blue = color & 31;
    fill(table,
         {128, 0x07e0, 0xf800, 32, of(red << 10), of(red << 10 | 512), 0x7c00, of(green << 5),
          of(green << 5 | 16), 0x001f, of(blue), 2048, of(blue << 5 | 16), 2});
  }
};
/// How much fog there is in front of each pixel, by the upper half of its depth.
/// @param table What to say for each of the 256 there can be.
inline void look_up(const uint8_t *table, const uint16_t *depths, uint16_t *to, int eights) {
  uint32_t a, b;
  // clang-format off
#define ESPP_RENDER3D_TWO(FROM_A, FROM_B, TO_A, TO_B)                                              \
    "l8ui  %[a], %[depths], " #FROM_A "\n"                                                         \
    "l8ui  %[b], %[depths], " #FROM_B "\n"                                                         \
    "add   %[a], %[a], %[table]\n"                                                                 \
    "add   %[b], %[b], %[table]\n"                                                                 \
    "l8ui  %[a], %[a], 0\n"                                                                        \
    "l8ui  %[b], %[b], 0\n"                                                                        \
    "s16i  %[a], %[to], " #TO_A "\n"                                                               \
    "s16i  %[b], %[to], " #TO_B "\n"
  asm volatile("loopnez %[eights], 1f\n"
               ESPP_RENDER3D_TWO(1, 3, 0, 2) ESPP_RENDER3D_TWO(5, 7, 4, 6)
               ESPP_RENDER3D_TWO(9, 11, 8, 10) ESPP_RENDER3D_TWO(13, 15, 12, 14)
               "addi  %[depths], %[depths], 16\n"
               "addi  %[to], %[to], 16\n"
               "1:\n"
               : [depths] "+&r"(depths), [to] "+&r"(to), [eights] "+&r"(eights), [a] "=&r"(a),
                 [b] "=&r"(b)
               : [table] "r"(table)
               : "memory");
#undef ESPP_RENDER3D_TWO
  // clang-format on
}

/// Fog in front of pixels: each color is what it is more than that of the fog, times how much is
/// left of it, and that of the fog.
/// @param left How much there is left of each pixel, 0 to 32.
inline void put_fog(const Fog &fog, const uint16_t *left, uint16_t *to, int eights) {
  const Lanes *table = fog.table.data();
  // clang-format off
  asm volatile("ssai 6\n"
               "ee.vld.128.ip  q7, %[table], 16\n"
               "ee.vld.128.ip  q4, %[table], 16\n"
               "loopnez %[eights], 1f\n"
               "ee.vld.128.ip  q1, %[left], 16\n"
               "ee.vld.128.ip  q0, %[to], 0\n"
               "ee.vld.128.ip  q6, %[table], 16\n"
               "ee.vmul.u16.ld.incp  q5, %[table], q1, q1, q7\n" // times 2
               // red, times 32 * 32
               "ee.andq        q2, q0, q6\n"
               "ee.vmul.u16.ld.incp  q6, %[table], q2, q2, q5\n"
               "ee.andq        q3, q0, q4\n"
               "ee.vsubs.s16.ld.incp q5, %[table], q2, q2, q6\n"
               "ee.vmul.s16.ld.incp  q6, %[table], q2, q2, q1\n"
               "ee.vadds.s16.ld.incp q5, %[table], q2, q2, q5\n"
               "ee.andq        q2, q2, q6\n"
               "ee.vmul.u16.ld.incp  q6, %[table], q2, q2, q7\n"
               // green, times 32
               "ee.vsubs.s16.ld.incp q5, %[table], q3, q3, q5\n"
               "ee.vmul.s16    q3, q3, q1\n"
               "ee.andq        q0, q0, q5\n"
               "ee.vadds.s16.ld.incp q6, %[table], q3, q3, q6\n"
               "ee.vld.128.ip  q5, %[table], 16\n"
               "ee.andq        q3, q3, q4\n"
               // blue, times 32 at the end
               "ee.vsubs.s16.ld.incp q6, %[table], q0, q0, q6\n"
               "ee.vmul.u16    q1, q1, q5\n"
               "ee.orq         q2, q2, q3\n"
               "ee.vmul.s16.ld.incp  q5, %[table], q0, q0, q1\n"
               "ee.vadds.s16   q0, q0, q6\n"
               "addi           %[table], %[table], -96\n"
               "ee.vmul.u16    q0, q0, q5\n"
               "addi           %[table], %[table], -96\n"
               "ee.orq         q2, q2, q0\n"
               "ee.vst.128.ip  q2, %[to], 16\n"
               "1:\n"
               : [table] "+&r"(table), [left] "+&r"(left), [to] "+&r"(to), [eights] "+&r"(eights)
               :
               : "memory");
  // clang-format on
}

/// The numbers that mix() or add() goes through for each eight.
struct alignas(16) Weights {
  std::array<Lanes, 14> table;

  /// All of them with the same weight, 0 to 32.
  void set(bool is_mixed, uint32_t weight) {
    const auto w = static_cast<uint16_t>(weight), rest = static_cast<uint16_t>(32 - weight);
    if (is_mixed)
      fill(table, {0xf800, w, rest, 512, 0x7c00, 128, 0x07e0, twice(w), twice(rest), 16, 0x001f,
                   times_64(w), times_64(rest), 2});
    else
      fill(table, {0xf800, w, 512, 32, 128, 0x07e0, static_cast<uint16_t>(w * 32), 256, 1024, 4,
                   0x001f, times_64(w), 16, 2});
  }
  /// Eight that each have their own.
  /// @param own How opaque they are, 0 to 32. This is that, times the weight for all of them.
  void set_own(bool is_mixed, uint32_t weight, const uint16_t *own) {
    alignas(16) std::array<uint16_t, 8> numbers{
        static_cast<uint16_t>(weight), 16, 1, 32, 2, 64, 0, 0};
    const uint16_t *from = numbers.data();
    // (which of them are the weight, what is left of 32, and those times 2, 32 and 64)
    Lanes *a = &table[1], *b = &table[is_mixed ? 7 : 6];
    // clang-format off
    asm volatile("ssai 0\n"
                 "ee.vld.128.ip  q0, %[own], 0\n"
                 "ee.vldbc.16.ip q1, %[from], 2\n"
                 "ee.vldbc.16.ip q2, %[from], 2\n"
                 "ee.vldbc.16.ip q3, %[from], 2\n"
                 "ee.vmul.u16    q0, q0, q1\n"
                 "ee.vldbc.16.ip q4, %[from], 2\n"
                 "ee.vadds.s16   q0, q0, q2\n"
                 "ssai 5\n"
                 "ee.vldbc.16.ip q5, %[from], 2\n"
                 "ee.vmul.u16    q0, q0, q3\n" // the weight of each
                 "ee.vldbc.16.ip q6, %[from], 2\n"
                 : [own] "+&r"(own), [from] "+&r"(from)
                 :
                 : "memory");
    if (is_mixed)
      asm volatile("ssai 0\n"
                   "ee.vsubs.s16   q1, q4, q0\n"
                   "ee.vmul.u16    q2, q0, q5\n"
                   "ee.vmul.u16    q3, q1, q5\n"
                   "ee.vmul.u16    q4, q0, q6\n"
                   "ee.vmul.u16    q5, q1, q6\n"
                   "ee.vst.128.ip  q0, %[a], 16\n"
                   "ee.vst.128.ip  q1, %[a], 0\n"
                   "ee.vst.128.ip  q2, %[b], 16\n"
                   "ee.vst.128.ip  q3, %[b], 48\n"
                   "ee.vst.128.ip  q4, %[b], 16\n"
                   "ee.vst.128.ip  q5, %[b], 0\n"
                   : [a] "+&r"(a), [b] "+&r"(b)
                   :
                   : "memory");
    else
      asm volatile("ssai 0\n"
                   "ee.vmul.u16    q2, q0, q4\n"
                   "ee.vmul.u16    q3, q0, q6\n"
                   "ee.vst.128.ip  q0, %[a], 0\n"
                   "ee.vst.128.ip  q2, %[b], 80\n"
                   "ee.vst.128.ip  q3, %[b], 0\n"
                   : [a] "+&r"(a), [b] "+&r"(b)
                   :
                   : "memory");
    // clang-format on
  }

private:
  static uint16_t twice(uint16_t v) { return static_cast<uint16_t>(v * 2); }
  static uint16_t times_64(uint16_t v) { return static_cast<uint16_t>(v * 64); }
};

// clang-format off
/// What is in q6 goes into the picture, whose pixels are in q1, but where it is to stay as it is
#define ESPP_RENDER3D_PUT                                                                          \
    "ee.ld.128.usar.ip q2, %[same], 16\n"                                                          \
    "ee.vld.128.ip  q3, %[same], 0\n"                                                              \
    "ee.xorq        q1, q1, q6\n"                                                                  \
    "ee.src.q       q2, q2, q3\n"                                                                  \
    "ee.andq        q1, q1, q2\n"                                                                  \
    "ee.xorq        q1, q1, q6\n"                                                                  \
    "addmi          %[table], %[table], -256\n"                                                    \
    "ee.vst.128.ip  q1, %[to], 16\n"                                                               \
    "addi           %[table], %[table], 32\n"                                                      \
    "1:\n"                                                                                         \
    : [colors] "+&r"(colors), [same] "+&r"(same), [to] "+&r"(to), [table] "+&r"(table),            \
      [eights] "+&r"(eights)                                                                       \
    :                                                                                              \
    : "memory"

/// Colors over those in the picture: each is (over * weight + below * (32 - weight) + 16) / 32.
/// @param same 0xffff where the picture stays as it is. It may begin anywhere.
inline void mix(const Weights &weights, const uint16_t *colors, const uint16_t *same, uint16_t *to,
                int eights) {
  const Lanes *table = weights.table.data();
  asm volatile("ssai 6\n"
               "loopnez %[eights], 1f\n"
               "ee.vld.128.ip  q0, %[colors], 16\n"
               "ee.vld.128.ip  q1, %[to], 0\n"
               // red, times 32 * 32: more would not fit
               "ee.vld.128.ip  q7, %[table], 16\n"
               "ee.vld.128.ip  q4, %[table], 16\n"
               "ee.andq        q2, q0, q7\n"
               "ee.andq        q3, q1, q7\n"
               "ee.vmul.u16.ld.incp  q5, %[table], q2, q2, q4\n"
               "ee.vmul.u16.ld.incp  q4, %[table], q3, q3, q5\n"
               "ee.vadds.s16.ld.incp q7, %[table], q2, q2, q4\n"
               "ee.vadds.s16.ld.incp q5, %[table], q2, q2, q3\n"
               "ee.andq        q2, q2, q7\n"
               "ee.vmul.u16.ld.incp  q7, %[table], q6, q2, q5\n"
               // green, times 32
               "ee.vld.128.ip  q4, %[table], 16\n"
               "ee.andq        q2, q0, q7\n"
               "ee.andq        q3, q1, q7\n"
               "ee.vmul.u16.ld.incp  q5, %[table], q2, q2, q4\n"
               "ee.vmul.u16.ld.incp  q4, %[table], q3, q3, q5\n"
               "ee.vadds.s16   q2, q2, q4\n"
               "ee.vadds.s16   q2, q2, q3\n"
               "ee.andq        q2, q2, q7\n"
               "ee.vld.128.ip  q7, %[table], 16\n"
               "ee.orq         q6, q6, q2\n"
               // blue
               "ee.vld.128.ip  q5, %[table], 16\n"
               "ee.andq        q0, q0, q7\n"
               "ee.andq        q3, q1, q7\n"
               "ee.vmul.u16.ld.incp  q7, %[table], q0, q0, q5\n"
               "ee.vadds.s16   q0, q0, q4\n"
               "ee.vmul.u16.ld.incp  q5, %[table], q3, q3, q7\n"
               "ee.vadds.s16   q0, q0, q3\n"
               "ee.vmul.u16    q0, q0, q5\n"
               "ee.orq         q6, q6, q0\n"
               ESPP_RENDER3D_PUT);
}

/// Colors added to those in the picture: each is below + (over * weight + 16) / 32, but not more
/// than there can be.
inline void add(const Weights &weights, const uint16_t *colors, const uint16_t *same, uint16_t *to,
                int eights) {
  const Lanes *table = weights.table.data();
  asm volatile("ssai 6\n"
               "loopnez %[eights], 1f\n"
               "ee.vld.128.ip  q0, %[colors], 16\n"
               "ee.vld.128.ip  q1, %[to], 0\n"
               // red, times 32 * 32: where it is more than there can be, the sum stops at 0x7fff
               "ee.vld.128.ip  q7, %[table], 16\n"
               "ee.vld.128.ip  q4, %[table], 16\n"
               "ee.andq        q2, q0, q7\n"
               "ee.andq        q3, q1, q7\n"
               "ee.vmul.u16.ld.incp  q5, %[table], q2, q2, q4\n"
               "ee.vld.128.ip  q4, %[table], 16\n"
               "ee.vadds.s16.ld.incp q5, %[table], q2, q2, q5\n"
               "ee.vmul.u16    q3, q3, q4\n"
               "ee.vadds.s16   q2, q2, q3\n"
               "ee.vmul.u16    q6, q2, q5\n"
               "ee.andq        q6, q6, q7\n"
               // green, times 32 * 16
               "ee.vld.128.ip  q7, %[table], 16\n"
               "ee.vld.128.ip  q4, %[table], 16\n"
               "ee.andq        q2, q0, q7\n"
               "ee.andq        q3, q1, q7\n"
               "ee.vmul.u16.ld.incp  q5, %[table], q2, q2, q4\n"
               "ee.vld.128.ip  q4, %[table], 16\n"
               "ee.vadds.s16.ld.incp q5, %[table], q2, q2, q5\n"
               "ee.vmul.u16    q3, q3, q4\n"
               "ee.vadds.s16   q2, q2, q3\n"
               "ee.vmul.u16    q2, q2, q5\n"
               "ee.andq        q2, q2, q7\n"
               "ee.vld.128.ip  q7, %[table], 16\n"
               "ee.orq         q6, q6, q2\n"
               // blue
               "ee.vld.128.ip  q4, %[table], 16\n"
               "ee.andq        q0, q0, q7\n"
               "ee.andq        q3, q1, q7\n"
               "ee.vmul.u16.ld.incp  q5, %[table], q0, q0, q4\n"
               "ee.vadds.s16.ld.incp q4, %[table], q0, q0, q5\n"
               "ee.vmul.u16    q0, q0, q4\n"
               "ee.vadds.s16   q0, q0, q3\n"
               "ee.vmin.s16    q0, q0, q7\n"
               "ee.orq         q6, q6, q0\n"
               ESPP_RENDER3D_PUT);
}
#undef ESPP_RENDER3D_PUT
// clang-format on

/// The same, where each pixel has its own weight.
/// @param weights What there is room for them in. It is for these after that.
/// @param weight What all of them have.
/// @param own And how opaque each pixel is, 0 to 32: this is that, times the other one.
inline void put_soft(bool is_mixed, Weights &weights, uint32_t weight, const uint16_t *own,
                     const uint16_t *colors, const uint16_t *same, uint16_t *to, int eights) {
  do {
    weights.set_own(is_mixed, weight, own);
    if (is_mixed)
      mix(weights, colors, same, to, 1);
    else
      add(weights, colors, same, to, 1);
    own += 8;
    colors += 8;
    same += 8;
    to += 8;
    asm("" : "+r"(eights)); // (see not_counted())
  } while (--eights > 0);
}
} // namespace espp::render3d::eight
