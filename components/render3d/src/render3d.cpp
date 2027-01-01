#include "render3d.hpp"

#include <bit>
#include <cmath>
#include <cstring>
#include <limits>

#include "swap_bytes.hpp"

#if defined(ESP_PLATFORM)
#include <sdkconfig.h>
#if defined(CONFIG_RENDER3D_GRAY_LIGHT_ON_TEXTURES)
#define ESPP_RENDER3D_GRAY_LIGHT_ON_TEXTURES
#endif
#endif
// The ESP32 and ESP32-S3 have loops that take no time by themselves, but GCC does not make one of a
// loop with a float whose bits are needed. So what most pixels go through is written out for them.
// (Not for an ESP32 before revision 3 with external memory: each store has to be followed by
// something there, or it may be lost, and GCC does not add that to what is written out.)
#if defined(ESPP_RENDER3D_XTENSA)
// a test has chosen: see target_test
#elif defined(__XTENSA__) && !defined(__XTENSA_SOFT_FLOAT__) &&                                    \
    !defined(CONFIG_SPIRAM_CACHE_WORKAROUND)
#include <xtensa/config/core-isa.h>
#define ESPP_RENDER3D_XTENSA XCHAL_HAVE_LOOPS
#else
#define ESPP_RENDER3D_XTENSA 0
#endif
// And the ESP32-S3 does some things to eight pixels at a time.
#if ESPP_RENDER3D_XTENSA && defined(CONFIG_IDF_TARGET_ESP32S3)
#define ESPP_RENDER3D_EIGHT 1
#include "eight_pixels.hpp"
#else
#define ESPP_RENDER3D_EIGHT 0
#endif
#if defined(__GNUC__)
#define ESPP_RENDER3D_INLINE __attribute__((always_inline)) inline
#define ESPP_RENDER3D_NOINLINE __attribute__((noinline)) // a loop needs the registers for itself
#else
#define ESPP_RENDER3D_INLINE inline
#define ESPP_RENDER3D_NOINLINE
#endif

using namespace espp::render3d;
using espp::render3d::detail::Holes;
using espp::render3d::detail::Number;
using espp::render3d::detail::Shine;

namespace {
/// How many bits of a texture's coordinates are below its pixels.
constexpr int kFraction = 10;
/// The most of a texture that a triangle can have on it, in either direction, as whole number of
/// those: more would not fit into 31 bits.
constexpr float kMostFixed = 1073741824.0f; // 2^30
/// Whether light has its color on textures as well. Without it there are fewer loops.
#if defined(ESPP_RENDER3D_GRAY_LIGHT_ON_TEXTURES)
constexpr bool kColoredOnTextures = false;
#else
constexpr bool kColoredOnTextures = true;
#endif
/// Whether a line is drawn in parts of up to 32 pixels, each of which begins with what is exactly
/// right there. That is for what is done to eight pixels at a time, which takes them from a buffer.
/// (And for all that has to come out as that does.)
#if defined(CONFIG_IDF_TARGET_ESP32S3) || defined(ESPP_RENDER3D_IN_PARTS)
constexpr bool kInParts = true;
#else
constexpr bool kInParts = false;
#endif
/// Whether the chip calculates with floats itself. Without that each time takes as long as some ten
/// pixels, so there it is better to do so less often.
#if defined(__XTENSA_SOFT_FLOAT__) || (defined(__riscv) && !defined(__riscv_flen))
constexpr bool kFastFloats = false;
#else
constexpr bool kFastFloats = true;
#endif
/// The most pixels from one that is worked out exactly on a texture to the next, 2 to this power.
constexpr int kLongRun = 6;
/// And in light that has a color: see Shades.
constexpr int kLongRunColored = 5;
/// Where a corner is further from the middle than this, its triangles are cut: pixels.
constexpr float kFarBeside = 4096;
/// A depth is 1 / how far ahead something is, in units of the nearest that is drawn: so it is from
/// 1/16384 to 1, and to 2 by what rounding there is. Of its bits as a float 16 are kept: the last 4
/// of the power of two, which are 0 below 2^-14 and 15 from 1 on, and 12 below that. So it is known
/// to 1/4096 of itself however far away it is, and a larger one has larger bits.
constexpr int kDepthShift = 11;
static_assert((std::bit_cast<uint32_t>(1.0f) >> kDepthShift & 0xffff) == 0xf000);
static_assert((std::bit_cast<uint32_t>(1.0f / 16384) >> kDepthShift & 0xffff) == 0x1000);

/// The bits of a float. (On an ESP32 GCC goes through memory for it otherwise.)
inline int32_t bits(float v) {
#if defined(__XTENSA__) && !defined(__XTENSA_SOFT_FLOAT__)
  int32_t result;
  asm("rfr %0, %1" : "=a"(result) : "f"(v));
  return result;
#else
  return std::bit_cast<int32_t>(v);
#endif
}

/// 1 / v, to the last bit or two. On an ESP32 a division takes several times as long. (It has an
/// instruction to begin this with, recip0.s, but the emulator does not know it.)
inline float reciprocal(float v) {
#if defined(__XTENSA__) && !defined(__XTENSA_SOFT_FLOAT__)
  float result; // to 1/8 of itself
  asm("wfr %0, %1" : "=f"(result) : "a"(0x7eb53567U - static_cast<uint32_t>(bits(v))));
  // to 1/3800 of it, with those numbers that leave the least, and then it squares what it is off by
  result *= 1.9395974f * (1.436142f - v * result);
  return result + result * (1.0f - v * result);
#else
  return 1.0f / v;
#endif
}

/// 1 / the square root of what is more than 0, to 1/100000 of itself: a call takes several times as
/// long on an ESP32.
inline float one_over_root(float v) {
  float inverse = std::bit_cast<float>(0x5f3759df - (std::bit_cast<uint32_t>(v) >> 1));
  for (int step = 0; step < 2; step++)
    inverse *= 1.5f - 0.5f * v * inverse * inverse;
  return inverse;
}

/// How much there is of red, green and blue in a color, 0 to 1 each.
std::array<float, 3> parts_of(uint16_t color, float times) {
  return {static_cast<float>(color >> 11) / 31.0f * times,
          static_cast<float>(color >> 5 & 63) / 63.0f * times,
          static_cast<float>(color & 31) / 31.0f * times};
}

/// Without what is behind the point; one that does not fit is as large as can be.
inline int32_t to_fixed(float v) {
#if defined(__XTENSA__) && !defined(__XTENSA_SOFT_FLOAT__)
  int32_t result; // (it stops at the largest by itself)
  asm("trunc.s %0, %1, 0" : "=a"(result) : "f"(v));
  return result;
#else
  constexpr float kMost = 2147483520.0f;
  return v > -kMost && v < kMost ? static_cast<int32_t>(v) : (v > 0 ? 2147483520 : -2147483520);
#endif
}

/// The first pixel whose middle is at or beyond a place.
inline int first_pixel(float place) {
  const float from = place - 0.5f;
#if defined(__XTENSA__) && !defined(__XTENSA_SOFT_FLOAT__)
  int up;
  asm("ceil.s %0, %1, 0" : "=a"(up) : "f"(from));
  return up;
#else
  const int whole = static_cast<int>(from);
  return whole + (from > static_cast<float>(whole) ? 1 : 0);
#endif
}

/// Keep the compiler from working out what follows before it is known to be needed.
inline void only_now([[maybe_unused]] uint32_t &v) {
#if defined(__GNUC__)
  asm("" : "+r"(v));
#endif
}

/// sum + a * b. An ESP32 rounds that only once, as many others do, and so does GCC wherever it
/// finds both next to each other. That depends on what is round them, and here and there a pixel
/// would come out differently in one loop and in another. So where a line begins is worked out with
/// this.
inline float plus_product(float sum, float a, float b) {
#if defined(__XTENSA__) && !defined(__XTENSA_SOFT_FLOAT__)
  asm("madd.s %0, %1, %2" : "+f"(sum) : "f"(a), "f"(b));
  return sum;
#elif defined(__FP_FAST_FMAF)
  return std::fma(a, b, sum);
#else
  return sum + a * b;
#endif
}
/// A product that is rounded before it is added to another one, of which only one can be not.
inline float rounded(float product) {
#if defined(__XTENSA__) && !defined(__XTENSA_SOFT_FLOAT__)
  asm("" : "+f"(product));
#endif
  return product;
}

/// Keep the compiler from knowing how often a loop is gone through. (GCC makes one that takes no
/// time by itself of a loop that it can count, and there can only be one of those at a time: it
/// does not know of those that are written out in assembly.)
template <typename T> inline void not_counted([[maybe_unused]] T &v) {
#if defined(__XTENSA__)
  asm("" : "+r"(v));
#endif
}

/// Two pixels at a time.
void fill_pixels(uint16_t *pixels, size_t count, uint16_t value) {
  if ((value >> 8) == (value & 0xff)) {
    std::memset(pixels, value & 0xff, count * sizeof(uint16_t));
    return;
  }
  std::fill_n(pixels, std::min<size_t>(count, 64), value);
  for (size_t done = 64; done < count; done *= 2)
    std::memcpy(pixels + done, pixels, std::min(done, count - done) * sizeof(uint16_t));
}

/// A color channel, 0 to 255, or how bright, as what draw_run() counts in: 0 to `most` with 16 bits
/// below. A little off either end, for what the steps along a line round by.
inline float to_steps(float shade, float most) {
  return (0.02f + shade * ((most + 0.96f) / 255.0f)) * 65536.0f;
}

/// 1 / how many pixels there are from the first of a run to its last.
constexpr size_t kMostInRun = size_t(1) << kLongRun;
constexpr auto kPerStep = [] {
  std::array<float, kMostInRun> all{};
  for (size_t i = 1; i != all.size(); i++)
    all[i] = 1.0f / static_cast<float>(i);
  return all;
}();

/// How many steps there are from nothing of a color to all of it.
constexpr uint32_t kFull = 32;
/// The colors of a pixel with room between them, so that all can be multiplied at once.
constexpr uint32_t kApart = 0x07e0f81f;
inline uint32_t apart(uint32_t color) { return (color | color << 16) & kApart; }
inline uint16_t together(uint32_t colors) { return static_cast<uint16_t>(colors | colors >> 16); }
/// Half a step of each of them, when they are times kFull: so that they are rounded to the nearest.
/// (A little at a time would never change them otherwise, but for green, which has more steps.)
constexpr uint32_t kHalves = 0x02008010;
/// A color over another one, `weight` of kFull.
inline uint16_t mixed(uint32_t color, uint32_t below, uint32_t weight) {
  static_assert(kFull == 32);
  const uint32_t under = apart(below);
  return together((((under << 5) + (apart(color) - under) * weight + kHalves) >> 5) & kApart);
}
/// The sum of two colors that are apart. What is more than there can be is all of it.
inline uint16_t capped(uint32_t sum) {
  const uint32_t red_blue = sum & 0x00010020, green = sum & 0x08000000; // the bit above each
  return together((sum | (red_blue - (red_blue >> 5)) | (green - (green >> 6))) & kApart);
}
/// A color added to another one.
inline uint16_t added(uint32_t color, uint32_t below, uint32_t weight) {
  return capped(apart(below) + ((apart(color) * weight + kHalves) >> 5 & kApart));
}

/// How much of kFull an opacity is.
inline uint8_t weight_of(float opacity) {
  return opacity > 0 ? static_cast<uint8_t>(std::min(opacity, 1.0f) * kFull + 0.5f) : 0;
}
/// And that of a color in a palette, 0 to 255.
inline uint32_t weight_in(uint8_t opacity) {
  static_assert(kFull == 32);
  return (opacity + 4U) >> 3;
}
/// Whether each color of its texture has an opacity of its own.
bool is_soft(const Material &material) {
  const Texture *const texture = material.texture;
  return texture != nullptr && texture->is_valid() && texture->texels == nullptr &&
         !texture->palette.opacity.empty();
}
/// How a thing goes over what is behind it: there may be nothing to be seen through it.
Blend blend_of(const Material &material, bool all_of_it) {
  return material.blend == Blend::Mix && all_of_it && !is_soft(material) ? Blend::Cover
                                                                         : material.blend;
}

/// How much nearer something is that is to be mixed or added than what it lies on, where nothing
/// can be seen through it: 2 to 4 steps of a depth. Both depths are rounded, so it is in front of
/// that by one. (But for a pixel now and then where they are seen at a flat angle)
constexpr float kRaised = 1 + 2 / 4096.0f;
/// And how much where something can be seen through it, and a shadow than what it falls on: 7 to 14
/// steps. So they are in front of that one as well, as draw_over() asks for two, and depths get up
/// to two more by make_ready_for_shadows() and the mark of one.
constexpr float kRaisedOver = 1 + 7 / 4096.0f;
/// The least that the light has to come from above for a shadow: from there on it is 20 times as
/// long as what throws it.
constexpr float kLowestLight = 0.05f;

/// How much red, green and blue falls on a pixel, all in one number, which goes on from pixel to
/// pixel by adding another one. Each is 0 to 32: red and green with 11 bits, of which 5 are below
/// the whole number, and blue with 10, of which 4 are.
///
/// So a step is off by up to 1/64, or 1/32 for blue, and over a run of 32 pixels that would be 1/2
/// or 1. It is right in the middle of the run, and off by half of that at its ends. That is how far
/// each of them has to be from 0. And all of a color is so far from 32 that it is neither less than
/// all of it, nor so much more that the most of green would be more than there can be: from 32.51.
struct Shades {
  static constexpr int kRed = 21, kGreen = 10;
  /// How many bits there are below the whole number.
  static constexpr std::array<int, 3> kBelow{5, 5, 4};
  /// @param shade 0 to 255.
  /// @param color 0 for red, 1 for green and 2 for blue.
  /// @return 0 to 32 and a part more, with 16 bits below.
  static float from(float shade, size_t color) {
    const float least = color < 2 ? 0.28f : 0.55f;
    return (least + shade * ((32.2f - least) / 255.0f)) * 65536.0f;
  }
  /// With as many bits below as there are here, to the nearest.
  static uint32_t rounded(uint32_t v, size_t color) {
    const int below = kBelow[color];
    return static_cast<uint32_t>(static_cast<int32_t>(v + (1U << (15 - below))) >> (16 - below));
  }
  /// What rounding leaves of a step.
  static uint32_t rest_of(uint32_t step, size_t color) {
    return step - (rounded(step, color) << (16 - kBelow[color]));
  }
  /// Those of the first pixel of a run.
  static uint32_t pack(const std::array<uint32_t, 3> &shade, const std::array<uint32_t, 3> &rest,
                       int count) {
    const auto half = static_cast<uint32_t>(count / 2);
    return (rounded(shade[0] + rest[0] * half, 0) << kRed) +
           (rounded(shade[1] + rest[1] * half, 1) << kGreen) +
           rounded(shade[2] + rest[2] * half, 2);
  }
  /// What is added for each of the others, which may be less than 0.
  static uint32_t pack_step(const std::array<uint32_t, 3> &step) {
    return (rounded(step[0], 0) << kRed) + (rounded(step[1], 1) << kGreen) + rounded(step[2], 2);
  }
  /// A color in that light.
  static uint16_t apply(uint32_t color, uint32_t shades) {
    const uint32_t red = (color >> 11) * (shades >> kRed),
                   green = (color >> 5 & 63) * (shades >> kGreen & 0x7ff),
                   blue = (color & 31) * (shades & 0x3ff);
    static_assert(kFull == 32);
    return static_cast<uint16_t>(red >> 10 << 11 | green >> 10 << 5 | blue >> 9);
  }
};
} // namespace

namespace {
/// (These are added at many places, and it takes a lot of instructions to add one.)
/// Where something is, and how many there are of it.
ESPP_RENDER3D_NOINLINE void add_place(espp::detail::Checksum &sum, const void *first,
                                      size_t count) {
  sum.add(first);
  sum.add(static_cast<uint32_t>(count));
}
ESPP_RENDER3D_NOINLINE void add_all(espp::detail::Checksum &sum, const float *numbers,
                                    size_t count) {
  for (size_t i = 0; i < count; i++)
    sum.add(numbers[i]);
}
void add_all(espp::detail::Checksum &sum, const Vector &v) { add_all(sum, &v[0], 3); }
void add_all(espp::detail::Checksum &sum, std::initializer_list<float> numbers) {
  add_all(sum, numbers.begin(), numbers.size());
}
} // namespace

/// What draw() works with.
struct Renderer::Drawing {
  const Mesh &mesh;
  const Material &material;
  Batch *batch{nullptr};
  Frame at{};     ///< the mesh, seen from the camera
  Vector light{}; ///< toward the light, in the mesh's frame
  bool textured{false};
  bool colored{false};       ///< each vertex has its own color
  float width{0}, height{0}; ///< of the texture
  uint8_t weight{0};         ///< how much of its color there is
  size_t first_point{0};
  size_t left_out{0};                   ///< how much there was no room for before it
  std::array<float, 3> bright{1, 1, 1}; ///< of red, green and blue, where it is not lit
  /// Of a shadow: what is above the surface it falls on goes `away` from the light for each unit of
  /// that. That is seen from the camera, and how far above it something is comes from the mesh. A
  /// triangle is cut where it goes into the surface, if that is deeper than `deepest`: with less
  /// its shadow comes out no further than 1/32 of the size of the thing on the side of the light.
  bool is_shadow{false};
  Vector away{}, up{};
  float high{0}, deepest{0};
  /// A lamp that reaches the mesh, in its frame.
  struct Near {
    Vector at{};
    float reach_squared{0}, per_reach_squared{0};
    std::array<float, 3> color{};
  };
  std::array<Near, kMostLamps> lamps{};
  size_t lamps_used{0};
};

/// Where render() draws.
struct Renderer::Strip {
  int first{0}, end{0}; ///< its lines
  uint16_t *pixels{nullptr}, *depths{nullptr};
};

/// What is the same all over a triangle: what changes from each pixel to the next, and its texture.
struct Renderer::Surface {
  /// What a value is over the triangle: at its first corner, and how it changes to the right and
  /// down.
  struct Slope {
    float at{0}, right{0}, down{0};
    float operator()(float x, float y) const {
      return plus_product(plus_product(at, x, right), y, down);
    }
  };
  Slope inverse{};
  Slope u{}, v{};               ///< where on the texture, times the inverse
  std::array<Slope, 3> shade{}; ///< how bright, or the color
  std::array<uint32_t, 3> shade_step{};
  uint32_t shades_step{0};               ///< all three in one, for a texture
  std::array<uint32_t, 3> shades_rest{}; ///< and what that lacks
  uint16_t color{0}; ///< if it is not shaded; or the one of its texture that is left out
  const uint16_t *colors{nullptr};
  const uint8_t *indices{nullptr}, *opacity{nullptr};
  uint32_t opacities{0};
  /// With Shine::Ready: the 16 colors in their light, and above that how opaque each is.
  const uint32_t *ready{nullptr};
  int bits{0}; ///< that an index has
  uint32_t u_mask{0}, v_mask{0};
  int log2_width{0};
  float furthest{0}, nearest{0}; ///< the inverse at its corners
  /// How large the inverse has to be for runs of 1, 2, 4... pixels, and how long they can always
  /// be.
  std::array<float, kLongRun + 1> enough{};
  int always{0};
  /// What draws its pixels, if they are not drawn into the picture but go over what is there: see
  /// draw_over().
  DrawLines draw{nullptr};
  Blend blend{Blend::Cover};
  uint32_t weight{0};
  bool soft{false};            ///< whether each pixel has its own as well
  bool is_even{false};         ///< whether all of it has the same color
  bool is_shadow{false};       ///< then it is only seen where there is none: all of it is even
  const uint8_t *fog{nullptr}; ///< how much is left of a pixel in it, by its depth, or none
  uint16_t fog_color{0};
#if ESPP_RENDER3D_EIGHT
  uint16_t *begin{nullptr}, *end{nullptr}; ///< the strip
  const eight::Light *light{nullptr};
#endif
};

/// Pixels of a triangle that are next to each other.
struct Renderer::Line {
  uint16_t *pixel, *depth; ///< the first of them
  float right, down;       ///< and how far it is from the first corner
  int count;
  uint16_t *weight; ///< with Holes::Soft: where to say how opaque each pixel is
};

Renderer::Renderer(const Config &config)
    : config_(config) {
  const size_t needed = memory_needed(config);
  if (needed == 0)
    return;
  own_ = std::make_unique_for_overwrite<std::byte[]>(needed);
  set_up({own_.get(), needed});
}

Renderer::Renderer(const Config &config, std::span<std::byte> memory)
    : config_(config) {
  set_up(memory);
}

Renderer::~Renderer() = default;

namespace {
size_t strips_of(const Renderer::Config &config) {
  return static_cast<size_t>((config.height + config.strip_height - 1) / config.strip_height);
}
} // namespace

size_t Renderer::memory_needed(const Config &config) {
  const auto within = [](auto v, auto low, auto high) { return v >= low && v <= high; };
  if (!within(config.width, 1, 2048) || !within(config.height, 1, 2048) ||
      !within(config.strip_height, 1, 2048) || strips_of(config) > 250 ||
      !within(config.max_vertices, size_t(3), kMostVertices) ||
      !within(config.max_triangles, size_t(1), size_t(1) << 24) ||
      !within(config.max_meshes, size_t(1), kMostVertices))
    return 0;
  return config.max_vertices * sizeof(Point) + config.max_triangles * sizeof(Triangle) +
         config.max_meshes * (sizeof(Batch) + sizeof(Number)) + strips_of(config) * sizeof(Sum) +
         std::max(alignof(Sum), alignof(Batch));
}

void Renderer::set_up(std::span<std::byte> memory) {
  const size_t needed = memory_needed(config_);
  if (needed == 0 || memory.data() == nullptr || memory.size() < needed)
    return;
  void *place = memory.data();
  size_t space = memory.size();
  // what needs the most to be aligned goes first
  static_assert(sizeof(Sum) % alignof(Batch) == 0);
  std::byte *at =
      static_cast<std::byte *>(std::align(std::max(alignof(Sum), alignof(Batch)), 1, place, space));
  const auto take = [&]<typename T>(T *&items, size_t count) {
    items = reinterpret_cast<T *>(at);
    std::uninitialized_default_construct_n(items, count);
    at += count * sizeof(T);
  };
  take(sums_, strips_of(config_));
  take(batches_, config_.max_meshes);
  take(points_, config_.max_vertices);
  take(triangles_, config_.max_triangles);
  take(order_, config_.max_meshes);
  valid_ = true;
}

void Renderer::begin(const Camera &camera, const Light &light, std::span<const Lamp> lamps,
                     const std::optional<Fog> &fog) {
  points_used_ = triangles_used_ = batches_used_ = covering_ = 0;
  counts_ = {};
  foggy_ = shadows_ = false;
  palettes_.begin();
  for (size_t strip = 0; strip < strips(); strip++) { // (what was shown stays)
    sums_[strip].now = Checksum{}.sum();
    sums_[strip].over = false;
  }
  seeing_ = valid_ && camera.is_valid();
  if (!seeing_)
    return;
  camera_ = camera.frame;
  nearest_ = camera.nearest;
  furthest_ = camera.furthest;
  middle_x_ = static_cast<float>(config_.width) / 2;
  middle_y_ = static_cast<float>(config_.height) / 2;
  slope_y_ = std::tan(camera.field_of_view / 2);
  slope_x_ = slope_y_ * middle_x_ / middle_y_;
  scale_ = middle_y_ / slope_y_;
  across_x_ = 1 / std::sqrt(1 + slope_x_ * slope_x_);
  across_y_ = 1 / std::sqrt(1 + slope_y_ * slope_y_);
  light_ = light.direction.normalized();
  const float ambient = std::clamp(light.ambient, 0.0f, 1.0f);
  ambient_ = parts_of(light.ambient_color, ambient);
  sun_ = parts_of(light.color, 1 - ambient);
  lamps_ = lamps;
  foggy_ = fog.has_value();
  seen_to_ = furthest_;
  view_ = {};
  add_all(view_, {nearest_, furthest_, slope_y_});
  if (!foggy_)
    return;
  set_fog(*fog);
  add_all(view_, {fog_.from, fog_.to});
  view_.add(uint32_t{fog_.color} | (fog_.background ? 1U << 16 : 0U));
  // (it is seen as well where there is nothing, or it is not)
  if (fog_.background) {
    Checksum nothing;
    nothing.add(uint32_t{fog_.color});
    for (size_t strip = 0; strip < strips(); strip++)
      sums_[strip].now = nothing.sum();
  }
}

void Renderer::forget() {
  for (size_t strip = 0; strip < strips(); strip++)
    sums_[strip].set_shown(0);
}

/// All that a strip depends on. It is never 0.
uint64_t Renderer::sum_of(size_t strip) const {
  const Sum &sum = sums_[strip];
  // (where there is any shadow in the picture, what can be seen through is drawn a little otherwise
  // in all strips: see render())
  return std::max<uint64_t>(sum.over && shadows_ ? ~sum.now : sum.now, 1);
}

// All that a picture depends on has to be in the checksums, also what other numbers seem to tell as
// well: as soon as two of them are others at a time they may make up for each other.

/// What a thing looks like, but for the light on it.
void Renderer::add_look(Checksum &sum, const Drawing &drawing) {
  const Batch &batch = *drawing.batch;
  const Material &material = drawing.material;
  const bool is_seen = !drawing.textured && !drawing.colored; // the color
  sum.add((is_seen ? uint32_t{material.color} : 0U) | static_cast<uint32_t>(batch.blend) << 16 |
          (batch.transparent ? 1U << 18 : 0U) | uint32_t{batch.log2_width} << 19 |
          uint32_t{batch.log2_height} << 23 | uint32_t{batch.bits} << 27);
  sum.add(static_cast<uint32_t>(batch.kind) | (material.lit ? 4U : 0U) |
          (material.two_sided ? 8U : 0U) | (drawing.colored ? 16U : 0U) |
          (batch.is_raised ? 32U : 0U));
  if (batch.bits == 0)
    return;
  if (batch.indices == nullptr) {
    sum.add(batch.colors);
    sum.add(uint32_t{batch.left_out});
    return;
  }
  const auto &[colors, opacity] = material.texture->palette;
  const size_t most = size_t{1} << batch.bits;
  sum.add(batch.indices);
  sum.add(palettes_.of(colors.first(most), opacity.first(std::min(opacity.size(), most))));
}

/// All that it depends on how a mesh is seen, but for what is in it.
Renderer::Checksum Renderer::sum_of(const Drawing &drawing) {
  Checksum sum = view_;
  const Mesh &mesh = drawing.mesh;
  add_place(sum, mesh.vertices.data(), mesh.vertices.size());
  add_place(sum, mesh.triangles.data(), mesh.triangles.size());
  if (drawing.colored)
    sum.add(mesh.colors.data());
  add_all(sum, drawing.at.origin);
  for (const Vector &axis : drawing.at.axes)
    add_all(sum, axis);
  add_look(sum, drawing);
  sum.add(uint32_t{drawing.weight});
  if (drawing.is_shadow) {
    add_all(sum, drawing.away);
    add_all(sum, drawing.up);
    add_all(sum, {drawing.high, drawing.deepest});
  }
  if (drawing.material.lit) {
    add_all(sum, drawing.light);
    add_all(sum, {sun_[0], sun_[1], sun_[2], ambient_[0], ambient_[1], ambient_[2]});
    for (size_t i = 0; i < drawing.lamps_used; i++) {
      const auto &lamp = drawing.lamps[i];
      add_all(sum, {lamp.at.x(), lamp.at.y(), lamp.at.z(), lamp.reach_squared, lamp.color[0],
                    lamp.color[1], lamp.color[2]});
    }
  }
  return sum;
}

void Renderer::set_fog(const Fog &fog) {
  if (fog.background) // then nothing is left of what is further away
    seen_to_ = std::min(furthest_, std::max(fog.from, fog.to));
  const bool is_known = fog.from == fog_.from && fog.to == fog_.to &&
                        fog.background == fog_.background && nearest_ == fog_nearest_;
  fog_ = fog;
  if (is_known)
    return;
  fog_nearest_ = nearest_;
  const float deep = fog.to - fog.from;
  clearer_[0] = fog.background ? 0 : kFull;
  for (uint32_t i = 1; i < clearer_.size(); i++) {
    // the furthest, the middle and the nearest of those depths that begin with this
    const auto ahead = [&](uint32_t depth) {
      return nearest_ / std::bit_cast<float>(0x38000000U + (depth << kDepthShift));
    };
    const float middle = ahead(i << 8 | 128), left = 1 - (middle - fog.from) / deep;
    // (it gets thicker quickly at first, and then slowly, as fog does)
    if (ahead(i << 8) >= fog.to)
      clearer_[i] = 0;
    else
      clearer_[i] = ahead(i << 8 | 255) < fog.from ? kFull : weight_of(left * left);
  }
}

bool Renderer::is_in_view(const Vector &center, float radius) const {
  return center.z() + radius >= nearest_ && center.z() - radius <= seen_to_ &&
         (std::abs(center.x()) - slope_x_ * center.z()) * across_x_ <= radius &&
         (std::abs(center.y()) - slope_y_ * center.z()) * across_y_ <= radius;
}

bool Renderer::draw(const Mesh &mesh, const Frame &frame, const Material &material) {
  if (!seeing_)
    return false;
  counts_.meshes++;
  const Frame at = frame.seen_from(camera_);
  const Vector center = at.to_world(mesh.center);
  const float r = mesh.radius;
  if (!is_in_view(center, r))
    return false;
  const uint8_t weight = material.blend == Blend::Cover ? kFull : weight_of(material.opacity);
  if (weight == 0)
    return false;
  const Blend blend = blend_of(material, weight == kFull);
  const size_t vertices = mesh.vertices.size();
  Batch *const batch =
      vertices > config_.max_vertices - points_used_ ? nullptr : new_batch(material, blend);
  if (batch == nullptr) {
    counts_.left_out++;
    return false;
  }
  batch->nearest = blend == Blend::Cover ? center.z() - r : center.z();
  const bool textured = batch->bits > 0;
  Drawing drawing{.mesh = mesh,
                  .material = material,
                  .batch = batch,
                  .at = at,
                  .light = frame.turn_to_body(light_),
                  .textured = textured,
                  .colored = !textured && mesh.colors.size() >= vertices && vertices > 0,
                  .width = static_cast<float>(1 << batch->log2_width),
                  .height = static_cast<float>(1 << batch->log2_height),
                  .weight = weight,
                  .first_point = points_used_,
                  .left_out = counts_.left_out};
  if (material.lit) {
    for (const Lamp &lamp : lamps_) {
      const Vector place = frame.to_body(lamp.position);
      const float reach = lamp.reach, far = reach + r;
      if (!(reach > 0 && lamp.brightness > 0 &&
            (place - mesh.center).magnitude_squared() < far * far))
        continue;
      const float squared = reach * reach;
      drawing.lamps[drawing.lamps_used++] = {
          .at = place,
          .reach_squared = squared,
          .per_reach_squared = 1 / squared,
          .color = parts_of(lamp.color, std::min(lamp.brightness, 1e6f))};
      if (drawing.lamps_used == kMostLamps)
        break;
    }
  }
  add(drawing);
  return finish(drawing, sum_of(drawing));
}

bool Renderer::draw_shadow(const Mesh &mesh, const Frame &frame, const Shadow &shadow) {
  if (!seeing_)
    return false;
  counts_.meshes++;
  const uint8_t weight = weight_of(shadow.opacity);
  const Vector up = shadow.normal.normalized();
  const float toward = up.dot(light_), high = up.dot(frame.to_world(mesh.center) - shadow.on),
              r = mesh.radius;
  // (what is behind the surface throws no shadow on it, and from there none is seen)
  if (weight == 0 ||
      !(toward > kLowestLight && high + r > 0 && up.dot(camera_.origin - shadow.on) > 0))
    return false;
  const Frame at = frame.seen_from(camera_);
  const Vector away = camera_.turn_to_body(light_) * (1 / toward);
  if (!is_in_view(at.to_world(mesh.center) - away * std::max(high, 0.0f), r / toward))
    return false;
  const Material material{
      .color = shadow.color, .lit = false, .two_sided = shadow.two_sided, .blend = Blend::Mix};
  Batch *const batch = mesh.vertices.size() > config_.max_vertices - points_used_
                           ? nullptr
                           : new_batch(material, Blend::Mix);
  if (batch == nullptr) {
    counts_.left_out++;
    return false;
  }
  // before all others that can be seen through, as if it were the furthest of them
  batch->nearest = std::numeric_limits<float>::max();
  batch->kind = Batch::Kind::Shadow;
  batch->is_raised = false; // (each of its corners is: see project())
  const Vector up_in_mesh = frame.turn_to_body(up);
  const Drawing drawing{.mesh = mesh,
                        .material = material,
                        .batch = batch,
                        .at = at,
                        .weight = weight,
                        .first_point = points_used_,
                        .left_out = counts_.left_out,
                        .is_shadow = true,
                        .away = away,
                        .up = up_in_mesh,
                        .high = high - up_in_mesh.dot(mesh.center),
                        .deepest = r * toward * (-1 / 32.0f)};
  add(drawing);
  if (!finish(drawing, sum_of(drawing)))
    return false;
  shadows_ = true;
  return true;
}

bool Renderer::draw_sprites(std::span<const Sprite> sprites, const Material &material) {
  if (!seeing_)
    return false;
  counts_.meshes++;
  const bool is_covering = material.blend == Blend::Cover;
  const float opacity = material.opacity;
  const auto weight_of_one = [&](const Sprite &sprite) {
    return is_covering ? static_cast<uint8_t>(kFull) : weight_of(opacity * sprite.opacity);
  };
  const Blend blend =
      blend_of(material, std::all_of(sprites.begin(), sprites.end(), [&](const Sprite &sprite) {
                 return weight_of_one(sprite) == kFull;
               }));
  // the four corners of each, as the camera sees them
  std::array<Vertex, 4> corners;
  const Mesh mesh{.vertices = corners};
  Material look = material;
  look.color = 0xffff; // each has its own
  look.lit = false;    // and its light as well
  look.two_sided = false;
  Drawing drawing{
      .mesh = mesh, .material = look, .first_point = points_used_, .left_out = counts_.left_out};
  Checksum sum = view_;
  Batch *batch = nullptr;
  float nearest = furthest_, ahead = 0, count = 0;
  for (const Sprite &sprite : sprites) {
    const Vector center = camera_.to_body(sprite.position);
    const float half_width = sprite.width / 2, half_height = sprite.height / 2;
    const float r = std::sqrt(half_width * half_width + half_height * half_height);
    drawing.weight = weight_of_one(sprite);
    if (drawing.weight == 0 || !is_in_view(center, r))
      continue;
    // to its right, and to its top
    Vector right, up = camera_.turn_to_body(sprite.along);
    const float length = up.magnitude();
    if (length > 0) {
      up = up * (1 / length);
      right = center.cross(up);
      const float beside = right.magnitude();
      if (!(beside > 1e-4f * center.magnitude()))
        continue; // only its end is seen
      right = right * (1 / beside);
    } else {
      if (!(center.z() >= nearest_ && center.z() <= furthest_))
        continue; // all of it is as far ahead
      const bool is_upright = sprite.turn == 0;
      const float c = is_upright ? 1 : std::cos(sprite.turn),
                  s = is_upright ? 0 : std::sin(sprite.turn);
      right = Vector(c, -s, 0); // (y is down)
      up = Vector(-s, -c, 0);
    }
    if (batch == nullptr) {
      batch = new_batch(look, blend);
      if (batch == nullptr) {
        counts_.left_out++;
        return false;
      }
      batch->kind = Batch::Kind::Sprites;
      drawing.batch = batch;
      drawing.textured = batch->bits > 0;
      drawing.width = static_cast<float>(1 << batch->log2_width);
      drawing.height = static_cast<float>(1 << batch->log2_height);
      add_look(sum, drawing);
    }
    // (those that go over each other are put in order by a point before their corners, which only
    // says how far ahead the middle is: see sort_sprites())
    const size_t before = points_used_, more = blend == Blend::Mix ? 1 : 0;
    if (corners.size() + more > config_.max_vertices - points_used_) {
      counts_.left_out++;
      continue;
    }
    if (more > 0)
      points_[points_used_++] = {.x = center.z()};
    // It ends a little before the edge of its part of the texture. A place that is worked out may
    // be a little beyond it, and there is something else, or the other side of it. (Where one side
    // of it is nearer than the other that is off by up to 1/8 of a pixel more: see fill())
    const Sprite::Part &part = sprite.part;
    const float edge = length > 0 ? 3 / 16.0f : 1 / 16.0f;
    const float in_u = std::copysign(edge / drawing.width, part.width),
                in_v = std::copysign(edge / drawing.height, part.height);
    const float left = part.u + in_u, top = part.v + in_v, right_end = part.u + part.width - in_u,
                bottom = part.v + part.height - in_v;
    right = right * half_width;
    up = up * half_height;
    corners[0] = {.position = center - right + up, .u = left, .v = top};
    corners[1] = {.position = center - right - up, .u = left, .v = bottom};
    corners[2] = {.position = center + right - up, .u = right_end, .v = bottom};
    corners[3] = {.position = center + right + up, .u = right_end, .v = top};
    drawing.bright = parts_of(sprite.color, 1);
    if (material.lit) {
      const std::array<float, 3> light = light_round(sprite.position);
      for (size_t c = 0; c < 3; c++)
        drawing.bright[c] *= light[c];
    }
    for (const Vector &v : {center, right, up})
      add_all(sum, v);
    add_all(sum, {left, top, right_end, bottom, drawing.bright[0], drawing.bright[1],
                  drawing.bright[2]});
    sum.add(uint32_t{drawing.weight});
    // (all of its corners are as bright, so that is worked out only once)
    Point point = project(drawing, corner(drawing, 0), kFarBeside);
    bool is_known = true;
    std::array<Number, 4> of;
    for (size_t i = 0; i < corners.size(); i++) {
      point.u = corners[i].u * drawing.width;
      point.v = corners[i].v * drawing.height;
      point.inverse = 0;
      locate(point, corners[i].position, kFarBeside);
      is_known = is_known && point.inverse > 0;
      of[i] = static_cast<Number>(points_used_ + i);
      points_[of[i]] = point;
    }
    const size_t triangles_before = triangles_used_;
    if (is_known) {
      points_used_ += corners.size();
      put(drawing, {of[0], of[1], of[2]});
      put(drawing, {of[0], of[2], of[3]});
    } else { // (all of it at once, so that its triangles have one corner in common here as well)
      cut(drawing, std::array<Number, 4>{0, 1, 2, 3});
    }
    counts_.triangles += 2;
    if (triangles_used_ == triangles_before)
      points_used_ = before;
    nearest = std::min(nearest, center.z() - r);
    ahead += center.z();
    count++;
  }
  if (batch == nullptr)
    return false;
  batch->nearest = blend == Blend::Cover ? nearest : ahead / count;
  return finish(drawing, sum);
}

/// How much there is of red, green and blue at a place, from all sides.
std::array<float, 3> Renderer::light_round(const Vector &place) const {
  std::array bright{ambient_[0] + sun_[0], ambient_[1] + sun_[1], ambient_[2] + sun_[2]};
  size_t used = 0;
  for (const Lamp &lamp : lamps_) {
    const float squared = (lamp.position - place).magnitude_squared(),
                reach_squared = lamp.reach * lamp.reach;
    if (!(lamp.reach > 0 && lamp.brightness > 0 && squared < reach_squared))
      continue;
    const float left = 1 - squared / reach_squared;
    const auto color = parts_of(lamp.color, std::min(lamp.brightness, 1e6f));
    for (size_t c = 0; c < 3; c++)
      bright[c] += color[c] * left * left;
    if (++used == kMostLamps)
      break;
  }
  return {std::min(bright[0], 1.0f), std::min(bright[1], 1.0f), std::min(bright[2], 1.0f)};
}

/// Begin with a thing: what it looks like.
/// @return None if there is no room for it.
Renderer::Batch *Renderer::new_batch(const Material &material, Blend blend) {
  if (batches_used_ == config_.max_meshes)
    return nullptr;
  Batch &batch = batches_[batches_used_];
  batch = {.blend = blend, .triangles = static_cast<uint32_t>(triangles_used_)};
  // What is to be mixed or added is seen where it lies on something: a footprint, or the thing
  // itself once more, to make it brighter. That is so as well where nothing can be seen through it.
  batch.is_raised = material.blend != Blend::Cover;
  if (material.texture == nullptr || !material.texture->is_valid())
    return &batch;
  const Texture &texture = *material.texture;
  batch.log2_width = texture.log2_width;
  batch.log2_height = texture.log2_height;
  if (texture.texels != nullptr) {
    batch.bits = 16;
    batch.colors = texture.texels;
    batch.transparent = texture.transparent.has_value();
    batch.left_out = texture.transparent.value_or(0);
  } else {
    const auto &[colors, opacity] = texture.palette;
    batch.bits = texture.bits;
    batch.colors = colors.data();
    batch.indices = texture.indices;
    batch.opacity = opacity.data();
    batch.opacities = static_cast<uint16_t>(std::min<size_t>(opacity.size(), 256));
    batch.transparent = !opacity.empty();
  }
  return &batch;
}

/// Put a mesh in, for which there are enough vertices left.
void Renderer::add(const Drawing &drawing) {
  const Mesh &mesh = drawing.mesh;
  const size_t vertices = mesh.vertices.size();
  for (size_t i = 0; i < vertices; i++)
    points_[points_used_ + i] = project(drawing, corner(drawing, i), kFarBeside);
  points_used_ += vertices;

  size_t triangles = 0;
  for (size_t i = 0; i + 2 < mesh.triangles.size(); i += 3) {
    const std::array<Number, 3> of{mesh.triangles[i], mesh.triangles[i + 1], mesh.triangles[i + 2]};
    if (of[0] >= vertices || of[1] >= vertices || of[2] >= vertices)
      continue;
    triangles++;
    const auto known = [&](Number p) { return points_[drawing.first_point + p].inverse > 0; };
    if (known(of[0]) && known(of[1]) && known(of[2])) {
      put(drawing, {static_cast<Number>(drawing.first_point + of[0]),
                    static_cast<Number>(drawing.first_point + of[1]),
                    static_cast<Number>(drawing.first_point + of[2])});
    } else {
      cut(drawing, of);
    }
  }
  if (drawing.batch->count > 0)
    counts_.triangles += triangles;
}

/// All of a thing is in: put it in order with the others.
/// @param sum All that it depends on, but for its order and how much of it there was room for.
/// @return Whether any of it is to be seen.
bool Renderer::finish(const Drawing &drawing, const Checksum &sum) {
  const Batch &batch = *drawing.batch;
  if (batch.count == 0) {
    points_used_ = drawing.first_point;
    return false;
  }
  Checksum of_it = sum;
  of_it.add(batch.nearest);
  of_it.add(batch.count);
  // Where some of its triangles were left out for want of room, which ones those are is also up to
  // how much room there was
  if (counts_.left_out != drawing.left_out)
    of_it.add(static_cast<uint32_t>(drawing.first_point));
  for (size_t strip = batch.first; strip <= batch.last; strip++) {
    Checksum all{sums_[strip].now};
    all.add(of_it);
    sums_[strip].now = all.sum();
    if (batch.blend != Blend::Cover && batch.kind != Batch::Kind::Shadow)
      sums_[strip].over = true;
  }
  counts_.vertices = points_used_;
  Number *const end = order_ + batches_used_;
  Number *place = nullptr;
  if (batch.blend == Blend::Cover) {
    // the nearest first, so that most of what is hidden is not drawn before
    place = std::upper_bound(
        order_, order_ + covering_, batch.nearest,
        [this](float nearest, Number other) { return nearest < batches_[other].nearest; });
    covering_++;
  } else {
    // the furthest first, and after all that can hide it
    place = std::upper_bound(
        order_ + covering_, end, batch.nearest,
        [this](float nearest, Number other) { return nearest > batches_[other].nearest; });
    // and its triangles as well (it makes no difference in which order they are added, and a shadow
    // is flat)
    Triangle *const first = triangles_ + batch.triangles, *const last =
                                                              triangles_ + triangles_used_;
    if (batch.blend == Blend::Mix && batch.kind == Batch::Kind::Sprites)
      sort_sprites(first, last);
    else if (batch.blend == Blend::Mix && batch.kind == Batch::Kind::Mesh)
      sort_triangles(first, last, drawing.material.two_sided);
  }
  std::move_backward(place, end, end + 1);
  *place = static_cast<Number>(batches_used_++);
  counts_.meshes_drawn++;
  return true;
}

/// Those that are seen from behind come first, as they are the far side of a closed thing, and then
/// the others, each from the furthest to the nearest.
void Renderer::sort_triangles(Triangle *first, Triangle *last, bool two_sided) const {
  Triangle *middle = first;
  if (two_sided)
    middle = std::partition(first, last, [this](const Triangle &triangle) {
      const Point &a = points_[triangle.points[0]], &b = points_[triangle.points[1]],
                  &c = points_[triangle.points[2]];
      return (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y) > 0; // (see put())
    });
  const auto how_near = [this](const Triangle &triangle) {
    const auto &[a, b, c] = triangle.points;
    return points_[a].inverse + points_[b].inverse + points_[c].inverse;
  };
  const auto is_further = [&](const Triangle &a, const Triangle &b) {
    return how_near(a) < how_near(b);
  };
  for (const auto &[from, to] : {std::pair(first, middle), std::pair(middle, last)}) {
    std::make_heap(from, to, is_further);
    std::sort_heap(from, to, is_further);
  }
}

/// The triangles of sprites, from the furthest to the nearest by how far ahead the middle of each
/// sprite is. So those of one stay together, and where two are as far away the later one is on top.
void Renderer::sort_sprites(Triangle *first, Triangle *last) const {
  const auto is_further = [this](const Triangle &a, const Triangle &b) {
    const Number of_a = a.points[0], of_b = b.points[0]; // (all of a sprite have that in common)
    const float ahead_a = points_[of_a - 1].x, ahead_b = points_[of_b - 1].x;
    return ahead_a > ahead_b || (ahead_a == ahead_b && of_a < of_b);
  };
  std::make_heap(first, last, is_further);
  std::sort_heap(first, last, is_further);
}

Renderer::Corner Renderer::corner(const Drawing &drawing, size_t vertex) const {
  const Vertex &from = drawing.mesh.vertices[vertex];
  Corner corner{.at = drawing.at.to_world(from.position)};
  if (drawing.is_shadow) { // (it has no texture, so there is room for how high that is)
    corner.u = drawing.up.dot(from.position) + drawing.high;
    corner.at = corner.at - drawing.away * corner.u;
  }
  std::array<float, 3> bright = drawing.bright; // of red, green and blue
  if (drawing.material.lit) {
    const float toward = std::clamp(from.normal.dot(drawing.light), 0.0f, 1.0f);
    for (size_t c = 0; c < 3; c++)
      bright[c] = ambient_[c] + sun_[c] * toward;
    for (size_t i = 0; i < drawing.lamps_used; i++) {
      const Drawing::Near &lamp = drawing.lamps[i];
      const Vector way = lamp.at - from.position;
      const float squared = way.magnitude_squared(), facing = from.normal.dot(way);
      if (!(squared < lamp.reach_squared && facing > 0))
        continue;
      // (nothing is left of it where it ends, and it does not end at once)
      const float left = 1 - squared * lamp.per_reach_squared;
      const float falls = facing * one_over_root(squared) * left * left;
      for (size_t c = 0; c < 3; c++)
        bright[c] += lamp.color[c] * falls;
    }
    // (a texture cannot be brighter than it is, so nothing else is either)
    if (drawing.lamps_used > 0)
      std::replace_if(
          bright.begin(), bright.end(), [](float part) { return part > 1; }, 1.0f);
  }
  if (drawing.textured) {
    corner.u = from.u * drawing.width;
    corner.v = from.v * drawing.height;
    if constexpr (!kColoredOnTextures) // (as bright as it looks)
      bright.fill(0.299f * bright[0] + 0.587f * bright[1] + 0.114f * bright[2]);
    corner.shade = {255 * bright[0], 255 * bright[1], 255 * bright[2]};
  } else {
    const uint16_t color = drawing.colored ? drawing.mesh.colors[vertex] : drawing.material.color;
    corner.shade = {static_cast<float>(color >> 11) * (255.0f / 31) * bright[0],
                    static_cast<float>((color >> 5) & 63) * (255.0f / 63) * bright[1],
                    static_cast<float>(color & 31) * (255.0f / 31) * bright[2]};
  }
  return corner;
}

Renderer::Point Renderer::project(const Drawing &drawing, const Corner &from,
                                  float most_beside) const {
  Point point{.u = from.u, .v = from.v};
  point.shade[3] = drawing.weight;
  for (size_t i = 0; i < 3; i++) // (a light that is not a number makes it dark)
    point.shade[i] =
        from.shade[i] >= 0 ? static_cast<uint8_t>(std::min(from.shade[i] + 0.5f, 255.0f)) : 0;
  if (drawing.is_shadow && from.u < drawing.deepest)
    return point;
  locate(point, from.at, most_beside);
  if (drawing.is_shadow)
    point.inverse *= kRaisedOver;
  return point;
}

/// Where something is on the screen.
void Renderer::locate(Point &point, const Vector &at, float most_beside) const {
  const float z = at.z();
  if (!(z >= nearest_ && z <= furthest_))
    return;
  const float inverse = reciprocal(z);
  const float x = scale_ * at.x() * inverse, y = scale_ * at.y() * inverse;
  if (std::abs(x) <= most_beside && std::abs(y) <= most_beside) {
    point.x = middle_x_ + x;
    point.y = middle_y_ + y;
    point.inverse = nearest_ * inverse;
  }
}

/// Put in what is in view of a triangle, or of a flat shape with four corners.
void Renderer::cut(const Drawing &drawing, std::span<const Number> shape) {
  // Each side of the view takes a piece off, and so does what a shadow falls on, and leaves at most
  // one corner more than there was. A triangle that lies along where two of them meet may get more
  // by rounding: what does not fit is nothing to be seen. (Each step below puts in up to two.)
  constexpr size_t kSides = 7, kMost = 4 + kSides + 1;
  std::array<std::array<Corner, kMost>, 2> room;
  Corner *corners = room[0].data(),
         *left = room[1].data(); // (what is left of them goes to and fro)
  size_t count = shape.size();
  for (size_t i = 0; i < count; i++)
    corners[i] = corner(drawing, shape[i]);
  // Only where a corner has no place on the screen, and not at the sides of the picture already:
  // the triangle beyond an edge may not have to be cut, and the edge has to be the same one in both
  const float beside = kFarBeside / scale_;
  const auto inside = [&](const Corner &one, size_t side) {
    const Vector &at = one.at;
    switch (side) {
    case 0:
      return one.u; // how far above that it is
    case 1:
      return at.z() - nearest_;
    case 2:
      return furthest_ - at.z();
    case 3:
      return beside * at.z() - at.x();
    case 4:
      return beside * at.z() + at.x();
    case 5:
      return beside * at.z() - at.y();
    default:
      return beside * at.z() + at.y();
    }
  };
  for (size_t side = drawing.is_shadow ? 0 : 1; side < kSides && count > 0; side++) {
    if (std::all_of(corners, corners + count,
                    [&](const Corner &one) { return inside(one, side) >= 0; }))
      continue; // it takes nothing off
    size_t kept = 0;
    for (size_t i = 0; i < count && kept + 2 <= kMost; i++) {
      const Corner &from = corners[i], &to = corners[i + 1 < count ? i + 1 : 0];
      const float a = inside(from, side), b = inside(to, side);
      if (a >= 0)
        left[kept++] = from;
      if ((a >= 0) == (b >= 0))
        continue;
      // from the one that is inside, so that it is the same point in the triangle beyond this edge
      const Corner &in = a >= 0 ? from : to, &out = a >= 0 ? to : from;
      const float share = (a >= 0 ? a : b) / std::abs(a - b);
      Corner &between = left[kept++];
      between.at = in.at + (out.at - in.at) * share;
      between.u = in.u + (out.u - in.u) * share;
      between.v = in.v + (out.v - in.v) * share;
      for (size_t c = 0; c < 3; c++)
        between.shade[c] = in.shade[c] + (out.shade[c] - in.shade[c]) * share;
    }
    std::swap(corners, left);
    count = kept;
  }
  if (count < 3)
    return;
  if (count > config_.max_vertices - points_used_) {
    counts_.left_out++;
    return;
  }
  const size_t first = points_used_;
  for (size_t i = 0; i < count; i++) {
    corners[i].at.z(std::clamp(corners[i].at.z(), nearest_, furthest_)); // (it rounds)
    points_[points_used_] = project(drawing, corners[i], 1.01f * kFarBeside);
    if (!(points_[points_used_++].inverse > 0))
      return; // not a number
  }
  for (size_t i = 1; i + 1 < count; i++)
    put(drawing, {static_cast<Number>(first), static_cast<Number>(first + i),
                  static_cast<Number>(first + i + 1)});
}

/// @return Whether it is to be seen, and there was room for it.
bool Renderer::put(const Drawing &drawing, const std::array<Number, 3> &points) {
  const Point &a = points_[points[0]], &b = points_[points[1]], &c = points_[points[2]];
  // (y is down, so counter-clockwise is less than 0)
  const float area = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
  if (!(area < 0 || (area > 0 && drawing.material.two_sided)))
    return false;
  const auto [top, bottom] = std::minmax({a.y, b.y, c.y});
  const auto [left, right] = std::minmax({a.x, b.x, c.x});
  const int first = std::max(first_pixel(top), 0);
  const int last = std::min(first_pixel(bottom), config_.height) - 1;
  if (first > last || first_pixel(left) >= std::min(first_pixel(right), config_.width) ||
      first_pixel(right) <= 0)
    return false; // there is no middle of a pixel in it
  if (triangles_used_ == config_.max_triangles) {
    counts_.left_out++;
    return false;
  }
  Batch &batch = *drawing.batch;
  Triangle &triangle = triangles_[triangles_used_++];
  triangle = {points, static_cast<uint8_t>(first / config_.strip_height),
              static_cast<uint8_t>(last / config_.strip_height)};
  batch.first = std::min(batch.first, triangle.first);
  batch.last = std::max(batch.last, triangle.last);
  batch.count++;
  counts_.triangles_drawn++;
  return true;
}

namespace {
/// Fog in front of pixels, by how far away they are.
/// @param left How much is left of them, of kFull: see Renderer::set_fog().
void put_fog_one_by_one(const uint8_t *left, uint16_t color, const uint16_t *depths,
                        uint16_t *pixels, size_t count) {
  for (const uint16_t *const end = depths + count; depths != end; depths++, pixels++) {
    if (const uint32_t part = left[*depths >> 8]; part != kFull)
      *pixels = mixed(*pixels, color, part);
  }
}
/// The same.
/// @param has_room Whether up to seven pixels and depths before these and after them can be read
/// and changed.
ESPP_RENDER3D_NOINLINE void put_fog(const uint8_t *left, uint16_t color, const uint16_t *depths,
                                    uint16_t *pixels, size_t count,
                                    [[maybe_unused]] bool has_room) {
#if ESPP_RENDER3D_EIGHT
  const auto behind = static_cast<size_t>(eight::behind(pixels));
  if (has_room) {
    pixels -= behind;
    depths -= behind;
    count = (count + behind + 7) & ~size_t(7);
  } else {
    const size_t before = std::min((8 - behind) % 8, count);
    put_fog_one_by_one(left, color, depths, pixels, before);
    pixels += before;
    depths += before;
    count -= before;
  }
  const eight::Fog fog(color);
  alignas(16) std::array<uint16_t, 32> left_of;
  while (count >= 8) {
    const size_t eights = std::min<size_t>(count, left_of.size()) / 8;
    eight::look_up(left, depths, left_of.data(), static_cast<int>(eights));
    eight::put_fog(fog, left_of.data(), pixels, static_cast<int>(eights));
    pixels += eights * 8;
    depths += eights * 8;
    count -= eights * 8;
  }
#endif
  put_fog_one_by_one(left, color, depths, pixels, count);
}
/// The lowest bit of a depth says whether a pixel is in a shadow already, so that it gets no darker
/// where another one is as well, on whatever that falls. Before the first shadow it is 0 in all of
/// them: each is as near as it was or nearer by one step.
void make_ready_for_shadows(uint16_t *depths, size_t count) {
  // (none of them is so near that there is no next one)
  const auto ready = [](uint32_t depth) { return static_cast<uint16_t>((depth + 1) & 0xfffe); };
  size_t done = 0;
#if ESPP_RENDER3D_EIGHT
  const size_t before =
      std::min<size_t>((8 - static_cast<size_t>(eight::behind(depths))) % 8, count);
  for (; done < before; done++)
    depths[done] = ready(depths[done]);
  const size_t eights = (count - done) / 8;
  eight::make_even(depths + done, static_cast<int>(eights));
  done += eights * 8;
#elif defined(__GNUC__)
  // Two at a time. (With std::memcpy, which needs no type of its own, GCC calls that for an ESP32.
  // And clang does not see the attribute in `using Two = uint32_t __attribute__(...)`)
  typedef uint32_t __attribute__((__may_alias__)) Two;
  if (count > 0 && reinterpret_cast<uintptr_t>(depths) % sizeof(Two) != 0)
    depths[done++] = ready(depths[0]);
  for (; done + 2 <= count; done += 2) {
    Two &two = *reinterpret_cast<Two *>(depths + done);
    two = (two + 0x00010001) & 0xfffefffe;
  }
#endif
  for (; done < count; done++)
    depths[done] = ready(depths[done]);
}
} // namespace

bool Renderer::render(size_t strip, std::span<uint16_t> pixels, std::span<uint16_t> depths) const {
  if (strip >= strips())
    return false;
  const Strip into{first_line(strip), first_line(strip) + lines(strip), pixels.data(),
                   depths.data()};
  const size_t count =
      static_cast<size_t>(into.end - into.first) * static_cast<size_t>(config_.width);
  if (pixels.size() < count || depths.size() < count)
    return false;
  if (config_.background)
    fill_pixels(pixels.data(), count, *config_.background);
  fill_pixels(depths.data(), count, 0);
  const auto draw_all = [&](size_t from, size_t to) {
    for (size_t i = from; i < to; i++) {
      const Batch &batch = batches_[order_[i]];
      if (strip < batch.first || strip > batch.last)
        continue;
      const Triangle *triangle = triangles_ + batch.triangles;
      for (const Triangle *end = triangle + batch.count; triangle != end; triangle++) {
        if (triangle->first <= strip && strip <= triangle->last)
          fill(batch, *triangle, into);
      }
    }
  };
  draw_all(0, covering_);
  if (foggy_) // (what can be seen through gets its own fog: see draw_over())
    put_fog(clearer_.data(), fog_.color, depths.data(), pixels.data(), count, false);
  // (Shadows come first. If there are any the depths are made ready in all strips, so that what
  // comes after them is the same however high those are. That is in sum_of() as well)
  if (shadows_)
    make_ready_for_shadows(depths.data(), count);
  draw_all(covering_, batches_used_);
  if (config_.swap_bytes)
    espp::swap_bytes(pixels.first(count));
  sums_[strip].set_shown(sum_of(strip));
  return true;
}

template <bool kShaded>
void Renderer::draw_colored(const Surface &surface, const Line *line, const Line *last) {
  const float inverse_step = surface.inverse.right;
  const auto [red_step, green_step, blue_step] = surface.shade_step;
  const uint16_t color = surface.color;
  for (; line != last; line++) {
    uint16_t *pixel = line->pixel, *depth = line->depth;
    const float right = line->right, down = line->down;
    float inverse = std::clamp(surface.inverse(right, down), surface.furthest, surface.nearest);
    uint32_t red = 0, green = 0, blue = 0;
    if constexpr (kShaded) {
      red = static_cast<uint32_t>(to_fixed(surface.shade[0](right, down)));
      green = static_cast<uint32_t>(to_fixed(surface.shade[1](right, down)));
      blue = static_cast<uint32_t>(to_fixed(surface.shade[2](right, down)));
    }
    const uint16_t *const end = depth + line->count;
    do {
      const auto far_off = static_cast<uint16_t>(bits(inverse) >> kDepthShift);
      if (far_off > *depth) {
        *depth = far_off;
        if constexpr (kShaded) {
          only_now(red);
          *pixel = static_cast<uint16_t>((red >> 16) << 11 | (green >> 16) << 5 | blue >> 16);
        } else {
          *pixel = color;
        }
      }
      depth++;
      pixel++;
      inverse += inverse_step;
      if constexpr (kShaded) {
        red += red_step;
        green += green_step;
        blue += blue_step;
      }
    } while (depth != end);
  }
}

namespace {
/// Pixels along a line, with a place on the texture that goes on by as much from each to the next.
struct TexturedRun {
  uint16_t *pixel{nullptr}, *depth{nullptr};
  float inverse{0};
  uint32_t shade{0};         ///< how bright, or Shades
  uint16_t *weight{nullptr}; ///< with Holes::Soft
  uint32_t u{0}, v{0}, u_step{0}, v_step{0};
};

/// With Shine::Later: how many pixels after its color it says that there is one.
constexpr int kThere = (1 << kLongRunColored) + 8;
#if ESPP_RENDER3D_EIGHT
/// Do something to a part of a line that begins and ends at a multiple of eight pixels. Where that
/// is more than the strip has, what is beside it belongs to someone else, who may be writing to it:
/// so there it is done to a copy.
/// @tparam kMost How many pixels the part has at the most.
template <size_t kMost>
ESPP_RENDER3D_INLINE void in_eights(const uint16_t *begin, const uint16_t *end, uint16_t *pixel,
                                    int behind, int count, int eights, const auto &action) {
  uint16_t *const from = pixel - behind;
  const bool is_inside = from >= begin && from + eights * 8 <= end;
  alignas(16) std::array<uint16_t, kMost> copy;
  if (!is_inside)
    std::copy_n(pixel, count, copy.data() + behind);
  action(is_inside ? from : copy.data());
  if (!is_inside)
    std::copy_n(copy.data() + behind, count, pixel);
}
#endif

/// Draw one, and go on to the pixel after it. (It is inlined, because at a call all the floats that
/// are in registers go to memory and back, which takes longer than a short run does.)
/// @tparam kBits How many bits a pixel of the texture has: its color, or an index of 8 or 4. Or 0
/// for an index of either, which takes longer.
/// @tparam kShine How it is lit: not at all, or all of it, or each of red, green and blue. Or
/// later, and then it also puts 0xffff kThere after each pixel. Or it is in Surface::ready.
/// @tparam kHoles What is left out. With Holes::Soft it tells how opaque each pixel is as well.
template <int kBits, Shine kShine, Holes kHoles, typename Surface>
ESPP_RENDER3D_INLINE void draw_run(const Surface &surface, TexturedRun &run, int count) {
#if ESPP_RENDER3D_XTENSA
  if constexpr (kHoles == Holes::None) {
    constexpr bool kShaded = kShine == Shine::Gray;
    static_assert(kDepthShift == 11 && kFraction == 10);
    // (without what is left of it above the texture's width, so that there is nothing to mask)
    const int up = 32 - kFraction - surface.log2_width;
    uint32_t u = run.u << up;
    uint32_t a = static_cast<uint32_t>(count), b = static_cast<uint32_t>(surface.log2_width), c;
    // (GCC counts on nothing in the shift amount register, and has no such loop round this one.
    // What is loaded is there one instruction later, so where there is one it goes in between.)
    // clang-format off
#define ESPP_RENDER3D_PLACE                                                                        \
    "ssl    %[b]\n"                                                                                \
    "loopnez %[a], 2f\n"                                                                           \
    "l16ui  %[a], %[depth], 0\n"      /* is it nearer than what is there? */                       \
    "rfr    %[b], %[inverse]\n"                                                                    \
    "srl    %[c], %[u]\n"                                                                          \
    "extui  %[b], %[b], 11, 16\n"                                                                  \
    "bgeu   %[a], %[b], 1f\n"                                                                      \
    "srli   %[a], %[v], 10\n"                                                                      \
    "and    %[a], %[a], %[v_mask]\n"                                                               \
    "add    %[c], %[c], %[a]\n"
#define ESPP_RENDER3D_COLOR_16                                                                     \
    "addx2  %[c], %[c], %[colors]\n"                                                               \
    "l16ui  %[c], %[c], 0\n"                                                                       \
    "s16i   %[b], %[depth], 0\n"
#define ESPP_RENDER3D_COLOR_8                                                                      \
    "add    %[c], %[c], %[indices]\n"                                                              \
    "l8ui   %[c], %[c], 0\n"                                                                       \
    "s16i   %[b], %[depth], 0\n"                                                                   \
    "addx2  %[c], %[c], %[colors]\n"                                                               \
    "l16ui  %[c], %[c], 0\n"
#define ESPP_RENDER3D_COLOR_4         /* the left one of two is the upper half */                  \
    "srli   %[a], %[c], 1\n"                                                                       \
    "add    %[a], %[a], %[indices]\n"                                                              \
    "l8ui   %[a], %[a], 0\n"                                                                       \
    "s16i   %[b], %[depth], 0\n"                                                                   \
    "extui  %[b], %[c], 0, 1\n"                                                                    \
    "extui  %[c], %[a], 0, 4\n"                                                                    \
    "extui  %[a], %[a], 4, 4\n"                                                                    \
    "moveqz %[c], %[a], %[b]\n"                                                                    \
    "addx2  %[c], %[c], %[colors]\n"                                                               \
    "l16ui  %[c], %[c], 0\n"
#define ESPP_RENDER3D_LIGHT           /* each channel times how bright, 1 to 32 */                 \
    "slli   %[a], %[c], 16\n"                                                                      \
    "add    %[c], %[c], %[a]\n"                                                                    \
    "movi   %[a], 0x07e0f81f\n"                                                                    \
    "extui  %[b], %[shade], 16, 16\n"                                                              \
    "and    %[c], %[c], %[a]\n"                                                                    \
    "mull   %[c], %[c], %[b]\n"                                                                    \
    "srli   %[c], %[c], 5\n"                                                                       \
    "and    %[c], %[c], %[a]\n"                                                                    \
    "extui  %[a], %[c], 16, 16\n"                                                                  \
    "add    %[c], %[c], %[a]\n"
#define ESPP_RENDER3D_COLORED         /* and each times its own of the Shades */                   \
    "extui  %[a], %[shade], 21, 11\n"                                                              \
    "extui  %[b], %[c], 11, 5\n"                                                                   \
    "mull   %[b], %[b], %[a]\n"                                                                    \
    "extui  %[a], %[shade], 10, 11\n"                                                              \
    "srli   %[b], %[b], 10\n"                                                                      \
    "slli   %[b], %[b], 11\n"                                                                      \
    "extui  %[d], %[c], 5, 6\n"                                                                    \
    "mull   %[d], %[d], %[a]\n"                                                                    \
    "extui  %[a], %[shade], 0, 10\n"                                                               \
    "srli   %[d], %[d], 10\n"                                                                      \
    "slli   %[d], %[d], 5\n"                                                                       \
    "add    %[b], %[b], %[d]\n"                                                                    \
    "extui  %[c], %[c], 0, 5\n"                                                                    \
    "mull   %[c], %[c], %[a]\n"                                                                    \
    "srli   %[c], %[c], 9\n"                                                                       \
    "add    %[c], %[c], %[b]\n"
#define ESPP_RENDER3D_STORE                                                                        \
    "s16i   %[c], %[pixel], 0\n"                                                                   \
    "1:\n"
#define ESPP_RENDER3D_NEXT                                                                         \
    "add.s  %[inverse], %[inverse], %[inverse_step]\n"                                             \
    "add    %[u], %[u], %[u_step]\n"                                                               \
    "add    %[v], %[v], %[v_step]\n"                                                               \
    "addi   %[depth], %[depth], 2\n"                                                               \
    "addi   %[pixel], %[pixel], 2\n"
#define ESPP_RENDER3D_OUT                                                                          \
    [pixel] "+&r"(run.pixel), [depth] "+&r"(run.depth), [inverse] "+&f"(run.inverse),              \
    [u] "+&r"(u), [v] "+&r"(run.v), [a] "+&r"(a), [b] "+&r"(b), [c] "=&r"(c)
#define ESPP_RENDER3D_IN                                                                           \
    [inverse_step] "f"(surface.inverse.right), [u_step] "r"(run.u_step << up),                      \
    [v_step] "r"(run.v_step), [v_mask] "r"(surface.v_mask), [colors] "r"(surface.colors)
#define ESPP_RENDER3D_INDEXED(COLOR)                                                               \
    if constexpr (kShaded)                                                                         \
      asm volatile(ESPP_RENDER3D_PLACE COLOR ESPP_RENDER3D_LIGHT ESPP_RENDER3D_STORE               \
                   "rfr    %[a], %[shade_step]\n"                                                  \
                   ESPP_RENDER3D_NEXT                                                              \
                   "add    %[shade], %[shade], %[a]\n"                                             \
                   "2:\n"                                                                          \
                   : ESPP_RENDER3D_OUT, [shade] "+&r"(run.shade)                                   \
                   : ESPP_RENDER3D_IN, [indices] "r"(surface.indices), [shade_step] "f"(shade_step)\
                   : "memory");                                                                    \
    else                                                                                           \
      asm volatile(ESPP_RENDER3D_PLACE COLOR ESPP_RENDER3D_STORE ESPP_RENDER3D_NEXT                \
                   "2:\n"                                                                          \
                   : ESPP_RENDER3D_OUT                                                             \
                   : ESPP_RENDER3D_IN, [indices] "r"(surface.indices)                              \
                   : "memory")
    // (Two steps wait in registers for floats: there are 14 others, of which these loops would need
    // all, and with a frame pointer there are only 13.)
#define ESPP_RENDER3D_IN_COLORS(COLOR, ...)                                                        \
    asm volatile(ESPP_RENDER3D_PLACE COLOR ESPP_RENDER3D_COLORED ESPP_RENDER3D_STORE               \
                 "add.s  %[inverse], %[inverse], %[inverse_step]\n"                                \
                 "rfr    %[a], %[v_step]\n"                                                        \
                 "add    %[u], %[u], %[u_step]\n"                                                  \
                 "rfr    %[b], %[shade_step]\n"                                                    \
                 "add    %[v], %[v], %[a]\n"                                                       \
                 "addi   %[depth], %[depth], 2\n"                                                  \
                 "addi   %[pixel], %[pixel], 2\n"                                                  \
                 "add    %[shade], %[shade], %[b]\n"                                               \
                 "2:\n"                                                                            \
                 : ESPP_RENDER3D_OUT, [shade] "+&r"(run.shade), [d] "=&r"(d)                       \
                 : [inverse_step] "f"(surface.inverse.right), [u_step] "r"(run.u_step << up),       \
                   [v_step] "f"(std::bit_cast<float>(run.v_step)), [v_mask] "r"(surface.v_mask),   \
                   [colors] "r"(surface.colors),                                                   \
                   [shade_step] "f"(std::bit_cast<float>(surface.shades_step))                     \
                   __VA_OPT__(,) __VA_ARGS__                                                       \
                 : "memory")
#if ESPP_RENDER3D_EIGHT
#define ESPP_RENDER3D_KEEP(COLOR, ...)                                                             \
    asm volatile(ESPP_RENDER3D_PLACE COLOR                                                         \
                 "s16i   %[all], %[pixel], 80\n"                                                   \
                 ESPP_RENDER3D_STORE ESPP_RENDER3D_NEXT                                            \
                 "2:\n"                                                                            \
                 : ESPP_RENDER3D_OUT                                                               \
                 : ESPP_RENDER3D_IN, [all] "r"(-1) __VA_OPT__(,) __VA_ARGS__                       \
                 : "memory")
    if constexpr (kShine == Shine::Later) {
      static_assert(kThere * sizeof(uint16_t) == 80);
      if constexpr (kBits == 16) {
        ESPP_RENDER3D_KEEP(ESPP_RENDER3D_COLOR_16);
      } else if constexpr (kBits == 8) {
        ESPP_RENDER3D_KEEP(ESPP_RENDER3D_COLOR_8, [indices] "r"(surface.indices));
      } else {
        ESPP_RENDER3D_KEEP(ESPP_RENDER3D_COLOR_4, [indices] "r"(surface.indices));
      }
    } else
#undef ESPP_RENDER3D_KEEP
#else
    if constexpr (kShine == Shine::Colored) {
      static_assert(Shades::kBelow == std::array{5, 5, 4} && Shades::kRed == 21 &&
                    Shades::kGreen == 10);
      uint32_t d;
      if constexpr (kBits == 16) {
        ESPP_RENDER3D_IN_COLORS(ESPP_RENDER3D_COLOR_16);
      } else if constexpr (kBits == 8) {
        ESPP_RENDER3D_IN_COLORS(ESPP_RENDER3D_COLOR_8, [indices] "r"(surface.indices));
      } else {
        ESPP_RENDER3D_IN_COLORS(ESPP_RENDER3D_COLOR_4, [indices] "r"(surface.indices));
      }
    } else
#endif
    if constexpr (kBits == 16 && kShaded) {
      asm volatile(ESPP_RENDER3D_PLACE ESPP_RENDER3D_COLOR_16 ESPP_RENDER3D_LIGHT
                   ESPP_RENDER3D_STORE ESPP_RENDER3D_NEXT
                   "add    %[shade], %[shade], %[shade_step]\n"
                   "2:\n"
                   : ESPP_RENDER3D_OUT, [shade] "+&r"(run.shade)
                   : ESPP_RENDER3D_IN, [shade_step] "r"(surface.shade_step[0])
                   : "memory");
    } else if constexpr (kBits == 16) {
      asm volatile(ESPP_RENDER3D_PLACE ESPP_RENDER3D_COLOR_16 ESPP_RENDER3D_STORE ESPP_RENDER3D_NEXT
                   "2:\n"
                   : ESPP_RENDER3D_OUT
                   : ESPP_RENDER3D_IN
                   : "memory");
    } else {
      // (The step of the light waits in a register for floats: there are 14 others, of which these
      // loops would need all, and with a frame pointer there are only 13.)
      const float shade_step = std::bit_cast<float>(surface.shade_step[0]);
      if constexpr (kBits == 8) {
        ESPP_RENDER3D_INDEXED(ESPP_RENDER3D_COLOR_8);
      } else {
        ESPP_RENDER3D_INDEXED(ESPP_RENDER3D_COLOR_4);
      }
    }
#undef ESPP_RENDER3D_PLACE
#undef ESPP_RENDER3D_COLOR_16
#undef ESPP_RENDER3D_COLOR_8
#undef ESPP_RENDER3D_COLOR_4
#undef ESPP_RENDER3D_LIGHT
#undef ESPP_RENDER3D_COLORED
#undef ESPP_RENDER3D_IN_COLORS
#undef ESPP_RENDER3D_STORE
#undef ESPP_RENDER3D_NEXT
#undef ESPP_RENDER3D_OUT
#undef ESPP_RENDER3D_IN
#undef ESPP_RENDER3D_INDEXED
    // clang-format on
    return;
  } else if constexpr (kShine == Shine::Ready) {
    const int up = 32 - kFraction - surface.log2_width;
    uint32_t u = run.u << up;
    uint32_t a = static_cast<uint32_t>(count), b = static_cast<uint32_t>(surface.log2_width), c;
    // clang-format off
    asm volatile("ssl    %[b]\n"
                 "loopnez %[a], 2f\n"
                 "l16ui  %[a], %[depth], 0\n"
                 "rfr    %[b], %[inverse]\n"
                 "srl    %[c], %[u]\n"
                 "extui  %[b], %[b], 11, 16\n"
                 "bgeu   %[a], %[b], 1f\n"
                 "srli   %[a], %[v], 10\n"
                 "and    %[a], %[a], %[v_mask]\n"
                 "add    %[c], %[c], %[a]\n"
                 "srli   %[a], %[c], 1\n"
                 "add    %[a], %[a], %[indices]\n"
                 "l8ui   %[a], %[a], 0\n"
                 "s16i   %[b], %[depth], 0\n"
                 "extui  %[b], %[c], 0, 1\n"
                 "extui  %[c], %[a], 0, 4\n"
                 "extui  %[a], %[a], 4, 4\n"
                 "moveqz %[c], %[a], %[b]\n"
                 "addx4  %[c], %[c], %[ready]\n"
                 "l32i   %[c], %[c], 0\n"
                 "s16i   %[c], %[pixel], 0\n"
                 "extui  %[c], %[c], 16, 16\n"
                 "s16i   %[c], %[weight], 0\n"
                 "1:\n"
                 "rfr    %[b], %[v_step]\n"
                 "add.s  %[inverse], %[inverse], %[inverse_step]\n"
                 "add    %[u], %[u], %[u_step]\n"
                 "add    %[v], %[v], %[b]\n"
                 "addi   %[depth], %[depth], 2\n"
                 "addi   %[pixel], %[pixel], 2\n"
                 "addi   %[weight], %[weight], 2\n"
                 "2:\n"
                 : [pixel] "+&r"(run.pixel), [depth] "+&r"(run.depth), [weight] "+&r"(run.weight),
                   [inverse] "+&f"(run.inverse), [u] "+&r"(u), [v] "+&r"(run.v), [a] "+&r"(a),
                   [b] "+&r"(b), [c] "=&r"(c)
                 : [inverse_step] "f"(surface.inverse.right), [u_step] "r"(run.u_step << up),
                   [v_step] "f"(std::bit_cast<float>(run.v_step)), [v_mask] "r"(surface.v_mask),
                   [indices] "r"(surface.indices), [ready] "r"(surface.ready)
                 : "memory");
    // clang-format on
    return;
  }
#endif
  auto [pixel, depth, inverse, shade, weight, u, v, u_step, v_step] = run;
  const uint32_t shade_step =
      kShine == Shine::Colored ? surface.shades_step : surface.shade_step[0];
  const uint16_t *const colors = surface.colors;
  const uint8_t *const indices = surface.indices, *const opacity = surface.opacity;
  const uint32_t u_mask = surface.u_mask, v_mask = surface.v_mask;
  const uint32_t left_out = surface.color, opacities = surface.opacities;
  const uint16_t *const end = depth + count;
  do {
    const auto far_off = static_cast<uint16_t>(bits(inverse) >> kDepthShift);
    if (far_off > *depth) {
      only_now(u);
      uint32_t place = ((v >> kFraction) & v_mask) | ((u >> kFraction) & u_mask);
      bool is_there = true;
      if constexpr (kBits < 16) {
        if (kBits == 8 || (kBits == 0 && surface.bits == 8))
          place = indices[place];
        else // the left one of two is the upper half
          place = place % 2 == 0 ? indices[place / 2] >> 4 : indices[place / 2] & 15;
        if constexpr (kShine == Shine::Ready) { // (what is not to be seen does no harm either)
          *weight = static_cast<uint16_t>(surface.ready[place] >> 16);
        } else if constexpr (kHoles == Holes::Soft) {
          *weight = static_cast<uint16_t>(place < opacities ? weight_in(opacity[place]) : kFull);
          is_there = *weight > 0;
        } else {
          is_there = kHoles == Holes::None || place >= opacities || opacity[place] >= 128;
        }
      }
      const uint32_t texel = kShine == Shine::Ready ? surface.ready[place] : colors[place];
      if constexpr (kBits == 16)
        is_there = kHoles == Holes::None || texel != left_out;
      if (is_there) {
        *depth = far_off;
        if constexpr (kShine == Shine::Colored) {
          *pixel = Shades::apply(texel, shade);
        } else if constexpr (kShine == Shine::Gray) { // each channel times how bright, 1 to 32
          *pixel = together((apart(texel) * (shade >> 16) >> 5) & kApart);
        } else {
          *pixel = static_cast<uint16_t>(texel);
          if constexpr (kShine == Shine::Later)
            pixel[kThere] = 0xffff;
        }
      }
    }
    depth++;
    pixel++;
    inverse += surface.inverse.right;
    u += u_step;
    v += v_step;
    if constexpr (kShine == Shine::Gray || kShine == Shine::Colored)
      shade += shade_step;
    if constexpr (kHoles == Holes::Soft)
      weight++;
  } while (depth != end);
  run.pixel = pixel;
  run.depth = depth;
  run.shade = shade;
  if constexpr (kHoles == Holes::Soft)
    run.weight = weight;
}
} // namespace

namespace {
/// How much red, green and blue there is at the first pixel of a line.
template <typename Surface, typename Line>
inline std::array<uint32_t, 3> shade_at(const Surface &surface, const Line &line) {
  std::array<uint32_t, 3> shade;
  for (size_t i = 0; i < 3; i++)
    shade[i] = static_cast<uint32_t>(to_fixed(surface.shade[i](line.right, line.down)));
  return shade;
}
} // namespace

template <int kBits, Shine kShine, Holes kHoles>
ESPP_RENDER3D_INLINE void Renderer::draw_textured_line(const Surface &surface, const Line &line) {
  constexpr bool kColored = kShine == Shine::Colored;
  constexpr int kLongest = kColored ? kLongRunColored : kLongRun;
  TexturedRun run{.pixel = line.pixel, .depth = line.depth};
  if constexpr (kHoles == Holes::Soft)
    run.weight = line.weight;
  const float right = line.right, down = line.down;
  float inverse = std::clamp(surface.inverse(right, down), surface.furthest, surface.nearest),
        u_over = surface.u(right, down), v_over = surface.v(right, down);
  int left = line.count;
  if constexpr (kShine == Shine::Gray)
    run.shade = static_cast<uint32_t>(to_fixed(surface.shade[0](right, down)));
  std::array<uint32_t, 3> shade{};
  if constexpr (kColored)
    shade = shade_at(surface, line);
  if constexpr (kColored && kInParts) // (one part is not longer than those can be)
    run.shade = Shades::pack(shade, surface.shades_rest, left);

  // most lines are short, and only one run
  constexpr int kMostInOne = kFastFloats ? kLongest : -1; // (2 to this)
  const int needed = std::bit_width(static_cast<uint32_t>(left - 1));
  const bool is_one =
      needed <= kMostInOne &&
      (needed <= surface.always || inverse >= surface.enough[static_cast<size_t>(needed)]);
  int count = left;
  int log2 = kLongest;
  int32_t u_here = 0, v_here = 0;
  if (is_one) {
    const auto far_on = static_cast<float>(left - 1);
    const float last =
        std::clamp(inverse + surface.inverse.right * far_on, surface.furthest, surface.nearest);
    // (1 / one of them is the other one / both)
    const float of_both = reciprocal(inverse * last);
    const float ahead = of_both * last, last_ahead = of_both * inverse;
    const float first_u = rounded(u_over * ahead), first_v = rounded(v_over * ahead);
    const float per_step = kPerStep[static_cast<size_t>(left - 1)];
    const float last_u = (u_over + surface.u.right * far_on) * last_ahead,
                last_v = (v_over + surface.v.right * far_on) * last_ahead;
    run.inverse = inverse;
    run.u = static_cast<uint32_t>(to_fixed(first_u));
    run.v = static_cast<uint32_t>(to_fixed(first_v));
    run.u_step = static_cast<uint32_t>(to_fixed((last_u - first_u) * per_step));
    run.v_step = static_cast<uint32_t>(to_fixed((last_v - first_v) * per_step));
  } else {
    const float ahead = reciprocal(inverse);
    u_here = to_fixed(u_over * ahead);
    v_here = to_fixed(v_over * ahead);
  }
  do {
    if (!is_one) {
      while (log2 > surface.always && inverse < surface.enough[static_cast<size_t>(log2)])
        log2--;
      // up to the first pixel of the next run, or to the last of this one
      const int longest = 1 << log2;
      count = std::min(left, longest);
      const int steps = left > longest ? longest : count - 1;
      const auto far_on = static_cast<float>(steps);
      const float next =
          std::clamp(inverse + surface.inverse.right * far_on, surface.furthest, surface.nearest);
      u_over += surface.u.right * far_on;
      v_over += surface.v.right * far_on;
      const float ahead = reciprocal(next);
      const int32_t u_there = to_fixed(u_over * ahead), v_there = to_fixed(v_over * ahead);
      const auto step = [&](int32_t from, int32_t to) {
        const uint32_t way = static_cast<uint32_t>(to) - static_cast<uint32_t>(from);
        const uint32_t half = 1U << log2 >> 1;
        return static_cast<uint32_t>(steps == longest ? static_cast<int32_t>(way + half) >> log2
                                     : steps > 0      ? static_cast<int32_t>(way) / steps
                                                      : 0);
      };
      run.inverse = inverse;
      run.u = static_cast<uint32_t>(u_here);
      run.v = static_cast<uint32_t>(v_here);
      run.u_step = step(u_here, u_there);
      run.v_step = step(v_here, v_there);
      inverse = next;
      u_here = u_there;
      v_here = v_there;
      log2 = std::min(log2 + 1, kLongest);
    }
    if constexpr (kColored && !kInParts) {
      run.shade = Shades::pack(shade, surface.shades_rest, count);
      for (size_t i = 0; i < 3; i++)
        shade[i] += surface.shade_step[i] * static_cast<uint32_t>(count);
    }
    draw_run<kBits, kShine, kHoles>(surface, run, count);
    left -= count;
  } while (left > 0);
}

#if ESPP_RENDER3D_EIGHT
/// Pixels of a texture get their light, and go into the picture.
/// @param colors What the texture has there, and where there is something: see Shine::Later. The
/// first of them is as far behind a multiple of eight pixels as it is in the picture.
ESPP_RENDER3D_INLINE void Renderer::light_up(const Surface &surface, const Line &line,
                                             const uint16_t *colors) {
  const int behind = eight::behind(line.pixel), eights = (behind + line.count + 7) >> 3;
  const uint32_t shades = Shades::pack(shade_at(surface, line), surface.shades_rest, line.count);
  const eight::Light &light = *surface.light;
  const auto at_first = [&](uint32_t shade, size_t color) {
    return static_cast<int16_t>(static_cast<int>(shade) - behind * light.steps[color]);
  };
  const std::array<int16_t, 3> first{at_first(shades >> Shades::kRed, 0),
                                     at_first(shades >> Shades::kGreen & 0x7ff, 1),
                                     at_first((shades & 0x3ff) << 1, 2)};
  // (the buffer of draw_over() has room beside it)
  const bool is_picture = surface.draw == nullptr;
  const uint16_t *const from = line.pixel - behind;
  in_eights<kThere>(is_picture ? surface.begin : from, is_picture ? surface.end : from + eights * 8,
                    line.pixel, behind, line.count, eights, [&](uint16_t *pixels) {
                      eight::light_up(light, first, colors, colors + kThere, pixels, eights);
                    });
}
/// The same as a call, which takes longer, but there is only one of it.
ESPP_RENDER3D_NOINLINE void Renderer::call_light_up(const Surface &surface, const Line &line,
                                                    const uint16_t *colors) {
  light_up(surface, line, colors);
}
#endif

template <int kBits, Shine kShine, Holes kHoles>
void Renderer::draw_textured(const Surface &surface, const Line *line, const Line *last) {
  for (; line != last; line++) {
    not_counted(line);
    if constexpr (kShine == Shine::Colored && kInParts) {
      constexpr int kMost = 1 << kLongRunColored;
      for (int done = 0; done < line->count; done += kMost) {
        Line part = *line;
        part.pixel += done;
        part.depth += done;
        part.right += static_cast<float>(done);
        part.count = std::min(line->count - done, kMost);
        if constexpr (kHoles == Holes::Soft)
          part.weight += done;
#if ESPP_RENDER3D_EIGHT
        // the colors go into a buffer, and then all of them are lit
        static_assert(kThere % 8 == 0);
        alignas(16) std::array<uint16_t, 2 * kThere> colors; // and where there are some
        const int behind = eight::behind(part.pixel);
        eight::clear(colors.data() + kThere, (behind + part.count + 7) >> 3);
        Line aside = part;
        aside.pixel = colors.data() + behind;
        draw_textured_line<kBits, Shine::Later, kHoles>(surface, aside);
        if constexpr (kHoles == Holes::None) // as most of them are
          light_up(surface, part, colors.data());
        else
          call_light_up(surface, part, colors.data());
#else
        draw_textured_line<kBits, kShine, kHoles>(surface, part);
#endif
      }
    } else {
      draw_textured_line<kBits, kShine, kHoles>(surface, *line);
    }
  }
}

namespace {
#if !ESPP_RENDER3D_EIGHT
/// Pixels that go over those that are in the picture, where their depth is another one.
struct Over {
  uint16_t *to;
  const uint16_t *before;          ///< the depths in the picture
  const uint16_t *colors, *depths; ///< and what is to be put there
  const uint16_t *weights;         ///< how opaque each pixel is, or none
};
template <Blend kBlend, bool kSoft>
ESPP_RENDER3D_NOINLINE void put_over(const Over &over, int count, uint32_t weight) {
  auto [to, before, colors, depths, weights] = over;
  for (; count > 0; count--) {
    if (*depths++ > *before++ + 1) { // (see draw_over())
      uint32_t part = weight;
      if constexpr (kSoft)
        part = (*weights * weight + kFull / 2) / kFull;
      *to = kBlend == Blend::Mix ? mixed(*colors, *to, part) : added(*colors, *to, part);
    }
    to++;
    colors++;
    if constexpr (kSoft)
      weights++;
  }
}
#endif
} // namespace

/// Pixels of one color that go over those in the picture, each by itself: see draw_over(). (What is
/// the same for all of them is not looked up again for each.)
void Renderer::draw_even(const Surface &surface, const Line &line) {
  const bool is_mixed = surface.blend == Blend::Mix, is_shadow = surface.is_shadow;
  const uint32_t weight = surface.weight, rest = is_mixed ? kFull - weight : 1;
  // what there is of a color in each pixel, as mixed() and added() have it
  const auto part_of = [&](uint32_t color) {
    const uint32_t part = apart(color) * weight + kHalves;
    return is_mixed ? part : part >> 5 & kApart;
  };
  const uint32_t color = surface.color, fog_color = surface.fog_color;
  const uint8_t *const fog = surface.fog;
  uint32_t part = part_of(color);
  const float step = surface.inverse.right;
  float inverse =
      std::clamp(surface.inverse(line.right, line.down), surface.furthest, surface.nearest);
  uint16_t *pixel = line.pixel, *depth = line.depth;
  for (const uint16_t *const end = depth + line.count; depth != end; depth++, pixel++) {
    const uint32_t far_off = static_cast<uint32_t>(bits(inverse)) >> kDepthShift & 0xffff,
                   before = *depth;
    inverse += step;
    if (far_off <= before + 1)
      continue;
    if (is_shadow) { // (see make_ready_for_shadows())
      if (before % 2 != 0)
        continue;
      *depth = static_cast<uint16_t>(before | 1);
    }
    if (fog != nullptr)
      part = part_of(mixed(color, fog_color, fog[far_off >> 8]));
    const uint32_t sum = apart(*pixel) * rest + part;
    *pixel = is_mixed ? together(sum >> 5 & kApart) : capped(sum);
  }
}

/// Pixels of something that can be seen through. They are drawn as those of anything else, a few at
/// a time, but not into the picture: next to it, over a copy of the depths. Where the depth is
/// another one then, a pixel of it is to be seen, and goes over the one in the picture.
///
/// But only where it is nearer by more than the least that there is. So something that is drawn
/// once more, to make it brighter, does not come out in front of itself here and there, by how its
/// depths are rounded.
///
/// Those that have all one color do without that, but for an ESP32-S3, which is faster with eight
/// at a time where there are more of them.
void Renderer::draw_over(const Surface &surface, const Line *line, const Line *last) {
  constexpr int kMost = kInParts ? 32 : 64;
#if ESPP_RENDER3D_EIGHT
  constexpr size_t kRoom = kMost + 8;
  alignas(16) std::array<uint16_t, kRoom> colors, weights;
  alignas(16) std::array<uint16_t, kRoom + 24> with_more; // eight in front, and some after them
  uint16_t *const depths = with_more.data() + 8;
  const bool is_mixed = surface.blend == Blend::Mix;
  eight::Weights all;
  all.set(is_mixed, surface.weight);
#else
  std::array<uint16_t, kMost> colors, depths, weights;
  const bool is_mixed = surface.blend == Blend::Mix;
  const auto put = surface.soft
                       ? (is_mixed ? &put_over<Blend::Mix, true> : &put_over<Blend::Add, true>)
                       : (is_mixed ? &put_over<Blend::Mix, false> : &put_over<Blend::Add, false>);
#endif
  for (; line != last; line++) {
    if (surface.is_even && (!kInParts || line->count <= 8)) {
      draw_even(surface, *line);
      continue;
    }
    for (int done = 0; done < line->count; done += kMost) {
      const int count = std::min(line->count - done, kMost);
      uint16_t *const pixel = line->pixel + done, *const depth = line->depth + done;
      Line aside{.pixel = colors.data(),
                 .depth = &depths[0],
                 .right = line->right + static_cast<float>(done),
                 .down = line->down,
                 .count = count,
                 .weight = weights.data()};
#if ESPP_RENDER3D_EIGHT
      const int behind = eight::behind(pixel), eights = (behind + count + 7) >> 3;
      const int depth_behind = eight::behind(depth), depth_eights = (depth_behind + count + 7) >> 3;
      eight::copy_nearer(depth - depth_behind, depths, depth_eights);
      aside.pixel += behind;
      aside.depth += depth_behind;
      aside.weight += behind;
      surface.draw(surface, &aside, &aside + 1);
      if (surface.fog != nullptr)
        put_fog(surface.fog, surface.fog_color, aside.depth, aside.pixel, count, true);
      if (surface.is_shadow) { // (which have no weights)
        eight::find_same_or_marked(depth - depth_behind, depths, weights.data(), depth_eights);
        std::memcpy(depth, weights.data() + depth_behind,
                    static_cast<size_t>(count) * sizeof(*depth));
      } else {
        eight::find_same(depth - depth_behind, depths, depth_eights);
      }
      const uint16_t *const stays = depths + depth_behind - behind;
      const auto put = [&](uint16_t *pixels) {
        if (surface.soft)
          eight::put_soft(is_mixed, all, surface.weight, weights.data(), colors.data(), stays,
                          pixels, eights);
        else if (is_mixed)
          eight::mix(all, colors.data(), stays, pixels, eights);
        else
          eight::add(all, colors.data(), stays, pixels, eights);
      };
      in_eights<kRoom>(surface.begin, surface.end, pixel, behind, count, eights, put);
#else
      if (surface.is_even) { // (in parts, as on an ESP32-S3)
        aside.pixel = pixel;
        aside.depth = depth;
        draw_even(surface, aside);
        continue;
      }
      std::copy_n(depth, count, depths.begin());
      surface.draw(surface, &aside, &aside + 1);
      if (surface.fog != nullptr)
        put_fog(surface.fog, surface.fog_color, depths.data(), colors.data(), count, false);
      put({pixel, depth, colors.data(), depths.data(), weights.data()}, count, surface.weight);
#endif
    }
  }
}

void Renderer::fill(const Batch &batch, const Triangle &triangle, const Strip &strip) const {
  // from the top down
  const Point *a = &points_[triangle.points[0]], *b = &points_[triangle.points[1]],
              *c = &points_[triangle.points[2]];
  if (a->y > b->y)
    std::swap(a, b);
  if (b->y > c->y)
    std::swap(b, c);
  if (a->y > b->y)
    std::swap(a, b);
  int line = std::max(first_pixel(a->y), strip.first);
  const int end = std::min(first_pixel(c->y), strip.end);
  if (line >= end)
    return;

  // What a value is over the triangle: at a, and how it changes to the right and down
  const float abx = b->x - a->x, aby = b->y - a->y, acx = c->x - a->x, acy = c->y - a->y;
  const float area = abx * acy - rounded(acx * aby);
  // how much of what it is more at b than at a, and at c, there is to each pixel to the right
  // and down
  float b_right = 0, b_down = 0, c_right, c_down;
  if (std::abs(area) > 1e-4f * (std::abs(abx * acy) + std::abs(acx * aby))) {
    const float per_area = reciprocal(area);
    b_right = acy * per_area;
    b_down = -acx * per_area;
    c_right = -aby * per_area;
    c_down = abx * per_area;
  } else { // so thin that this is only rounding: it changes along the longest side
    const float per_length = 1 / (acx * acx + rounded(acy * acy));
    c_right = acx * per_length;
    c_down = acy * per_length;
  }
  using Slope = Surface::Slope;
  const auto slope = [&](float at_a, float at_b, float at_c) {
    const float ab = at_b - at_a, ac = at_c - at_a;
    return Slope{at_a, ab * b_right + rounded(ac * c_right), ab * b_down + rounded(ac * c_down)};
  };
  const bool textured = batch.bits > 0, blended = batch.blend != Blend::Cover;
  const bool is_shadow = batch.kind == Batch::Kind::Shadow;
  // Something may be a hair nearer than it is, so that it is seen where it lies on another thing.
  // (Its texture is divided by the same, so that stays where it is)
  const float nearer = !batch.is_raised ? 1 : blended ? kRaisedOver : kRaised;
  const std::array<float, 3> inverses{a->inverse * nearer, b->inverse * nearer,
                                      c->inverse * nearer};
  const Slope inverse = slope(inverses[0], inverses[1], inverses[2]);
  const auto [furthest, nearest] = std::minmax({inverses[0], inverses[1], inverses[2]});

  // (then each color of a palette can be more or less opaque)
  const bool soft = blended && batch.transparent && batch.bits < 16;
  Surface surface{.inverse = inverse, .furthest = furthest, .nearest = nearest};
  std::array<uint32_t, 16> ready; // (as is this)
#if ESPP_RENDER3D_EIGHT
  eight::Light light; // (only set where it is needed)
  surface.begin = strip.pixels;
  surface.end = strip.pixels + static_cast<ptrdiff_t>(strip.end - strip.first) *
                                   static_cast<ptrdiff_t>(config_.width);
#endif
  if (textured) {
    surface.colors = batch.colors;
    surface.indices = batch.indices;
    surface.opacity = batch.opacity;
    surface.opacities = batch.opacities;
    surface.bits = batch.bits;
    surface.color = batch.left_out;
    surface.log2_width = batch.log2_width;
    surface.u_mask = (1U << batch.log2_width) - 1;
    surface.v_mask = ((1U << batch.log2_height) - 1) << batch.log2_width;
    // whole textures further on it is the same, so begin near 0
    const auto from = [](float low, int log2) {
      const auto size = static_cast<float>(1 << log2);
      const float sizes = low * std::bit_cast<float>((127 - log2) << 23); // low / size
      if (!(std::abs(sizes) < 1e6f))
        return size * std::floor(sizes);
      const auto whole = static_cast<float>(static_cast<int>(sizes)); // toward 0
      return size * (whole > sizes ? whole - 1 : whole);
    };
    const float u0 = from(std::min({a->u, b->u, c->u}), batch.log2_width);
    const float v0 = from(std::min({a->v, b->v, c->v}), batch.log2_height);
    constexpr auto kU = static_cast<float>(1 << kFraction);
    const float kV = static_cast<float>(1 << (kFraction + batch.log2_width));
    const auto part = [](float value, float first, float fixed) {
      return std::min((value - first) * fixed, kMostFixed);
    };
    surface.u = slope(part(a->u, u0, kU) * inverses[0], part(b->u, u0, kU) * inverses[1],
                      part(c->u, u0, kU) * inverses[2]);
    surface.v = slope(part(a->v, v0, kV) * inverses[0], part(b->v, v0, kV) * inverses[1],
                      part(c->v, v0, kV) * inverses[2]);
  }

  // how bright, or the color
  auto &shade = surface.shade;
  bool shaded = false;
  Shine shine = Shine::Full;
  if (textured) {
    // (a gray in RGB565 is not exactly one: its green has a bit more, which makes up to 5 of 255)
    const auto is_gray = [](const Point *point) {
      const auto &[red, green, blue, unused] = point->shade;
      return std::abs(red - green) <= 5 && std::abs(blue - green) <= 5;
    };
    // (there is one loop for all soft ones, for light of any color)
    if (soft || (kColoredOnTextures && (!is_gray(a) || !is_gray(b) || !is_gray(c))))
      shine = Shine::Colored;
    else if (a->shade[1] != 255 || b->shade[1] != 255 || c->shade[1] != 255)
      shine = Shine::Gray;
    const size_t shades = shine == Shine::Colored ? 3 : shine == Shine::Gray ? 1 : 0;
    // (white light is what it always was)
    const auto steps = [&](const Point *point, size_t i) {
      return shine == Shine::Colored ? Shades::from(point->shade[i], i)
                                     : 65536 + to_steps(point->shade[i], 31);
    };
    for (size_t i = 0; i < shades; i++) {
      const size_t color = shades == 1 ? 1 : i; // (of a gray green is the most exact)
      shade[i] = slope(steps(a, color), steps(b, color), steps(c, color));
      surface.shade_step[i] = static_cast<uint32_t>(to_fixed(shade[i].right));
    }
    if (shine == Shine::Colored) {
      surface.shades_step = Shades::pack_step(surface.shade_step);
      for (size_t i = 0; i < 3; i++)
        surface.shades_rest[i] = Shades::rest_of(surface.shade_step[i], i);
#if ESPP_RENDER3D_EIGHT
      // (here all of them have 5 bits below the whole number)
      const auto one = [&](size_t i) {
        return static_cast<int>(Shades::rounded(surface.shade_step[i], i)) * (i == 2 ? 2 : 1);
      };
      light.set({one(0), one(1), one(2)});
      surface.light = &light;
#endif
    }
    // where the light is the same all over it, few colors get it once and for all
    // (if it is so large that it is worth it)
    if (blended && shine == Shine::Colored && batch.bits == 4 && a->shade == b->shade &&
        a->shade == c->shade && std::abs(area) > 64) {
      shine = Shine::Ready;
      const uint32_t light_on_it = Shades::pack(shade_at(surface, Line{}), {}, 0);
      for (size_t i = 0; i < ready.size(); i++) {
        const uint32_t part = i < batch.opacities ? weight_in(batch.opacity[i]) : kFull;
        ready[i] = part << 16 | Shades::apply(batch.colors[i], light_on_it);
      }
      surface.ready = ready.data();
    }
  } else if (a->shade == b->shade && a->shade == c->shade) {
    surface.color = rgb565(a->shade[0], a->shade[1], a->shade[2]);
  } else {
    shaded = true;
    for (size_t i = 0; i < 3; i++) {
      const float most = i == 1 ? 63.0f : 31.0f;
      shade[i] = slope(to_steps(a->shade[i], most), to_steps(b->shade[i], most),
                       to_steps(c->shade[i], most));
      surface.shade_step[i] = static_cast<uint32_t>(to_fixed(shade[i].right));
    }
  }

  const auto textured_line = [&]<int kBits>(std::integral_constant<int, kBits>) -> DrawLines {
    const auto line = [&]<Shine kShine>(std::integral_constant<Shine, kShine>) -> DrawLines {
      return batch.transparent ? &Renderer::draw_textured<kBits, kShine, Holes::Cut>
                               : &Renderer::draw_textured<kBits, kShine, Holes::None>;
    };
    if constexpr (kColoredOnTextures) {
      if (shine == Shine::Colored)
        return line(std::integral_constant<Shine, Shine::Colored>{});
    }
    return shine == Shine::Gray ? line(std::integral_constant<Shine, Shine::Gray>{})
                                : line(std::integral_constant<Shine, Shine::Full>{});
  };
  DrawLines draw = shaded ? &Renderer::draw_colored<true> : &Renderer::draw_colored<false>;
  if (shine == Shine::Ready)
    draw = &Renderer::draw_textured<4, Shine::Ready, Holes::Soft>;
  else if (soft)
    draw = &Renderer::draw_textured<0, Shine::Colored, Holes::Soft>;
  else if (textured)
    draw = batch.bits == 16  ? textured_line(std::integral_constant<int, 16>{})
           : batch.bits == 8 ? textured_line(std::integral_constant<int, 8>{})
                             : textured_line(std::integral_constant<int, 4>{});

  if (blended) {
    surface.draw = draw;
    surface.blend = batch.blend;
    surface.weight = a->shade[3];
    surface.soft = soft;
    surface.is_even = !textured && !shaded;
    surface.is_shadow = is_shadow;
    if (foggy_) {
      surface.fog = clearer_.data();
      surface.fog_color = batch.blend == Blend::Mix ? fog_.color : 0; // (it takes away from light)
    }
    draw = &Renderer::draw_over;
  }

  // The edges: where each is on a line comes from its upper end alone, so two triangles that
  // share one leave no gap and do not overlap.
  const auto edge = [](const Point &from, const Point &to) {
    const float down = to.y - from.y;
    return down > 0 ? (to.x - from.x) * reciprocal(down) : 0;
  };
  const float ac = edge(*a, *c);
  const bool b_is_right = area > 0;
  const int width = config_.width;

  // On a texture that recedes only some pixels are worked out, and those between are on a straight
  // line from one to the next. Over n of them that is off by n * n * step / (4 * inverse) pixels at
  // the most, with the inverse where it is the least. So this is how much it has to be at the first
  // of 1, 2, 4... pixels to keep that to 1/8 of one.
  if (textured) {
    const float steep = std::abs(inverse.right), falls = inverse.right < 0 ? steep : 0;
    for (int log2 = 1; log2 <= kLongRun; log2++) {
      const auto n = static_cast<float>(1 << log2);
      const float enough = 2 * n * n * steep + n * falls;
      surface.enough[static_cast<size_t>(log2)] = enough;
      if (enough <= furthest)
        surface.always = log2;
    }
  }

  std::array<Line, 8> lines; // so many at a time
  size_t used = 0;
  uint16_t *pixels = strip.pixels + static_cast<ptrdiff_t>(line - strip.first) * width,
           *depths = strip.depths + static_cast<ptrdiff_t>(line - strip.first) * width;
  // above the middle corner, and below it
  for (const auto &[from, to] : {std::pair(a, b), std::pair(b, c)}) {
    const int until = to == c ? end : std::min(first_pixel(b->y), end);
    if (line >= until)
      continue;
    const float short_side = edge(*from, *to);
    const Point &left = b_is_right ? *a : *from, &right = b_is_right ? *from : *a;
    const float left_edge = b_is_right ? ac : short_side, right_edge = b_is_right ? short_side : ac;
    for (; line < until; line++, pixels += width, depths += width) {
      const float y = static_cast<float>(line) + 0.5f;
      const int x = std::max(first_pixel(left.x + (y - left.y) * left_edge), 0);
      const int count = std::min(first_pixel(right.x + (y - right.y) * right_edge), width) - x;
      if (count <= 0)
        continue;
      Line &one = lines[used++];
      one.pixel = pixels + x;
      one.depth = depths + x;
      one.right = static_cast<float>(x) + 0.5f - a->x;
      one.down = y - a->y;
      one.count = count;
      one.weight = nullptr;
      if (used == lines.size()) {
        draw(surface, lines.data(), lines.data() + used);
        used = 0;
      }
    }
  }
  if (used > 0)
    draw(surface, lines.data(), lines.data() + used);
}
