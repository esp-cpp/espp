#include "render3d.hpp"

#include <bit>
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
  float result; // to 1/8 of itself, and each step squares what it is off by
  asm("wfr %0, %1" : "=f"(result) : "a"(0x7ef311c7U - static_cast<uint32_t>(bits(v))));
  for (int step = 0; step < 3; step++)
    result += result * (1.0f - v * result);
  return result;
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
  const int whole = static_cast<int>(from);
  return whole + (from > static_cast<float>(whole) ? 1 : 0);
}

/// Keep the compiler from working out what follows before it is known to be needed.
inline void only_now([[maybe_unused]] uint32_t &v) {
#if defined(__GNUC__)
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
/// And added to it. What is more than there can be is all of it.
inline uint16_t added(uint32_t color, uint32_t below, uint32_t weight) {
  const uint32_t sum = apart(below) + ((apart(color) * weight + kHalves) >> 5 & kApart);
  const uint32_t red_blue = sum & 0x00010020, green = sum & 0x08000000; // the bit above each
  return together((sum | (red_blue - (red_blue >> 5)) | (green - (green >> 6))) & kApart);
}

/// How much red, green and blue falls on a pixel, all in one number, which goes on from pixel to
/// pixel by adding another one. Red and green are 1 to 32 with 11 bits each, of which 5 are below
/// the whole number, and blue is less by 1, so that it needs only 10.
///
/// So a step is off by up to 1/64, and over a run of 32 pixels that would be 1/2. It is right in
/// the middle of the run, and off by 1/4 at its ends. That is how far each of them has to be from
/// what would run over into the next one: from 33, and blue from 1 as well.
struct Shades {
  static constexpr int kBelow = 5, kRed = 21, kGreen = 10;
  /// @param shade 0 to 255.
  /// @param color 0 for red, 1 for green and 2 for blue.
  /// @return 1 to 32 and a part more, with 16 bits below.
  static float from(float shade, size_t color) {
    const float least = color < 2 ? 1.02f : 1.3f;
    return (least + shade * ((32.68f - least) / 255.0f)) * 65536.0f;
  }
  /// With as many bits below as there are here, to the nearest.
  static uint32_t rounded(uint32_t v) {
    return static_cast<uint32_t>(static_cast<int32_t>(v + (1U << (15 - kBelow))) >> (16 - kBelow));
  }
  /// What rounding leaves of a step.
  static uint32_t rest_of(uint32_t step) { return step - (rounded(step) << (16 - kBelow)); }
  /// Those of the first pixel of a run.
  static uint32_t pack(const std::array<uint32_t, 3> &shade, const std::array<uint32_t, 3> &rest,
                       int count) {
    const auto half = static_cast<uint32_t>(count / 2);
    return (rounded(shade[0] + rest[0] * half) << kRed) +
           (rounded(shade[1] + rest[1] * half) << kGreen) +
           rounded(shade[2] + rest[2] * half - 65536);
  }
  /// What is added for each of the others, which may be less than 0.
  static uint32_t pack_step(const std::array<uint32_t, 3> &step) {
    return (rounded(step[0]) << kRed) + (rounded(step[1]) << kGreen) + rounded(step[2]);
  }
  /// A color in that light.
  static uint16_t apply(uint32_t color, uint32_t shades) {
    const uint32_t red = (color >> 11) * (shades >> (kRed + kBelow)),
                   green = (color >> 5 & 63) * (shades >> (kGreen + kBelow) & 63),
                   blue = (color & 31) * ((shades >> kBelow & 31) + 1);
    return static_cast<uint16_t>(red >> 5 << 11 | green >> 5 << 5 | blue >> 5);
  }
};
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
  size_t first_point{0};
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
  float inverse_step{0};
  std::array<uint32_t, 3> shade_step{};
  uint32_t shades_step{0};               ///< all three in one, for a texture
  std::array<uint32_t, 3> shades_rest{}; ///< and what that lacks
  uint16_t color{0}; ///< if it is not shaded; or the one of its texture that is left out
  const uint16_t *colors{nullptr};
  const uint8_t *indices{nullptr}, *opacity{nullptr};
  uint32_t opacities{0};
  int bits{0}; ///< that an index has
  uint32_t u_mask{0}, v_mask{0};
  int log2_width{0};
  float u_step{0}, v_step{0};    ///< (where on the texture, times the inverse)
  float furthest{0}, nearest{0}; ///< the inverse at its corners
  /// How large the inverse has to be for runs of 1, 2, 4... pixels, and how long they can always
  /// be.
  std::array<float, kLongRun + 1> enough{};
  int always{0};
  /// What draws its pixels, if they are not drawn into the picture but go over what is there: see
  /// draw_over().
  DrawLine draw_line{nullptr};
  Blend blend{Blend::Cover};
  uint32_t weight{0};
  bool soft{false}; ///< whether each pixel has its own as well
};

/// The first pixel of a line.
struct Renderer::Start {
  uint16_t *pixel{nullptr}, *depth{nullptr};
  float inverse{0}, u{0}, v{0};
  uint8_t *weight{nullptr}; ///< with Holes::Soft: where to say how opaque each pixel is
  std::array<uint32_t, 3> shade{};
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

size_t Renderer::memory_needed(const Config &config) {
  const auto within = [](auto v, auto low, auto high) { return v >= low && v <= high; };
  if (!within(config.width, 1, 2048) || !within(config.height, 1, 2048) ||
      !within(config.strip_height, 1, 2048) ||
      (config.height + config.strip_height - 1) / config.strip_height > 250 ||
      !within(config.max_vertices, size_t(3), kMostVertices) ||
      !within(config.max_triangles, size_t(1), size_t(1) << 24) ||
      !within(config.max_meshes, size_t(1), kMostVertices))
    return 0;
  return config.max_vertices * sizeof(Point) + config.max_triangles * sizeof(Triangle) +
         config.max_meshes * (sizeof(Batch) + sizeof(Number)) + alignof(Batch);
}

void Renderer::set_up(std::span<std::byte> memory) {
  const size_t needed = memory_needed(config_);
  if (needed == 0 || memory.data() == nullptr || memory.size() < needed)
    return;
  void *place = memory.data();
  size_t space = memory.size();
  // what needs the most to be aligned goes first
  std::byte *at = static_cast<std::byte *>(std::align(alignof(Batch), 1, place, space));
  const auto take = [&]<typename T>(T *&items, size_t count) {
    items = reinterpret_cast<T *>(at);
    std::uninitialized_default_construct_n(items, count);
    at += count * sizeof(T);
  };
  take(batches_, config_.max_meshes);
  take(points_, config_.max_vertices);
  take(triangles_, config_.max_triangles);
  take(order_, config_.max_meshes);
  valid_ = true;
}

void Renderer::begin(const Camera &camera, const Light &light, std::span<const Lamp> lamps) {
  points_used_ = triangles_used_ = batches_used_ = covering_ = 0;
  counts_ = {};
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
}

bool Renderer::draw(const Mesh &mesh, const Frame &frame, const Material &material) {
  if (!seeing_)
    return false;
  counts_.meshes++;
  Frame at = frame.seen_from(camera_);
  const Vector center = at.to_world(mesh.center);
  const float r = mesh.radius;
  const bool in_view = center.z() + r >= nearest_ && center.z() - r <= furthest_ &&
                       (std::abs(center.x()) - slope_x_ * center.z()) * across_x_ <= r &&
                       (std::abs(center.y()) - slope_y_ * center.z()) * across_y_ <= r;
  if (!in_view)
    return false;
  const size_t vertices = mesh.vertices.size();
  const bool textured = material.texture != nullptr && material.texture->is_valid();
  Blend blend = material.blend;
  uint32_t weight = kFull;
  if (blend != Blend::Cover) {
    const float opacity = material.opacity;
    weight = opacity > 0 ? static_cast<uint32_t>(std::min(opacity, 1.0f) * kFull + 0.5f) : 0;
    if (weight == 0)
      return false;
    const bool soft = textured && material.texture->texels == nullptr &&
                      !material.texture->palette.opacity.empty();
    if (blend == Blend::Mix && weight == kFull && !soft)
      blend = Blend::Cover; // there is nothing to be seen through it
  }
  const bool colored = !textured && mesh.colors.size() >= vertices && vertices > 0;
  if (batches_used_ == config_.max_meshes || vertices > config_.max_vertices - points_used_) {
    counts_.left_out++;
    return false;
  }

  Batch &batch = batches_[batches_used_];
  batch = {.blend = blend,
           .weight = static_cast<uint8_t>(weight),
           .nearest = blend == Blend::Cover ? center.z() - r : center.z(),
           .triangles = static_cast<uint32_t>(triangles_used_)};
  if (textured) {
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
  }
  Drawing drawing{.mesh = mesh,
                  .material = material,
                  .batch = &batch,
                  .at = at,
                  .light = frame.turn_to_body(light_),
                  .textured = textured,
                  .colored = colored,
                  .width = static_cast<float>(1 << batch.log2_width),
                  .height = static_cast<float>(1 << batch.log2_height),
                  .first_point = points_used_};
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
  for (size_t i = 0; i < vertices; i++)
    points_[points_used_ + i] = project(corner(drawing, i), kFarBeside);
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
  if (batch.count == 0) { // nothing of it is to be seen
    points_used_ = drawing.first_point;
    return false;
  }
  counts_.vertices = points_used_;
  counts_.triangles += triangles;
  Number *const end = order_ + batches_used_;
  Number *place = nullptr;
  if (blend == Blend::Cover) {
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
    // and its triangles as well (it makes no difference in which order they are added)
    if (blend == Blend::Mix)
      sort_triangles(triangles_ + batch.triangles, triangles_ + triangles_used_,
                     material.two_sided);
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

Renderer::Corner Renderer::corner(const Drawing &drawing, size_t vertex) const {
  const Vertex &from = drawing.mesh.vertices[vertex];
  Corner corner{.at = drawing.at.to_world(from.position)};
  std::array<float, 3> bright{1, 1, 1}; // of red, green and blue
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

Renderer::Point Renderer::project(const Corner &from, float most_beside) const {
  Point point{.u = from.u, .v = from.v};
  for (size_t i = 0; i < 3; i++) // (a light that is not a number makes it dark)
    point.shade[i] =
        from.shade[i] >= 0 ? static_cast<uint8_t>(std::min(from.shade[i] + 0.5f, 255.0f)) : 0;
  const float z = from.at.z();
  if (!(z >= nearest_ && z <= furthest_))
    return point;
  const float inverse = reciprocal(z);
  const float x = scale_ * from.at.x() * inverse, y = scale_ * from.at.y() * inverse;
  if (std::abs(x) <= most_beside && std::abs(y) <= most_beside) {
    point.x = middle_x_ + x;
    point.y = middle_y_ + y;
    point.inverse = nearest_ * inverse;
  }
  return point;
}

void Renderer::cut(const Drawing &drawing, const std::array<Number, 3> &triangle) {
  // Each side of the view takes a piece off, and leaves at most one corner more than there was. A
  // triangle that lies along where two of them meet may get more by rounding: what does not fit is
  // nothing to be seen. (Each step below puts in up to two.)
  constexpr size_t kSides = 6, kMost = 3 + kSides + 1;
  std::array<Corner, kMost> corners, left;
  size_t count = 3;
  for (size_t i = 0; i < count; i++)
    corners[i] = corner(drawing, triangle[i]);
  // Only where a corner has no place on the screen, and not at the sides of the picture already:
  // the triangle beyond an edge may not have to be cut, and the edge has to be the same one in both
  const float beside = kFarBeside / scale_;
  const auto inside = [&](const Vector &at, size_t side) {
    switch (side) {
    case 0:
      return at.z() - nearest_;
    case 1:
      return furthest_ - at.z();
    case 2:
      return beside * at.z() - at.x();
    case 3:
      return beside * at.z() + at.x();
    case 4:
      return beside * at.z() - at.y();
    default:
      return beside * at.z() + at.y();
    }
  };
  for (size_t side = 0; side < kSides && count > 0; side++) {
    size_t kept = 0;
    for (size_t i = 0; i < count && kept + 2 <= kMost; i++) {
      const Corner &from = corners[i], &to = corners[i + 1 < count ? i + 1 : 0];
      const float a = inside(from.at, side), b = inside(to.at, side);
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
    points_[points_used_] = project(corners[i], 1.01f * kFarBeside);
    if (!(points_[points_used_++].inverse > 0))
      return; // not a number
  }
  for (size_t i = 1; i + 1 < count; i++)
    put(drawing, {static_cast<Number>(first), static_cast<Number>(first + i),
                  static_cast<Number>(first + i + 1)});
}

void Renderer::put(const Drawing &drawing, const std::array<Number, 3> &points) {
  const Point &a = points_[points[0]], &b = points_[points[1]], &c = points_[points[2]];
  // (y is down, so counter-clockwise is less than 0)
  const float area = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
  if (!(area < 0 || (area > 0 && drawing.material.two_sided)))
    return;
  const auto [top, bottom] = std::minmax({a.y, b.y, c.y});
  const auto [left, right] = std::minmax({a.x, b.x, c.x});
  const int first = std::max(first_pixel(top), 0);
  const int last = std::min(first_pixel(bottom), config_.height) - 1;
  if (first > last || first_pixel(left) >= std::min(first_pixel(right), config_.width) ||
      first_pixel(right) <= 0)
    return; // there is no middle of a pixel in it
  if (triangles_used_ == config_.max_triangles) {
    counts_.left_out++;
    return;
  }
  Batch &batch = *drawing.batch;
  Triangle &triangle = triangles_[triangles_used_++];
  triangle = {points, static_cast<uint8_t>(first / config_.strip_height),
              static_cast<uint8_t>(last / config_.strip_height)};
  batch.first = std::min(batch.first, triangle.first);
  batch.last = std::max(batch.last, triangle.last);
  batch.count++;
  counts_.triangles_drawn++;
}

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
  for (size_t i = 0; i < batches_used_; i++) {
    const Batch &batch = batches_[order_[i]];
    if (strip < batch.first || strip > batch.last)
      continue;
    const Triangle *triangle = triangles_ + batch.triangles;
    for (const Triangle *end = triangle + batch.count; triangle != end; triangle++) {
      if (triangle->first <= strip && strip <= triangle->last)
        fill(batch, *triangle, into);
    }
  }
  if (config_.swap_bytes)
    espp::swap_bytes(pixels.first(count));
  return true;
}

template <bool kShaded>
void Renderer::draw_colored(const Surface &surface, const Start &start, int count) {
  uint16_t *pixel = start.pixel, *depth = start.depth;
  float inverse = start.inverse;
  const float inverse_step = surface.inverse_step;
  uint32_t red = start.shade[0], green = start.shade[1], blue = start.shade[2];
  const auto [red_step, green_step, blue_step] = surface.shade_step;
  const uint16_t color = surface.color;
  const uint16_t *const end = depth + count;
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

namespace {
/// Pixels along a line, with a place on the texture that goes on by as much from each to the next.
struct TexturedRun {
  uint16_t *pixel{nullptr}, *depth{nullptr};
  float inverse{0};
  uint32_t shade{0};        ///< how bright, or Shades
  uint8_t *weight{nullptr}; ///< with Holes::Soft
  uint32_t u{0}, v{0}, u_step{0}, v_step{0};
};

/// Draw one, and go on to the pixel after it. (It is inlined, because at a call all the floats that
/// are in registers go to memory and back, which takes longer than a short run does.)
/// @tparam kBits How many bits a pixel of the texture has: its color, or an index of 8 or 4. Or 0
/// for an index of either, which takes longer.
/// @tparam kShine How it is lit: not at all, or all of it, or each of red, green and blue.
/// @tparam kHoles What is left out. With Holes::Soft it tells how opaque each pixel is as well.
template <int kBits, Shine kShine, Holes kHoles, typename Surface>
ESPP_RENDER3D_INLINE void draw_run(const Surface &surface, TexturedRun &run, int count) {
#if ESPP_RENDER3D_XTENSA
  if constexpr (kHoles == Holes::None) {
    constexpr bool kShaded = kShine == Shine::Gray, kColored = kShine == Shine::Colored;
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
    "extui  %[a], %[shade], 26, 6\n"                                                               \
    "extui  %[b], %[c], 11, 5\n"                                                                   \
    "mull   %[b], %[b], %[a]\n"                                                                    \
    "extui  %[a], %[shade], 15, 6\n"                                                               \
    "srli   %[b], %[b], 5\n"                                                                       \
    "slli   %[b], %[b], 11\n"                                                                      \
    "extui  %[d], %[c], 5, 6\n"                                                                    \
    "mull   %[d], %[d], %[a]\n"                                                                    \
    "extui  %[a], %[shade], 5, 5\n"                                                                \
    "srli   %[d], %[d], 5\n"                                                                       \
    "slli   %[d], %[d], 5\n"                                                                       \
    "add    %[b], %[b], %[d]\n"                                                                    \
    "extui  %[c], %[c], 0, 5\n"                                                                    \
    "addi   %[a], %[a], 1\n"                                                                       \
    "mull   %[c], %[c], %[a]\n"                                                                    \
    "srli   %[c], %[c], 5\n"                                                                       \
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
    [inverse_step] "f"(surface.inverse_step), [u_step] "r"(run.u_step << up),                      \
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
                 : [inverse_step] "f"(surface.inverse_step), [u_step] "r"(run.u_step << up),       \
                   [v_step] "f"(std::bit_cast<float>(run.v_step)), [v_mask] "r"(surface.v_mask),   \
                   [colors] "r"(surface.colors),                                                   \
                   [shade_step] "f"(std::bit_cast<float>(surface.shades_step))                     \
                   __VA_OPT__(,) __VA_ARGS__                                                       \
                 : "memory")
    if constexpr (kColored) {
      static_assert(Shades::kBelow == 5 && Shades::kRed == 21 && Shades::kGreen == 10);
      uint32_t d;
      if constexpr (kBits == 16) {
        ESPP_RENDER3D_IN_COLORS(ESPP_RENDER3D_COLOR_16);
      } else if constexpr (kBits == 8) {
        ESPP_RENDER3D_IN_COLORS(ESPP_RENDER3D_COLOR_8, [indices] "r"(surface.indices));
      } else {
        ESPP_RENDER3D_IN_COLORS(ESPP_RENDER3D_COLOR_4, [indices] "r"(surface.indices));
      }
    } else if constexpr (kBits == 16 && kShaded) {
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
        if constexpr (kHoles == Holes::Soft) {
          static_assert(kFull == 32);
          *weight = static_cast<uint8_t>(place < opacities ? (opacity[place] + 4U) >> 3 : kFull);
          is_there = *weight > 0;
        } else {
          is_there = kHoles == Holes::None || place >= opacities || opacity[place] >= 128;
        }
      }
      const uint32_t texel = colors[place];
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
        }
      }
    }
    depth++;
    pixel++;
    inverse += surface.inverse_step;
    u += u_step;
    v += v_step;
    if constexpr (kShine != Shine::Full)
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

template <int kBits, Shine kShine, Holes kHoles>
void Renderer::draw_textured(const Surface &surface, const Start &start, int left) {
  constexpr bool kColored = kShine == Shine::Colored;
  constexpr int kLongest = kColored ? kLongRunColored : kLongRun;
  TexturedRun run{.pixel = start.pixel, .depth = start.depth, .shade = start.shade[0]};
  if constexpr (kHoles == Holes::Soft)
    run.weight = start.weight;
  auto shade = start.shade;
  float inverse = start.inverse, u_over = start.u, v_over = start.v;
  float ahead = reciprocal(inverse);
  int32_t u_here = to_fixed(u_over * ahead), v_here = to_fixed(v_over * ahead);
  int log2 = kLongest;
  while (left > 0) {
    while (log2 > surface.always && inverse < surface.enough[static_cast<size_t>(log2)])
      log2--;
    // up to the first pixel of the next run, or to the last of this one
    const int longest = 1 << log2;
    const int count = std::min(left, longest), steps = left > longest ? longest : count - 1;
    const auto far_on = static_cast<float>(steps);
    const float next =
        std::clamp(inverse + surface.inverse_step * far_on, surface.furthest, surface.nearest);
    u_over += surface.u_step * far_on;
    v_over += surface.v_step * far_on;
    ahead = reciprocal(next);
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
    if constexpr (kColored) {
      run.shade = Shades::pack(shade, surface.shades_rest, count);
      for (size_t i = 0; i < 3; i++)
        shade[i] += surface.shade_step[i] * static_cast<uint32_t>(count);
    }
    draw_run<kBits, kShine, kHoles>(surface, run, count);
    inverse = next;
    u_here = u_there;
    v_here = v_there;
    left -= count;
    log2 = std::min(log2 + 1, kLongest);
  }
}

namespace {
/// Pixels that go over those that are in the picture, where their depth is another one.
struct Over {
  uint16_t *to;
  const uint16_t *before;          ///< the depths in the picture
  const uint16_t *colors, *depths; ///< and what is to be put there
  const uint8_t *weights;          ///< how opaque each pixel is, or none
};
template <Blend kBlend, bool kSoft>
ESPP_RENDER3D_NOINLINE void put_over(const Over &over, int count, uint32_t weight) {
  auto [to, before, colors, depths, weights] = over;
  for (; count > 0; count--) {
    if (*depths++ != *before++ + 1) { // (see draw_over())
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
} // namespace

/// Pixels of something that can be seen through. They are drawn as those of anything else, a few at
/// a time, but not into the picture: next to it, over a copy of the depths. Where the depth is
/// another one then, a pixel of it is to be seen, and goes over the one in the picture.
///
/// In that copy all is nearer by the least that there is. So something that is drawn once more, to
/// make it brighter, does not come out in front of itself here and there, by how its depths are
/// rounded.
void Renderer::draw_over(const Surface &surface, const Start &first, int count) {
  constexpr int kMost = 64;
  std::array<uint16_t, kMost> colors, depths;
  std::array<uint8_t, kMost> weights;
  Start start = first;
  const bool is_mixed = surface.blend == Blend::Mix;
  const auto put = surface.soft
                       ? (is_mixed ? &put_over<Blend::Mix, true> : &put_over<Blend::Add, true>)
                       : (is_mixed ? &put_over<Blend::Mix, false> : &put_over<Blend::Add, false>);
  while (true) {
    const int some = std::min(count, kMost);
    std::transform(start.depth, start.depth + some, depths.begin(),
                   [](uint16_t depth) { return static_cast<uint16_t>(depth + 1); });
    Start aside = start;
    aside.pixel = colors.data();
    aside.depth = depths.data();
    aside.weight = weights.data();
    surface.draw_line(surface, aside, some);
    put({start.pixel, start.depth, colors.data(), depths.data(), weights.data()}, some,
        surface.weight);
    count -= some;
    if (count == 0)
      return;
    const auto far_on = static_cast<float>(some);
    start.pixel += some;
    start.depth += some;
    start.inverse = std::clamp(start.inverse + surface.inverse_step * far_on, surface.furthest,
                               surface.nearest);
    start.u += surface.u_step * far_on;
    start.v += surface.v_step * far_on;
    for (size_t i = 0; i < 3; i++)
      start.shade[i] += surface.shade_step[i] * static_cast<uint32_t>(some);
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
  const float area = abx * acy - acx * aby;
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
    const float per_length = 1 / (acx * acx + acy * acy);
    c_right = acx * per_length;
    c_down = acy * per_length;
  }
  struct Slope {
    float at, right, down;
    float operator()(float x, float y) const { return at + x * right + y * down; }
  };
  const auto slope = [&](float at_a, float at_b, float at_c) {
    const float ab = at_b - at_a, ac = at_c - at_a;
    return Slope{at_a, ab * b_right + ac * c_right, ab * b_down + ac * c_down};
  };
  const Slope inverse = slope(a->inverse, b->inverse, c->inverse);
  const auto [furthest, nearest] = std::minmax({a->inverse, b->inverse, c->inverse});

  const bool textured = batch.bits > 0, blended = batch.blend != Blend::Cover;
  // (then each color of a palette can be more or less opaque)
  const bool soft = blended && batch.transparent && batch.bits < 16;
  Surface surface{.inverse_step = inverse.right, .furthest = furthest, .nearest = nearest};
  Slope u{}, v{};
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
    u = slope(part(a->u, u0, kU) * a->inverse, part(b->u, u0, kU) * b->inverse,
              part(c->u, u0, kU) * c->inverse);
    v = slope(part(a->v, v0, kV) * a->inverse, part(b->v, v0, kV) * b->inverse,
              part(c->v, v0, kV) * c->inverse);
  }

  // how bright, or the color
  std::array<Slope, 3> shade{};
  bool shaded = false;
  size_t shades = 0; // how many of them there are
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
    shades = shine == Shine::Colored ? 3 : shine == Shine::Gray ? 1 : 0;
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
        surface.shades_rest[i] = Shades::rest_of(surface.shade_step[i]);
    }
  } else if (a->shade == b->shade && a->shade == c->shade) {
    surface.color = rgb565(a->shade[0], a->shade[1], a->shade[2]);
  } else {
    shaded = true;
    shades = 3;
    for (size_t i = 0; i < 3; i++) {
      const float most = i == 1 ? 63.0f : 31.0f;
      shade[i] = slope(to_steps(a->shade[i], most), to_steps(b->shade[i], most),
                       to_steps(c->shade[i], most));
      surface.shade_step[i] = static_cast<uint32_t>(to_fixed(shade[i].right));
    }
  }

  const auto textured_line = [&]<int kBits>(std::integral_constant<int, kBits>) -> DrawLine {
    const auto line = [&]<Shine kShine>(std::integral_constant<Shine, kShine>) -> DrawLine {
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
  DrawLine draw_line = shaded ? &Renderer::draw_colored<true> : &Renderer::draw_colored<false>;
  if (soft)
    draw_line = &Renderer::draw_textured<0, Shine::Colored, Holes::Soft>;
  else if (textured)
    draw_line = batch.bits == 16  ? textured_line(std::integral_constant<int, 16>{})
                : batch.bits == 8 ? textured_line(std::integral_constant<int, 8>{})
                                  : textured_line(std::integral_constant<int, 4>{});

  if (blended) {
    surface.draw_line = draw_line;
    surface.blend = batch.blend;
    surface.weight = batch.weight;
    surface.soft = soft;
    draw_line = &Renderer::draw_over;
  }

  // The edges: where each is on a line comes from its upper end alone, so two triangles that
  // share one leave no gap and do not overlap.
  const auto edge = [](const Point &from, const Point &to) {
    const float down = to.y - from.y;
    return down > 0 ? (to.x - from.x) * reciprocal(down) : 0;
  };
  const float ac = edge(*a, *c), ab = edge(*a, *b), bc = edge(*b, *c);
  const auto x_at = [](const Point &from, float per_line, float y) {
    return from.x + (y - from.y) * per_line;
  };
  const bool b_is_right = area > 0;
  const int width = config_.width;

  // On a texture that recedes only some pixels are worked out, and those between are on a straight
  // line from one to the next. Over n of them that is off by n * n * step / (4 * inverse) pixels at
  // the most, with the inverse where it is the least. So this is how much it has to be at the first
  // of 1, 2, 4... pixels to keep that to 1/8 of one.
  if (textured) {
    surface.u_step = u.right;
    surface.v_step = v.right;
    const float steep = std::abs(inverse.right), falls = inverse.right < 0 ? steep : 0;
    for (int log2 = 1; log2 <= kLongRun; log2++) {
      const auto n = static_cast<float>(1 << log2);
      const float enough = 2 * n * n * steep + n * falls;
      surface.enough[static_cast<size_t>(log2)] = enough;
      if (enough <= furthest)
        surface.always = log2;
    }
  }

  for (; line < end; line++) {
    const float y = static_cast<float>(line) + 0.5f;
    const float long_side = x_at(*a, ac, y);
    const float short_side = y < b->y ? x_at(*a, ab, y) : x_at(*b, bc, y);
    const int x = std::max(first_pixel(b_is_right ? long_side : short_side), 0);
    const int count = std::min(first_pixel(b_is_right ? short_side : long_side), width) - x;
    if (count <= 0)
      continue;
    const size_t place = static_cast<size_t>(line - strip.first) * static_cast<size_t>(width) +
                         static_cast<size_t>(x);
    const float right = static_cast<float>(x) + 0.5f - a->x, down = y - a->y;
    Start start{.pixel = strip.pixels + place,
                .depth = strip.depths + place,
                .inverse = std::clamp(inverse(right, down), furthest, nearest)};
    if (textured) {
      start.u = u(right, down);
      start.v = v(right, down);
    }
    if (shades > 0)
      start.shade[0] = static_cast<uint32_t>(to_fixed(shade[0](right, down)));
    if (shades > 1) {
      start.shade[1] = static_cast<uint32_t>(to_fixed(shade[1](right, down)));
      start.shade[2] = static_cast<uint32_t>(to_fixed(shade[2](right, down)));
    }
    draw_line(surface, start, count);
  }
}
