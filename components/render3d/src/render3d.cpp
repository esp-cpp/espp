#include "render3d.hpp"

#include <bit>
#include <cstring>
#include <limits>

using namespace espp::render3d;

namespace {
/// How many bits of a texture's coordinates are below its pixels.
constexpr int kFraction = 10;
/// The most of a texture that a triangle can have on it, in either direction, as whole number of
/// those: more would not fit into 31 bits.
constexpr float kMostFixed = 1073741824.0f; // 2^30
/// The most pixels from one that is worked out exactly on a texture to the next, 2 to this power.
constexpr int kLongRun = 4;
/// Where a corner is further from the middle than this, its triangles are cut: pixels.
constexpr float kFarBeside = 4096;
/// The bits of a depth below what is kept of it: 4 bits for the power of two and 12 below that,
/// so it is known to 1/4096 of itself however far away it is.
constexpr int kDepthShift = 11;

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
  asm("wfr %0, %1" : "=f"(result) : "a"(0x7ef311c7 - bits(v)));
  for (int step = 0; step < 3; step++)
    result += result * (1.0f - v * result);
  return result;
#else
  return 1.0f / v;
#endif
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
#if defined(__GNUC__)
using TwoPixels = uint32_t __attribute__((may_alias));
#else
using TwoPixels = uint32_t;
#endif
void swap_pixels(uint16_t *pixels, size_t count) {
  const auto swap = [](uint16_t v) { return static_cast<uint16_t>(v << 8 | v >> 8); };
  if (count > 0 && reinterpret_cast<uintptr_t>(pixels) % sizeof(TwoPixels) != 0) {
    *pixels = swap(*pixels);
    pixels++;
    count--;
  }
  // (memcpy() would be called for each two of them)
  auto *two = reinterpret_cast<TwoPixels *>(pixels);
  for (const TwoPixels *end = two + count / 2; two != end; two++)
    *two = ((*two & 0x00ff00ffU) << 8) | ((*two >> 8) & 0x00ff00ffU);
  if (count % 2 != 0)
    pixels[count - 1] = swap(pixels[count - 1]);
}

/// A color channel, 0 to 255, or how bright, as what draw_run() counts in: 0 to `most` with 16 bits
/// below. A little off either end, for what the steps along a line round by.
inline float to_steps(float shade, float most) {
  return (0.02f + shade * ((most + 0.96f) / 255.0f)) * 65536.0f;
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
  size_t first_point{0};
};

/// Where render() draws.
struct Renderer::Strip {
  int first{0}, end{0}; ///< its lines
  uint16_t *pixels{nullptr}, *depths{nullptr};
};

/// A run of pixels along a line, at its first one, and what changes from each to the next.
struct Renderer::Run {
  uint16_t *pixel{nullptr}, *depth{nullptr};
  float inverse{0}, inverse_step{0};
  int32_t low{0};
  const uint16_t *texels{nullptr};
  uint32_t u_mask{0}, v_mask{0};
  uint32_t u{0}, v{0}, u_step{0}, v_step{0};
  std::array<uint32_t, 3> shade{}, shade_step{};
  uint16_t color{0}; ///< if it is not shaded; or the one that is left out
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
      !within(config.max_vertices, size_t(3), size_t(65536)) ||
      !within(config.max_triangles, size_t(1), size_t(1) << 24) ||
      !within(config.max_meshes, size_t(1), size_t(65536)))
    return 0;
  return config.max_vertices * sizeof(Point) + config.max_triangles * sizeof(Triangle) +
         config.max_meshes * (sizeof(Batch) + sizeof(uint16_t)) + alignof(Batch);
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

void Renderer::begin(const Camera &camera, const Light &light) {
  points_used_ = triangles_used_ = batches_used_ = 0;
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
  // the most that a depth can be, twice what is at the nearest, is 65535
  low_ = std::bit_cast<int32_t>(2 / nearest_) - (65535 << kDepthShift);
  light_ = light.direction.normalized();
  ambient_ = std::clamp(light.ambient, 0.0f, 1.0f);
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
  const bool colored = !textured && mesh.colors.size() >= vertices && vertices > 0;
  if (batches_used_ == config_.max_meshes || vertices > config_.max_vertices - points_used_) {
    counts_.left_out++;
    return false;
  }

  Batch &batch = batches_[batches_used_];
  batch = {.look = textured ? Look::Textured : Look::Colored,
           .nearest = center.z() - r,
           .triangles = static_cast<uint32_t>(triangles_used_)};
  if (textured)
    batch.texture = *material.texture;
  const Drawing drawing{.mesh = mesh,
                        .material = material,
                        .batch = &batch,
                        .at = at,
                        .light = frame.turn_to_body(light_),
                        .textured = textured,
                        .colored = colored,
                        .width = static_cast<float>(batch.texture.width()),
                        .height = static_cast<float>(batch.texture.height()),
                        .first_point = points_used_};
  for (size_t i = 0; i < vertices; i++)
    points_[points_used_ + i] = project(corner(drawing, i), kFarBeside);
  points_used_ += vertices;

  for (size_t i = 0; i + 2 < mesh.triangles.size(); i += 3) {
    const std::array<uint16_t, 3> of{mesh.triangles[i], mesh.triangles[i + 1],
                                     mesh.triangles[i + 2]};
    if (of[0] >= vertices || of[1] >= vertices || of[2] >= vertices)
      continue;
    counts_.triangles++;
    const auto known = [&](uint16_t p) { return points_[drawing.first_point + p].inverse > 0; };
    if (known(of[0]) && known(of[1]) && known(of[2])) {
      put(drawing, {static_cast<uint16_t>(drawing.first_point + of[0]),
                    static_cast<uint16_t>(drawing.first_point + of[1]),
                    static_cast<uint16_t>(drawing.first_point + of[2])});
    } else {
      cut(drawing, of);
    }
  }
  counts_.vertices = points_used_;
  if (batch.count == 0) { // nothing of it is to be seen
    points_used_ = drawing.first_point;
    return false;
  }
  // the nearest first, so that most of what is hidden is not drawn before
  size_t place = batches_used_;
  for (; place > 0 && batches_[order_[place - 1]].nearest > batch.nearest; place--)
    order_[place] = order_[place - 1];
  order_[place] = static_cast<uint16_t>(batches_used_++);
  counts_.meshes_drawn++;
  return true;
}

Renderer::Corner Renderer::corner(const Drawing &drawing, size_t vertex) const {
  const Vertex &from = drawing.mesh.vertices[vertex];
  Corner corner{.at = drawing.at.to_world(from.position)};
  float bright = 1;
  if (drawing.material.lit)
    bright = ambient_ + (1 - ambient_) * std::clamp(from.normal.dot(drawing.light), 0.0f, 1.0f);
  if (drawing.textured) {
    corner.u = from.u * drawing.width;
    corner.v = from.v * drawing.height;
    corner.shade[0] = 255 * bright;
  } else {
    const uint16_t color = drawing.colored ? drawing.mesh.colors[vertex] : drawing.material.color;
    corner.shade = {static_cast<float>(color >> 11) * (255.0f / 31) * bright,
                    static_cast<float>((color >> 5) & 63) * (255.0f / 63) * bright,
                    static_cast<float>(color & 31) * (255.0f / 31) * bright};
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
    point.inverse = inverse;
  }
  return point;
}

void Renderer::cut(const Drawing &drawing, const std::array<uint16_t, 3> &triangle) {
  // each side of the view takes a piece off, and leaves at most one corner more than there was
  constexpr size_t kSides = 6, kMost = 3 + kSides;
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
    for (size_t i = 0; i < count; i++) {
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
    put(drawing, {static_cast<uint16_t>(first), static_cast<uint16_t>(first + i),
                  static_cast<uint16_t>(first + i + 1)});
}

void Renderer::put(const Drawing &drawing, const std::array<uint16_t, 3> &points) {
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
    swap_pixels(pixels.data(), count);
  return true;
}

template <bool kTextured, bool kShaded, bool kTransparent>
void Renderer::draw_run(const Run &start, int count) {
  uint16_t *pixel = start.pixel, *depth = start.depth;
  float inverse = start.inverse;
  const float inverse_step = start.inverse_step;
  const int32_t low = start.low;
  const uint16_t *texels = start.texels;
  const uint32_t u_mask = start.u_mask, v_mask = start.v_mask;
  uint32_t u = start.u, v = start.v;
  const uint32_t u_step = start.u_step, v_step = start.v_step;
  uint32_t red = start.shade[0], green = start.shade[1], blue = start.shade[2];
  const uint32_t red_step = start.shade_step[0], green_step = start.shade_step[1],
                 blue_step = start.shade_step[2];
  const uint16_t color = start.color;
  const uint16_t *const end = depth + count;
  do {
    const auto far_off =
        static_cast<uint16_t>(static_cast<uint32_t>(bits(inverse) - low) >> kDepthShift);
    if (far_off > *depth) {
      if constexpr (kTextured) {
        only_now(u);
        const uint32_t texel = texels[((v >> kFraction) & v_mask) | ((u >> kFraction) & u_mask)];
        if (!kTransparent || texel != color) {
          *depth = far_off;
          if constexpr (kShaded) { // each channel times how bright, 1 to 32
            const uint32_t apart = (texel | texel << 16) & 0x07e0f81fU;
            const uint32_t lit = ((apart * (red >> 16)) >> 5) & 0x07e0f81fU;
            *pixel = static_cast<uint16_t>(lit | lit >> 16);
          } else {
            *pixel = static_cast<uint16_t>(texel);
          }
        }
      } else {
        *depth = far_off;
        if constexpr (kShaded) {
          only_now(red);
          *pixel = static_cast<uint16_t>((red >> 16) << 11 | (green >> 16) << 5 | blue >> 16);
        } else {
          *pixel = color;
        }
      }
    }
    depth++;
    pixel++;
    inverse += inverse_step;
    if constexpr (kTextured) {
      u += u_step;
      v += v_step;
    }
    if constexpr (kShaded) {
      red += red_step;
      if constexpr (!kTextured) {
        green += green_step;
        blue += blue_step;
      }
    }
  } while (depth != end);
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
  // (one so thin that this is only rounding is the same all over)
  const bool thin = std::abs(area) <= 1e-4f * (std::abs(abx * acy) + std::abs(acx * aby));
  const float per_area = thin ? 0 : reciprocal(area);
  struct Slope {
    float at, right, down;
    float operator()(float x, float y) const { return at + x * right + y * down; }
  };
  const auto slope = [&](float at_a, float at_b, float at_c) {
    const float ab = at_b - at_a, ac = at_c - at_a;
    return Slope{at_a, (ab * acy - ac * aby) * per_area, (ac * abx - ab * acx) * per_area};
  };
  const Slope inverse = slope(a->inverse, b->inverse, c->inverse);
  const auto [furthest, nearest] = std::minmax({a->inverse, b->inverse, c->inverse});

  const bool textured = batch.look == Look::Textured;
  Run run{.inverse_step = inverse.right, .low = low_};
  Slope u{}, v{};
  if (textured) {
    const Texture &texture = batch.texture;
    run.texels = texture.texels;
    run.u_mask = (1U << texture.log2_width) - 1;
    run.v_mask = ((1U << texture.log2_height) - 1) << texture.log2_width;
    if (texture.transparent)
      run.color = *texture.transparent;
    // whole textures further on it is the same, so begin near 0
    const auto from = [](float low, int log2) {
      const auto size = static_cast<float>(1 << log2);
      return std::floor(low / size) * size;
    };
    const float u0 = from(std::min({a->u, b->u, c->u}), texture.log2_width);
    const float v0 = from(std::min({a->v, b->v, c->v}), texture.log2_height);
    constexpr auto kU = static_cast<float>(1 << kFraction);
    const float kV = static_cast<float>(1 << (kFraction + texture.log2_width));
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
  if (textured) {
    shaded = a->shade[0] != 255 || b->shade[0] != 255 || c->shade[0] != 255;
    if (shaded) {
      shade[0] = slope(65536 + to_steps(a->shade[0], 31), 65536 + to_steps(b->shade[0], 31),
                       65536 + to_steps(c->shade[0], 31));
      run.shade_step[0] = static_cast<uint32_t>(to_fixed(shade[0].right));
    }
  } else if (a->shade == b->shade && a->shade == c->shade) {
    run.color = rgb565(a->shade[0], a->shade[1], a->shade[2]);
  } else {
    shaded = true;
    for (size_t i = 0; i < 3; i++) {
      const float most = i == 1 ? 63.0f : 31.0f;
      shade[i] = slope(to_steps(a->shade[i], most), to_steps(b->shade[i], most),
                       to_steps(c->shade[i], most));
      run.shade_step[i] = static_cast<uint32_t>(to_fixed(shade[i].right));
    }
  }

  const bool transparent = textured && batch.texture.transparent.has_value();
  void (*const draw_pixels)(const Run &, int) =
      textured ? (transparent ? (shaded ? &Renderer::draw_run<true, true, true>
                                        : &Renderer::draw_run<true, false, true>)
                              : (shaded ? &Renderer::draw_run<true, true, false>
                                        : &Renderer::draw_run<true, false, false>))
               : (shaded ? &Renderer::draw_run<false, true, false>
                         : &Renderer::draw_run<false, false, false>);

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
  for (; line < end; line++) {
    const float y = static_cast<float>(line) + 0.5f;
    const float long_side = x_at(*a, ac, y);
    const float short_side = y < b->y ? x_at(*a, ab, y) : x_at(*b, bc, y);
    const int x = std::max(first_pixel(b_is_right ? long_side : short_side), 0);
    int left = std::min(first_pixel(b_is_right ? short_side : long_side), width) - x;
    if (left <= 0)
      continue;
    const size_t place = static_cast<size_t>(line - strip.first) * static_cast<size_t>(width) +
                         static_cast<size_t>(x);
    run.pixel = strip.pixels + place;
    run.depth = strip.depths + place;
    const float right = static_cast<float>(x) + 0.5f - a->x, down = y - a->y;
    run.inverse = std::clamp(inverse(right, down), furthest, nearest);
    if (shaded) {
      for (size_t i = 0; i < (textured ? 1 : 3); i++)
        run.shade[i] = static_cast<uint32_t>(to_fixed(shade[i](right, down)));
    }
    if (!textured) {
      draw_pixels(run, left);
      continue;
    }
    // On a texture that recedes only some pixels are worked out, and those between are on a
    // straight line from one to the next. Over n of them that is off by n * n * step / (4 *
    // inverse) pixels at the most, so there are as many as keep it to 1/4 of one: mostly 16.
    const float steep = std::abs(inverse.right);
    float u_over = u(right, down), v_over = v(right, down);
    float ahead = reciprocal(run.inverse);
    int32_t u_here = to_fixed(u_over * ahead), v_here = to_fixed(v_over * ahead);
    while (left > 0) {
      int log2 = kLongRun;
      const float flat = std::min(run.inverse, run.inverse + 16 * inverse.right);
      for (float over = 256 * steep; log2 > 0 && !(over <= flat); over /= 4)
        log2--;
      // up to the first pixel of the next run, or to the last of this one
      const int longest = 1 << log2;
      const int count = std::min(left, longest), steps = left > longest ? longest : count - 1;
      const auto far_on = static_cast<float>(steps);
      const float next = std::clamp(run.inverse + inverse.right * far_on, furthest, nearest);
      u_over += u.right * far_on;
      v_over += v.right * far_on;
      ahead = reciprocal(next);
      const int32_t u_there = to_fixed(u_over * ahead), v_there = to_fixed(v_over * ahead);
      const auto step = [&](int32_t from, int32_t to) {
        const int32_t way =
            static_cast<int32_t>(static_cast<uint32_t>(to) - static_cast<uint32_t>(from));
        return static_cast<uint32_t>(steps == longest ? way >> log2
                                                      : (steps > 0 ? way / steps : 0));
      };
      run.u = static_cast<uint32_t>(u_here);
      run.v = static_cast<uint32_t>(v_here);
      run.u_step = step(u_here, u_there);
      run.v_step = step(v_here, v_there);
      draw_pixels(run, count);
      run.pixel += count;
      run.depth += count;
      run.inverse = next;
      run.shade[0] += run.shade_step[0] * static_cast<uint32_t>(count);
      u_here = u_there;
      v_here = v_there;
      left -= count;
    }
  }
}
