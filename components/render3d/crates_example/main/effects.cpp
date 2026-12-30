#include "effects.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <span>
#include <tuple>

using namespace crates;
namespace render3d = espp::render3d;

namespace {
constexpr float kSlowestHit = 1.2f; // that is seen, m/s
constexpr uint16_t kDust = render3d::rgb565(225, 210, 185);
constexpr uint16_t gray(int of_15) {
  const auto part = static_cast<uint8_t>(of_15 * 17);
  return render3d::rgb565(part, part, part);
}

/// Something round and soft in 64 x 64 pixels, two in a byte: how much of it there is, 0 to 15. It
/// is the glow round a ball if these are colors, and a puff of dust if they say how opaque it is.
constexpr int kSoftSize = 64;
constexpr auto kSoft = [] {
  std::array<uint8_t, kSoftSize * kSoftSize / 2> soft{};
  // (in halves of a pixel. It goes on beyond the rim, but is less than 1 there)
  constexpr int kMiddle = kSoftSize - 1, kNothing = kMiddle * kMiddle * 1348 / 1000;
  for (int y = 0; y < kSoftSize; y++) {
    for (int x = 0; x < kSoftSize; x++) {
      const int right = 2 * x - kMiddle, down = 2 * y - kMiddle;
      const int left = (kNothing - right * right - down * down) / 64, all = kNothing / 64;
      // the most in the middle
      const int much = left > 0 ? 15 * left * left / (all * all) : 0;
      uint8_t &two = soft[static_cast<size_t>((y * kSoftSize + x) / 2)];
      two = static_cast<uint8_t>(two | much << (x % 2 == 0 ? 4 : 0));
    }
  }
  return soft;
}();
constexpr auto kGrays = [] {
  std::array<uint16_t, 16> grays{};
  for (int i = 0; i < 16; i++)
    grays[static_cast<size_t>(i)] = gray(i);
  return grays;
}();
constexpr auto kWhites = [] {
  std::array<uint16_t, 16> whites{};
  whites.fill(0xffff);
  return whites;
}();
constexpr auto kOpacities = [] {
  std::array<uint8_t, 16> opacities{};
  for (int i = 0; i < 16; i++)
    opacities[static_cast<size_t>(i)] = static_cast<uint8_t>(i * 17);
  return opacities;
}();
constexpr render3d::Texture kGlowTexture{.log2_width = 6,
                                         .log2_height = 6,
                                         .indices = kSoft.data(),
                                         .bits = 4,
                                         .palette = {.colors = kGrays}},
    kDustTexture{.log2_width = 6,
                 .log2_height = 6,
                 .indices = kSoft.data(),
                 .bits = 4,
                 .palette = {.colors = kWhites, .opacity = kOpacities}};
} // namespace

void crates::add_side(render3d::Shape &shape, const Vector &half, size_t axis, float side) {
  constexpr int kPieces = 6;
  const size_t across = (axis + 1) % 3, up = (axis + 2) % 3;
  const auto first = static_cast<uint16_t>(shape.vertices.size());
  for (int j = 0; j <= kPieces; j++) {
    for (int i = 0; i <= kPieces; i++) {
      const float a = static_cast<float>(i) / kPieces, b = static_cast<float>(j) / kPieces;
      // (on the sides along x it is y that goes across, and the bricks are to lie on each other)
      render3d::Vertex vertex{.u = 3 * (axis == 0 ? b : a), .v = 3 * (1 - (axis == 0 ? a : b))};
      vertex.position[axis] = side * half[axis];
      vertex.position[across] = (2 * a - 1) * half[across];
      vertex.position[up] = (2 * b - 1) * half[up];
      vertex.position = vertex.position + Vector(0, half.y(), 0);
      vertex.normal[axis] = -side;
      shape.vertices.push_back(vertex);
    }
  }
  for (int j = 0; j < kPieces; j++) {
    for (int i = 0; i < kPieces; i++) {
      const auto a = static_cast<uint16_t>(first + j * (kPieces + 1) + i),
                 c = static_cast<uint16_t>(a + kPieces + 1);
      const auto b = static_cast<uint16_t>(a + 1), d = static_cast<uint16_t>(c + 1);
      // counter-clockwise from inside
      if (side < 0)
        shape.triangles.insert(shape.triangles.end(), {a, b, d, a, d, c});
      else
        shape.triangles.insert(shape.triangles.end(), {a, d, b, a, c, d});
    }
  }
}

render3d::Shape crates::disc_toward(const Vector &to_light, float radius) {
  constexpr int kCorners = 16;
  const Vector aside = to_light.cross(Vector::unit_x()).normalized(),
               beside = to_light.cross(aside);
  render3d::Shape disc;
  for (int corner = 0; corner < kCorners; corner++) {
    const float turn = 2 * std::numbers::pi_v<float> * static_cast<float>(corner) / kCorners;
    disc.vertices.push_back(
        {.position = (aside * std::cos(turn) + beside * std::sin(turn)) * radius,
         .normal = to_light});
    if (corner >= 2)
      disc.triangles.insert(disc.triangles.end(), {uint16_t(0), static_cast<uint16_t>(corner - 1),
                                                   static_cast<uint16_t>(corner)});
  }
  return disc;
}

void crates::draw_glow(render3d::Renderer &renderer, const Vector &position, float radius,
                       uint16_t color) {
  const render3d::Sprite glow{
      .position = position, .width = 4.48f * radius, .height = 4.48f * radius, .color = color};
  renderer.draw_sprites(
      {&glow, 1},
      {.texture = &kGlowTexture, .lit = false, .blend = render3d::Blend::Add, .opacity = 0.5f});
}

void Bits::draw(render3d::Renderer &renderer) const {
  std::array<render3d::Sprite, std::tuple_size_v<decltype(bits_)>> sprites;
  size_t count = 0;
  for (const Bit &bit : bits_) {
    if (!bit.is_there())
      continue;
    const float share = bit.age / bit.life;
    render3d::Sprite &sprite = sprites[count++];
    sprite = {.position = bit.position, .color = bit.color};
    if (sparks_) { // a line, as long as it flies in a moment
      sprite.along = bit.velocity;
      sprite.width = bit.size;
      sprite.height = bit.size + 0.03f * bit.velocity.magnitude();
      sprite.opacity = 1 - share * share;
    } else { // a puff of dust gets larger and thinner
      sprite.width = sprite.height = bit.size * (1 + 2 * share);
      sprite.opacity = 0.7f * (1 - share);
    }
  }
  const std::span<const render3d::Sprite> all(sprites.data(), count);
  if (sparks_)
    renderer.draw_sprites(all, {.lit = false, .blend = render3d::Blend::Add});
  else
    renderer.draw_sprites(all, {.texture = &kDustTexture, .blend = render3d::Blend::Mix});
}

float Bits::any(float low, float high) {
  last_number_ = last_number_ * 1664525U + 1013904223U;
  return low + (high - low) * static_cast<float>(last_number_ >> 8) / 16777216.0f;
}

void Bits::scatter(const World::Hit &hit, uint16_t color) {
  if (hit.speed < kSlowestHit)
    return;
  // away from what is larger, which is the first one
  const float force = std::min(hit.speed, 6.0f);
  const int count = static_cast<int>(sparks_ ? 3 + 3 * force : 1 + force);
  for (int i = 0; i < count; i++) {
    const Vector way(any(-1, 1), any(-1, 1), any(-1, 1));
    Bit &bit = bits_[next_];
    next_ = (next_ + 1) % bits_.size();
    if (sparks_)
      bit = {.position = hit.place,
             .velocity = (way + hit.normal * 0.8f) * (0.4f * force),
             .age = 0,
             .life = any(0.25f, 0.7f),
             .size = 0.015f,
             .color = color};
    else
      bit = {.position = hit.place + way * 0.06f,
             .velocity = (way + hit.normal * 0.5f) * (0.08f * force),
             .age = 0,
             .life = any(0.5f, 0.9f),
             .size = any(0.1f, 0.2f),
             .color = kDust};
  }
}

void Bits::move(float seconds, const Vector &gravity) {
  for (Bit &bit : bits_) {
    if (!bit.is_there())
      continue;
    bit.age += seconds;
    if (sparks_)
      bit.velocity = bit.velocity + gravity * (0.6f * seconds);
    else // dust floats, and soon stays where it is
      bit.velocity = bit.velocity * (1 / (1 + 3 * seconds));
    bit.position = bit.position + bit.velocity * seconds;
  }
}

void Bits::set_sparks(bool sparks) {
  if (sparks != sparks_)
    clear(); // sparks do not become dust
  sparks_ = sparks;
}
