#include "room.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

using namespace crates;
namespace render3d = espp::render3d;

namespace {
/// Half its size, m. The picture is as wide as high as this is.
const Vector kHalf(1.6f, 1.2f, 1.2f);
constexpr size_t kWalls = 6;
constexpr float kThroughTheRoom = 6; // is further than from the camera to its back wall, m
constexpr float kFinger = 0.06f;     // how far beside something a finger may be, m
const Vector kToLight = Vector(0.3f, 0.9f, 0.5f).normalized(); // from behind the one who looks
constexpr float kSlowestHit = 1.2f;                            // that is seen, m/s

float half_of_thinnest(const Body &body) {
  if (const auto *ball = std::get_if<espp::collision::Ball3<float>>(&body.shape))
    return ball->radius;
  const auto &box = std::get<espp::collision::Box3<float>>(body.shape);
  return std::min({box.half.x(), box.half.y(), box.half.z()}) + box.radius;
}

/// Textures of 32 x 32 pixels, made when they are compiled.
constexpr int kSize = 32;
using Texels = std::array<uint16_t, kSize * kSize>;
constexpr uint16_t color(int red, int green, int blue) {
  const auto fit = [](int v) { return static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v)); };
  return render3d::rgb565(fit(red), fit(green), fit(blue));
}
template <typename F> constexpr Texels painted(const F &color_at) {
  Texels texels{};
  for (int y = 0; y < kSize; y++) {
    for (int x = 0; x < kSize; x++)
      texels[static_cast<size_t>(y * kSize + x)] = color_at(x, y);
  }
  return texels;
}
constexpr Texels kWood = painted([](int x, int y) {
  const bool rim = x < 3 || x > 28 || y < 3 || y > 28, brace = x - y < 3 && y - x < 3;
  const bool gap = !rim && !brace && y % 6 == 0;
  const int shade = (gap ? 82 : (rim ? 215 : (brace ? 200 : 165))) + (x * 7 + y * 13) % 11 * 2;
  return color(shade, shade * 72 / 100, shade * 42 / 100);
});
constexpr Texels kBricks = painted([](int x, int y) {
  const int row = y / 8, along = (x + row % 2 * 8) % 16;
  const int shade = 88 + (x * 31 + row * 57 + y * 3) % 17;
  return y % 8 == 0 || along == 0 ? color(70, 70, 74)
                                  : color(shade * 105 / 100, shade * 80 / 100, shade * 75 / 100);
});
constexpr Texels kTiles = painted([](int x, int y) {
  const int shade = ((x < 16) == (y < 16) ? 95 : 140) + (x * 5 + y * 11) % 7;
  return x % 16 == 0 || y % 16 == 0 ? color(60, 62, 66)
                                    : color(shade * 92 / 100, shade, shade * 108 / 100);
});
constexpr render3d::Texture kWoodTexture{kWood.data(), 5, 5}, kBrickTexture{kBricks.data(), 5, 5},
    kTileTexture{kTiles.data(), 5, 5};
constexpr std::array<uint16_t, Room::kBalls> kColors{color(230, 70, 60), color(70, 160, 230),
                                                     color(240, 190, 50), color(110, 200, 100)};
/// What light they give when they glow, which is stronger than they look.
constexpr std::array<uint16_t, Room::kBalls> kGlows{color(255, 60, 40), color(40, 120, 255),
                                                    color(255, 190, 40), color(60, 255, 80)};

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
    grays[static_cast<size_t>(i)] = color(i * 17, i * 17, i * 17);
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

/// One side of the room, seen from inside, of small squares.
/// @param axis Which way it is from the middle of the room, and `side` is 1 or -1.
void add_side(render3d::Shape &shape, size_t axis, float side) {
  constexpr int kPieces = 6;
  const size_t across = (axis + 1) % 3, up = (axis + 2) % 3;
  const auto first = static_cast<uint16_t>(shape.vertices.size());
  for (int j = 0; j <= kPieces; j++) {
    for (int i = 0; i <= kPieces; i++) {
      const float a = static_cast<float>(i) / kPieces, b = static_cast<float>(j) / kPieces;
      // (on the sides along x it is y that goes across, and the bricks are to lie on each other)
      render3d::Vertex vertex{.u = 3 * (axis == 0 ? b : a), .v = 3 * (1 - (axis == 0 ? a : b))};
      vertex.position[axis] = side * kHalf[axis];
      vertex.position[across] = (2 * a - 1) * kHalf[across];
      vertex.position[up] = (2 * b - 1) * kHalf[up];
      vertex.position = vertex.position + Vector(0, kHalf.y(), 0);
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
} // namespace

Room::Room()
    : world_(kWalls + kCrates + kBalls) {
  // walls half a meter thick, so that nothing gets through them in a step
  constexpr float kThick = 0.5f;
  for (size_t axis = 0; axis < 3; axis++) {
    for (const float side : {-1.0f, 1.0f}) {
      Vector half = kHalf + Vector(kThick, kThick, kThick), at(0, kHalf.y(), 0);
      half[axis] = kThick;
      at[axis] += side * (kHalf[axis] + kThick);
      world_.add(Body::box(half, at, 0));
    }
  }
  // a pyramid of six, and the others that fall in
  for (size_t i = 0; i < kCrates; i++) {
    const auto n = static_cast<float>(i);
    if (i < 6) {
      const float level = i < 3 ? 0.0f : (i < 5 ? 1.0f : 2.0f),
                  place = i < 3 ? n : (i < 5 ? n - 3 : 0.0f);
      world_.add(Body::box(
          Vector(0.2f, 0.2f, 0.2f),
          Vector(-0.5f + 0.42f * place + 0.21f * level, 0.2f + 0.4f * level, -0.5f), 200));
      continue;
    }
    Body crate = Body::box(Vector(0.16f, 0.16f, 0.16f),
                           Vector(-1.1f + 0.7f * (n - 6), 1.0f + 0.3f * (n - 6), 0.4f), 200);
    crate.turn = Turn::from_axis_angle(Vector(0.6f, 0.0f, 0.8f), 0.7f * n);
    crate.frame = Frame::from(crate.position, crate.turn);
    world_.add(crate);
  }
  for (size_t i = 0; i < kBalls; i++) {
    const auto n = static_cast<float>(i);
    world_.add(Body::ball(0.13f + 0.03f * n, Vector(0.9f - 0.6f * n, 1.4f + 0.2f * n, 0.6f), 150));
  }

  looks_.resize(kCrates + kBalls);
  for (size_t i = 0; i < looks_.size(); i++) {
    Look &look = looks_[i];
    look.body = kWalls + i;
    look.shape = std::visit([](const auto &shape) { return render3d::make_shape(shape); },
                            world_.bodies()[look.body].shape);
    look.mesh = look.shape.mesh();
    if (i == kCrates - 1) // one of them is of glass, so its far side is seen as well
      look.material = {.color = color(150, 210, 230),
                       .two_sided = true,
                       .blend = render3d::Blend::Mix,
                       .opacity = 0.35f};
    else if (i < kCrates)
      look.material.texture = &kWoodTexture;
    else
      look.material.color = kColors[i - kCrates];
  }
  // the room is a box that is seen from inside, so its triangles go round the other way
  room_ = render3d::make_box(kHalf, Vector(0, kHalf.y(), 0), 3);
  for (size_t i = 0; i < room_.triangles.size(); i += 3) {
    const bool level = i / 12 == 1; // the sides along y
    inward_[level ? 1 : 0].insert(
        inward_[level ? 1 : 0].end(),
        {room_.triangles[i], room_.triangles[i + 2], room_.triangles[i + 1]});
  }
  for (size_t i = 0; i < 2; i++)
    room_meshes_[i] = render3d::Mesh::of(room_.vertices, inward_[i]);
  // and for the dark, without the side toward the camera, which is never seen
  add_side(fine_room_[0], 0, -1);
  add_side(fine_room_[0], 0, 1);
  add_side(fine_room_[0], 2, -1);
  add_side(fine_room_[1], 1, -1);
  add_side(fine_room_[1], 1, 1);
  for (size_t i = 0; i < 2; i++)
    fine_room_meshes_[i] = fine_room_[i].mesh();
  const Vector aside = kToLight.cross(Vector::unit_x()).normalized(),
               beside = kToLight.cross(aside);
  for (size_t i = 0; i < kBalls; i++) {
    constexpr int kCorners = 16;
    const float radius = world_.bodies()[kWalls + kCrates + i].reach;
    for (int corner = 0; corner < kCorners; corner++) {
      const float turn = 2 * std::numbers::pi_v<float> * static_cast<float>(corner) / kCorners;
      discs_[i].vertices.push_back(
          {.position = (aside * std::cos(turn) + beside * std::sin(turn)) * radius,
           .normal = kToLight});
      if (corner >= 2)
        discs_[i].triangles.insert(
            discs_[i].triangles.end(),
            {uint16_t(0), static_cast<uint16_t>(corner - 1), static_cast<uint16_t>(corner)});
    }
  }
  camera_ = render3d::Camera::looking(Vector(0, 1.45f, 3.3f), Vector(0, 1.0f, 0));
  camera_.field_of_view = 0.78f;
}

std::array<render3d::Lamp, Room::kBalls> Room::glows() const {
  std::array<render3d::Lamp, kBalls> lamps;
  for (size_t i = 0; i < kBalls; i++)
    lamps[i] = {.position = world_.bodies()[kWalls + kCrates + i].position,
                .reach = 2.6f,
                .color = kGlows[i],
                .brightness = 2.4f};
  return lamps;
}

void Room::draw(render3d::Renderer &renderer) const {
  const auto lamps = glows(); // (they are looked at until the last draw())
  if (is_light_)
    renderer.begin(camera_, {.direction = kToLight, .ambient = 0.4f});
  else // only a little is left of what comes from all round, and that is blue
    renderer.begin(camera_, {.ambient = 0.35f, .color = 0, .ambient_color = color(110, 130, 255)},
                   lamps);
  for (size_t i = 0; i < looks_.size(); i++) {
    const Look &look = looks_[i];
    auto material = look.material;
    const bool is_held = held_ && held_->body == look.body, is_lamp = !is_light_ && i >= kCrates;
    material.lit = !is_held && !is_lamp; // these are bright all over
    renderer.draw(look.mesh, world_.bodies()[look.body].frame, material);
  }
  const auto &walls = is_light_ ? room_meshes_ : fine_room_meshes_;
  renderer.draw(walls[0], {}, {.texture = &kBrickTexture, .lit = !is_light_});
  renderer.draw(walls[1], {}, {.texture = &kTileTexture, .lit = !is_light_});
  draw_bits(renderer);
  if (is_light_) {
    draw_shadows(renderer);
    return;
  }
  // The glow round the balls. (Each is a thing of its own, as it may be before the glass or behind)
  for (size_t i = 0; i < kBalls; i++) {
    const Body &ball = world_.bodies()[kWalls + kCrates + i];
    const render3d::Sprite glow{.position = ball.position,
                                .width = 4.48f * ball.reach,
                                .height = 4.48f * ball.reach,
                                .color = kGlows[i]};
    renderer.draw_sprites(
        {&glow, 1},
        {.texture = &kGlowTexture, .lit = false, .blend = render3d::Blend::Add, .opacity = 0.5f});
  }
}

void Room::draw_shadows(render3d::Renderer &renderer) const {
  // on the floor, and on the walls behind and at the left, which the light gets to
  static const std::array<render3d::Shadow, 3> kOn{
      {{.on = Vector(0, 0, 0), .normal = Vector(0, 1, 0), .opacity = 0.42f},
       {.on = Vector(0, 0, -kHalf.z()), .normal = Vector(0, 0, 1), .opacity = 0.42f},
       {.on = Vector(-kHalf.x(), 0, 0), .normal = Vector(1, 0, 0), .opacity = 0.42f}}};
  for (size_t i = 0; i < looks_.size(); i++) {
    const Body &body = world_.bodies()[looks_[i].body];
    const Frame frame = i < kCrates ? body.frame : Frame{.origin = body.position};
    const auto mesh = i < kCrates ? looks_[i].mesh : discs_[i - kCrates].mesh();
    for (const auto &shadow : kOn) {
      // (most of them are below the floor or behind a wall there, so nothing is seen of them)
      const float toward = shadow.normal.dot(kToLight), reach = body.reach / toward;
      const Vector place =
          body.position - kToLight * (shadow.normal.dot(body.position - shadow.on) / toward);
      if (place.y() > -reach && place.x() > -kHalf.x() - reach && place.z() > -kHalf.z() - reach)
        renderer.draw_shadow(mesh, frame, shadow);
    }
  }
}

void Room::draw_bits(render3d::Renderer &renderer) const {
  std::array<render3d::Sprite, 64> sprites;
  size_t count = 0;
  for (const Bit &bit : bits_) {
    if (!bit.is_there())
      continue;
    const float share = bit.age / bit.life;
    render3d::Sprite &sprite = sprites[count++];
    sprite = {.position = bit.position, .color = bit.color};
    if (is_light_) { // a puff of dust gets larger and thinner
      sprite.width = sprite.height = bit.size * (1 + 2 * share);
      sprite.opacity = 0.7f * (1 - share);
    } else { // a spark is a line, as long as it flies in a moment
      sprite.along = bit.velocity;
      sprite.width = bit.size;
      sprite.height = bit.size + 0.03f * bit.velocity.magnitude();
      sprite.opacity = 1 - share * share;
    }
  }
  const std::span<const render3d::Sprite> all(sprites.data(), count);
  if (is_light_)
    renderer.draw_sprites(all, {.texture = &kDustTexture, .blend = render3d::Blend::Mix});
  else
    renderer.draw_sprites(all, {.lit = false, .blend = render3d::Blend::Add});
}

float Room::any(float low, float high) {
  last_number_ = last_number_ * 1664525U + 1013904223U;
  return low + (high - low) * static_cast<float>(last_number_ >> 8) / 16777216.0f;
}

void Room::scatter(const World::Hit &hit) {
  if (hit.speed < kSlowestHit)
    return;
  // away from what is larger, which is the first one
  const float force = std::min(hit.speed, 6.0f);
  const int count = static_cast<int>(is_light_ ? 1 + force : 3 + 3 * force);
  // the color of a ball, or that of hot metal
  const size_t first_ball = kWalls + kCrates;
  const uint16_t of_it = hit.b >= first_ball   ? kGlows[hit.b - first_ball]
                         : hit.a >= first_ball ? kGlows[hit.a - first_ball]
                                               : color(255, 200, 110);
  for (int i = 0; i < count; i++) {
    const Vector way(any(-1, 1), any(-1, 1), any(-1, 1));
    Bit &bit = bits_[next_bit_];
    next_bit_ = (next_bit_ + 1) % bits_.size();
    if (is_light_)
      bit = {.position = hit.place + way * 0.06f,
             .velocity = (way + hit.normal * 0.5f) * (0.08f * force),
             .age = 0,
             .life = any(0.5f, 0.9f),
             .size = any(0.1f, 0.2f),
             .color = color(225, 210, 185)};
    else
      bit = {.position = hit.place,
             .velocity = (way + hit.normal * 0.8f) * (0.4f * force),
             .age = 0,
             .life = any(0.25f, 0.7f),
             .size = 0.015f,
             .color = of_it};
  }
}

void Room::move_bits(float seconds) {
  for (Bit &bit : bits_) {
    if (!bit.is_there())
      continue;
    bit.age += seconds;
    if (is_light_) // dust floats, and soon stays where it is
      bit.velocity = bit.velocity * (1 / (1 + 3 * seconds));
    else
      bit.velocity = bit.velocity + world_.gravity * (0.6f * seconds);
    bit.position = bit.position + bit.velocity * seconds;
  }
}

void Room::set_light(bool on) {
  if (on != is_light_)
    bits_.fill({}); // sparks do not become dust
  is_light_ = on;
}

void Room::stir(const Vector &way) {
  for (size_t i = 0; i < kCrates + kBalls; i++) {
    Body &body = world_.bodies()[kWalls + i];
    const auto n = static_cast<float>(i);
    body.velocity = body.velocity + way * (0.25f + 0.05f * static_cast<float>(i * 5 % 7));
    body.spin = body.spin + Vector(std::sin(n), std::sin(2 * n), std::cos(n)) * 0.6f;
    body.wake();
  }
}

void Room::throw_ball(float x, float y) {
  Body &ball = world_.bodies()[kWalls + kCrates + next_ball_];
  next_ball_ = (next_ball_ + 1) % kBalls;
  // where the touched point's line of sight comes into the room
  const Vector way = way_to(x, y).normalized();
  const float front = kHalf.z() - ball.reach - 0.02f;
  Vector from = camera_.frame.origin + way * ((front - camera_.frame.origin.z()) / way.z());
  const float beside = kHalf.x() - ball.reach - 0.02f;
  from.x(std::clamp(from.x(), -beside, beside));
  from.y(std::clamp(from.y(), ball.reach + 0.02f, 2 * kHalf.y() - ball.reach - 0.02f));
  ball.position = from;
  ball.frame.origin = from;
  ball.velocity = way * 8;
  ball.spin = {};
  ball.wake();
}

Vector Room::way_to(float x, float y) const {
  const float high = std::tan(camera_.field_of_view / 2), wide = high * kHalf.x() / kHalf.y();
  const auto &[right, down, ahead] = camera_.frame.axes;
  return ahead + right * (x * wide) + down * (y * high);
}

bool Room::grab(float x, float y) {
  held_.reset();
  const Vector from = camera_.frame.origin, way = way_to(x, y);
  for (const float beside : {0.0f, kFinger}) {
    if (const auto met = world_.first_met(from, way, kThroughTheRoom, beside)) {
      const Vector on_it = world_.bodies()[met->body].frame.to_body(from + way * met->ahead);
      held_ = Held{.body = met->body, .on_it = on_it, .ahead = met->ahead, .way = way};
      return true;
    }
  }
  return false;
}

void Room::drag(float x, float y) {
  if (held_)
    held_->way = way_to(x, y);
}

Vector Room::place_of_held() const {
  const Body &body = world_.bodies()[held_->body];
  // where its middle can be when it lies flat against a wall
  const float inside = half_of_thinnest(body);
  const Vector low(-kHalf.x() + inside, inside, -kHalf.z() + inside),
      high(kHalf.x() - inside, 2 * kHalf.y() - inside, kHalf.z() - inside);
  const Vector from = camera_.frame.origin - body.frame.turn_to_world(held_->on_it);
  const Vector &way = held_->way;
  float ahead = held_->ahead;
  for (size_t i = 0; i < 3; i++) {
    if (std::abs(way[i]) > 1e-6f)
      ahead = std::min(ahead, ((way[i] > 0 ? high[i] : low[i]) - from[i]) / way[i]);
  }
  return from + way * ahead;
}

void Room::step(float seconds) {
  world_.pull.reset();
  if (held_)
    world_.pull = World::Pull{.body = held_->body, .to = place_of_held()};
  world_.step(seconds);
  move_bits(seconds);
  for (const World::Hit &hit : world_.hits())
    scatter(hit);
}
