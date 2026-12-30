#include "room.hpp"

#include <algorithm>
#include <cmath>

using namespace crates;
namespace render3d = espp::render3d;

namespace {
/// Half its size, m. The picture is as wide as high as this is.
const Vector kHalf(1.6f, 1.2f, 1.2f);
constexpr size_t kWalls = 6;
constexpr float kThroughTheRoom = 6; // is further than from the camera to its back wall, m
constexpr float kFinger = 0.06f;     // how far beside something a finger may be, m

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

/// The glow round them: how bright it is, 0 to 15, in 64 x 64 pixels, two in a byte. Each of them
/// has the same with colors of its own.
constexpr int kHaloSize = 64;
constexpr auto kHalo = [] {
  std::array<uint8_t, kHaloSize * kHaloSize / 2> halo{};
  // (in halves of a pixel. It goes on beyond the rim, but is less than 1 there)
  constexpr int kMiddle = kHaloSize - 1, kNothing = kMiddle * kMiddle * 1348 / 1000;
  for (int y = 0; y < kHaloSize; y++) {
    for (int x = 0; x < kHaloSize; x++) {
      const int right = 2 * x - kMiddle, down = 2 * y - kMiddle;
      const int left = (kNothing - right * right - down * down) / 64, all = kNothing / 64;
      // the most in the middle
      const int bright = left > 0 ? 15 * left * left / (all * all) : 0;
      uint8_t &two = halo[static_cast<size_t>((y * kHaloSize + x) / 2)];
      two = static_cast<uint8_t>(two | bright << (x % 2 == 0 ? 4 : 0));
    }
  }
  return halo;
}();
constexpr auto kHaloColors = [] {
  std::array<std::array<uint16_t, 16>, Room::kBalls> all{};
  for (size_t ball = 0; ball != all.size(); ball++) {
    const int red = kGlows[ball] >> 11, green = kGlows[ball] >> 5 & 63, blue = kGlows[ball] & 31;
    for (int i = 0; i < 16; i++)
      all[ball][static_cast<size_t>(i)] =
          static_cast<uint16_t>((red * i / 15) << 11 | (green * i / 15) << 5 | blue * i / 15);
  }
  return all;
}();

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
  for (size_t i = 0; i < kBalls; i++) {
    const float size = 2.24f * world_.bodies()[kWalls + kCrates + i].reach;
    const Vector x(size, 0, 0), y(0, size, 0), out(0, 0, 1);
    halos_[i] = {.vertices = {{y - x, out, 0, 0},
                              {(x + y) * -1.0f, out, 0, 1},
                              {x - y, out, 1, 1},
                              {x + y, out, 1, 0}},
                 .triangles = {0, 1, 2, 0, 2, 3}};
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
    renderer.begin(camera_, {.direction = Vector(0.3f, 0.9f, 0.5f), .ambient = 0.4f});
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
  if (is_light_)
    return;
  // the glow round the balls, on squares that face the camera
  const auto &[right, down, ahead] = camera_.frame.axes;
  Frame facing{.origin = {}, .axes = {right, down * -1.0f, ahead * -1.0f}};
  for (size_t i = 0; i < kBalls; i++) {
    facing.origin = world_.bodies()[kWalls + kCrates + i].position;
    const render3d::Texture halo{.log2_width = 6,
                                 .log2_height = 6,
                                 .indices = kHalo.data(),
                                 .bits = 4,
                                 .palette = {.colors = kHaloColors[i]}};
    renderer.draw(halos_[i].mesh(), facing,
                  {.texture = &halo, .lit = false, .blend = render3d::Blend::Add, .opacity = 0.5f});
  }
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
}
