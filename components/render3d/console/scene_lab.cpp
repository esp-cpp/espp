#include "scene_lab.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <utility>

#include "collision.hpp"
#include "collision_contacts.hpp"

#include "room.hpp" // of the crates example

using namespace espp::scene_lab;
using espp::render3d::rgb565;
namespace collision = espp::collision;
namespace gltf = espp::gltf;
namespace render3d = espp::render3d;

namespace {
constexpr int kStripHeight = 40;     // as in the examples
constexpr float kFieldOfView = 0.9f; // from the top of the picture to its bottom, rad
constexpr float kSmallest = 0.03f, kLargest = 0.6f; // half a thing's size, m
constexpr float kDensity = 200;                     // kg/m^3
constexpr float kFar = 30;                          // further than all there is, m
constexpr float kTouches = 0.002f;                  // m

/// Writes JSON.
class Json {
public:
  Json &open(char what) {
    comma();
    text_ += what;
    first_ = true;
    return *this;
  }
  Json &close(char what) {
    text_ += what;
    first_ = false;
    return *this;
  }
  Json &key(std::string_view name) {
    comma();
    quote(name);
    text_ += ':';
    first_ = true; // (what comes next takes no comma)
    return *this;
  }
  Json &text(std::string_view value) {
    comma();
    quote(value);
    return *this;
  }
  Json &yes(bool value) { return raw(value ? "true" : "false"); }
  Json &number(size_t value) { return raw(std::to_string(value)); }
  Json &number(int value) { return raw(std::to_string(value)); }
  Json &number(float value) {
    if (!std::isfinite(value))
      return raw("null");
    std::array<char, 32> digits{};
    std::snprintf(digits.data(), digits.size(), "%.6g", static_cast<double>(value));
    return raw(digits.data());
  }
  Json &numbers(std::span<const float> values) {
    open('[');
    for (const float value : values)
      number(value);
    return close(']');
  }
  Json &vector(const Vector &v) { return numbers(std::array{v.x(), v.y(), v.z()}); }
  /// Something that is JSON already.
  Json &object(std::string_view json) { return raw(json); }
  std::string take() { return std::move(text_); }

private:
  Json &raw(std::string_view value) {
    comma();
    text_ += value;
    return *this;
  }
  void comma() {
    if (!first_)
      text_ += ',';
    first_ = false;
  }
  void quote(std::string_view value) {
    text_ += '"';
    for (const char c : value) {
      if (static_cast<unsigned char>(c) < 0x20) {
        std::array<char, 8> code{};
        std::snprintf(code.data(), code.size(), "\\u%04x", static_cast<unsigned>(c));
        text_ += code.data();
        continue;
      }
      if (c == '"' || c == '\\')
        text_ += '\\';
      text_ += c;
    }
    text_ += '"';
  }
  std::string text_{};
  bool first_{true};
};

/// Textures of 32 x 32 pixels for the room and the crates.
constexpr int kSize = 32;
using Texels = std::array<uint16_t, kSize * kSize>;
template <typename F> constexpr Texels painted(const F &gray_at, int red, int green, int blue) {
  Texels texels{};
  for (int y = 0; y < kSize; y++) {
    for (int x = 0; x < kSize; x++) {
      const auto part = [&](int of) { return static_cast<uint8_t>(gray_at(x, y) * of / 256); };
      texels[static_cast<size_t>(y * kSize + x)] = rgb565(part(red), part(green), part(blue));
    }
  }
  return texels;
}
constexpr Texels kWood = painted(
    [](int x, int y) {
      const bool rim = x < 3 || x > 28 || y < 3 || y > 28, brace = x - y < 3 && y - x < 3;
      return (rim ? 225 : brace ? 210 : y % 6 == 0 ? 95 : 175) + (x * 7 + y * 13) % 11 * 2;
    },
    255, 184, 108);
constexpr Texels kTiles = painted(
    [](int x, int y) {
      return x % 16 == 0 || y % 16 == 0 ? 90 : ((x < 16) == (y < 16) ? 130 : 175);
    },
    228, 240, 255);
constexpr Texels kPlaster =
    painted([](int x, int y) { return 128 + (x * 5 + y * 11) % 9; }, 220, 226, 255);
constexpr render3d::Texture kWoodTexture{kWood.data(), 5, 5}, kTileTexture{kTiles.data(), 5, 5},
    kPlasterTexture{kPlaster.data(), 5, 5};
constexpr std::array<uint16_t, 6> kColors{rgb565(230, 70, 60),   rgb565(70, 160, 230),
                                          rgb565(240, 190, 50),  rgb565(110, 200, 100),
                                          rgb565(190, 120, 230), rgb565(240, 140, 70)};

std::string_view name_of(Kind kind) {
  constexpr std::array<std::string_view, 5> kNames{"box", "ball", "capsule", "model",
                                                   "model_in_ball"};
  return kNames[static_cast<size_t>(kind)];
}
std::string_view name_of(gltf::Result result) {
  switch (result) {
  case gltf::Result::Good:
    return "";
  case gltf::Result::NoFile:
    return "It refers to another file. Open that along with it, or use a .glb, which has "
           "everything in it.";
  case gltf::Result::NotGltf:
    return "This is no glTF 2.0 file.";
  case gltf::Result::Damaged:
    return "The file is damaged: it ends too early, or it contradicts itself.";
  case gltf::Result::NoMemory:
    return "It takes too much memory.";
  case gltf::Result::Unsupported:
    return "It needs an extension that gltf does not know, such as Draco or meshopt compression. "
           "Export it without compression.";
  case gltf::Result::Empty:
    break;
  }
  return "There is nothing in it that can be drawn.";
}

/// Half of a body's size along its own axes, all round it.
Vector half_of(const crates::Body &body) {
  if (const auto *ball = std::get_if<collision::Ball3<float>>(&body.shape))
    return Vector(ball->radius, ball->radius, ball->radius);
  const auto &box = std::get<collision::Box3<float>>(body.shape);
  return box.half + Vector(box.radius, box.radius, box.radius);
}
/// A number that is not below or above the others, or another one if it is none.
float between(float value, float low, float high, float otherwise) {
  return std::isfinite(value) ? std::clamp(value, low, high) : otherwise;
}
float largest_of(const Vector &v) { return std::max({v.x(), v.y(), v.z()}); }
/// What `with` says of the shapes of two bodies.
auto of_both(const crates::Body &a, const crates::Body &b, const auto &with) {
  return std::visit([&](const auto &one, const auto &other) { return with(one, other); }, a.shape,
                    b.shape);
}

render3d::Camera camera_round(const Vector &middle, float size, float away, const View &view) {
  const float above = between(view.above, -1.55f, 1.55f, 0),
              turn = between(view.turn, -1e4f, 1e4f, 0);
  const Vector back(std::cos(above) * std::sin(turn), std::sin(above),
                    std::cos(above) * std::cos(turn));
  render3d::Camera camera = render3d::Camera::looking(back * away, {});
  const auto &[right, down, ahead] = camera.frame.axes;
  camera.frame.origin = middle + back * away +
                        (right * between(view.shift.x(), -100, 100, 0) -
                         down * between(view.shift.y(), -100, 100, 0)) *
                            size;
  camera.field_of_view = kFieldOfView;
  return camera;
}
} // namespace

// ---- the picture ----

Lab::Lab() {
  crates::Room example;
  const auto &bodies = example.world().bodies();
  walls_.assign(bodies.begin(), bodies.end() - crates::Room::kCrates - crates::Room::kBalls);
  // where the walls at the right, at the top and in front begin
  half_ = Vector(walls_[1].position.x() - half_of(walls_[1]).x(),
                 (walls_[3].position.y() - half_of(walls_[3]).y()) / 2,
                 walls_[5].position.z() - half_of(walls_[5]).z());
  // the room is a box that is seen from inside, so its triangles go round the other way
  room_ = render3d::make_box(half_, Vector(0, half_.y(), 0), 3);
  for (size_t i = 0; i < room_.triangles.size(); i += 3) {
    auto &to = inward_[i / 12 == 1 ? 1 : 0]; // (floor and ceiling have another texture)
    to.insert(to.end(), {room_.triangles[i], room_.triangles[i + 2], room_.triangles[i + 1]});
  }
  build_world({});
  set_display(320, 240);
}

bool Lab::set_display(int wide, int high) {
  const render3d::Renderer::Config config{.width = wide,
                                          .height = high,
                                          .strip_height = kStripHeight,
                                          .max_vertices = 1 << 16,
                                          .max_triangles = 1 << 16,
                                          .max_meshes = 1 << 10,
                                          .background = rgb565(32, 36, 48)};
  auto renderer = std::make_unique<render3d::Renderer>(config);
  if (!renderer->is_valid())
    return false;
  renderer_ = std::move(renderer);
  width_ = wide;
  height_ = high;
  pixels_.assign(renderer_->strip_pixels(), 0);
  depths_ = pixels_;
  rgba_.assign(4 * static_cast<size_t>(wide) * static_cast<size_t>(high), 255);
  return true;
}

void Lab::draw(const render3d::Camera &camera, const auto &fill) {
  camera_ = camera;
  for (;;) {
    renderer_->begin(camera, {.direction = Vector(0.4f, 0.8f, 0.6f), .ambient = 0.4f});
    fill(*renderer_);
    auto config = renderer_->config();
    if (renderer_->counts().left_out == 0 || config.max_vertices == render3d::kMostVertices)
      break;
    const auto more = [](size_t &most) { most = std::min(4 * most, render3d::kMostVertices); };
    more(config.max_vertices);
    more(config.max_triangles);
    more(config.max_meshes);
    renderer_ = std::make_unique<render3d::Renderer>(config);
  }
  uint8_t *to = rgba_.data();
  for (size_t strip = 0; strip < renderer_->strips(); strip++) {
    renderer_->render(strip, pixels_, depths_);
    const size_t count = static_cast<size_t>(renderer_->lines(strip)) * static_cast<size_t>(width_);
    for (size_t i = 0; i < count; i++, to += 4) {
      const uint32_t pixel = pixels_[i];
      to[0] = static_cast<uint8_t>((pixel >> 11) * 255 / 31);
      to[1] = static_cast<uint8_t>((pixel >> 5 & 63) * 255 / 63);
      to[2] = static_cast<uint8_t>((pixel & 31) * 255 / 31);
    }
  }
}

std::string Lab::tell_drawn() const {
  // what a microcontroller takes for it, which has smaller numbers of vertices: see render3d
  constexpr size_t kVertex = 24, kTriangle = 8, kMesh = 30;
  const auto &counts = renderer_->counts();
  Json json;
  json.open('{');
  json.key("vertices").number(counts.vertices).key("triangles").number(counts.triangles_drawn);
  json.key("meshes").number(counts.meshes_drawn).key("left_out").number(counts.left_out);
  json.key("renderer_bytes")
      .number(kVertex * counts.vertices + kTriangle * counts.triangles_drawn +
              kMesh * counts.meshes_drawn);
  // pixels and depths of a strip, and the pixels of the one that is on its way to the display
  json.key("strip_bytes").number(3 * sizeof(uint16_t) * renderer_->strip_pixels());
  return json.close('}').take();
}

std::optional<std::array<float, 2>> Lab::in_picture(const Vector &point) const {
  const Vector at = camera_.frame.to_body(point);
  if (!(at.z() > camera_.nearest))
    return std::nullopt;
  const float size = static_cast<float>(height_) / 2 / std::tan(camera_.field_of_view / 2);
  return std::array{static_cast<float>(width_) / 2 + size * at.x() / at.z(),
                    static_cast<float>(height_) / 2 + size * at.y() / at.z()};
}

/// The line of sight through a place in the picture, as long as it goes 1 ahead.
std::optional<Vector> Lab::ray(float x, float y) const {
  if (!(x >= 0 && x <= static_cast<float>(width_) && y >= 0 && y <= static_cast<float>(height_)))
    return std::nullopt;
  const float size = static_cast<float>(height_) / 2 / std::tan(camera_.field_of_view / 2);
  const auto &[right, down, ahead] = camera_.frame.axes;
  return ahead + right * ((x - static_cast<float>(width_) / 2) / size) +
         down * ((y - static_cast<float>(height_) / 2) / size);
}

// ---- a model ----

gltf::Result Lab::read(Source &source, gltf::Model &model, float scale) const {
  gltf::Model::Config config;
  config.largest_texture = largest_texture_;
  config.scale = scale;
  config.to_middle = true;
  config.most_bytes = size_t(1) << 29;
  // A picture of another kind is decoded by the page, which takes a while. So it is remembered,
  // and the page is told.
  config.decode_picture = [&](std::span<const uint8_t> file, const auto &size, const auto &row) {
    auto &pictures = source.pictures;
    const auto found = std::find_if(pictures.begin(), pictures.end(), [&](const Picture &one) {
      return std::equal(one.file.begin(), one.file.end(), file.begin(), file.end());
    });
    if (found == pictures.end()) {
      pictures.push_back({.file = {file.begin(), file.end()}});
      return false;
    }
    if (found->pixels.empty() || !size(found->width, found->height))
      return false;
    const size_t each = 4 * static_cast<size_t>(found->width);
    for (int y = 0; y < found->height; y++) {
      if (!row(y, std::span(found->pixels).subspan(static_cast<size_t>(y) * each, each)))
        return false;
    }
    return true;
  };
  return model.load(source.file, config);
}

std::string Lab::open(std::vector<uint8_t> file, int largest_texture) {
  source_ = std::make_shared<Source>(Source{.file = std::move(file)});
  return reopen(largest_texture);
}

std::string Lab::reopen(int largest_texture) {
  largest_texture_ = std::clamp(largest_texture, 1, 256);
  model_ = std::make_unique<gltf::Model>();
  const auto result = source_ != nullptr ? read(*source_, *model_, 1) : gltf::Result::NotGltf;
  std::string text = tell_model(result);
  if (result != gltf::Result::Good)
    model_.reset();
  return text;
}

std::string Lab::tell_model(gltf::Result result) const {
  const auto &counts = model_->counts();
  Json json;
  json.open('{').key("why").text(name_of(result));
  json.key("vertices").number(counts.vertices).key("triangles").number(counts.triangles);
  json.key("textures").number(counts.textures).key("bytes").number(counts.bytes);
  json.key("left_out").number(counts.left_out);
  json.key("pictures_left_out").number(counts.pictures_left_out);
  json.key("half").vector(model_->half()).key("parts").open('[');
  for (const auto &part : model_->parts()) {
    json.open('{').key("name").text(part.name);
    json.key("vertices").number(part.mesh.vertices.size());
    json.key("triangles").number(part.mesh.triangles.size() / 3);
    json.key("texture").number(part.material.texture == nullptr ? 0
                                                                : part.material.texture->width());
    const uint32_t color = part.material.color;
    json.key("color").open('[').number(static_cast<size_t>((color >> 11) * 255 / 31));
    json.number(static_cast<size_t>((color >> 5 & 63) * 255 / 63));
    json.number(static_cast<size_t>((color & 31) * 255 / 31)).close(']');
    json.key("lit").yes(part.material.lit).key("two_sided").yes(part.material.two_sided);
    json.close('}');
  }
  json.close(']').key("pictures").open('[');
  for (size_t i = 0; source_ != nullptr && i < source_->pictures.size(); i++) {
    if (source_->pictures[i].pixels.empty())
      json.number(i);
  }
  return json.close(']').close('}').take();
}

std::span<const uint8_t> Lab::picture_file(size_t picture) const {
  if (source_ == nullptr || picture >= source_->pictures.size())
    return {};
  return source_->pictures[picture].file;
}

bool Lab::set_picture(size_t picture, int wide, int high, std::span<const uint8_t> pixels) {
  if (source_ == nullptr || picture >= source_->pictures.size() || wide < 1 || high < 1 ||
      wide > 16384 || high > 16384 ||
      pixels.size() != 4 * static_cast<size_t>(wide) * static_cast<size_t>(high))
    return false;
  Picture &one = source_->pictures[picture];
  one.width = wide;
  one.height = high;
  one.pixels.assign(pixels.begin(), pixels.end());
  return true;
}

std::string Lab::draw_model(const View &view) {
  const float size = model_ != nullptr ? std::max(model_->half().magnitude(), 1e-6f) : 1;
  const float wide = std::atan(std::tan(kFieldOfView / 2) * static_cast<float>(width_) /
                               static_cast<float>(height_));
  const float away =
      size * between(view.away, 0.05f, 20, 1) / std::sin(std::min(kFieldOfView / 2, wide));
  auto camera = camera_round({}, size, away, view);
  // (it may be moved aside, and nearer to the camera by that)
  const float beside =
      size * 1.01f + (camera.frame.origin + camera.frame.axes[2] * away).magnitude();
  camera.nearest = std::max(away - beside, away / 100);
  camera.furthest = away + beside;
  draw(camera, [&](render3d::Renderer &renderer) {
    if (model_ != nullptr)
      model_->draw(renderer, {});
  });
  // where it is seen from, to do the same in a program
  Json json;
  json.open('{').key("from").vector(camera.frame.origin);
  json.key("at").vector(camera.frame.origin + camera.frame.axes[2] * away);
  json.key("field_of_view").number(camera.field_of_view).key("nearest").number(camera.nearest);
  json.key("furthest").number(camera.furthest);
  json.key("drawn").object(tell_drawn());
  return json.close('}').take();
}

// ---- a scene ----

std::optional<size_t> Lab::index_of(int id) const {
  const auto found = std::find_if(things_.begin(), things_.end(),
                                  [&](const auto &thing) { return thing->id == id; });
  if (found == things_.end())
    return std::nullopt;
  return static_cast<size_t>(std::distance(things_.begin(), found));
}

std::unique_ptr<Lab::Thing> Lab::make(Kind kind, const Vector &size, std::shared_ptr<Source> source,
                                      float natural) const {
  auto thing = std::make_unique<Thing>();
  thing->kind = kind;
  for (size_t i = 0; i < 3; i++)
    thing->size[i] = between(size[i], kSmallest, kLargest, kSmallest);
  const float x = thing->size.x(), y = thing->size.y();
  switch (kind) {
  case Kind::Box:
    thing->shape = render3d::make_box(thing->size);
    thing->material.texture = &kWoodTexture;
    break;
  case Kind::Ball:
    thing->shape = render3d::make_ball(x);
    break;
  case Kind::Capsule:
    thing->shape = render3d::make_capsule(Vector(0, -y, 0), Vector(0, y, 0), x);
    break;
  case Kind::Model:
  case Kind::ModelInBall: {
    auto model = std::make_unique<gltf::Model>();
    if (source == nullptr || !(natural > 0) ||
        read(*source, *model, x / natural) != gltf::Result::Good)
      return nullptr;
    thing->source = std::move(source);
    thing->natural = natural;
    thing->model = std::move(model);
    break;
  }
  }
  return thing;
}

crates::Body Lab::body_of(const Thing &thing, const Vector &position) const {
  const Vector &size = thing.size;
  switch (thing.kind) {
  case Kind::Box:
    return crates::Body::box(size, position, kDensity);
  case Kind::Ball:
    return crates::Body::ball(size.x(), position, kDensity);
  case Kind::Capsule: {
    auto bar = crates::Body::box(Vector(size.x(), size.y() + size.x(), size.x()), position,
                                 kDensity * 0.7f);
    // (a box that is only a line, with a radius all round it)
    bar.shape = collision::Box3<float>{.half = Vector(0, size.y(), 0), .radius = size.x()};
    bar.reach = size.x() + size.y();
    return bar;
  }
  case Kind::Model: {
    Vector half = thing.model->half();
    for (size_t i = 0; i < 3; i++)
      half[i] = std::max(half[i], kSmallest);
    return crates::Body::box(half, position, kDensity);
  }
  case Kind::ModelInBall:
    break;
  }
  return crates::Body::ball(std::max(largest_of(thing.model->half()), kSmallest), position,
                            kDensity);
}

void Lab::build_world(std::span<const crates::Body> bodies) {
  const Vector gravity = world_ != nullptr ? world_->gravity : crates::World(0).gravity;
  auto world = std::make_unique<crates::World>(walls() + kMostThings);
  world->gravity = gravity;
  for (const auto &wall : walls_)
    world->add(wall);
  for (const auto &one : bodies)
    world->add(one);
  world_ = std::move(world);
}

void Lab::reset(bool with_crates) {
  things_.clear();
  held_.reset();
  next_thrown_ = 0;
  if (!with_crates) {
    build_world({});
    return;
  }
  crates::Room example;
  const auto bodies = std::span(example.world().bodies()).subspan(walls());
  for (const auto &one : bodies) {
    const bool ball = std::holds_alternative<collision::Ball3<float>>(one.shape);
    auto thing = make(ball ? Kind::Ball : Kind::Box, half_of(one), nullptr, 0);
    thing->id = next_id_++;
    thing->thrown = ball;
    thing->material.color = kColors[things_.size() % kColors.size()];
    things_.push_back(std::move(thing));
  }
  build_world(bodies);
}

int Lab::add(Kind kind, const Vector &size) {
  if (things_.size() >= kMostThings || kind > Kind::ModelInBall)
    return -1;
  auto thing = make(kind, size, model_ != nullptr ? source_ : nullptr,
                    model_ != nullptr ? largest_of(model_->half()) : 0);
  if (thing == nullptr)
    return -1;
  thing->id = next_id_++;
  thing->material.color = kColors[static_cast<size_t>(thing->id) % kColors.size()];
  const auto n = static_cast<float>(things_.size() % 5),
             row = static_cast<float>(things_.size() / 5 % 3);
  auto one = body_of(*thing, {});
  put(one, Vector(0.45f * (n - 2), 1.4f + 0.2f * row, 0.5f - 0.4f * row));
  world_->add(one);
  things_.push_back(std::move(thing));
  return things_.back()->id;
}

bool Lab::remove(int id) {
  const auto index = index_of(id);
  if (!index)
    return false;
  if (held_ && held_->id == id)
    held_.reset();
  auto bodies = world_->bodies();
  bodies.erase(bodies.begin() + static_cast<std::ptrdiff_t>(walls() + *index));
  things_.erase(things_.begin() + static_cast<std::ptrdiff_t>(*index));
  build_world(std::span(bodies).subspan(walls()));
  // what lay on it has to fall
  for (size_t i = 0; i < things_.size(); i++)
    body(i).wake();
  return true;
}

bool Lab::resize(int id, const Vector &size) {
  const auto index = index_of(id);
  if (!index)
    return false;
  const Thing &thing = *things_[*index];
  auto other = make(thing.kind, size, thing.source, thing.natural);
  if (other == nullptr)
    return false;
  other->id = id;
  other->thrown = thing.thrown;
  other->material.color = thing.material.color;
  auto one = body_of(*other, {});
  one.turn = body(*index).turn;
  put(one, body(*index).position);
  body(*index) = one;
  things_[*index] = std::move(other);
  return true;
}

/// Put it somewhere in the room, where it is at rest.
void Lab::put(crates::Body &one, const Vector &position) const {

  one.position = Vector(between(position.x(), -half_.x(), half_.x(), 0),
                        between(position.y(), 0, 2 * half_.y(), half_.y()),
                        between(position.z(), -half_.z(), half_.z(), 0));
  one.frame = Frame::from(one.position, one.turn);
  one.velocity = one.spin = {};
  one.wake();
}

bool Lab::place(int id, const Vector &position) {
  const auto index = index_of(id);
  if (index)
    put(body(*index), position);
  return index.has_value();
}

bool Lab::turn(int id, const Vector &axis, float angle) {
  const auto index = index_of(id);
  const float length = axis.magnitude();
  if (!index || !(length > 1e-6f && length < 1e6f) || !(std::abs(angle) < 1e4f))
    return false;
  crates::Body &one = body(*index);
  one.turn = (crates::Turn::from_axis_angle(axis, angle) * one.turn).normalized();
  put(one, one.position);
  return true;
}

std::string Lab::things() const {
  Json json;
  json.open('[');
  for (size_t i = 0; i < things_.size(); i++) {
    const Thing &thing = *things_[i];
    json.open('{').key("id").number(thing.id).key("kind").text(name_of(thing.kind));
    json.key("size").vector(thing.size).key("position").vector(body(i).position);
    json.key("asleep").yes(body(i).asleep).close('}');
  }
  return json.close(']').take();
}

int Lab::grab(float x, float y) {
  held_.reset();
  const auto sight = ray(x, y);
  if (!sight)
    return -1;
  const Vector from = camera_.frame.origin, way = *sight;
  // whether the line of sight gets that far without meeting it
  const auto passes = [&](const crates::Body &one, float ahead) {
    const collision::Capsule3<float> line{.from = from, .to = from + way * ahead};
    return std::visit(
        [&](const auto &shape) {
          return collision::are_apart(line, Frame{}, shape, one.frame, 0.0f);
        },
        one.shape);
  };
  float nearest = kFar;
  for (size_t i = 0; i < things_.size(); i++) {
    if (passes(body(i), nearest))
      continue;
    float before = 0, there = nearest;
    for (int halves = 0; halves < 24; halves++) {
      const float middle = (before + there) / 2;
      (passes(body(i), middle) ? before : there) = middle;
    }
    nearest = there;
    const Vector at = from + way * there;
    held_ = Held{
        .id = things_[i]->id, .ahead = there, .height = at.y(), .offset = body(i).position - at};
  }
  return held_ ? held_->id : -1;
}

bool Lab::drag(float x, float y, bool level, bool settle) {
  const auto index = held_ ? index_of(held_->id) : std::nullopt;
  const auto sight = ray(x, y);
  if (!index || !sight)
    return false;
  const Vector from = camera_.frame.origin, way = *sight;
  float ahead = held_->ahead;
  if (level) {
    ahead = (held_->height - from.y()) / way.y();
    if (!(ahead > 0.2f && ahead < kFar / 2)) // the line of sight does not get to that level
      return false;
    held_->ahead = ahead;
  }
  const Vector at = from + way * ahead;
  held_->height = at.y();
  held_->to = at + held_->offset;
  if (settle)
    put(body(*index), *held_->to);
  return true;
}

void Lab::set_gravity(const Vector &gravity) {
  for (size_t i = 0; i < 3; i++)
    world_->gravity[i] = between(gravity[i], -50, 50, 0);
}

void Lab::stir() {
  // (as the example does)
  for (size_t i = 0; i < things_.size(); i++) {
    const auto n = static_cast<float>(i);
    body(i).velocity.y(body(i).velocity.y() + 0.25f + 0.05f * static_cast<float>(i * 5 % 7));
    body(i).spin = body(i).spin + Vector(std::sin(n), std::sin(2 * n), std::cos(n)) * 0.6f;
    body(i).wake();
  }
}

void Lab::throw_ball(float x, float y) {
  const auto sight = ray(x, y);
  if (!sight)
    return;
  constexpr size_t kThrown = 4;
  const auto is_thrown = [](const auto &thing) { return thing->thrown; };
  auto count = static_cast<size_t>(std::count_if(things_.begin(), things_.end(), is_thrown));
  if (count < kThrown) {
    if (add(Kind::Ball, Vector(0.13f + 0.03f * static_cast<float>(count), 0, 0)) < 0)
      return;
    things_.back()->thrown = true;
    next_thrown_ = count++;
  }
  size_t which = next_thrown_ % count, index = 0;
  next_thrown_ = which + 1;
  for (;; index++) {
    if (is_thrown(things_[index]) && which-- == 0)
      break;
  }
  crates::Body &ball = body(index);
  // where the line of sight comes into the room, a little inside
  const Vector from = camera_.frame.origin, way = *sight;
  const float inside = ball.reach + 0.02f;
  const Vector low(-half_.x() + inside, inside, -half_.z() + inside),
      high(half_.x() - inside, 2 * half_.y() - inside, half_.z() - inside);
  float enters = 0.3f;
  for (size_t i = 0; i < 3; i++) {
    if (std::abs(way[i]) > 1e-6f)
      enters =
          std::max(enters, std::min((low[i] - from[i]) / way[i], (high[i] - from[i]) / way[i]));
  }
  Vector at = from + way * enters;
  for (size_t i = 0; i < 3; i++)
    at[i] = std::clamp(at[i], low[i], high[i]);
  put(ball, at);
  ball.velocity = way.normalized() * 8;
}

void Lab::step(float seconds) {
  if (!(seconds > 1e-5f))
    return;
  // as long as the last picture took, in steps that are not too long
  seconds = std::min(seconds, 0.05f);
  const int steps = seconds > 0.02f ? 2 : 1;
  for (int i = 0; i < steps; i++) {
    const auto index = held_ && held_->to ? index_of(held_->id) : std::nullopt;
    if (index) { // it is pulled to where it is to be
      crates::Body &one = body(*index);
      const Vector way = (*held_->to - one.position) * 12;
      const float fast = way.magnitude();
      one.velocity = fast > 6 ? way * (6 / fast) : way;
      one.spin = one.spin * 0.9f;
      one.wake();
    }
    world_->step(seconds / static_cast<float>(steps));
  }
}

std::string Lab::draw_scene(const View &view) {
  const float away = 3.4f * between(view.away, 0.15f, 3, 1);
  auto camera = camera_round(Vector(0, 0.9f * half_.y(), 0), 1, away, view);
  camera.nearest = 0.05f;
  camera.furthest = kFar;
  draw(camera, [&](render3d::Renderer &renderer) {
    for (size_t i = 0; i < things_.size(); i++) {
      const Thing &thing = *things_[i];
      if (thing.model != nullptr)
        thing.model->draw(renderer, body(i).frame);
      else
        renderer.draw(thing.shape.mesh(), body(i).frame, thing.material);
    }
    for (size_t i = 0; i < inward_.size(); i++)
      renderer.draw(render3d::Mesh::of(room_.vertices, inward_[i]), {},
                    {.texture = i == 0 ? &kPlasterTexture : &kTileTexture, .lit = false});
  });
  return tell_drawn();
}

std::string Lab::look(int id) const {
  const auto &bodies = world_->bodies();
  const auto id_of = [&](size_t i) {
    return i < walls() ? -2 - static_cast<int>(i) : things_[i - walls()]->id;
  };
  Json json;
  const auto mark = [&](std::string_view key, const Vector &at) {
    json.key(key);
    if (const auto found = in_picture(at))
      json.numbers(*found);
    else
      json.open('[').close(']');
  };
  json.open('{').key("contacts").open('[');
  size_t count = 0;
  for (size_t i = 0; i < bodies.size(); i++) {
    for (size_t j = std::max(i + 1, walls()); j < bodies.size(); j++) {
      const auto &a = bodies[i], &b = bodies[j];
      if (i >= walls() && (a.position - b.position).magnitude() > a.reach + b.reach + kTouches)
        continue;
      const auto found = of_both(a, b, [&](const auto &one, const auto &other) {
        return collision::contacts(one, a.frame, other, b.frame, kTouches);
      });
      if (found.count == 0)
        continue;
      count += found.count;
      float deepest = kFar;
      json.open('{').key("a").number(id_of(i)).key("b").number(id_of(j)).key("points").open('[');
      for (const auto &contact : found) {
        deepest = std::min(deepest, contact.distance);
        json.open('{').key("distance").number(contact.distance);
        mark("at", contact.position);
        mark("to", contact.position + found.normal * 0.12f);
        json.close('}');
      }
      json.close(']').key("distance").number(deepest).close('}');
    }
  }
  json.close(']').key("count").number(count);

  if (const auto index = index_of(id)) {
    const auto &one = body(*index);
    json.key("outline").open('[');
    const Vector half = half_of(one);
    for (int corner = 0; corner < 8; corner++) {
      const auto side = [&](int axis) { return corner >> axis & 1 ? 1.0f : -1.0f; };
      const auto at = in_picture(
          one.frame.to_world(Vector(half.x() * side(0), half.y() * side(1), half.z() * side(2))));
      if (at)
        json.numbers(*at);
      else
        json.open('[').close(']');
    }
    json.close(']').key("near").open('[');
    struct Other {
      int id{0};
      collision::Distance<Vector> distance{};
    };
    std::vector<Other> others;
    for (size_t i = 0; i < bodies.size(); i++) {
      if (i == walls() + *index)
        continue;
      const auto &other = bodies[i];
      others.push_back({id_of(i), of_both(other, one, [&](const auto &a, const auto &b) {
                          return collision::signed_distance(a, other.frame, b, one.frame);
                        })});
    }
    std::sort(others.begin(), others.end(), [](const Other &a, const Other &b) {
      return a.distance.distance < b.distance.distance;
    });
    for (const auto &[other, distance] : others) {
      json.open('{').key("id").number(other).key("distance").number(distance.distance);
      json.key("exactly").yes(distance.known == collision::Known::Exactly);
      mark("from", distance.on_b);
      mark("to", distance.on_a);
      json.close('}');
    }
    json.close(']');
  }
  return json.close('}').take();
}
