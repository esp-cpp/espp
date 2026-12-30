#include "scene_lab.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <numbers>
#include <numeric>
#include <utility>

#include "collision.hpp"
#include "collision_contacts.hpp"

#include "room.hpp" // of the crates example
#include "saying.hpp"

using namespace espp::scene_lab;
using espp::render3d::rgb565;
namespace collision = espp::collision;
namespace gltf = espp::gltf;
namespace render3d = espp::render3d;

namespace {
constexpr int kStripHeight = 40; // as in the examples
// What it is drawn with, which program() tells as well.
constexpr std::array<uint8_t, 3> kBackground{32, 36, 48};
constexpr float kFieldOfView = 0.9f; // from the top of the picture to its bottom, rad
const Vector kLight(0.4f, 0.8f, 0.6f);
constexpr float kAmbient = 0.4f;
// and in the dark: only a little is left of what comes from all round, and that is blue
constexpr render3d::Light kNight{
    .ambient = 0.35f, .color = 0, .ambient_color = rgb565(110, 130, 255)};
constexpr float kLampReach = 2.6f, kLampBrightness = 2.4f;
constexpr uint16_t kHotMetal = rgb565(255, 200, 110);
constexpr uint16_t kHaze = rgb565(178, 188, 204), kNightHaze = rgb565(16, 20, 36);
constexpr float kFogBegins = 0.3f;                  // of how far one can see in it
constexpr float kSmallest = 0.03f, kLargest = 0.6f; // half a thing's size, m
constexpr float kDensity = 200;                     // kg/m^3
constexpr float kFar = 30;                          // further than all there is, m
constexpr float kTouches = 0.002f;                  // m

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
constexpr std::array<const render3d::Texture *, 2> kRoomTextures{&kPlasterTexture, &kTileTexture};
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
/// The color of the light that something of this color gives: as bright and as strong as it can be.
uint16_t glow_of(uint16_t color) {
  const int red = (color >> 11) * 255 / 31, green = (color >> 5 & 63) * 255 / 63,
            blue = (color & 31) * 255 / 31;
  const int gray = std::min({red, green, blue}) * 2 / 3,
            most = std::max(std::max({red, green, blue}) - gray, 1);
  const auto part = [&](int of) { return static_cast<uint8_t>((of - gray) * 255 / most); };
  return color == 0 ? color : rgb565(part(red), part(green), part(blue));
}
float largest_of(const Vector &v) { return std::max({v.x(), v.y(), v.z()}); }
/// How far a model reaches from its middle.
float reach_of(const gltf::Model &model) {
  float squared = 0;
  for (const auto &part : model.parts()) {
    const auto &vertices = part.mesh.vertices;
    squared = std::accumulate(vertices.begin(), vertices.end(), squared,
                              [](float most, const render3d::Vertex &vertex) {
                                return std::max(most, vertex.position.magnitude_squared());
                              });
  }
  return std::sqrt(squared);
}
/// A part of a mesh, which can be a large one.
struct Part {
  std::vector<render3d::Vertex> vertices{};
  std::vector<uint32_t> triangles{};
  render3d::Mesh mesh() const {
    return render3d::Mesh::of(vertices, std::span<const uint32_t>(triangles));
  }
};
/// The part of a mesh where `inside` is not less than 0, which has to be linear. It is open where
/// it is cut, which makes no difference to its shadow.
Part cut(const render3d::Mesh &mesh, const auto &inside) {
  Part part;
  part.vertices.assign(mesh.vertices.begin(), mesh.vertices.end());
  std::vector<float> places(part.vertices.size());
  std::transform(part.vertices.begin(), part.vertices.end(), places.begin(),
                 [&](const render3d::Vertex &vertex) { return inside(vertex.position); });
  for (size_t i = 0; i + 2 < mesh.triangles.size(); i += 3) {
    // up to four corners, in their order
    std::array<size_t, 4> corners{};
    size_t count = 0;
    for (size_t k = 0; k < 3; k++) {
      const size_t from = mesh.triangles[i + k], to = mesh.triangles[i + (k + 1) % 3];
      if (places[from] >= 0)
        corners[count++] = from;
      if ((places[from] >= 0) == (places[to] >= 0))
        continue;
      const float share = places[from] / (places[from] - places[to]);
      const Vector &a = part.vertices[from].position, &b = part.vertices[to].position;
      const Vector between_them = a + (b - a) * share;
      corners[count++] = part.vertices.size();
      part.vertices.push_back({.position = between_them});
    }
    for (size_t k = 2; k < count; k++) {
      for (const size_t corner : {corners[0], corners[k - 1], corners[k]})
        part.triangles.push_back(static_cast<uint32_t>(corner));
    }
  }
  return part;
}
/// Lines round a body, in its own frame: the edges of a box, and circles round a ball and a bar.
std::vector<std::vector<Vector>> outline_of(const crates::Body &body) {
  constexpr int kParts = 32;
  std::vector<std::vector<Vector>> lines;
  // round the middle, or round the ends of a bar, with a part of it between them
  const auto circle = [&](size_t across, size_t along, float radius, float straight, float at) {
    std::vector<Vector> line;
    for (int i = 0; i <= kParts; i++) {
      const float angle = 2 * std::numbers::pi_v<float> * static_cast<float>(i) / kParts;
      Vector point(0, at, 0);
      point[across] += radius * std::cos(angle);
      point[along] += radius * std::sin(angle);
      point.y(point.y() + (i % kParts < kParts / 2 ? straight : -straight));
      line.push_back(point);
    }
    line.back() = line.front();
    lines.push_back(std::move(line));
  };
  if (const auto *ball = std::get_if<collision::Ball3<float>>(&body.shape)) {
    circle(0, 1, ball->radius, 0, 0);
    circle(2, 1, ball->radius, 0, 0);
    circle(0, 2, ball->radius, 0, 0);
    return lines;
  }
  const auto &box = std::get<collision::Box3<float>>(body.shape);
  if (box.half.x() == 0 && box.half.z() == 0) {
    circle(0, 1, box.radius, box.half.y(), 0);
    circle(2, 1, box.radius, box.half.y(), 0);
    circle(0, 2, box.radius, 0, box.half.y());
    circle(0, 2, box.radius, 0, -box.half.y());
    return lines;
  }
  const Vector half = half_of(body);
  const auto corner = [&](size_t which) {
    const auto side = [&](size_t axis) { return which >> axis & 1 ? half[axis] : -half[axis]; };
    return Vector(side(0), side(1), side(2));
  };
  for (size_t i = 0; i < 8; i++) {
    for (size_t axis = 0; axis < 3; axis++) {
      if ((i >> axis & 1) == 0)
        lines.push_back({corner(i), corner(i | size_t(1) << axis)});
    }
  }
  return lines;
}
/// What `with` says of the shapes of two bodies.
auto of_both(const crates::Body &a, const crates::Body &b, const auto &with) {
  return std::visit([&](const auto &one, const auto &other) { return with(one, other); }, a.shape,
                    b.shape);
}

/// Where a view is from, and what is in the middle of it.
std::array<Vector, 2> eye_round(const Vector &middle, float size, float away, const View &view) {
  const float above = between(view.above, -1.55f, 1.55f, 0),
              turn = between(view.turn, -1e4f, 1e4f, 0);
  const Vector back(std::cos(above) * std::sin(turn), std::sin(above),
                    std::cos(above) * std::cos(turn));
  const auto &[right, down, ahead] = render3d::Camera::looking(back, {}).frame.axes;
  const Vector at = middle + (right * between(view.shift.x(), -100, 100, 0) -
                              down * between(view.shift.y(), -100, 100, 0)) *
                                 size;
  return {at + back * away, at};
}

/// A little more than there was, since it may be seen from elsewhere: but not more than there can
/// be on a microcontroller.
size_t with_room(size_t count, size_t step) {
  constexpr size_t kMost = 65536;
  const size_t more = (count + count / 10 + step) / step * step;
  return std::max(count, std::min(more, kMost));
}
} // namespace

// ---- the picture ----

Lab::Lab(MostMemory most_memory)
    : most_memory_(most_memory) {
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
  for (size_t axis = 0; axis < 3; axis++) {
    for (const float side : {-1.0f, 1.0f})
      crates::add_side(fine_room_[axis == 1 ? 1 : 0], half_, axis, side);
  }
  build_world({});
  set_display(320, 240);
}

bool Lab::set_display(int wide, int high) {
  const render3d::Renderer::Config config{
      .width = wide,
      .height = high,
      .strip_height = kStripHeight,
      .max_vertices = 1 << 16,
      .max_triangles = 1 << 16,
      .max_meshes = 1 << 10,
      .background = rgb565(kBackground[0], kBackground[1], kBackground[2])};
  auto renderer = std::make_unique<render3d::Renderer>(config);
  if (!renderer->is_valid())
    return false;
  renderer_ = std::move(renderer);
  width_ = wide;
  height_ = high;
  pixels_.assign(renderer_->strip_pixels(), 0);
  depths_ = pixels_;
  shown_.resize(wide, high, kStripHeight);
  most_ = {};
  return true;
}

void Lab::draw(const render3d::Camera &camera, const auto &begin) {
  camera_ = camera;
  for (;;) {
    begin(*renderer_);
    auto config = renderer_->config();
    if (renderer_->counts().left_out == 0 || config.max_vertices == render3d::kMostVertices)
      break;
    const auto more = [](size_t &most) { most = std::min(4 * most, render3d::kMostVertices); };
    more(config.max_vertices);
    more(config.max_triangles);
    more(config.max_meshes);
    renderer_ = std::make_unique<render3d::Renderer>(config);
  }
  shown_.begin();
  for (size_t strip = 0; strip < renderer_->strips(); strip++) {
    renderer_->render(strip, pixels_, depths_);
    shown_.take(strip, pixels_);
  }
}

std::string Lab::tell_drawn(size_t renderer_bytes) const {
  const auto &counts = renderer_->counts();
  Json json;
  json.open('{');
  json.key("vertices").number(counts.vertices).key("triangles").number(counts.triangles_drawn);
  json.key("meshes").number(counts.meshes_drawn).key("left_out").number(counts.left_out);
  json.key("renderer_bytes").number(renderer_bytes);
  // pixels and depths of a strip, and the pixels of the one that is on its way to the display
  json.key("strip_bytes").number(3 * sizeof(uint16_t) * renderer_->strip_pixels());
  shown_.tell(json);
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

std::string Lab::open(std::vector<uint8_t> file, int largest_texture, size_t beside) {
  source_ = std::make_shared<Source>(Source{.file = std::move(file), .beside = beside});
  most_ = {};
  return reopen(largest_texture);
}

std::string Lab::reopen(int largest_texture) {
  largest_texture_ = std::clamp(largest_texture, 1, 256);
  model_ = std::make_unique<gltf::Model>();
  if (most_memory_ != nullptr)
    most_memory_(true);
  const auto result = source_ != nullptr ? read(*source_, *model_, 1) : gltf::Result::NotGltf;
  reading_bytes_ = most_memory_ != nullptr ? most_memory_(false) + source_->beside : 0;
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
  json.key("reading_bytes").number(reading_bytes_);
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
  size_t decoded = 0;
  for (size_t i = 0; source_ != nullptr && i < source_->pictures.size(); i++) {
    if (source_->pictures[i].pixels.empty())
      json.number(i);
    else
      decoded++;
  }
  return json.close(']').key("pictures_decoded").number(decoded).close('}').take();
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

/// The numbers are first written and then read back, so that the program has the very same.
Lab::Seen Lab::seen(const Vector &from, const Vector &at, float away, float beside) {
  // to 1/10000 of how far away it is: that is much less than a pixel
  const int digits = std::clamp(4 - static_cast<int>(std::floor(std::log10(away))), 0, 12);
  const auto rounded = [&](const Vector &v) {
    return Vector(read_back(written(v.x(), digits)), read_back(written(v.y(), digits)),
                  read_back(written(v.z(), digits)));
  };
  // (a little nearer and further, so that rounding cuts nothing off)
  const float little = away / 1000;
  const std::string nearest = written(std::max(away - beside - little, away / 100), digits),
                    furthest = written(away + beside + little, digits);
  Seen found{.camera = render3d::Camera::looking(rounded(from), rounded(at))};
  found.camera.field_of_view = kFieldOfView;
  found.camera.nearest = read_back(nearest);
  found.camera.furthest = read_back(furthest);
  found.text = "auto camera = Camera::looking(" + written(from, digits) + ",\n" +
               "                              " + written(at, digits) + ");\n" +
               "camera.field_of_view = " + written(kFieldOfView, 3) + ";\n" +
               "camera.nearest = " + nearest + ";\n" + "camera.furthest = " + furthest + ";\n";
  return found;
}

std::string Lab::draw_model(const View &view) {
  const float size = model_ != nullptr ? std::max(model_->half().magnitude(), 1e-6f) : 1;
  const float wide = std::atan(std::tan(kFieldOfView / 2) * static_cast<float>(width_) /
                               static_cast<float>(height_));
  const float away =
      size * between(view.away, 0.05f, 20, 1) / std::sin(std::min(kFieldOfView / 2, wide));
  const auto [from, at] = eye_round({}, size, away, view);
  // (it may be moved aside, and nearer to the camera by that)
  const auto [text, camera] = seen(from, at, away, size * 1.01f + at.magnitude());
  seen_ = text;
  draw(camera, [&](render3d::Renderer &renderer) {
    renderer.begin(camera_, {.direction = kLight, .ambient = kAmbient});
    if (model_ != nullptr)
      model_->draw(renderer, {});
  });
  const auto &counts = renderer_->counts();
  most_.vertices = std::max(most_.vertices, counts.vertices);
  most_.triangles_drawn = std::max(most_.triangles_drawn, counts.triangles_drawn);
  most_.meshes_drawn = std::max(most_.meshes_drawn, counts.meshes_drawn);
  // what a microcontroller takes for it, which has smaller numbers of vertices: see render3d
  constexpr size_t kVertex = 24, kTriangle = 8, kMesh = 30;
  return tell_drawn(kVertex * with_room(most_.vertices, 64) +
                    kTriangle * with_room(most_.triangles_drawn, 64) +
                    kMesh * with_room(most_.meshes_drawn, 4));
}

std::string Lab::program() const {
  if (model_ == nullptr)
    return "";
  const bool decodes = std::any_of(source_->pictures.begin(), source_->pictures.end(),
                                   [](const Picture &one) { return !one.pixels.empty(); });
  const std::string load = source_->beside > 0 ? "model.load_file(path, {" : "model.load(file, {",
                    below = ",\n" + std::string(load.size(), ' ');
  const auto number = [](size_t value) { return std::to_string(value); };
  const auto config = [&](const std::string &name, const std::string &value) {
    return ",\n                   ." + name + " = " + value;
  };
  return "using namespace espp::render3d;\n"
         "espp::gltf::Model model;\n" +
         load + ".largest_texture = " + std::to_string(largest_texture_) + below +
         ".to_middle = true" + (decodes ? below + ".decode_picture = decode_picture" : "") +
         "});\n\n"
         "Renderer renderer({.width = " +
         std::to_string(width_) + config("height", std::to_string(height_)) +
         config("max_vertices", number(with_room(most_.vertices, 64))) +
         config("max_triangles", number(with_room(most_.triangles_drawn, 64))) +
         config("max_meshes", number(with_room(most_.meshes_drawn, 4))) +
         config("background", "rgb565(" + std::to_string(kBackground[0]) + ", " +
                                  std::to_string(kBackground[1]) + ", " +
                                  std::to_string(kBackground[2]) + ")") +
         "});\n" + seen_ + "\nrenderer.begin(camera, {.direction = " + written(kLight, 3) +
         ", .ambient = " + written(kAmbient, 3) +
         "});\n"
         "model.draw(renderer, {});\n"
         "// and then renderer.render() for each strip\n";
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
    thing->disc = crates::disc_toward(kLight.normalized(), x);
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
  return crates::Body::ball(std::max(reach_of(*thing.model), kSmallest), position, kDensity);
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
  bits_.clear();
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
  other->material = thing.material;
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

bool Lab::paint(int id, uint16_t color, render3d::Blend blend, float opacity) {
  const auto index = index_of(id);
  if (!index || things_[*index]->model != nullptr)
    return false;
  things_[*index]->material = {.color = color,
                               .lit = blend != render3d::Blend::Add,
                               // what is behind is seen through what is before it
                               .two_sided = blend == render3d::Blend::Mix,
                               .blend = blend,
                               .opacity = between(opacity, 0, 1, 1)};
  return true;
}

bool Lab::make_wooden(int id) {
  const auto index = index_of(id);
  if (!index || things_[*index]->kind != Kind::Box)
    return false;
  auto &material = things_[*index]->material;
  material = {.texture = &kWoodTexture, .color = material.color};
  return true;
}

std::string Lab::things() const {
  Json json;
  json.open('[');
  for (size_t i = 0; i < things_.size(); i++) {
    const Thing &thing = *things_[i];
    json.open('{').key("id").number(thing.id).key("kind").text(name_of(thing.kind));
    json.key("size").vector(thing.size).key("position").vector(body(i).position);
    json.key("asleep").yes(body(i).asleep);
    if (thing.model == nullptr) {
      json.key("color").text(hex_of(thing.material.color));
      json.key("blend").number(static_cast<int>(thing.material.blend));
      json.key("opacity").number(thing.material.opacity);
      json.key("wood").yes(thing.material.texture != nullptr);
    }
    json.close('}');
  }
  return json.close(']').take();
}

int Lab::grab(float x, float y) {
  held_.reset();
  const auto sight = ray(x, y);
  if (!sight)
    return -1;
  const Vector from = camera_.frame.origin, way = *sight;
  const auto met = world_->first_met(from, way, kFar);
  if (!met)
    return -1;
  const Vector at = from + way * met->ahead;
  held_ = Held{.id = things_[met->body - walls()]->id,
               .ahead = met->ahead,
               .height = at.y(),
               .offset = world_->bodies()[met->body].position - at};
  return held_->id;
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

void Lab::set_effects(const Effects &effects) {
  effects_ = effects;
  effects_.sight = between(effects.sight, 1, kFar, kFar);
  bits_.set_sparks(effects.dark);
  if (!effects.bits)
    bits_.clear();
}

void Lab::step(float seconds) {
  if (!(seconds > 1e-5f))
    return;
  // as long as the last picture took, in steps that are not too long
  seconds = std::min(seconds, 0.05f);
  const int steps = seconds > 0.02f ? 2 : 1;
  for (int i = 0; i < steps; i++) {
    const auto index = held_ && held_->to ? index_of(held_->id) : std::nullopt;
    world_->pull.reset();
    if (index)
      world_->pull = crates::World::Pull{.body = walls() + *index, .to = *held_->to};
    world_->step(seconds / static_cast<float>(steps));
    if (!effects_.bits)
      continue;
    bits_.move(seconds / static_cast<float>(steps), world_->gravity);
    for (const auto &hit : world_->hits()) {
      // sparks have the color of a ball, or that of hot metal
      uint16_t color = kHotMetal;
      for (const size_t one : {hit.a, hit.b}) {
        if (one >= walls() && things_[one - walls()]->kind == Kind::Ball)
          color = glow_of(things_[one - walls()]->material.color);
      }
      bits_.scatter(hit, color);
    }
  }
}

std::string Lab::draw_scene(const View &view) {
  const float away = 3.4f * between(view.away, 0.15f, 3, 1);
  const auto [from, at] = eye_round(Vector(0, 0.9f * half_.y(), 0), 1, away, view);
  auto camera = render3d::Camera::looking(from, at);
  camera.field_of_view = kFieldOfView;
  camera.nearest = 0.05f;
  camera.furthest = kFar;
  const bool dark = effects_.dark;
  std::vector<render3d::Lamp> lamps;
  for (size_t i = 0; dark && i < things_.size(); i++) {
    if (things_[i]->kind == Kind::Ball)
      lamps.push_back({.position = body(i).position,
                       .reach = kLampReach,
                       .color = glow_of(things_[i]->material.color),
                       .brightness = kLampBrightness});
  }
  std::optional<render3d::Fog> fog;
  if (effects_.fog)
    fog = {.color = dark ? kNightHaze : kHaze,
           .from = kFogBegins * effects_.sight,
           .to = effects_.sight};
  draw(camera, [&](render3d::Renderer &renderer) {
    renderer.begin(camera_,
                   dark ? kNight : render3d::Light{.direction = kLight, .ambient = kAmbient}, lamps,
                   fog);
    for (size_t i = 0; i < things_.size(); i++) {
      const Thing &thing = *things_[i];
      if (thing.model != nullptr) {
        thing.model->draw(renderer, body(i).frame);
        continue;
      }
      auto material = thing.material;
      if (dark && thing.kind == Kind::Ball) {
        material.lit = false; // it is a lamp
        crates::draw_glow(renderer, body(i).position, thing.size.x(), glow_of(material.color));
      }
      renderer.draw(thing.shape.mesh(), body(i).frame, material);
    }
    for (size_t i = 0; i < inward_.size(); i++)
      renderer.draw(dark ? fine_room_[i].mesh() : render3d::Mesh::of(room_.vertices, inward_[i]),
                    {}, {.texture = kRoomTextures[i], .lit = dark});
    if (effects_.shadows && !dark)
      draw_shadows(renderer);
    bits_.draw(renderer);
  });
  return tell_drawn(0);
}

/// A shadow is on all of a plane. In the crates example the next wall hides what is beyond the
/// edge, but here one can go round the room, and look over its walls and through them from behind.
/// So of a thing at an edge only that part throws its shadow there whose shadow is in the room.
void Lab::draw_shadows(render3d::Renderer &renderer) const {
  const Vector to_light = kLight.normalized(), low(-half_.x(), 0, -half_.z()),
               high(half_.x(), 2 * half_.y(), half_.z());
  for (size_t i = 0; i < things_.size(); i++) {
    const Thing &thing = *things_[i];
    const auto &one = body(i);
    if (thing.material.blend == render3d::Blend::Add)
      continue; // it is only light
    const Frame frame = thing.kind == Kind::Ball ? Frame{.origin = one.position} : one.frame;
    const auto draw = [&](render3d::Shadow shadow) {
      const size_t axis = shadow.normal.x() > 0   ? 0
                          : shadow.normal.y() > 0 ? 1
                                                  : 2,
                   across = (axis + 1) % 3, up = (axis + 2) % 3;
      struct Edge {
        size_t along{0};
        bool upper{false};
      };
      // how far inside of an edge the shadow of a place is
      const auto inside = [&](const Vector &place, const Edge &edge) {
        const float at =
            place[edge.along] - (place[axis] - low[axis]) * to_light[edge.along] / to_light[axis];
        return edge.upper ? high[edge.along] - at : at - low[edge.along];
      };
      std::vector<Edge> crossed;
      for (const Edge &edge :
           {Edge{across, false}, Edge{across, true}, Edge{up, false}, Edge{up, true}}) {
        if (!(inside(one.position, edge) >
              one.reach * std::hypot(1.0f, to_light[edge.along] / to_light[axis])))
          crossed.push_back(edge);
      }
      const auto throw_it = [&](const render3d::Mesh &mesh) {
        Part part;
        for (size_t k = 0; k < crossed.size(); k++)
          part = cut(k == 0 ? mesh : part.mesh(),
                     [&](const Vector &v) { return inside(frame.to_world(v), crossed[k]); });
        if (crossed.empty())
          renderer.draw_shadow(mesh, frame, shadow);
        else if (!part.triangles.empty())
          renderer.draw_shadow(part.mesh(), frame, shadow);
      };
      if (thing.model != nullptr) {
        for (const auto &part : thing.model->parts()) {
          shadow.two_sided = part.material.two_sided;
          throw_it(part.mesh);
        }
        return;
      }
      if (thing.material.blend == render3d::Blend::Mix)
        shadow.opacity *= thing.material.opacity;
      throw_it(thing.kind == Kind::Ball ? thing.disc.mesh() : thing.shape.mesh());
    };
    crates::for_each_shadow(half_, to_light, one.position, one.reach, draw);
  }
}

std::string Lab::scene_program(int id) const {
  const auto index = index_of(id);
  const Thing *thing = index ? things_[*index].get() : nullptr;
  const bool dark = effects_.dark, model = thing != nullptr && thing->model != nullptr;
  std::string text = "using namespace espp::render3d;\n";
  // the light, and the fog
  if (dark)
    text += "const Light light{.ambient = " + written(kNight.ambient, 3) +
            ", .color = 0,\n                  .ambient_color = " + written(kNight.ambient_color) +
            "};\n"
            "// one for each ball. They have to stay where they are until the last draw()\n"
            "const std::array lamps{Lamp{.position = position, .reach = " +
            written(kLampReach, 3) +
            ",\n                            .color = color, .brightness = " +
            written(kLampBrightness, 3) + "}};\n";
  else
    text += "const Light light{.direction = " + written(kLight, 3) +
            ", .ambient = " + written(kAmbient, 3) + "};\n";
  if (effects_.fog)
    text += "const Fog fog{.color = " + written(dark ? kNightHaze : kHaze) +
            ",\n              .from = " + written(kFogBegins * effects_.sight, 2) +
            ", .to = " + written(effects_.sight, 2) + "};\n";
  text += "renderer.begin(camera, light";
  text += dark ? ", lamps" : effects_.fog ? ", {}" : "";
  text += effects_.fog ? ", fog);\n\n" : ");\n\n";

  // a thing
  const auto &material = thing != nullptr ? thing->material : render3d::Material{};
  const bool lamp = dark && thing != nullptr && thing->kind == Kind::Ball;
  const bool solid = material.blend == render3d::Blend::Cover;
  if (model) {
    text += "model.draw(renderer, frame);\n";
  } else {
    text += "renderer.draw(mesh, frame, {";
    if (thing == nullptr || material.texture != nullptr)
      text += ".texture = &texture";
    else
      text += ".color = " + written(material.color);
    if (!material.lit || lamp)
      text += ", .lit = false";
    if (material.two_sided)
      text += ", .two_sided = true";
    if (!solid)
      text += std::string(",\n                            .blend = Blend::") +
              (material.blend == render3d::Blend::Mix ? "Mix" : "Add") +
              ", .opacity = " + written(material.opacity, 2);
    text += "});\n";
  }
  if (effects_.shadows && !dark && material.blend != render3d::Blend::Add) {
    const float opacity = crates::kShadow * (solid ? 1 : material.opacity);
    text += "// its shadow on the floor. On a wall it is another one\n" +
            std::string(model ? "model.draw_shadow(renderer, frame, "
                              : "renderer.draw_shadow(mesh, frame, ") +
            "{.on = Vector(0, 0, 0), .normal = Vector(0, 1, 0),\n" +
            std::string(model ? 36 : 35, ' ') + ".opacity = " + written(opacity, 2) + "});\n";
  }

  // and what is only a picture
  if (dark)
    text +=
        "// the glow round a ball: a texture that is bright in its middle, and black at the rim\n"
        "const Sprite glow{.position = position, .width = size, .height = size, .color = color};\n"
        "renderer.draw_sprites({&glow, 1}, {.texture = &bright, .lit = false,\n"
        "                                   .blend = Blend::Add, .opacity = 0.5f});\n";
  if (effects_.bits && dark)
    text += "// sparks: a Sprite for each, whose `along` is the way that it flies\n"
            "renderer.draw_sprites(sparks, {.lit = false, .blend = Blend::Add});\n";
  else if (effects_.bits)
    text += "// dust: a Sprite for each puff, and a texture that cannot be seen at its rim\n"
            "renderer.draw_sprites(puffs, {.texture = &soft, .blend = Blend::Mix});\n";
  return text + "// and then renderer.render() for each strip\n";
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
    for (const auto &line : outline_of(one)) {
      json.open('[');
      for (const Vector &point : line) {
        if (const auto at = in_picture(one.frame.to_world(point)))
          json.numbers(*at);
        else
          json.open('[').close(']');
      }
      json.close(']');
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
