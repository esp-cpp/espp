// Host tests of the renderer. The judge shares nothing with it: for the middle of each pixel it
// follows the line of sight in double, looks for the nearest triangle on it, and works out what
// is to be seen there. A pixel may also be what is to be seen a hair beside its middle, as at the
// edges, and between two pixels of a texture, either is right.

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <new>
#include <numbers>
#include <numeric>
#include <optional>
#include <random>
#include <ranges>
#include <thread>
#include <vector>

#include <doctest/doctest.h>

#include "render3d.hpp"
#include "render3d_shapes.hpp"

using espp::Quaternion;
using espp::render3d::Blend;
using espp::render3d::Camera;
using espp::render3d::Fog;
using espp::render3d::Frame;
using espp::render3d::kMostVertices;
using espp::render3d::Lamp;
using espp::render3d::Light;
using espp::render3d::Material;
using espp::render3d::Mesh;
using espp::render3d::Renderer;
using espp::render3d::rgb565;
using espp::render3d::Shadow;
using espp::render3d::Shape;
using espp::render3d::Sprite;
using espp::render3d::Texture;
using espp::render3d::Vertex;
using V = espp::Vector3d<float>;
using D = espp::Vector3d<double>;

namespace {
std::atomic<size_t> g_allocations{0};
} // namespace

// count what the test allocates, to check that drawing does not
void *operator new(std::size_t size) {
  g_allocations++;
  if (void *p = std::malloc(size > 0 ? size : 1))
    return p;
  throw std::bad_alloc();
}
void operator delete(void *p) noexcept { std::free(p); }
void operator delete(void *p, std::size_t) noexcept { std::free(p); }

namespace {
constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
constexpr float kInfinity = std::numeric_limits<float>::infinity();
constexpr uint16_t kNothing = 0x0821; // a background that nothing else has
#if defined(ESPP_RENDER3D_GRAY_LIGHT_ON_TEXTURES)
constexpr bool kColoredOnTextures = false;
#else
constexpr bool kColoredOnTextures = true;
#endif

struct Thing {
  Mesh mesh{};
  Frame frame{};
  Material material{};
  bool throws{false}; ///< a shadow: each of Scene::shadows
};
struct Sprites {
  std::vector<Sprite> all{};
  Material material{};
};
struct Scene {
  Camera camera{};
  Light light{};
  std::vector<Thing> things{};
  std::vector<Lamp> lamps{};
  std::vector<Sprites> sprites{};
  std::vector<Shadow> shadows{};
  std::optional<Fog> fog{};
};
/// Put all of it into a picture.
void put(const Scene &scene, Renderer &renderer) {
  renderer.begin(scene.camera, scene.light, scene.lamps, scene.fog);
  for (const auto &thing : scene.things) {
    renderer.draw(thing.mesh, thing.frame, thing.material);
    if (!thing.throws)
      continue;
    for (const Shadow &shadow : scene.shadows)
      renderer.draw_shadow(thing.mesh, thing.frame, shadow);
  }
  for (const auto &sprites : scene.sprites)
    renderer.draw_sprites(sprites.all, sprites.material);
}

/// A whole picture, with a margin round its buffers that nothing may write to.
struct Picture {
  int width{0}, height{0};
  std::vector<uint16_t> pixels{};
  Renderer::Counts counts{};
  uint16_t at(int x, int y) const { return pixels[static_cast<size_t>(y * width + x)]; }
};
Picture draw(const Scene &scene, Renderer &renderer) {
  constexpr size_t kMargin = 64;
  constexpr uint16_t kMark = 0xa55a;
  const auto &config = renderer.config();
  Picture picture{.width = config.width, .height = config.height};
  picture.pixels.resize(static_cast<size_t>(config.width * config.height));
  std::vector<uint16_t> pixels(renderer.strip_pixels() + 2 * kMargin, kMark), depths = pixels;
  const size_t allocated = g_allocations;
  put(scene, renderer);
  bool good = true;
  for (size_t strip = 0; strip < renderer.strips(); strip++) {
    const size_t count =
        static_cast<size_t>(renderer.lines(strip)) * static_cast<size_t>(config.width);
    good = good && renderer.render(strip, std::span(pixels).subspan(kMargin, count),
                                   std::span(depths).subspan(kMargin, count));
    std::copy_n(pixels.begin() + kMargin, count,
                picture.pixels.begin() + renderer.first_line(strip) * config.width);
    for (const auto *buffer : {&pixels, &depths}) {
      good =
          good &&
          std::all_of(buffer->begin(), buffer->begin() + kMargin,
                      [&](uint16_t v) { return v == kMark; }) &&
          std::all_of(buffer->begin() + static_cast<std::ptrdiff_t>(kMargin + count), buffer->end(),
                      [&](uint16_t v) { return v == kMark || strip + 1 == renderer.strips(); });
    }
  }
  CHECK(g_allocations == allocated);
  CHECK(good);
  picture.counts = renderer.counts();
  return picture;
}
Renderer::Config config_of(int width = 80, int height = 60, int strip_height = 16) {
  return {.width = width,
          .height = height,
          .strip_height = strip_height,
          .max_vertices = 20000,
          .max_triangles = 20000,
          .background = kNothing};
}
Picture draw(const Scene &scene, const Renderer::Config &config = config_of()) {
  Renderer renderer(config);
  REQUIRE(renderer.is_valid());
  return draw(scene, renderer);
}

/// How many pixels are not the same in both.
size_t differing(const std::vector<uint16_t> &a, const std::vector<uint16_t> &b) {
  if (a.size() != b.size())
    return std::max(a.size(), b.size());
  size_t count = 0;
  for (size_t i = 0; i < a.size(); i++)
    count += a[i] != b[i];
  return count;
}
size_t differing(const Picture &a, const Picture &b) { return differing(a.pixels, b.pixels); }

D exact(const V &v) { return D(v.x(), v.y(), v.z()); }

/// What the judge sees along a line through a point of the picture: colors that are right there,
/// how far away it is, and what is behind it if that is about as near.
struct Seen {
  double z{std::numeric_limits<double>::infinity()};
  std::array<double, 3> low{}, high{}; ///< the color, 0 to 1 each, is from one to the other
};
std::array<double, 3> channels(uint16_t c) {
  return {(c >> 11) / 31.0, ((c >> 5) & 63) / 63.0, (c & 31) / 31.0};
}
/// A triangle as the camera sees it.
struct Facet {
  const Thing *thing{nullptr};
  std::array<const Vertex *, 3> vertices{};
  std::array<D, 3> at{}; ///< its corners, x to the right, y down and z ahead
  std::array<std::array<double, 3>, 3> bright{}; ///< and how much red, green, blue falls on them
  std::array<uint16_t, 3> colors{};              ///< without a texture
};
/// How much light falls on a place, of each color.
std::array<double, 3> light_on(const Scene &scene, const D &place, const D &normal) {
  const double ambient = std::clamp(double(scene.light.ambient), 0.0, 1.0),
               facing = std::max(normal.dot(exact(scene.light.direction).normalized()), 0.0);
  std::array<double, 3> all{};
  for (size_t c = 0; c < 3; c++)
    all[c] = channels(scene.light.ambient_color)[c] * ambient +
             channels(scene.light.color)[c] * (1 - ambient) * std::min(facing, 1.0);
  for (const Lamp &lamp : scene.lamps) {
    const D way = exact(lamp.position) - place;
    const double away = std::sqrt(way.magnitude_squared()), share = away / double(lamp.reach);
    if (!(share < 1) || !(away > 0))
      continue;
    const double falls = double(lamp.brightness) * std::max(normal.dot(way) / away, 0.0) *
                         std::pow(1 - share * share, 2);
    for (size_t c = 0; c < 3; c++)
      all[c] += channels(lamp.color)[c] * falls;
  }
  // (nothing is brighter than it is)
  std::replace_if(
      all.begin(), all.end(), [](double part) { return part > 1; }, 1.0);
  return all;
}
std::vector<Facet> facets_of(const Scene &scene) {
  const auto turned = [](const Frame &f, const D &v) {
    return exact(f.axes[0]) * v.x() + exact(f.axes[1]) * v.y() + exact(f.axes[2]) * v.z();
  };
  const Frame &camera = scene.camera.frame;
  std::vector<Facet> facets;
  for (const auto &thing : scene.things) {
    const auto &of = thing.mesh.triangles;
    for (size_t t = 0; t + 2 < of.size(); t += 3) {
      Facet facet{.thing = &thing};
      for (size_t i = 0; i < 3; i++) {
        const Vertex &vertex = thing.mesh.vertices[of[t + i]];
        const D place = exact(thing.frame.origin) + turned(thing.frame, exact(vertex.position));
        const D way = place - exact(camera.origin);
        facet.vertices[i] = &vertex;
        facet.at[i] = D(exact(camera.axes[0]).dot(way), exact(camera.axes[1]).dot(way),
                        exact(camera.axes[2]).dot(way));
        facet.bright[i] = {1, 1, 1};
        if (thing.material.lit)
          facet.bright[i] = light_on(scene, place, turned(thing.frame, exact(vertex.normal)));
        facet.colors[i] =
            thing.mesh.colors.empty() ? thing.material.color : thing.mesh.colors[of[t + i]];
      }
      facets.push_back(facet);
    }
  }
  return facets;
}
std::vector<Seen> look(const std::vector<Facet> &facets, const Camera &camera, int width,
                       int height, double px, double py) {
  const double slope = std::tan(double(camera.field_of_view) / 2) / (height / 2.0);
  const D way((px - width / 2.0) * slope, (py - height / 2.0) * slope, 1);
  std::vector<Seen> all;
  for (const auto &facet : facets) {
    const auto &[a, b, c] = facet.at;
    const Material &material = facet.thing->material;
    const D ab = b - a, ac = c - a, across = way.cross(ac);
    const double volume = ab.dot(across);
    // (against the way is seen from outside)
    if (!(std::abs(volume) > 0) || (volume < 0 && !material.two_sided))
      continue;
    const D from = a * -1.0;
    const double s = from.dot(across) / volume;
    if (!(s >= 0 && s <= 1))
      continue;
    const D q = from.cross(ab);
    const double r = way.dot(q) / volume, z = ac.dot(q) / volume;
    if (!(r >= 0 && s + r <= 1 && z >= double(camera.nearest) && z <= double(camera.furthest)))
      continue;
    const auto mix = [&](double at_a, double at_b, double at_c) {
      return at_a + (at_b - at_a) * s + (at_c - at_a) * r;
    };
    // Light and colors go evenly over the picture, not over the surface. In a triangle that has
    // to be cut they do in each of its parts, so all there is to say is that they are between
    // those of its corners
    const double pa = (1 - s - r) * a.z() / z, pb = s * b.z() / z, pc = r * c.z() / z;
    const bool in_parts = std::any_of(facet.at.begin(), facet.at.end(), [&](const D &p) {
      return !(p.z() >= double(camera.nearest) && p.z() <= double(camera.furthest) &&
               std::abs(p.x()) < 4095 * slope * p.z() && std::abs(p.y()) < 4095 * slope * p.z());
    });
    const auto even = [&](double at_a, double at_b, double at_c) {
      if (in_parts)
        return std::array{std::min({at_a, at_b, at_c}), std::max({at_a, at_b, at_c})};
      const double at = at_a * pa + at_b * pb + at_c * pc;
      return std::array{at, at};
    };
    Seen seen{.z = z};
    const auto &v = facet.vertices;
    const auto &bright = facet.bright;
    if (const auto *texture = material.texture) {
      const auto texel = [](double share, int size) {
        const auto i = static_cast<int64_t>(std::floor(share * size));
        return static_cast<size_t>(((i % size) + size) % size);
      };
      const size_t x = texel(mix(v[0]->u, v[1]->u, v[2]->u), texture->width());
      const size_t y = texel(mix(v[0]->v, v[1]->v, v[2]->v), texture->height());
      const uint16_t color = texture->texels[y * static_cast<size_t>(texture->width()) + x];
      if (texture->transparent && color == *texture->transparent)
        continue;
      const auto full = channels(color);
      for (size_t i = 0; i < 3; i++) { // (and how bright is one of 1/32 to 32/32)
        const auto most = [&](size_t corner) {
          const auto &[red, green, blue] = bright[corner];
          const double gray = 0.299 * red + 0.587 * green + 0.114 * blue;
          return kColoredOnTextures ? bright[corner][i] : gray;
        };
        const auto light = even(most(0), most(1), most(2));
        seen.low[i] = full[i] * (light[0] - 1 / 32.0);
        seen.high[i] = full[i] * (light[1] + 1 / 32.0);
      }
    } else {
      const std::array full{channels(facet.colors[0]), channels(facet.colors[1]),
                            channels(facet.colors[2])};
      for (size_t i = 0; i < 3; i++) {
        const auto at = [&](size_t corner) { return full[corner][i] * bright[corner][i]; };
        const auto from_to = even(at(0), at(1), at(2));
        seen.low[i] = from_to[0];
        seen.high[i] = from_to[1];
      }
    }
    all.push_back(seen);
  }
  std::sort(all.begin(), all.end(), [](const Seen &a, const Seen &b) { return a.z < b.z; });
  // what is as near as makes no difference to a depth
  if (!all.empty()) {
    const double least = all.front().z;
    std::erase_if(all, [&](const Seen &s) { return s.z > least * (1 + 1.0 / 1500); });
  }
  return all;
}

/// How many pixels are not what the judge sees at their middle or `beside` it.
struct Judged {
  int wrong{0}, seen{0};
  int x{-1}, y{-1}; ///< the first that is wrong
};
/// @param below How far above or below it, where that is less.
/// @param times And how many times as far each way. (On a texture whose pixels are many times as
/// large as those of the picture, one of them may end up to 1/16 of itself off.)
Judged judge(const Scene &scene, const Picture &picture, double below = 0.02, double times = 1) {
  Judged judged;
  const auto facets = facets_of(scene);
  for (int y = 0; y < picture.height; y++) {
    for (int x = 0; x < picture.width; x++) {
      const uint16_t pixel = picture.at(x, y);
      const auto is = channels(pixel);
      const auto fits = [&](double dx, double dy) {
        const auto all =
            look(facets, scene.camera, picture.width, picture.height, x + 0.5 + dx, y + 0.5 + dy);
        if (all.empty())
          return pixel == kNothing;
        return std::any_of(all.begin(), all.end(), [&](const Seen &seen) {
          // (rounded to 8 bits, and then to 5 or 6: dark ones down and bright ones up)
          for (size_t i = 0; i < 3; i++) {
            const double step = i == 1 ? 1 / 63.0 : 1 / 31.0;
            if (is[i] > seen.high[i] + (seen.high[i] + 0.1) * step + 0.003 ||
                is[i] < seen.low[i] - (1.1 - seen.low[i]) * step - 0.003)
              return false;
          }
          return true;
        });
      };
      judged.seen += pixel != kNothing;
      bool good = fits(0, 0);
      // (what is on a texture may be off by up to 1/4 of a pixel along a line, but not where it
      // ends)
      for (const double far : {0.01, 0.02, 0.05, 0.1, 0.15, 0.2, 0.25, 0.3}) {
        for (const double x_off : {-far, 0.0, far}) {
          for (const double y_off : {-std::min(far, below), 0.0, std::min(far, below)})
            good = good || fits(x_off * times, y_off * times);
        }
      }
      if (good)
        continue;
      if (judged.wrong++ == 0) {
        judged.x = x;
        judged.y = y;
      }
    }
  }
  return judged;
}

class Random {
public:
  explicit Random(uint32_t seed)
      : engine_(seed) {}
  float operator()(float low = -1, float high = 1) {
    return low + (high - low) * static_cast<float>(engine_() >> 8) / 16777216.0f;
  }
  size_t below(size_t n) { return engine_() % n; }
  V vector(float most = 1) { return V((*this)(), (*this)(), (*this)()) * most; }
  Frame frame(const V &at) {
    V axis = vector();
    if (!(axis.magnitude_squared() > 0.01f))
      axis = V::unit_x();
    return Frame::from(at, Quaternion<float>::from_axis_angle(axis.normalized(), (*this)(-3, 3)));
  }

private:
  std::mt19937 engine_;
};

/// A texture of 2^log2 pixels each way, each of them unlike those beside it.
std::vector<uint16_t> pattern(int log2_width, int log2_height, uint32_t seed = 3) {
  Random random(seed);
  std::vector<uint16_t> texels(size_t(1) << (log2_width + log2_height));
  std::generate(texels.begin(), texels.end(),
                [&] { return static_cast<uint16_t>(random.below(65536)); });
  return texels;
}
Camera camera_at(const V &from, const V &at = {}) {
  Camera camera = Camera::looking(from, at);
  camera.nearest = 0.1f;
  camera.furthest = 200;
  return camera;
}
} // namespace

TEST_CASE("a box is where it should be, as large and as bright") {
  const Shape box = espp::render3d::make_box(V(1, 1, 1));
  Scene scene{.camera = camera_at(V(0, 0, 5)),
              .light = {.direction = V(0, 0, 1), .ambient = 0.2f},
              .things = {{.mesh = box.mesh(), .material = {.color = rgb565(255, 0, 0)}}}};
  scene.camera.field_of_view = 2 * std::atan(0.5f); // 1 high at a distance of 1
  const auto picture = draw(scene, config_of(100, 100));
  // its near side is 4 away and 2 high: 50 of the 100 lines
  int across = 0, down = 0;
  for (int i = 0; i < 100; i++) {
    across += picture.at(i, 50) != kNothing;
    down += picture.at(50, i) != kNothing;
  }
  CHECK(across == 50);
  CHECK(down == 50);
  CHECK(picture.at(25, 50) == rgb565(255, 0, 0)); // full in the light
  CHECK(picture.at(24, 50) == kNothing);
  CHECK(picture.at(50, 25) == rgb565(255, 0, 0));
  CHECK(picture.at(50, 24) == kNothing);
  CHECK(picture.counts.triangles == 12);
  CHECK(picture.counts.triangles_drawn == 2);
  // turned away from the light only the ambient is left, 1/5
  scene.light.direction = V(0, 0, -1);
  CHECK((draw(scene, config_of(100, 100)).at(50, 50) >> 11) == 6);
  scene.things[0].material.lit = false;
  CHECK(draw(scene, config_of(100, 100)).at(50, 50) == rgb565(255, 0, 0));
}

TEST_CASE("up is up, right is right, and what is nearer hides what is behind it") {
  const Shape box = espp::render3d::make_box(V(0.2f, 0.2f, 0.2f));
  const auto thing = [&](const V &at, uint16_t color) {
    return Thing{box.mesh(), {.origin = at}, {.color = color, .lit = false}};
  };
  constexpr uint16_t kRed = 0xf800, kGreen = 0x07e0, kBlue = 0x001f, kWhite = 0xffff;
  // seen from +z, x is to the right and y up
  Scene scene{.camera = camera_at(V(0, 0, 4)),
              .things = {thing(V(1, 0, 0), kRed), thing(V(0, 1, 0), kGreen),
                         thing(V(0, 0, 0), kBlue), thing(V(0, 0, -1), kWhite)}};
  for (int order = 0; order < 2; order++) {
    const auto picture = draw(scene);
    const auto where = [&](uint16_t color) {
      double x = 0, y = 0;
      int count = 0;
      for (int i = 0; i < picture.height; i++) {
        for (int j = 0; j < picture.width; j++) {
          if (picture.at(j, i) != color)
            continue;
          x += j - (picture.width - 1) / 2.0;
          y += i - (picture.height - 1) / 2.0;
          count++;
        }
      }
      return std::array{x / count, y / count, double(count)};
    };
    CHECK(where(kRed)[0] > 10);
    CHECK(std::abs(where(kRed)[1]) < 1);
    CHECK(where(kGreen)[1] < -10);
    CHECK(std::abs(where(kGreen)[0]) < 1);
    CHECK(std::abs(where(kBlue)[0]) < 1);
    CHECK(where(kWhite)[2] == 0); // right behind the blue one
    std::reverse(scene.things.begin(), scene.things.end());
  }
}

TEST_CASE("random scenes are what the judge sees") {
  const auto small = pattern(3, 2), large = pattern(5, 6), leaf = pattern(4, 4, 9);
  const Texture textures[] = {{small.data(), 3, 2}, {large.data(), 5, 6}, {leaf.data(), 4, 4}};
  int seen = 0, wrong = 0;
  for (uint32_t seed = 0; seed < 80; seed++) {
    Random random(seed);
    std::vector<Shape> shapes;
    std::vector<std::vector<uint16_t>> colors;
    std::vector<Texture> cut_out;
    shapes.reserve(16);
    colors.reserve(16);
    cut_out.reserve(16);
    Scene scene{.camera = camera_at(random.vector(3) + V(0, 0, 5), random.vector()),
                .light = {.direction = random.vector(), .ambient = random(0, 1)}};
    if (seed % 2 == 1) { // light of any color, and lamps
      const auto color = [&] { return static_cast<uint16_t>(random.below(65536)); };
      scene.light.color = color();
      scene.light.ambient_color = color();
      scene.light.ambient *= random(0, 1);
      for (size_t i = random.below(Renderer::kMostLamps + 1); i > 0; i--)
        scene.lamps.push_back({.position = random.vector(3),
                               .reach = random(0.5f, 6),
                               .color = color(),
                               .brightness = random(0.2f, 3)});
    }
    scene.camera.field_of_view = random(0.3f, 2.2f);
    scene.camera.nearest = random(0.05f, 1);
    if (random.below(3) == 0)
      scene.camera.furthest = random(4, 9);
    const size_t things = 1 + random.below(8);
    for (size_t i = 0; i < things; i++) {
      switch (random.below(4)) {
      case 0:
        shapes.push_back(
            espp::render3d::make_box(V(random(0.1f, 2), random(0.1f, 2), random(0.1f, 2)),
                                     random.vector(), random(0.2f, 3)));
        break;
      case 1:
        shapes.push_back(espp::render3d::make_ball(random(0.2f, 1.5f), random.vector(),
                                                   4 + int(random.below(20))));
        break;
      case 2:
        shapes.push_back(espp::render3d::make_floor(random(1, 20), random(1, 20), random(0.5f, 12),
                                                    1 + int(random.below(6))));
        break;
      default: { // triangles anywhere, near the camera and behind it as well
        Shape soup;
        for (uint16_t k = 0; k < 12; k++) {
          soup.vertices.push_back({.position = random.vector(6),
                                   .normal = random.vector().normalized(),
                                   .u = random(-2, 2),
                                   .v = random(-2, 2)});
          soup.triangles.push_back(k);
        }
        shapes.push_back(soup);
      }
      }
      Thing thing{.mesh = shapes.back().mesh(),
                  .frame = random.frame(random.vector(2)),
                  .material = {.color = static_cast<uint16_t>(random.below(65536)),
                               .lit = random.below(3) > 0,
                               .two_sided = random.below(3) == 0}};
      const size_t look = random.below(5);
      if (look < 3) {
        thing.material.texture = &textures[look];
        if (random.below(3) == 0) { // without one of its colors
          cut_out.push_back(textures[look]);
          cut_out.back().transparent = textures[look].texels[random.below(16)];
          thing.material.texture = &cut_out.back();
        }
      } else if (look == 3) {
        colors.emplace_back();
        for (size_t k = 0; k < shapes.back().vertices.size(); k++)
          colors.back().push_back(static_cast<uint16_t>(random.below(65536)));
        thing.mesh.colors = colors.back();
      }
      scene.things.push_back(thing);
    }
    const auto picture = draw(scene, config_of(64, 48, 1 + int(random.below(48))));
    CHECK(picture.counts.left_out == 0);
    const auto judged = judge(scene, picture);
    CAPTURE(seed);
    CAPTURE(judged.x);
    CAPTURE(judged.y);
    // (a few, where dozens of a texture's pixels are in one of the picture's: any may be seen)
    CHECK(judged.wrong <= 12);
    wrong += judged.wrong;
    seen += judged.seen;
  }
  CHECK(seen > 80000);
  CHECK(wrong < seen / 3000);
  MESSAGE(wrong << " of " << seen << " pixels are not what the judge sees");
}

namespace {
/// A room with a few things in it, seen from inside.
struct Room {
  std::vector<uint16_t> texels = pattern(4, 4);
  Texture texture{texels.data(), 4, 4};
  Shape walls = espp::render3d::make_box(V(6, 3, 6), {}, 4), ball = espp::render3d::make_ball(0.8f),
        crate = espp::render3d::make_box(V(0.7f, 0.7f, 0.7f)),
        bar = espp::render3d::make_capsule(V(-1, 0, 0), V(1, 0.5f, 0), 0.2f);
  std::vector<uint16_t> inward{};
  Scene scene{};
  explicit Room(uint32_t seed) {
    for (size_t i = 0; i + 2 < walls.triangles.size(); i += 3)
      inward.insert(inward.end(),
                    {walls.triangles[i], walls.triangles[i + 2], walls.triangles[i + 1]});
    Random random(seed);
    scene.camera = camera_at(random.vector(2.5f), random.vector(2));
    scene.things.push_back(
        {Mesh::of(walls.vertices, inward), {}, {.texture = &texture, .lit = false}});
    for (int i = 0; i < 6; i++) {
      const Shape &shape = i % 3 == 0 ? ball : (i % 3 == 1 ? crate : bar);
      scene.things.push_back({shape.mesh(),
                              random.frame(random.vector(3)),
                              {.texture = i % 2 ? &texture : nullptr,
                               .color = static_cast<uint16_t>(random.below(65536))}});
    }
  }
};
} // namespace

TEST_CASE("a picture is the same in strips of any height, and by two tasks at once") {
  for (uint32_t seed = 0; seed < 6; seed++) {
    const Room room(seed);
    const auto whole = draw(room.scene, config_of(120, 90, 90));
    CHECK(std::none_of(whole.pixels.begin(), whole.pixels.end(),
                       [](uint16_t p) { return p == kNothing; })); // there is a wall everywhere
    for (const int height : {1, 7, 32, 89, 500}) {
      CAPTURE(height);
      CHECK(differing(draw(room.scene, config_of(120, 90, height)), whole) == 0);
    }
    Renderer renderer(config_of(120, 90, 8));
    renderer.begin(room.scene.camera, room.scene.light);
    for (const auto &thing : room.scene.things)
      renderer.draw(thing.mesh, thing.frame, thing.material);
    std::vector<uint16_t> pixels(120 * 96);
    std::atomic<size_t> next{0};
    const auto work = [&] {
      std::vector<uint16_t> depths(renderer.strip_pixels());
      for (size_t strip; (strip = next++) < renderer.strips();)
        renderer.render(strip, std::span(pixels).subspan(strip * 120 * 8, 120 * 8), depths);
    };
    std::thread other(work);
    work();
    other.join();
    pixels.resize(whole.pixels.size());
    CHECK(differing(pixels, whole.pixels) == 0);
  }
}

TEST_CASE("the order that things are drawn in makes no difference") {
  for (uint32_t seed = 10; seed < 20; seed++) {
    Room room(seed);
    const auto one = draw(room.scene);
    std::reverse(room.scene.things.begin(), room.scene.things.end());
    CHECK(differing(draw(room.scene), one) == 0);
    std::rotate(room.scene.things.begin(), room.scene.things.begin() + 3, room.scene.things.end());
    CHECK(differing(draw(room.scene), one) == 0);
  }
}

TEST_CASE("triangles that share an edge leave no gap and do not overlap") {
  // A bumpy sheet over the whole picture, each of its triangles in a color of its own, and not so
  // bumpy that any of it is behind another. Every second time so near that many of them are cut
  constexpr int kSide = 24;
  // (the last few are ones in which it showed that an edge was not cut at the same point twice)
  std::vector<uint32_t> seeds(40);
  std::iota(seeds.begin(), seeds.end(), 0);
  seeds.insert(seeds.end(), {1317, 12113, 14533, 15231, 15931, 30375});
  for (const uint32_t seed : seeds) {
    Random random(seed);
    std::vector<Vertex> vertices;
    std::vector<uint16_t> triangles, colors;
    std::vector<std::array<V, 3>> pieces;
    const bool close = seed % 2;
    std::array<std::array<V, kSide + 1>, kSide + 1> corners;
    for (int y = 0; y <= kSide; y++) {
      for (int x = 0; x <= kSide; x++) {
        const bool rim = x == 0 || y == 0 || x == kSide || y == kSide;
        const float move = rim ? 0 : 0.2f;
        corners[size_t(y)][size_t(x)] =
            V(float(x) - kSide / 2 + move * random(), float(y) - kSide / 2 + move * random(),
              random(-0.1f, 0.1f));
      }
    }
    for (int y = 0; y < kSide; y++) {
      for (int x = 0; x < kSide; x++) {
        const auto at = [&](int i, int j) { return corners[size_t(y + j)][size_t(x + i)]; };
        pieces.push_back({at(0, 0), at(1, 0), at(1, 1)});
        pieces.push_back({at(0, 0), at(1, 1), at(0, 1)});
      }
    }
    for (const auto &piece : pieces) {
      const auto color = static_cast<uint16_t>(0x1000 + pieces.size() - triangles.size() / 3);
      for (const V &corner : piece) {
        triangles.push_back(static_cast<uint16_t>(vertices.size()));
        vertices.push_back({.position = corner, .normal = V::unit_z()});
        colors.push_back(color);
      }
    }
    const V below(random(), random(), 0), beside = random.vector(close ? 0.08f : 1);
    Scene scene{
        .camera = camera_at(below + V(beside.x(), beside.y(), close ? 0.35f : 4), below),
        .things = {{Mesh::of(vertices, triangles, colors), {}, {.lit = false, .two_sided = true}}}};
    scene.camera.nearest = close ? 0.3f : 0.1f;
    scene.camera.field_of_view = 1.0f;
    const auto picture = draw(scene, config_of(160, 120, 40));
    CAPTURE(seed);
    if (!close) // (from near by one looks through it)
      CHECK(std::count(picture.pixels.begin(), picture.pixels.end(), kNothing) == 0);
    // each pixel is of one triangle: whichever is drawn first, it is the same one
    for (size_t i = 0; i < triangles.size() / 2; i += 3) {
      for (size_t k = 0; k < 3; k++)
        std::swap(triangles[i + k], triangles[triangles.size() - 3 - i + k]);
    }
    CHECK(differing(draw(scene, config_of(160, 120, 40)), picture) == 0);
  }
}

TEST_CASE("what is behind the camera, beside the picture or too far away is not drawn") {
  const Shape ball = espp::render3d::make_ball(1);
  Scene scene{.camera = camera_at(V(0, 0, 0), V(0, 0, 1)), .things = {{.mesh = ball.mesh()}}};
  scene.camera.furthest = 50;
  const auto drawn = [&](const V &at) {
    scene.things[0].frame.origin = at;
    const auto picture = draw(scene);
    const auto pixels = std::count_if(picture.pixels.begin(), picture.pixels.end(),
                                      [](uint16_t p) { return p != kNothing; });
    CHECK((picture.counts.meshes_drawn == 1) == (pixels > 0));
    return pixels;
  };
  CHECK(drawn(V(0, 0, 5)) > 100);
  CHECK(drawn(V(0, 0, -5)) == 0);
  CHECK(drawn(V(0, 0, 60)) == 0);
  CHECK(drawn(V(0, 0, 50)) > 0); // half of it is in reach
  CHECK(drawn(V(20, 0, 5)) == 0);
  CHECK(drawn(V(0, -20, 5)) == 0);
  // from inside there is nothing to see of it, but with both sides all round
  CHECK(drawn(V(0, 0, 0)) == 0);
  scene.things[0].material.two_sided = true;
  CHECK(drawn(V(0, 0, 0)) == 80 * 60);
}

TEST_CASE("a thing at the rim of the view is drawn as far as it is in view") {
  Random random(8);
  int partly = 0;
  for (int n = 0; n < 400; n++) {
    const Shape ball = espp::render3d::make_ball(random(0.1f, 2), random.vector(), 8);
    Scene scene{.camera = camera_at(V(), random.vector()), .things = {{.mesh = ball.mesh()}}};
    scene.camera.furthest = 6;
    scene.camera.nearest = 0.5f;
    scene.things[0].frame = random.frame(random.vector(7));
    scene.things[0].material.two_sided = true;
    const auto picture = draw(scene);
    scene.things[0].mesh.radius = 100; // now it is looked at in any case
    CHECK(differing(draw(scene), picture) == 0);
    const auto seen =
        picture.pixels.size() -
        static_cast<size_t>(std::count(picture.pixels.begin(), picture.pixels.end(), kNothing));
    partly += seen > 0 && seen < 200;
  }
  CHECK(partly > 20);
}

TEST_CASE("a triangle that is cut at every side") {
  const std::array<uint16_t, 3> of{0, 1, 2};
  const auto vertices_of = [&](const std::array<V, 3> &at, float furthest) {
    std::array<Vertex, 3> corners{};
    for (size_t i = 0; i < 3; i++)
      corners[i] = {.position = at[i], .normal = V::unit_z()};
    Scene scene{.camera = {.furthest = furthest},
                .things = {{Mesh::of(corners, of), {}, {.lit = false, .two_sided = true}}}};
    return draw(scene, config_of(320, 240, 240)).counts.vertices;
  };
  CHECK(vertices_of({V(-1, -1, 5), V(1, -1, 5), V(0, 1, 5)}, 100) == 3);
  // each of the six sides takes a corner off, and none of the nine that are left is lost
  CHECK(vertices_of(
            {V(-761.5f, -1263.6f, 100.8f), V(-136.1f, 433.1f, -152.0f), V(1017.2f, 865.9f, 80.6f)},
            100) == 3 + 9);
  // This one lies along where two sides meet, so whether a point is within either is no more than
  // rounding, and it goes in and out more often than a triangle can. (The sanitizer looks at this.)
  CHECK(vertices_of({V(-0x1.40d07ap+13f, 0x1.40d07cp+13f, 0x1.13459ep+9f),
                     V(-0x1.c94a1p+0f, 0x1.c94a12p+0f, 0x1.885f84p-4f),
                     V(-0x1.75627cp+2f, 0x1.75628p+2f, 0x1.406122p-2f)},
                    0x1.0839fcp+9f) <= 3 + 10);

  // the colors are cut as well: of a wall from black to white, a mile wide, the middle is grey
  std::array<Vertex, 4> corners{};
  for (size_t i = 0; i < 4; i++)
    corners[i].position = V(i % 2 ? 1600.0f : -1600.0f, i < 2 ? -9.0f : 9.0f, 1);
  const std::array<uint16_t, 6> both{0, 1, 2, 2, 1, 3};
  const std::array<uint16_t, 4> colors{0, 0xffff, 0, 0xffff};
  const auto wall =
      draw({.things = {{Mesh::of(corners, both, colors), {}, {.lit = false, .two_sided = true}}}});
  CHECK(wall.counts.vertices > 8);
  for (const int x : {0, 40, 79})
    CHECK(std::abs((wall.at(x, 30) >> 5 & 63) - 32) <= 1);
}

TEST_CASE("a sheet that is seen edge-on is no nearer than it is") {
  // A wall that fills the picture, 2 ahead, and behind it a large sheet, almost in a plane with the
  // camera. Its nearest corner is beside the picture; all that could be seen of it is 3.7 away.
  const Shape wall = espp::render3d::make_box(V(20, 20, 0.05f), V(0, 0, 2.05f));
  const std::array<uint16_t, 3> of{0, 1, 2};
  Renderer renderer(config_of(320, 240, 240));
  size_t seen = 0;
  for (int turn = 0; turn < 12; turn++) {
    for (int n = -50; n <= 50; n++) {
      const float tilt = 0.2f + 0.1f * float(turn), off = 8e-6f * float(n);
      const auto at = [&](float ahead, float beside) {
        return V(std::cos(tilt), std::sin(tilt), 0) * (-1.3125f - 0.375f * ahead) +
               V(-std::sin(tilt), std::cos(tilt), 0) * beside + V(0, 0, ahead);
      };
      const std::array<Vertex, 3> sheet{Vertex{.position = at(0.5f, 0)},
                                        Vertex{.position = at(40, 40 * off)},
                                        Vertex{.position = at(8, -8 * off)}};
      const auto picture = draw({.things = {{wall.mesh(), {}, {.color = 0x001f, .lit = false}},
                                            {Mesh::of(sheet, of),
                                             {},
                                             {.color = 0xf800, .lit = false, .two_sided = true}}}},
                                renderer);
      seen += std::any_of(picture.pixels.begin(), picture.pixels.end(),
                          [](uint16_t p) { return p == 0xf800; });
    }
  }
  CHECK(seen == 0);
}

TEST_CASE("a texture is upright, repeats, and may leave pixels out") {
  constexpr uint16_t kRed = 0xf800, kGreen = 0x07e0, kBlue = 0x001f, kWhite = 0xffff;
  const std::array<uint16_t, 4> texels{kRed, kGreen, kBlue, kWhite};
  Texture texture{texels.data(), 1, 1};
  const Shape box = espp::render3d::make_box(V(1, 1, 1));
  Scene scene{.camera = camera_at(V(0, 0, 4)),
              .things = {{.mesh = box.mesh(), .material = {.texture = &texture, .lit = false}}}};
  auto picture = draw(scene);
  CHECK(picture.at(30, 20) == kRed);
  CHECK(picture.at(50, 20) == kGreen);
  CHECK(picture.at(30, 40) == kBlue);
  CHECK(picture.at(50, 40) == kWhite);
  texture.transparent = kGreen;
  picture = draw(scene);
  CHECK(picture.at(30, 20) == kRed);
  CHECK(picture.at(50, 20) == kNothing); // (the far side is seen from behind)
  constexpr uint16_t kYellow = 0xffe0;
  scene.things.push_back({.mesh = box.mesh(),
                          .frame = {.origin = V(0, 0, -4)},
                          .material = {.color = kYellow, .lit = false}});
  picture = draw(scene);
  CHECK(picture.at(30, 20) == kRed);
  CHECK(picture.at(45, 25) == kYellow); // what is behind it shows there
  scene.things.pop_back();
  // the same three times across and down
  texture.transparent.reset();
  const Shape thrice = espp::render3d::make_box(V(1, 1, 1), {}, 3);
  scene.things[0].mesh = thrice.mesh();
  picture = draw(scene, config_of(240, 240));
  int changes = 0;
  for (int x = 60; x < 180; x++)
    changes += picture.at(x, 90) != picture.at(x + 1, 90) && picture.at(x + 1, 90) != kNothing &&
               picture.at(x, 90) != kNothing;
  CHECK(changes == 5);
  // and a long way on it is the same again, also a large one
  const auto many = pattern(8, 8);
  const Texture large{many.data(), 8, 8};
  scene.things[0].material.texture = &large;
  Shape beyond = box;
  for (auto &vertex : beyond.vertices) {
    vertex.u += 300;
    vertex.v -= 500;
  }
  scene.things[0].mesh = box.mesh();
  picture = draw(scene);
  scene.things[0].mesh = beyond.mesh();
  CHECK(differing(draw(scene), picture) < 30); // (300.1 is not as exact as 0.1)
}

TEST_CASE("a texture with a palette is the same as one with those colors") {
  Random random(31);
  size_t seen = 0, with_holes = 0;
  for (int run = 0; run < 1500; run++) {
    CAPTURE(run);
    const int bits = random.below(2) ? 4 : 8;
    const auto log2_width = static_cast<uint8_t>(random.below(9)),
               log2_height = static_cast<uint8_t>(random.below(9));
    const size_t count = size_t(1) << (log2_width + log2_height), most = size_t(1) << bits;
    // (all of it in memory of just the right size)
    std::vector<uint16_t> colors(most), texels(count);
    std::generate(colors.begin(), colors.end(),
                  [&] { return static_cast<uint16_t>(random.below(65536)); });
    constexpr uint16_t kHole = 0xf81f;
    std::replace(colors.begin(), colors.end(), kHole, uint16_t(0));
    const size_t opacities = random.below(2) ? 0 : random.below(3) ? 1 + random.below(most) : most;
    std::vector<uint8_t> opacity(opacities), indices(bits == 8 ? count : (count + 1) / 2);
    std::generate(opacity.begin(), opacity.end(), [&] {
      return static_cast<uint8_t>(std::array{0, 127, 128, 255}[random.below(4)]);
    });
    for (size_t i = 0; i < count; i++) {
      const auto index = static_cast<size_t>(random.below(most));
      if (bits == 8)
        indices[i] = static_cast<uint8_t>(index);
      else
        indices[i / 2] = static_cast<uint8_t>(indices[i / 2] | index << (i % 2 == 0 ? 4 : 0));
      const bool is_hole = index < opacity.size() && opacity[index] < 128;
      texels[i] = is_hole ? kHole : colors[index];
    }
    const Texture own{.texels = texels.data(),
                      .log2_width = log2_width,
                      .log2_height = log2_height,
                      .transparent = kHole},
        indexed{.log2_width = log2_width,
                .log2_height = log2_height,
                .indices = indices.data(),
                .bits = static_cast<uint8_t>(bits),
                .palette = {.colors = colors, .opacity = opacity}};
    REQUIRE(indexed.is_valid());
    const Shape box = espp::render3d::make_box(V(1, 1, 1), {}, random(0.2f, 9));
    Scene scene{.camera = camera_at(V(random(-3, 3), random(-3, 3), 2.5f)),
                .things = {{.mesh = box.mesh(),
                            .material = {.texture = &own,
                                         .lit = random.below(2) == 0,
                                         .two_sided = random.below(2) == 0}}}};
    if (random.below(2) == 0) {
      scene.light.color = static_cast<uint16_t>(random.below(65536));
      scene.lamps.push_back({.position = random.vector(3),
                             .reach = random(1, 8),
                             .color = static_cast<uint16_t>(random.below(65536))});
    }
    const auto config = config_of(80, 60, 1 + static_cast<int>(random.below(60)));
    const auto expected = draw(scene, config);
    scene.things[0].material.texture = &indexed;
    const auto picture = draw(scene, config);
    REQUIRE(differing(picture, expected) == 0);
    seen += expected.counts.triangles_drawn > 0;
    with_holes += std::count(texels.begin(), texels.end(), kHole) > 0;
  }
  CHECK(seen > 1000);
  CHECK(with_holes > 400);
}

namespace {
/// A floor of small pieces, seen from above: x is to the right in the picture and z down, and
/// (0, 0) is in its middle.
struct Below {
  Shape floor = espp::render3d::make_floor(4, 4, 1, 32);
  std::vector<uint16_t> white = std::vector<uint16_t>(1, 0xffff);
  Texture texture{white.data(), 0, 0};
  Scene scene{.light = {.direction = V(0, 1, 0), .ambient = 0, .color = 0}};
  Below() {
    scene.camera = Camera::looking(V(0, 10, 0), V(), V(0, 0, -1));
    scene.camera.field_of_view = 0.6f; // 6.19 of it from the top to the bottom
    scene.things = {{.mesh = floor.mesh(), .material = {.texture = &texture}}};
  }
  Picture picture() const { return draw(scene, config_of(160, 120, 40)); }
};
int red(uint16_t color) { return color >> 11; }
int green(uint16_t color) { return color >> 5 & 63; }
int blue(uint16_t color) { return color & 31; }
/// The pixel at a place on that floor.
uint16_t at_place(const Picture &picture, float x, float z) {
  const float scale = 60 / (10 * std::tan(0.3f));
  return picture.at(static_cast<int>(80 + x * scale), static_cast<int>(60 + z * scale));
}
} // namespace

TEST_CASE("a lamp shines all round it, as far as it reaches") {
  Below below;
  for (const bool textured : {true, false}) {
    CAPTURE(textured);
    below.scene.things[0].material.texture = textured ? &below.texture : nullptr;
    const int none = textured ? 1 : 0; // (a texture is never all dark)
    below.scene.lamps.clear();
    const auto dark = below.picture();
    CHECK(red(dark.at(80, 60)) <= none);
    below.scene.lamps = {{.position = V(1, 1, -0.5f), .reach = 2.5f}};
    auto picture = below.picture();
    // the brightest right below it, less the further away, and the same all round it
    int last = 32;
    for (const float away : {0.0f, 0.5f, 1.0f, 1.5f, 2.0f}) {
      CAPTURE(away);
      const int here = red(at_place(picture, 1 - away, -0.5f));
      CHECK(here < last);
      CHECK(std::abs(red(at_place(picture, 1, -0.5f + away)) - here) <= 1);
      last = here;
      // (1 / the distance for how it falls on the floor, times how much is left there)
      const float squared = 1 + away * away, left = 1 - squared / 6.25f;
      const float falls = std::max(left, 0.0f) * std::max(left, 0.0f) / std::sqrt(squared);
      CHECK(std::abs(static_cast<float>(here) - 31 * falls) <= 1.6f);
      if (!textured) // (that is only as exact as 1/32)
        CHECK(std::abs(static_cast<float>(green(at_place(picture, 1 - away, -0.5f))) -
                       63 * falls) <= 1.3f);
    }
    // it reaches 2.29 to each side on the floor, and beyond that there is nothing of it
    CHECK(red(at_place(picture, -1.4f, -0.5f)) <= none);
    CHECK(red(at_place(picture, -3, 2)) <= none);
    // one that is twice as bright, and one below the floor
    const int once = red(at_place(picture, 0, -0.5f));
    below.scene.lamps[0].brightness = 2;
    CHECK(std::abs(red(at_place(below.picture(), 0, -0.5f)) - 2 * once) <= 2);
    below.scene.lamps[0].brightness = 100; // (brighter than white it does not get)
    CHECK(at_place(below.picture(), 1, -0.5f) == 0xffff);
    below.scene.lamps[0] = {.position = V(1, -1, -0.5f), .reach = 2.5f};
    CHECK(differing(below.picture(), dark) == 0);
    // what is not lit is as it is
    below.scene.lamps[0].position = V(0, 1, 0);
    below.scene.things[0].material.lit = false;
    picture = below.picture();
    CHECK(picture.at(80, 60) == 0xffff);
    CHECK(at_place(picture, 2, 2) == 0xffff);
    below.scene.things[0].material.lit = true;
  }
}

TEST_CASE("light has a color") {
  Below below;
  for (const bool textured : {true, false}) {
    CAPTURE(textured);
    if (textured && !kColoredOnTextures)
      continue;
    below.scene.things[0].material.texture = textured ? &below.texture : nullptr;
    const auto seen = [&] { return below.picture().at(80, 60); };
    const auto near = [&](uint16_t color, int r, int g, int b) {
      CAPTURE(color);
      CHECK(std::abs(red(color) - r) <= 1);
      CHECK(std::abs(green(color) - g) <= 2);
      CHECK(std::abs(blue(color) - b) <= 1);
    };
    below.scene.lamps.clear();
    below.scene.light = {.direction = V(0, 1, 0), .ambient = 0, .color = rgb565(255, 128, 0)};
    near(seen(), 31, 32, 0);
    below.scene.light.color = rgb565(255, 255, 0);
    near(seen(), 31, 63, 0);
    below.scene.light.color = rgb565(0, 255, 255);
    near(seen(), 0, 63, 31);
    below.scene.light.color = rgb565(255, 0, 255);
    near(seen(), 31, 0, 31);
    below.scene.light = {
        .direction = V(0, -1, 0), .ambient = 1, .ambient_color = rgb565(64, 0, 255)};
    near(seen(), 8, 0, 31);
    // half of each: what is from all round, and what is from above
    below.scene.light = {.direction = V(0, 1, 0),
                         .ambient = 0.5f,
                         .color = rgb565(255, 0, 0),
                         .ambient_color = rgb565(0, 0, 255)};
    near(seen(), 16, 0, 16);
    // and lamps, whose colors add up
    below.scene.light = {.ambient = 0, .color = 0};
    below.scene.lamps = {{.position = V(-1.5f, 1, 0), .color = rgb565(255, 0, 0)},
                         {.position = V(1.5f, 1, 0), .color = rgb565(0, 255, 0)}};
    const auto picture = below.picture();
    const auto left = at_place(picture, -2.5f, 0), middle = at_place(picture, 0, 0),
               right = at_place(picture, 2.5f, 0);
    CHECK(red(left) > 10);
    CHECK(green(left) <= 2);
    CHECK(green(right) > 20);
    CHECK(red(right) <= 1);
    CHECK(red(middle) > 4);
    CHECK(std::abs(2 * red(middle) - green(middle)) <= 3);
    CHECK(blue(middle) <= 1);
  }
}

TEST_CASE("the first lamps that reach a thing count for it") {
  // Two halves of a floor. Around one of them there are many lamps, and for each half those that do
  // not reach it are as if they were not there
  Below below;
  const Shape half = espp::render3d::make_floor(1, 1, 1, 8);
  below.scene.things = {
      {.mesh = half.mesh(), .frame = {.origin = V(-2, 0, 0)}, .material = {.color = 0xffff}},
      {.mesh = half.mesh(), .frame = {.origin = V(2, 0, 0)}, .material = {.color = 0xffff}}};
  const Lamp left{.position = V(-2, 1, 0), .reach = 2, .color = 0x001f},
      right{.position = V(2, 1, 0), .reach = 2, .color = 0x001f};
  below.scene.lamps = {left, right};
  const auto expected = below.picture();
  CHECK(blue(at_place(expected, -2, 0)) > 10);
  CHECK(blue(at_place(expected, 2, 0)) > 10);
  below.scene.lamps.clear();
  for (size_t i = 0; i < 3 * Renderer::kMostLamps; i++)
    below.scene.lamps.push_back({.position = V(2, 1, 20), .reach = 2, .color = 0xf800});
  below.scene.lamps.push_back(left);
  below.scene.lamps.push_back(right);
  CHECK(differing(below.picture(), expected) == 0);
  // as many as count reach the right one before its own, and add nothing: that one is left out
  below.scene.lamps = {left};
  for (size_t i = 0; i < Renderer::kMostLamps; i++)
    below.scene.lamps.push_back({.position = V(2, -1, 0), .reach = 2, .color = 0xf800});
  below.scene.lamps.push_back(right);
  const auto crowded = below.picture();
  CHECK(at_place(crowded, -2, 0) == at_place(expected, -2, 0));
  CHECK(at_place(crowded, 2, 0) == 0);
  below.scene.lamps.erase(below.scene.lamps.begin() + 1); // one less, and it counts
  CHECK(differing(below.picture(), expected) == 0);
  // what counts is where the thing is, and not where its frame has its origin
  const Shape beside = espp::render3d::make_floor(1, 1, 1, 8);
  Shape moved = beside;
  for (auto &vertex : moved.vertices)
    vertex.position = vertex.position + V(7, 0, 3);
  below.scene.things[0] = {.mesh = moved.mesh(),
                           .frame = Frame::from(V(-2 - 3, 0, 7), // (which a quarter turn undoes)
                                                Quaternion<float>::from_axis_angle(
                                                    V(0, 1, 0), std::numbers::pi_v<float> / 2)),
                           .material = {.color = 0xffff}};
  below.scene.lamps = {left, right};
  auto picture = below.picture();
  int unlike =
      0; // (its small pieces are cut in two the other way, which makes a little difference)
  for (size_t i = 0; i < picture.pixels.size(); i++)
    unlike += std::abs(blue(picture.pixels[i]) - blue(expected.pixels[i])) > 2 ? 1 : 0;
  CHECK(unlike < 10);
  CHECK(at_place(picture, -2, 0) == at_place(expected, -2, 0));
  below.scene.things[0] = {
      .mesh = half.mesh(), .frame = {.origin = V(-2, 0, 0)}, .material = {.color = 0xffff}};
  // lamps that make no sense are as if they were not there
  below.scene.lamps = {left, right};
  for (const Lamp &bad :
       {Lamp{.position = V(-2, 1, 0), .reach = 0}, Lamp{.position = V(-2, 1, 0), .reach = -3},
        Lamp{.position = V(-2, 1, 0), .reach = kNan}, Lamp{.position = V(-2, kNan, 0)},
        Lamp{.position = V(kInfinity, 1, 0)}, Lamp{.position = V(-2, 1, 0), .brightness = 0},
        Lamp{.position = V(-2, 1, 0), .brightness = -2},
        Lamp{.position = V(-2, 1, 0), .brightness = kNan},
        Lamp{.position = V(-2, 0, 0), .reach = 1e-30f},
        Lamp{.position = V(-2, 1, 0), .color = 0}}) {
    below.scene.lamps.insert(below.scene.lamps.begin(), bad);
    CHECK(differing(below.picture(), expected) == 0);
    below.scene.lamps.erase(below.scene.lamps.begin());
  }
  // one that reaches for ever, and one that is right on a vertex, do no harm
  below.scene.lamps = {{.position = V(-2, 1, 0), .reach = kInfinity},
                       {.position = V(-2, 0, 0)},
                       {.position = V(2, 1, 0), .reach = 1e30f}};
  below.picture();
  // nor does one that is endlessly bright: it takes nothing from the others
  below.scene.lamps = {
      left, right, {.position = V(-2, 1, 0), .color = 0xf800, .brightness = kInfinity}};
  const auto red_as_well = below.picture();
  CHECK(red(at_place(red_as_well, -2, 0)) == 31);
  CHECK(blue(at_place(red_as_well, -2, 0)) == blue(at_place(expected, -2, 0)));
}

TEST_CASE("a texture and a color look the same in any light") {
  if (!kColoredOnTextures)
    return;
  Random random(43);
  Below below;
  for (int run = 0; run < 60; run++) {
    CAPTURE(run);
    const auto color = [&] { return static_cast<uint16_t>(random.below(65536)); };
    const uint16_t own = color();
    const Texture texture{&own, 0, 0};
    below.scene.light = {.direction = random.vector(),
                         .ambient = random(0, 1),
                         .color = random.below(3) == 0 ? uint16_t(0xffff) : color(),
                         .ambient_color = random.below(3) == 0 ? uint16_t(0xffff) : color()};
    below.scene.lamps.clear();
    for (size_t i = random.below(5); i > 0; i--)
      below.scene.lamps.push_back({.position = random.vector(3) + V(0, 1, 0),
                                   .reach = random(1, 9),
                                   .color = color(),
                                   .brightness = random(0.2f, 5)});
    below.scene.things[0].material = {.color = own};
    const auto plain = below.picture();
    below.scene.things[0].material = {.texture = &texture};
    const auto textured = below.picture();
    int unlike = 0;
    for (size_t i = 0; i < plain.pixels.size(); i++) {
      const uint16_t a = plain.pixels[i], b = textured.pixels[i];
      unlike += std::abs(red(a) - red(b)) > 1 || std::abs(green(a) - green(b)) > 3 ||
                std::abs(blue(a) - blue(b)) > 1;
    }
    CHECK(unlike == 0);
  }
}

TEST_CASE("gray light leaves a texture its colors") {
  Below below;
  below.scene.things[0].material.texture = &below.texture; // (a white one)
  for (int gray = 0; gray < 256; gray++) {
    CAPTURE(gray);
    const auto part = static_cast<uint8_t>(gray);
    below.scene.light.color = rgb565(part, part, part);
    const uint16_t pixel = below.picture().at(80, 60);
    // each of its colors is as many of 32 parts of it as the others
    bool same = false;
    for (int bright = 1; bright <= 32; bright++)
      same = same || (red(pixel) == 31 * bright / 32 && green(pixel) == 63 * bright / 32 &&
                      blue(pixel) == 31 * bright / 32);
    CHECK(same);
    CHECK(std::abs(green(pixel) - 63 * gray / 255) <= 3);
  }
}

TEST_CASE("colored light on a texture runs evenly, also where it is brightest and darkest") {
  if (!kColoredOnTextures)
    return;
  // How bright each color is goes along a line in one number for all three. So none of them may run
  // over into the next one: a triangle all over the picture, from any light to any other, and to
  // all of it and none
  Random random(41);
  const std::vector<uint16_t> white(1, 0xffff);
  const Texture texture{white.data(), 0, 0};
  constexpr int kWidth = 240, kHeight = 6;
  const Camera camera = camera_at(V(0, 0, 3));
  const float high = 3 * std::tan(camera.field_of_view / 2), wide = high * kWidth / kHeight;
  size_t wrong = 0, steep = 0;
  for (int run = 0; run < 1000; run++) {
    CAPTURE(run);
    // three lights, each of which one of the corners can turn to by its normal
    const std::array<V, 3> corners{V(-wide, random() * high, 0), V(wide, -high, 0),
                                   V(random() * wide, 2 * high, 0)};
    Shape shape;
    std::array<std::array<double, 3>, 3> light{};
    for (size_t k = 0; k < 3; k++) {
      shape.vertices.push_back({.position = corners[k], .normal = V(0, 0, 1)});
      shape.triangles.push_back(static_cast<uint16_t>(k));
    }
    // a lamp next to each corner, which reaches no other
    Scene scene{.camera = camera, .light = {.ambient = 0, .color = 0}};
    scene.camera.furthest = 1000;
    for (size_t k = 0; k < 3; k++) {
      std::array<uint8_t, 3> color{};
      for (size_t c = 0; c < 3; c++) {
        const size_t kind = random.below(4);
        const auto little = static_cast<uint8_t>(random.below(24));
        color[c] = static_cast<uint8_t>(kind == 0   ? little
                                        : kind == 1 ? 255 - little
                                                    : random.below(256));
      }
      // (some are white, so that the light of a triangle has a color only at one or two corners)
      const uint16_t packed =
          random.below(3) == 0 ? uint16_t(0xffff) : rgb565(color[0], color[1], color[2]);
      const float reach = 0.5f;
      scene.lamps.push_back({.position = corners[k] + V(0, 0, 0.05f),
                             .reach = reach,
                             .color = packed,
                             .brightness = 1 / ((1 - 0.01f) * (1 - 0.01f))});
      for (size_t c = 0; c < 3; c++)
        light[k][c] = channels(packed)[c];
    }
    scene.things = {{.mesh = shape.mesh(), .material = {.texture = &texture, .two_sided = true}}};
    const auto picture = draw(scene, config_of(kWidth, kHeight, kHeight));
    // where the middle of a pixel is between the corners
    const auto &[a, b, c] = corners;
    const double area = double(b.x() - a.x()) * double(c.y() - a.y()) -
                        double(c.x() - a.x()) * double(b.y() - a.y());
    for (int y = 0; y < kHeight; y++) {
      for (int x = 0; x < kWidth; x++) {
        const uint16_t pixel = picture.at(x, y);
        if (pixel == kNothing)
          continue;
        const double px = ((x + 0.5) / kWidth * 2 - 1) * double(wide),
                     py = (1 - (y + 0.5) / kHeight * 2) * double(high);
        const double of_b = ((px - double(a.x())) * double(c.y() - a.y()) -
                             double(c.x() - a.x()) * (py - double(a.y()))) /
                            area,
                     of_c = (double(b.x() - a.x()) * (py - double(a.y())) -
                             (px - double(a.x())) * double(b.y() - a.y())) /
                            area;
        const std::array<int, 3> is{red(pixel), green(pixel) / 2, blue(pixel)};
        for (size_t k = 0; k < 3; k++) {
          const double want = 31 * (light[0][k] + (light[1][k] - light[0][k]) * of_b +
                                    (light[2][k] - light[0][k]) * of_c);
          wrong += std::abs(is[k] - want) > 1.6 ? 1 : 0;
          steep += std::abs(light[0][k] - light[1][k]) > 0.5 ? 1 : 0;
        }
      }
    }
    REQUIRE(wrong == 0);
  }
  CHECK(steep > 50000);
}

namespace {
/// A picture and its depths, which say what is seen where.
struct Deep {
  std::vector<uint16_t> pixels{}, depths{};
};
Deep draw_deep(const Scene &scene, int width = 80, int height = 60) {
  Renderer renderer(config_of(width, height, height));
  Deep deep{.pixels = std::vector<uint16_t>(renderer.strip_pixels())};
  deep.depths = deep.pixels;
  put(scene, renderer);
  CHECK(renderer.render(0, deep.pixels, deep.depths));
  return deep;
}
/// Things that can be seen through, put over a picture one after another: by what each of them
/// would be as any other thing, and in double.
class Layers {
public:
  explicit Layers(const Deep &below)
      : below_(below)
      , colors_(below.pixels.size())
      , unsure_(below.pixels.size()) {
    std::transform(below.pixels.begin(), below.pixels.end(), colors_.begin(), channels);
  }
  /// @param alone The picture of only that thing, which hides what is behind it.
  /// @param opacity Of a pixel.
  /// @param is_unsure Whether it could also have a little another color.
  void put(const Deep &alone, Blend blend, const auto &opacity,
           const std::function<bool(size_t)> &is_unsure = nullptr) {
    // the least that something is 1 / as far away as, if this is its depth
    const auto from = [](int depth) {
      return double(std::bit_cast<float>(0x38000000U + (static_cast<uint32_t>(depth) << 11)));
    };
    for (size_t i = 0; i < colors_.size(); i++) {
      const int depth = alone.depths[i];
      if (depth == 0)
        continue;
      // It is seen as if it were 1/600 nearer, so that it is also where it lies on something. Just
      // where that ends it may be seen or not, by how the depths are rounded
      const double seen = from(below_.depths[i] + 2), nearer = 1 + 7 / 4096.0;
      if (from(depth + 2) * nearer <= seen)
        continue;
      if (from(depth - 1) * nearer < seen || (is_unsure && is_unsure(i))) {
        unsure_[i] = true;
        continue;
      }
      on_it_ += depth <= below_.depths[i] + 1;
      layers_++;
      const auto color = channels(alone.pixels[i]);
      const double part = std::round(opacity(i) * 32) / 32;
      for (size_t c = 0; c < 3; c++) {
        double &is = colors_[i][c];
        is =
            blend == Blend::Mix ? is + (color[c] - is) * part : std::min(is + color[c] * part, 1.0);
      }
    }
  }
  /// How many pixels are not like that. Each layer is rounded to the nearest step.
  /// @param more What else they may be off by, 0 to 1.
  size_t wrong(const Deep &picture, int most_layers, double more = 0) const {
    size_t count = 0;
    for (size_t i = 0; i < colors_.size(); i++) {
      if (unsure_[i])
        continue;
      const auto is = channels(picture.pixels[i]);
      for (size_t c = 0; c < 3; c++) {
        const double step = c == 1 ? 1 / 63.0 : 1 / 31.0;
        if (std::abs(is[c] - colors_[i][c]) > (0.5 * most_layers + 0.01) * step + more) {
          count++;
          break;
        }
      }
    }
    return count;
  }
  size_t layers() const { return layers_; } ///< how many pixels were put
  size_t on_it() const { return on_it_; }   ///< of them not in front of what is there
  size_t unsure() const { return static_cast<size_t>(std::ranges::count(unsure_, true)); }

private:
  Deep below_;
  std::vector<std::array<double, 3>> colors_;
  std::vector<bool> unsure_; ///< whether something may be there or not
  size_t layers_{0}, on_it_{0};
};
} // namespace

TEST_CASE("what can be seen through goes over what is behind it, the furthest first") {
  Random random(51);
  const auto small = pattern(3, 2), large = pattern(5, 6);
  std::vector<uint16_t> palette = pattern(4, 0, 7);
  std::vector<uint8_t> indices(32);
  std::generate(indices.begin(), indices.end(),
                [&] { return static_cast<uint8_t>(random.below(256)); });
  Texture textures[] = {{small.data(), 3, 2},
                        {large.data(), 5, 6},
                        {small.data(), 3, 2},
                        {.log2_width = 3,
                         .log2_height = 3,
                         .indices = indices.data(),
                         .bits = 4,
                         .palette = {.colors = palette}}};
  textures[2].transparent = small[3];
  size_t layers = 0, wide_layers = 0, wide_wrong = 0, unsure = 0;
  for (int run = 0; run < 900; run++) {
    CAPTURE(run);
    // (they are drawn 32 or 64 pixels of a line at a time, by the chip)
    const bool wide = run % 9 == 0;
    const int width = wide ? 300 : 32, height = wide ? 24 : 32;
    std::vector<Shape> shapes;
    shapes.reserve(16);
    Scene scene{.camera = camera_at(random.vector(2) + V(0, 0, 6), random.vector()),
                .light = {.direction = random.vector(), .ambient = random(0, 1)}};
    if (random.below(2) == 0)
      scene.lamps = {{.position = random.vector(3),
                      .reach = 5,
                      .color = static_cast<uint16_t>(random.below(65536))}};
    const auto any = [&] {
      shapes.push_back(
          random.below(2) == 0
              ? espp::render3d::make_box(
                    V(random(0.2f, 1.2f), random(0.2f, 1.2f), random(0.2f, 1.2f)), {},
                    random(0.3f, 3))
              : espp::render3d::make_ball(random(0.2f, 1.2f), {}, 5 + int(random.below(16))));
      const size_t look = random.below(7);
      return Thing{.mesh = shapes.back().mesh(),
                   .frame = random.frame(random.vector(2.5f)),
                   .material = {.texture = look < 4 ? &textures[look] : nullptr,
                                .color = static_cast<uint16_t>(random.below(65536)),
                                .lit = random.below(3) > 0}};
    };
    for (size_t i = random.below(5); i > 0; i--)
      scene.things.push_back(any());
    if (wide)
      scene.camera.field_of_view = 0.05f;
    const Deep below = draw_deep(scene, width, height);
    Layers expected(below);
    // (they are closed and without hollows, so each of them is seen once at each pixel)
    std::vector<Thing> clear;
    for (size_t i = 1 + random.below(4); i > 0; i--) {
      clear.push_back(any());
      clear.back().material.blend = random.below(2) == 0 ? Blend::Mix : Blend::Add;
      clear.back().material.opacity = random(0.03f, 0.98f); // (above that it covers all)
    }
    const auto ahead = [&](const Thing &thing) {
      return (thing.frame.origin - scene.camera.frame.origin).dot(scene.camera.frame.axes[2]);
    };
    auto in_order = clear;
    std::sort(in_order.begin(), in_order.end(),
              [&](const Thing &a, const Thing &b) { return ahead(a) > ahead(b); });
    // (of two that are as far away either may be the first one)
    if (std::adjacent_find(in_order.begin(), in_order.end(), [&](const Thing &a, const Thing &b) {
          return ahead(a) - ahead(b) < 0.15f;
        }) != in_order.end())
      continue;
    for (const Thing &thing : in_order) {
      Scene alone = scene;
      alone.things = {thing};
      alone.things[0].material.blend = Blend::Cover;
      expected.put(draw_deep(alone, width, height), thing.material.blend,
                   [&](size_t) { return double(thing.material.opacity); });
    }
    // whenever they are drawn
    Scene all = scene;
    for (const Thing &thing : clear)
      all.things.insert(all.things.begin() +
                            static_cast<std::ptrdiff_t>(random.below(all.things.size() + 1)),
                        thing);
    const Deep picture = draw_deep(all, width, height);
    const size_t wrong = expected.wrong(picture, static_cast<int>(clear.size()));
    if (wide && std::any_of(clear.begin(), clear.end(),
                            [](const Thing &thing) { return thing.material.texture != nullptr; })) {
      // some pixels are of the next one of the texture: where that is, is worked out exactly now
      // and then on a line only, and here not at the same pixels of it
      wide_wrong += wrong;
      wide_layers += expected.layers();
    } else {
      // (now and then one is of the next pixel of a texture, as its depths are rounded another way)
      CHECK(wrong <= 8);
    }
    CHECK(picture.depths == below.depths); // none of them hides anything
    // and in strips of any height
    CHECK(draw(all, config_of(width, height, 1 + int(random.below(static_cast<size_t>(height)))))
              .pixels == picture.pixels);
    layers += expected.layers();
    unsure += expected.unsure();
  }
  CHECK(layers > 100000);
  CHECK(unsure * 200 < layers);
  CHECK(wide_layers > 30000);
  CHECK(wide_wrong * 200 < wide_layers);
  MESSAGE(wide_wrong << " of " << wide_layers << " pixels of wide things are of the next texel");
}

TEST_CASE("each color of a palette can be more or less opaque") {
  // Those of a picture of the indices say which color is where
  Random random(52);
  size_t layers = 0, wrong = 0;
  for (int run = 0; run < 300; run++) {
    CAPTURE(run);
    const bool halves = run % 2 == 0;
    const size_t count = halves ? 16 : 256;
    std::vector<uint8_t> indices(halves ? 128 : 256), opacity(1 + random.below(count));
    std::generate(indices.begin(), indices.end(),
                  [&] { return static_cast<uint8_t>(random.below(256)); });
    std::generate(opacity.begin(), opacity.end(), [&] {
      return static_cast<uint8_t>(random.below(4) == 0 ? 255 * random.below(2) : random.below(256));
    });
    std::vector<uint16_t> colors(count), numbers(count);
    std::iota(numbers.begin(), numbers.end(), uint16_t(0));
    std::generate(colors.begin(), colors.end(),
                  [&] { return static_cast<uint16_t>(random.below(65536)); });
    Texture texture{.log2_width = 4,
                    .log2_height = 4,
                    .indices = indices.data(),
                    .bits = static_cast<uint8_t>(halves ? 4 : 8),
                    .palette = {.colors = numbers}};
    const Shape box = espp::render3d::make_box(V(1, 1, 1), {}, random(0.5f, 2)),
                wall = espp::render3d::make_box(V(3, 3, 0.1f));
    Scene scene{.camera = camera_at(random.vector(1) + V(0, 0, 5)),
                .light = {.direction = random.vector(), .ambient = random(0, 1)}};
    if (random.below(2) == 0)
      scene.light.color = static_cast<uint16_t>(random.below(65536));
    scene.things = {{.mesh = wall.mesh(),
                     .frame = {.origin = V(0, 0, random(-2, 1))},
                     .material = {.color = static_cast<uint16_t>(random.below(65536))}}};
    const Deep below = draw_deep(scene);
    const Blend blend = random.below(3) == 0 ? Blend::Add : Blend::Mix;
    const float of_all = random.below(2) == 0 ? 1 : random(0.1f, 1);
    scene.things.push_back({.mesh = box.mesh(),
                            .frame = random.frame(V(0, 0, 0)),
                            .material = {.texture = &texture, .lit = false}});
    const auto draw_alone = [&] {
      Scene alone = scene;
      alone.things = {scene.things.back()};
      return draw_deep(alone);
    };
    const Deep which = draw_alone();
    Material &material = scene.things.back().material;
    material.lit = random.below(3) > 0;
    texture.palette.colors = colors;
    const Deep alone = draw_alone();
    CHECK(alone.depths == which.depths);
    texture.palette.opacity = opacity;
    material.blend = blend;
    material.opacity = of_all;
    const Deep picture = draw_deep(scene);
    Layers expected(below);
    expected.put(alone, blend, [&](size_t i) {
      const size_t index = which.pixels[i];
      const double part = index < opacity.size() ? std::round(opacity[index] * 32 / 255.0) / 32 : 1;
      return part * std::round(double(of_all) * 32) / 32;
    });
    // (there is one loop for them, which rounds how bright they are, and where one pixel of the
    // texture ends, a little differently)
    wrong += expected.wrong(picture, 1, 1 / 32.0);
    CHECK(picture.depths == below.depths);
    layers += expected.layers();
  }
  CHECK(layers > 100000);
  CHECK(wrong * 2000 < layers);
}

TEST_CASE("the panes of one thing go over each other, the furthest first") {
  Random random(54);
  size_t layers = 0;
  for (int run = 0; run < 100; run++) {
    CAPTURE(run);
    const bool from_behind = run % 3 == 0;
    // some panes one behind the other, in any order, each larger or smaller than the others, and
    // slanted: so it is not a corner that says which is further
    const float slant = random(-0.3f, 0.3f);
    std::vector<float> places(2 + random.below(6));
    for (size_t i = 0; i < places.size(); i++)
      places[i] = -1 + 0.4f * static_cast<float>(i);
    std::vector<size_t> order(places.size());
    std::iota(order.begin(), order.end(), size_t(0));
    for (size_t i = order.size(); i > 1; i--)
      std::swap(order[i - 1], order[random.below(i)]);
    std::vector<Shape> panes(places.size());
    std::vector<std::vector<uint16_t>> colors(places.size());
    for (size_t i = 0; i < panes.size(); i++) {
      const float x = random(0.3f, 1.5f), y = random(0.3f, 1.5f), z = places[i];
      std::array<V, 4> corners{V(-x, y, z), V(-x, -y, z), V(x, -y, z), V(x, y, z)};
      std::rotate(corners.begin(), corners.begin() + random.below(4), corners.end());
      for (const V &corner : corners)
        panes[i].vertices.push_back(
            {.position = corner + V(0, 0, slant * corner.x()), .normal = V(0, 0, 1)});
      panes[i].triangles = {0, 1, 2, 0, 2, 3};
      if (from_behind) // all of them, as those come before all others
        panes[i].triangles = {0, 2, 1, 0, 3, 2};
      colors[i].assign(4, static_cast<uint16_t>(random.below(65536)));
    }
    Shape all;
    std::vector<uint16_t> all_colors;
    for (const size_t i : order) {
      const auto first = static_cast<uint16_t>(all.vertices.size());
      all.vertices.insert(all.vertices.end(), panes[i].vertices.begin(), panes[i].vertices.end());
      all_colors.insert(all_colors.end(), colors[i].begin(), colors[i].end());
      for (const uint16_t corner : panes[i].triangles)
        all.triangles.push_back(static_cast<uint16_t>(first + corner));
    }
    const float opacity = random(0.1f, 0.9f);
    Scene scene{.camera = camera_at(random.vector(0.5f) + V(0, 0, 6))};
    Layers expected(draw_deep(scene));
    for (size_t i = 0; i < panes.size(); i++) {
      scene.things = {{.mesh = Mesh::of(panes[i].vertices, panes[i].triangles, colors[i]),
                       .material = {.lit = false, .two_sided = true}}};
      expected.put(draw_deep(scene), Blend::Mix, [&](size_t) { return double(opacity); });
    }
    scene.things = {{.mesh = Mesh::of(all.vertices, all.triangles, all_colors),
                     .material = {.lit = false,
                                  .two_sided = from_behind || random.below(2) == 0,
                                  .blend = Blend::Mix,
                                  .opacity = opacity}}};
    CHECK(expected.wrong(draw_deep(scene), static_cast<int>(panes.size())) == 0);
    layers += expected.layers();
  }
  CHECK(layers > 50000);
}

TEST_CASE("colors are added exactly, and what is more than there can be is all of it") {
  Random random(55);
  const auto below = pattern(6, 6, 11), above = pattern(6, 6, 12);
  const Texture under{below.data(), 6, 6}, over{above.data(), 6, 6};
  // a pixel of the texture is one of the picture, or a few
  const Shape square = espp::render3d::make_floor(1, 1);
  Scene scene{.camera = Camera::looking(V(0, 4, 0), V(), V(0, 0, -1)),
              .things = {{.mesh = square.mesh(), .material = {.texture = &under, .lit = false}}}};
  scene.camera.field_of_view = 0.55f;
  const Deep first = draw_deep(scene, 90, 90);
  scene.things[0].material.texture = &over;
  const Deep second = draw_deep(scene, 90, 90);
  scene.things[0].material.texture = &under;
  scene.things.push_back({.mesh = square.mesh(),
                          .frame = {.origin = V(0, 0.003f, 0)},
                          .material = {.texture = &over, .lit = false, .blend = Blend::Add}});
  const Deep both = draw_deep(scene, 90, 90);
  int seen = 0, wrong = 0, full = 0;
  for (size_t i = 0; i < both.pixels.size(); i++) {
    const uint16_t a = first.pixels[i], b = second.pixels[i], is = both.pixels[i];
    if (a == kNothing || b == kNothing)
      continue;
    seen++;
    const int r = std::min(red(a) + red(b), 31), g = std::min(green(a) + green(b), 63),
              blue_of_both = std::min(blue(a) + blue(b), 31);
    full += r == 31 || g == 63 || blue_of_both == 31;
    wrong += is != (r << 11 | g << 5 | blue_of_both);
  }
  CHECK(seen > 5000);
  CHECK(full > 2500);
  CHECK(wrong < seen / 20); // (the upper one is a hair larger, so some pixels are of another one)
}

TEST_CASE("the light on a long line goes on from one part of it to the next") {
  Random random(57);
  const Shape wall = espp::render3d::make_box(V(4, 4, 0.1f));
  size_t layers = 0;
  for (int run = 0; run < 100; run++) {
    CAPTURE(run);
    // from bright at one end to dark at the other
    Scene scene{.camera = camera_at(random.vector(1) + V(0, 0, 5)), .light = {.ambient = 0}};
    scene.camera.field_of_view = 0.08f;
    for (size_t i = 1 + random.below(2); i > 0; i--)
      scene.lamps.push_back({.position = random.vector(3) + V(0, 0, 1),
                             .reach = 6,
                             .color = static_cast<uint16_t>(random.below(65536))});
    const Deep below = draw_deep(scene, 400, 16);
    scene.things = {{.mesh = wall.mesh(),
                     .frame = Frame::from(V(), Quaternion<float>::from_axis_angle(
                                                   V::unit_y(), random(-0.5f, 0.5f)))}};
    Layers expected(below);
    const float opacity = random(0.5f, 0.9f);
    expected.put(draw_deep(scene, 400, 16), Blend::Mix, [&](size_t) { return double(opacity); });
    scene.things[0].material.blend = Blend::Mix;
    scene.things[0].material.opacity = opacity;
    // (each part begins with what is exactly right there, and what is all in one is off by more and
    // more: so here and there it is the next step of a color)
    CHECK(expected.wrong(draw_deep(scene, 400, 16), 1, 1 / 31.0) == 0);
    layers += expected.layers();
  }
  CHECK(layers > 100000);
}

TEST_CASE("something that is drawn once more is seen all over itself") {
  Random random(56);
  const auto texels = pattern(5, 5);
  const Texture texture{texels.data(), 5, 5};
  size_t seen = 0;
  for (int run = 0; run < 120; run++) {
    CAPTURE(run);
    const Shape shape = random.below(2) == 0
                            ? espp::render3d::make_box(random.vector(0.5f) + V(1, 1, 1))
                            : espp::render3d::make_ball(1.2f, {}, 6 + int(random.below(20)));
    Scene scene{.camera = camera_at(random.vector(2) + V(0, 0, 4)),
                .things = {{.mesh = shape.mesh(),
                            .frame = random.frame(random.vector(0.5f)),
                            .material = {.texture = random.below(2) == 0 ? &texture : nullptr,
                                         .color = 0x4208,
                                         .lit = false},
                            .throws = run % 2 == 0}},
                .shadows = {{.on = V(0, -1.5f, 0)}}}; // (depths are rounded for those)
    const Deep once = draw_deep(scene, 320, 120);
    scene.things.push_back(scene.things[0]);
    scene.things[1].material = {.color = rgb565(64, 64, 64), .lit = false, .blend = Blend::Add};
    scene.things[1].throws = false;
    const Deep twice = draw_deep(scene, 320, 120);
    size_t missing = 0, beside = 0;
    for (size_t i = 0; i < once.pixels.size(); i++) {
      // (the mark of a shadow is the lowest bit of a depth of 0 also where there is nothing else)
      const bool is_there = once.depths[i] > 1, is_brighter = twice.pixels[i] != once.pixels[i];
      seen += is_there;
      missing += is_there && !is_brighter && once.pixels[i] != 0xffff;
      beside += !is_there && is_brighter;
    }
    CHECK(missing == 0);
    CHECK(beside == 0);
    CHECK(twice.depths == once.depths);
  }
  CHECK(seen > 400000);
}

TEST_CASE("what can be seen through is seen where it lies on something, and not behind it") {
  Random random(58);
  const std::array<uint8_t, 16> opacity{0, 128, 200, 90};
  std::array<uint16_t, 16> colors;
  colors.fill(0x07e0);
  const std::array<uint8_t, 2> indices{0x12, 0x31};
  const Texture soft{.log2_width = 1,
                     .log2_height = 1,
                     .indices = indices.data(),
                     .bits = 4,
                     .palette = {.colors = colors, .opacity = opacity}};
  const Texture even{.texels = colors.data(), .log2_width = 2, .log2_height = 2};
  size_t seen = 0;
  for (int run = 0; run < 400; run++) {
    CAPTURE(run);
    // a few triangles that lie on a wall, which is of others, as near as 1 or as far as 100
    const float away = std::exp(random(0, std::log(100.0f))), size = 0.3f * away;
    const Frame wall = Frame::from(
        V(), Quaternion<float>::from_axis_angle(random.vector(), random(0, 0.9f)).normalized());
    const auto sheet = [&](float wide, int triangles) {
      Shape shape;
      for (int i = 0; i < triangles; i++) {
        for (int c = 0; c < 3; c++) {
          const float angle = (static_cast<float>(c) + random(0, 0.8f)) * 2.0944f;
          shape.triangles.push_back(static_cast<uint16_t>(shape.vertices.size()));
          shape.vertices.push_back(
              {.position = V(std::cos(angle), std::sin(angle), 0) * (wide * size),
               .normal = V(0, 0, 1),
               .u = random(0, 9),
               .v = random(0, 9)});
        }
      }
      return shape;
    };
    const Shape on_it = sheet(1.2f, 1), large = espp::render3d::make_box(V(9, 9, 1) * size),
                box = espp::render3d::make_box(V(1, 1, 1) * size);
    Scene scene{
        .camera = Camera::looking(V(0, 0, away), V()),
        .things = {
            {.mesh = on_it.mesh(), .frame = wall, .material = {.color = 0xf800, .lit = false}}}};
    scene.camera.nearest = away * random(0.01f, 0.5f);
    scene.camera.furthest = scene.camera.nearest * 1000;
    const Deep alone = draw_deep(scene);
    // (its middle is half of how thick it is behind its front)
    scene.things[0] = {.mesh = large.mesh(),
                       .frame = {.origin = wall.axes[2] * (-size), .axes = wall.axes},
                       .material = {.color = 0x001f, .lit = false}};
    if (run % 2 == 0) { // (then the depths are rounded, and marked here and there)
      scene.things.push_back({.mesh = box.mesh(),
                              .frame = {.origin = wall.axes[2] * (-3 * size)}, // (behind it)
                              .throws = true});
      scene.light.direction = wall.axes[2] + random.vector(0.3f);
      scene.shadows = {{.on = V(), .normal = wall.axes[2], .opacity = 0.5f}};
    }
    const Deep below = draw_deep(scene);
    const std::array<Material, 5> materials{
        Material{.color = 0x07e0, .lit = false, .blend = Blend::Mix, .opacity = 0.5f},
        Material{.color = 0x07e0, .lit = false, .blend = Blend::Add, .opacity = 0.7f},
        Material{.texture = &soft, .lit = false, .blend = Blend::Mix},
        // (and where nothing can be seen through it)
        Material{.color = 0x07e0, .lit = false, .blend = Blend::Mix},
        Material{.texture = &even, .lit = false, .blend = Blend::Mix, .opacity = 0.99f}};
    const size_t which = random.below(materials.size());
    CAPTURE(which);
    scene.things.push_back({.mesh = on_it.mesh(), .frame = wall, .material = materials[which]});
    if (random.below(2) == 0) // (it makes no difference when it is drawn)
      std::swap(scene.things.front(), scene.things.back());
    const Deep picture = draw_deep(scene);
    size_t missing = 0;
    for (size_t i = 0; i < alone.depths.size(); i++) {
      const bool is_there = alone.depths[i] > 0;
      seen += is_there;
      missing += is_there != (picture.pixels[i] != below.pixels[i]);
    }
    CHECK(missing == 0);
    // a little behind it there is nothing of it
    const float step = -away / 200;
    for (Thing &thing : scene.things) {
      if (thing.mesh.vertices.data() == on_it.vertices.data())
        thing.frame.origin = wall.axes[2] * step;
    }
    CHECK(differing(draw_deep(scene).pixels, below.pixels) == 0);
  }
  CHECK(seen > 100000);

  // sprites as well, where they are in a wall that is square to where the camera looks
  const Shape wall = espp::render3d::make_box(V(4, 4, 1));
  Renderer renderer(config_of(160, 120, 120));
  std::vector<uint16_t> pixels(renderer.strip_pixels()), depths = pixels;
  std::vector<std::ptrdiff_t> counts;
  for (const float there : {0.3f, 0.6f, 0.98f, 1.0f}) {
    renderer.begin(Camera::looking(V(0, 0, 4), V()));
    renderer.draw(wall.mesh(), {.origin = V(0, 0, -1)}, {.color = 0x001f, .lit = false});
    const std::array<Sprite, 2> sprites{Sprite{.position = V(-0.6f, 0, 0), .color = 0x07e0},
                                        Sprite{.position = V(0.6f, 0, 0), .color = 0x07e0}};
    renderer.draw_sprites(sprites, {.blend = Blend::Mix, .opacity = there});
    REQUIRE(renderer.render(0, pixels, depths));
    counts.push_back(
        std::ranges::count_if(pixels, [](uint16_t pixel) { return green(pixel) > 0; }));
  }
  CHECK(counts[0] > 1000);
  CHECK(std::ranges::count(counts, counts[0]) == 4);
}

TEST_CASE("what has faded in is as if it had always been there") {
  // So has a floor: it gets a shadow, and what lies on it is seen, and itself once more as well
  Random random(61);
  const Shape floor = espp::render3d::make_floor(3, 3),
              box = espp::render3d::make_box(V(1, 0.1f, 1)),
              sign = espp::render3d::make_floor(0.7f, 0.7f);
  const auto texels = pattern(5, 5);
  const Texture texture{texels.data(), 5, 5};
  int changed = 0;
  for (int run = 0; run < 150; run++) {
    CAPTURE(run);
    const float scale = std::exp(random(0, std::log(30.0f)));
    const Camera camera =
        Camera::looking(V(random(-3, 3), random(1, 5), random(3, 6)) * scale, V(), V(0, 1, 0));
    Scene scene{.camera = camera,
                .light = {.direction = V(random(-0.3f, 0.3f), 1, random(-0.3f, 0.3f))}};
    scene.camera.nearest = scale * random(0.05f, 0.8f);
    scene.camera.furthest = scale * 1000;
    Shape large = floor, larger_box = box, larger_sign = sign;
    for (Shape *shape : {&large, &larger_box, &larger_sign}) {
      for (Vertex &vertex : shape->vertices)
        vertex.position = vertex.position * scale;
    }
    scene.things = {{.mesh = large.mesh(),
                     .material = {.texture = random.below(2) == 0 ? &texture : nullptr,
                                  .color = 0x630c,
                                  .lit = false,
                                  .blend = Blend::Mix}},
                    {.mesh = larger_box.mesh(),
                     .frame = {.origin = V(random(-1, 1), 1.2f, random(-1, 1)) * scale},
                     .material = {.color = 0xf800, .lit = false},
                     .throws = true},
                    {.mesh = larger_sign.mesh(),
                     .frame = {.origin = V(random(-2, 2), 0, random(-2, 2)) * scale},
                     .material = {.color = 0x07e0,
                                  .lit = false,
                                  .blend = Blend::Mix,
                                  .opacity = random(0.2f, 0.9f)}},
                    {.mesh = large.mesh(),
                     .material = {.color = rgb565(40, 40, 40), .lit = false, .blend = Blend::Add}}};
    scene.shadows = {{.on = V(), .opacity = 0.5f}};
    const Deep faded_in = draw_deep(scene, 160, 120);
    scene.things[0].material.blend = Blend::Cover;
    // (some pixels may be of the next one of the texture, as its depths are rounded another way)
    CHECK(differing(faded_in.pixels, draw_deep(scene, 160, 120).pixels) <=
          (scene.things[0].material.texture != nullptr ? 15 : 0));
    // (each of those is to be seen)
    for (const size_t which : {size_t{1}, size_t{2}, size_t{3}}) {
      Scene without = scene;
      if (which == 1)
        without.things[1].throws = false;
      else
        without.things.erase(without.things.begin() + static_cast<std::ptrdiff_t>(which));
      changed += differing(faded_in.pixels, draw_deep(without, 160, 120).pixels) > 20;
    }
  }
  CHECK(changed > 380);
}

TEST_CASE("many layers of a little smoke become its color") {
  // (each of them rounded down would leave red and blue as they are, and only green would change)
  std::vector<Shape> layers;
  for (int i = 0; i < 40; i++)
    layers.push_back(espp::render3d::make_floor(3, 3));
  Scene scene{.camera = Camera::looking(V(0, 8, 0), V(), V(0, 0, -1))};
  const Shape ground = espp::render3d::make_floor(4, 4);
  scene.things = {{.mesh = ground.mesh(), .material = {.color = rgb565(48, 48, 48), .lit = false}}};
  for (size_t i = 0; i < layers.size(); i++)
    scene.things.push_back(
        {.mesh = layers[i].mesh(),
         .frame = {.origin = V(0, 0.1f + 0.05f * static_cast<float>(i), 0)},
         .material = {
             .color = rgb565(200, 200, 200), .lit = false, .blend = Blend::Mix, .opacity = 0.12f}});
  const uint16_t pixel = draw(scene).at(40, 30);
  // (4 of 32 parts of what is missing, until that is less than half a step)
  CHECK(red(pixel) >= 21);
  CHECK(blue(pixel) >= 21);
  CHECK(std::abs(green(pixel) - 2 * red(pixel)) <= 4);
}

TEST_CASE("the far side of glass is behind its near side") {
  Random random(53);
  for (int run = 0; run < 200; run++) {
    CAPTURE(run);
    const Shape box =
        random.below(2) == 0
            ? espp::render3d::make_box(
                  V(random(0.4f, 1.5f), random(0.4f, 1.5f), random(0.4f, 1.5f)))
            : espp::render3d::make_ball(random(0.5f, 1.5f), {}, 6 + int(random.below(12)));
    Shape inside = box; // the same, seen from the other side
    for (size_t i = 0; i < inside.triangles.size(); i += 3)
      std::swap(inside.triangles[i], inside.triangles[i + 1]);
    std::vector<uint16_t> colors(box.vertices.size());
    std::generate(colors.begin(), colors.end(),
                  [&] { return static_cast<uint16_t>(random.below(65536)); });
    const Frame frame = random.frame(V(0, 0, 0));
    Scene scene{.camera = camera_at(random.vector(1) + V(0, 0, 5))};
    const Deep below = draw_deep(scene);
    Layers expected(below);
    const double opacity = double(random(0.1f, 0.9f));
    for (const Shape *shape : std::array<const Shape *, 2>{&inside, &box}) {
      scene.things = {{.mesh = Mesh::of(shape->vertices, shape->triangles, colors),
                       .frame = frame,
                       .material = {.lit = false}}};
      expected.put(draw_deep(scene), Blend::Mix, [&](size_t) { return opacity; });
    }
    scene.things[0].material = {.lit = false,
                                .two_sided = true,
                                .blend = Blend::Mix,
                                .opacity = static_cast<float>(opacity)};
    // (a few, where a triangle is right on the edge of what is seen from outside)
    CHECK(expected.wrong(draw_deep(scene), 2) <= 3);
    CHECK(expected.layers() > 50);
  }
}

TEST_CASE("nothing, all of it, and what makes no sense, as opacity") {
  const Room room(3);
  const Scene &before = room.scene;
  const Picture expected = draw(before);
  const Shape ball = espp::render3d::make_ball(1);
  Renderer renderer(config_of());
  const auto with = [&](Blend blend, float opacity, uint16_t color = 0xffff) {
    Scene scene = before;
    scene.things.push_back(
        {.mesh = ball.mesh(),
         .frame = {.origin = before.camera.frame.origin + before.camera.frame.axes[2] * 3},
         .material = {.color = color, .lit = false, .blend = blend, .opacity = opacity}});
    return draw(scene);
  };
  for (const Blend blend : {Blend::Mix, Blend::Add}) {
    for (const float opacity : {0.0f, -1.0f, 0.01f, kNan, -kInfinity}) { // (1/32 is the least)
      CAPTURE(opacity);
      CHECK(differing(with(blend, opacity), expected) == 0);
      renderer.begin(before.camera);
      CHECK(!renderer.draw(ball.mesh(), {}, {.blend = blend, .opacity = opacity}));
    }
    for (const float opacity : {1.0f, 2.0f, kInfinity})
      CHECK(with(blend, opacity).at(40, 30) == 0xffff);
  }
  // all of it is as if it could not be seen through, and Material::opacity is only for the others
  CHECK(differing(with(Blend::Mix, 1), with(Blend::Cover, 1)) == 0);
  {
    // also for what is behind it, which it hides
    Scene scene{.camera = camera_at(V(0, 0, 5))};
    const Shape other = espp::render3d::make_ball(0.5f);
    scene.things = {{.mesh = ball.mesh(), .material = {.color = 0xf800, .blend = Blend::Mix}},
                    {.mesh = other.mesh(),
                     .frame = {.origin = V(0, 0, -3)},
                     .material = {.lit = false, .blend = Blend::Add}}};
    const Deep mixed = draw_deep(scene);
    scene.things[0].material.blend = Blend::Cover;
    const Deep covered = draw_deep(scene);
    // (but for the hair that it is nearer)
    CHECK(std::ranges::equal(mixed.depths, covered.depths, [](int is, int was) {
      return was == 0 ? is == 0 : is > was && is <= was + 5;
    }));
    CHECK(mixed.pixels == covered.pixels);
    CHECK(std::count(covered.depths.begin(), covered.depths.end(), uint16_t(0)) < 4500);
  }
  CHECK(differing(with(Blend::Cover, 0.2f), with(Blend::Cover, 1)) == 0);
  CHECK(differing(with(Blend::Mix, 0.5f), with(Blend::Cover, 1)) > 100);
  // black adds nothing, and half of white over black is gray
  CHECK(differing(with(Blend::Add, 1, 0), expected) == 0);
  Scene dark{.camera = before.camera};
  dark.things = {{.mesh = ball.mesh(),
                  .frame = {.origin = before.camera.frame.origin + before.camera.frame.axes[2] * 3},
                  .material = {.lit = false, .blend = Blend::Mix, .opacity = 0.5f}}};
  auto config = config_of();
  config.background = 0;
  CHECK(draw(dark, config).at(40, 30) == (16 << 11 | 32 << 5 | 16));
  // over a picture that is there already
  config.background.reset();
  config.strip_height = config.height;
  Renderer over(config);
  std::vector<uint16_t> pixels(over.strip_pixels(), 0xf800), depths(over.strip_pixels());
  over.begin(dark.camera);
  CHECK(over.draw(dark.things[0].mesh, dark.things[0].frame, dark.things[0].material));
  CHECK(over.render(0, pixels, depths));
  CHECK(pixels[0] == 0xf800);
  CHECK(pixels[30 * 80 + 40] == (31 << 11 | 32 << 5 | 16));
}

namespace {
/// A sprite as a sheet in the world, worked out in another way: what it looks like has to be the
/// same.
struct Sheet {
  std::array<Vertex, 4> vertices{};
  static constexpr std::array<uint16_t, 6> kTriangles{0, 1, 2, 0, 2, 3};
  Mesh mesh() const { return Mesh::of(vertices, kTriangles); }
};
Sheet sheet_of(const Sprite &sprite, const Camera &camera, int width, int height) {
  const D right_of_it = exact(camera.frame.axes[0]), up_of_it = exact(camera.frame.axes[1]) * -1.0;
  const double turn = double(sprite.turn);
  D right = right_of_it * std::cos(turn) + up_of_it * std::sin(turn),
    up = up_of_it * std::cos(turn) - right_of_it * std::sin(turn);
  if (sprite.along.magnitude_squared() > 0) {
    const D back = exact(camera.frame.origin) - exact(sprite.position);
    up = exact(sprite.along).normalized();
    right = up.cross(back).normalized(); // right, up and back to the camera are right-handed
  }
  right = right * (double(sprite.width) / 2);
  up = up * (double(sprite.height) / 2);
  Sheet sheet;
  for (size_t i = 0; i < 4; i++) {
    const double x = i < 2 ? 0 : 1, y = i == 0 || i == 3 ? 0 : 1;
    const D at = exact(sprite.position) + right * (2 * x - 1) + up * (1 - 2 * y);
    // (it ends 1/16 of a pixel of the texture before the edge, or 3/16 if it recedes)
    const double edge = sprite.along.magnitude_squared() > 0 ? 3 / 16.0 : 1 / 16.0;
    const auto place = [&](double from, double size, double share, int pixels) {
      const double less = (size < 0 ? -edge : edge) / pixels;
      return static_cast<float>(from + less + (size - 2 * less) * share);
    };
    sheet.vertices[i] = {.position = V(float(at.x()), float(at.y()), float(at.z())),
                         .normal = V(0, 1, 0),
                         .u = place(double(sprite.part.u), double(sprite.part.width), x, width),
                         .v = place(double(sprite.part.v), double(sprite.part.height), y, height)};
  }
  return sheet;
}
Sprite any_sprite(Random &random, const V &at) {
  // (a part that is much smaller has pixels so large that the judge asks for too much)
  const auto size = [&] { return random(0.3f, 1) * (random.below(2) == 0 ? 1.0f : -1.0f); };
  Sprite sprite{.position = at,
                .width = random(0.1f, 2),
                .height = random(0.1f, 2),
                .turn = random(-4, 4),
                .part = {.u = random(0, 1), .v = random(0, 1), .width = size(), .height = size()}};
  if (random.below(3) == 0)
    sprite.turn = 0;
  if (random.below(3) == 0)
    sprite.along = random.vector(random.below(2) == 0 ? 0.01f : 50);
  if (random.below(3) == 0)
    sprite.part = {};
  return sprite;
}
} // namespace

TEST_CASE("sprites face the camera, upright, turned or along a way") {
  Random random(71);
  const auto texels = pattern(4, 5);
  Texture texture{texels.data(), 4, 5};
  int wrong = 0, seen = 0;
  for (int run = 0; run < 220; run++) {
    CAPTURE(run);
    const V eye = random.vector(1).normalized() * random(1, 5);
    // (its color is as if that much of the light fell on it, so all have the same one here)
    const uint16_t color =
        random.below(2) == 0 ? 0xffff : static_cast<uint16_t>(random.below(65536));
    texture.transparent = random.below(2) == 0 ? std::optional(texels[5]) : std::nullopt;
    const bool textured = random.below(4) > 0;
    Scene scene{.camera = camera_at(eye, random.vector(0.5f)), .light = {.ambient = 1}};
    Scene as_sheets = scene;
    if (textured)
      as_sheets.light.ambient_color = color;
    Sprites sprites{
        .material = {.texture = textured ? &texture : nullptr, .lit = random.below(2) == 0}};
    std::vector<Sheet> sheets;
    for (size_t i = 1 + random.below(4); i > 0; i--) {
      sprites.all.push_back(any_sprite(random, random.vector(1.5f)));
      sprites.all.back().color = color;
      sheets.push_back(sheet_of(sprites.all.back(), scene.camera, 16, 32));
    }
    const Shape box = espp::render3d::make_box(V(0.4f, 0.4f, 0.4f));
    const Thing thing{.mesh = box.mesh(),
                      .frame = random.frame(random.vector()),
                      .material = {.color = 0x1234, .lit = false}};
    scene.things = as_sheets.things = {thing};
    scene.sprites = {sprites};
    for (const Sheet &sheet : sheets)
      as_sheets.things.push_back(
          {.mesh = sheet.mesh(),
           .material = {.texture = textured ? &texture : nullptr, .color = color}});
    // how large a pixel of the texture is in the picture, at the most
    double largest = 0;
    for (const Sprite &sprite : sprites.all) {
      const float ahead = scene.camera.frame.to_body(sprite.position).z();
      if (ahead > scene.camera.nearest && textured)
        largest =
            std::max({largest, double(sprite.width / std::abs(sprite.part.width) / 16 / ahead) * 55,
                      double(sprite.height / std::abs(sprite.part.height) / 32 / ahead) * 55});
    }
    const auto judged = judge(as_sheets, draw(scene), 0.3, std::max(1.0, largest / 16 / 0.3));
    wrong += judged.wrong;
    seen += judged.seen;
    CHECK(judged.wrong <= 3);
  }
  MESSAGE(wrong << " of " << seen << " pixels are not what the judge sees");
  CHECK(seen > 100000);
  CHECK(wrong * 5000 < seen);
}

TEST_CASE("a sprite shows nothing of what is beside its part of a texture") {
  // Each of the 16 parts has a color of its own
  constexpr int kPart = 8;
  std::vector<uint16_t> texels(1024);
  const auto color_of = [](int part) { return static_cast<uint16_t>(0x1000 + part); };
  for (int i = 0; i < 1024; i++)
    texels[static_cast<size_t>(i)] = color_of(i / 32 / kPart * 4 + i % 32 / kPart);
  const Texture texture{texels.data(), 5, 5};
  Random random(72);
  size_t pixels = 0, beside = 0;
  for (int run = 0; run < 3000; run++) {
    const int part = static_cast<int>(random.below(16));
    Sprite sprite = any_sprite(random, V(random(-0.3f, 0.3f), random(-0.3f, 0.3f), 0));
    // (small and large ones, and those whose edges are right at the middles of pixels: 1 is 20)
    if (run % 3 == 0)
      sprite.width = sprite.height = static_cast<float>(1 + random.below(60)) * 0.05f;
    if (run % 6 == 0) {
      sprite.position = V(0, 0, 0);
      sprite.turn = 0;
      sprite.along = {};
    }
    if (run % 7 == 0) // as large as the picture, or much larger
      sprite.position.z(random(1.5f, 2.8f));
    sprite.part = {.u = static_cast<float>(part % 4) / 4,
                   .v = static_cast<float>(part / 4) / 4,
                   .width = 0.25f,
                   .height = 0.25f};
    if (random.below(2) == 0) {
      sprite.part.u += 0.25f;
      sprite.part.width = -0.25f;
    }
    if (random.below(2) == 0) {
      sprite.part.v += 0.25f;
      sprite.part.height = -0.25f;
    }
    Scene scene{.camera = camera_at(V(0, 0, 3)),
                .sprites = {{.all = {sprite}, .material = {.texture = &texture, .lit = false}}}};
    scene.camera.field_of_view = 2 * std::atan(0.5f);
    const auto picture = draw(scene, config_of(80, 60, 60));
    for (const uint16_t pixel : picture.pixels) {
      pixels += pixel == color_of(part);
      beside += pixel != color_of(part) && pixel != kNothing;
    }
  }
  CHECK(pixels > 500000);
  CHECK(beside == 0);
}

TEST_CASE("the light on a sprite comes from all sides") {
  Random random(73);
  const std::vector<uint16_t> white(16, 0xffff);
  const Texture texture{white.data(), 2, 2};
  for (int run = 0; run < 300; run++) {
    CAPTURE(run);
    Scene scene{.camera = camera_at(random.vector(1).normalized() * 3),
                .light = {.direction = random.vector(),
                          .ambient = random(0, 1),
                          .color = static_cast<uint16_t>(random.below(65536)),
                          .ambient_color = static_cast<uint16_t>(random.below(65536))}};
    // (some are many weak ones, all of which reach it)
    const bool many = run % 3 == 0;
    if (many)
      scene.light.ambient_color = scene.light.color = 0;
    for (size_t i = many ? 12 : random.below(8); i > 0; i--)
      scene.lamps.push_back({.position = random.vector(many ? 1.0f : 3.0f),
                             .reach = many ? 5.0f : random(-0.5f, 4),
                             .color = static_cast<uint16_t>(random.below(65536)),
                             .brightness = many ? random(0.05f, 0.2f) : random(-0.2f, 2)});
    const V at = random.vector(0.2f);
    const bool textured = random.below(2) == 0;
    const Sprite sprite{.position = at,
                        .width = 2,
                        .height = 2,
                        .turn = random(-3, 3),
                        .color = static_cast<uint16_t>(random.below(65536))};
    scene.sprites = {{.all = {sprite}, .material = {.texture = textured ? &texture : nullptr}}};
    std::array<double, 3> expected{};
    for (size_t c = 0; c < 3; c++)
      expected[c] = channels(scene.light.ambient_color)[c] * double(scene.light.ambient) +
                    channels(scene.light.color)[c] * (1 - double(scene.light.ambient));
    size_t used = 0;
    for (const Lamp &lamp : scene.lamps) {
      const double away = std::sqrt((exact(lamp.position) - exact(at)).magnitude_squared()),
                   share = away / double(lamp.reach);
      if (!(lamp.reach > 0 && lamp.brightness > 0 && share < 1) || used++ >= Renderer::kMostLamps)
        continue;
      for (size_t c = 0; c < 3; c++)
        expected[c] +=
            channels(lamp.color)[c] * double(lamp.brightness) * std::pow(1 - share * share, 2);
    }
    const auto is = channels(draw(scene).at(40, 30));
    if (textured && !kColoredOnTextures) // (as bright as it looks)
      continue;
    for (size_t c = 0; c < 3; c++) {
      const double step = c == 1 ? 1 / 63.0 : 1 / 31.0;
      CHECK(std::abs(is[c] - std::min(expected[c], 1.0) * channels(sprite.color)[c]) <
            (textured ? 1.6 : 1.05) * step + 0.004);
    }
  }
}

TEST_CASE("sprites go over each other, the furthest first") {
  Random random(74);
  std::vector<uint8_t> indices(128);
  std::generate(indices.begin(), indices.end(),
                [&] { return static_cast<uint8_t>(random.below(256)); });
  std::vector<uint16_t> colors = pattern(4, 0, 9);
  std::vector<uint8_t> opacity(16);
  std::iota(opacity.begin(), opacity.end(), uint8_t(0));
  std::transform(opacity.begin(), opacity.end(), opacity.begin(),
                 [](uint8_t v) { return static_cast<uint8_t>(v * 17); });
  const Texture soft{.log2_width = 4,
                     .log2_height = 4,
                     .indices = indices.data(),
                     .bits = 4,
                     .palette = {.colors = colors, .opacity = opacity}};
  size_t different = 0;
  for (int run = 0; run < 600; run++) {
    CAPTURE(run);
    Scene scene;
    const Shape wall = espp::render3d::make_box(V(3, 3, 0.1f));
    scene.things = {
        {.mesh = wall.mesh(), .frame = {.origin = V(0, 0, -2)}, .material = {.color = 0x5bcf}}};
    Sprites sprites{.material = {.texture = random.below(2) == 0 ? &soft : nullptr,
                                 .blend = run % 4 == 0 ? Blend::Add : Blend::Mix,
                                 .opacity = random(0.3f, 1)}};
    // Each at another distance, or all as far away, or round the camera, where they are cut
    const int where = run % 3;
    const V eye =
        where == 1 ? V(0, 0, 4) : random.vector().normalized() * (where == 0 ? 4.0f : 0.6f);
    scene.camera = camera_at(eye);
    for (int i = 0; i < 8; i++) {
      const V at = random.vector(where == 2 ? 1.5f : 1.0f);
      sprites.all.push_back(any_sprite(random, where == 1 ? V(at.x(), at.y(), 0) : at));
      Sprite &sprite = sprites.all.back();
      if (i % 2 == 0) // half of them stand upright, and are seen from above or below
        sprite.along = V(0, 1, 0);
      sprite.color = static_cast<uint16_t>(random.below(65536));
      sprite.opacity = random(-0.1f, 0.95f); // (one by itself that is all there hides others)
    }
    // one after the other, each as a thing of its own
    const auto one_by_one = [&] {
      Scene all = scene;
      all.sprites.clear();
      for (const Sprite &sprite : sprites.all)
        all.sprites.push_back({.all = {sprite}, .material = sprites.material});
      return draw(all);
    };
    const auto expected = one_by_one();
    // or all at once, in any order. (Of those that are as far away the last one is on top)
    if (where != 1) {
      for (size_t i = 7; i > 0; i--)
        std::swap(sprites.all[i], sprites.all[random.below(i + 1)]);
    }
    scene.sprites = {sprites};
    const auto picture = draw(scene);
    CHECK(differing(picture, expected) == 0);
    std::reverse(sprites.all.begin(), sprites.all.end());
    scene.sprites = {sprites};
    CHECK(differing(draw(scene), where == 1 ? one_by_one() : expected) == 0);
    CHECK(picture.counts.meshes == 2);
    different += differing(draw({.camera = scene.camera, .things = scene.things}), expected);
    // an opacity of all of them is that of each
    for (Sprite &sprite : scene.sprites[0].all)
      sprite.opacity = 0.5f;
    scene.sprites[0].material.opacity = 1;
    const auto halves = draw(scene);
    for (Sprite &sprite : scene.sprites[0].all)
      sprite.opacity = 1;
    scene.sprites[0].material.opacity = 0.5f;
    CHECK(differing(draw(scene), halves) == 0);
  }
  CHECK(different > 100000);
}

TEST_CASE("what is one of many layers counts by how far away all of them are") {
  // two groups of sprites with one before and one behind each other: the middles decide
  const Sprite red{.position = V(0, 0, 0), .width = 2, .height = 2, .color = 0xf800},
      blue{.position = V(0, 0, 1), .width = 2, .height = 2, .color = 0x001f};
  const Material half{.lit = false, .blend = Blend::Mix, .opacity = 0.5f};
  Scene scene{.camera = camera_at(V(0, 0, 5)), .sprites = {{{red}, half}, {{blue}, half}}};
  const auto blue_on_top = draw(scene);
  std::swap(scene.sprites[0], scene.sprites[1]);
  CHECK(differing(draw(scene), blue_on_top) == 0);
  // another one far behind the blue one takes its group behind the red one
  scene.sprites[0].all.push_back({.position = V(5, 0, -20), .color = 0x001f});
  const auto red_on_top = draw(scene);
  const auto redness = [](const Picture &picture) {
    const uint16_t pixel = picture.at(40, 30);
    return (pixel >> 11) - (pixel & 31);
  };
  CHECK(redness(red_on_top) > 0);
  CHECK(redness(blue_on_top) < 0);
}

TEST_CASE("sprites are left out where there is no room for them") {
  std::vector<Sprite> many;
  for (int i = 0; i < 100; i++)
    many.push_back({.position = V(float(i % 10) * 0.2f - 1, float(i / 10) * 0.2f - 1, 0),
                    .width = 0.1f,
                    .height = 0.1f});
  Scene scene{.camera = camera_at(V(0, 0, 3)), .sprites = {{.all = many}}};
  auto config = config_of(160, 120);
  const auto all = draw(scene, config);
  CHECK(all.counts.left_out == 0);
  CHECK(all.counts.vertices == 400);
  CHECK(all.counts.triangles == 200);
  CHECK(all.counts.triangles_drawn == 200);
  CHECK(all.counts.meshes_drawn == 1);
  config.max_vertices = 43;
  CHECK(draw(scene, config).counts.left_out == 90);
  CHECK(draw(scene, config).counts.triangles_drawn == 20);
  config.max_vertices = 400;
  CHECK(differing(draw(scene, config), all) == 0);
  config.max_triangles = 31;
  CHECK(draw(scene, config).counts.triangles_drawn == 31);
  CHECK(draw(scene, config).counts.left_out == 169);
  config = config_of(160, 120);
  config.max_meshes = 1;
  scene.sprites.push_back(scene.sprites[0]);
  CHECK(draw(scene, config).counts.left_out == 1);
  // those that are not to be seen take none: with nothing of them, or without a pixel
  Sprite nothing{.opacity = 0},
      tiny{.position = V(0.001f, 0.001f, 0), .width = 1e-4f, .height = 1e-4f};
  Renderer renderer(config_of(160, 120));
  renderer.begin(scene.camera);
  CHECK(!renderer.draw_sprites({&nothing, 1}, {.blend = Blend::Mix}));
  CHECK(renderer.draw_sprites({&nothing, 1})); // (it counts only with a blend)
  CHECK(!renderer.draw_sprites({&tiny, 1}));
  CHECK(renderer.counts().vertices == 4);
  const std::array both{tiny, nothing, tiny, tiny};
  CHECK(renderer.draw_sprites(both));
  CHECK(renderer.counts().vertices == 8);
  CHECK(renderer.counts().left_out == 0);
  // nor do those that are behind the camera, but so near that they might be in view
  for (const V &along : {V(), V(0, 1, 0), V(0.3f, 1, 0.5f)}) {
    std::vector<Sprite> behind(
        100, Sprite{.position = V(0, 0, 3.05f), .width = 0.4f, .height = 0.4f, .along = along});
    behind.push_back({.position = V(0, 0, 0)});
    auto small = config_of(160, 120);
    small.max_vertices = 40;
    Renderer another(small);
    another.begin(scene.camera);
    CHECK(another.draw_sprites(behind));
    CHECK(another.counts().left_out == 0);
  }
  // nor do those that are not in view
  for (Sprite &sprite : scene.sprites[1].all)
    sprite.position = sprite.position + V(0, 0, 50);
  CHECK(draw(scene, config).counts.left_out == 0);
  CHECK(draw(scene, config).counts.vertices == 400);
}

namespace {
/// Whether a line from a place meets a triangle, and where: how many times `way` it is to there.
std::optional<double> meets(const D &from, const D &way, const std::array<D, 3> &triangle) {
  const D ab = triangle[1] - triangle[0], ac = triangle[2] - triangle[0], across = way.cross(ac);
  const double volume = ab.dot(across);
  if (!(std::abs(volume) > 0))
    return {};
  const D to = from - triangle[0];
  const double s = to.dot(across) / volume, r = way.dot(to.cross(ab)) / volume;
  const double ahead = ac.dot(to.cross(ab)) / volume;
  return s >= 0 && r >= 0 && s + r <= 1 ? std::optional(ahead) : std::nullopt;
}
std::vector<std::array<D, 3>> triangles_of(const Thing &thing) {
  std::vector<std::array<D, 3>> all;
  const auto &of = thing.mesh.triangles;
  const auto at = [&](uint32_t i) {
    const D v = exact(thing.mesh.vertices[i].position);
    return exact(thing.frame.origin) + exact(thing.frame.axes[0]) * v.x() +
           exact(thing.frame.axes[1]) * v.y() + exact(thing.frame.axes[2]) * v.z();
  };
  for (size_t i = 0; i + 2 < of.size(); i += 3)
    all.push_back({at(of[i]), at(of[i + 1]), at(of[i + 2])});
  return all;
}
} // namespace

TEST_CASE("a shadow is where the light does not get to") {
  // For each pixel: what is seen there, and whether there is something between it and the light
  Random random(75);
  size_t shadowed = 0, lit = 0, wrong = 0, on_each_other = 0;
  for (int run = 0; run < 150; run++) {
    CAPTURE(run);
    // a flat surface any way round, things over it and partly in it, and light onto it
    const V normal = random.vector().normalized(), on = random.vector(0.5f);
    const V aside =
        normal.cross(std::abs(normal.x()) < 0.7f ? V::unit_x() : V::unit_y()).normalized();
    const Shape surface = espp::render3d::make_floor(6, 6);
    const Frame of_surface{.origin = on, .axes = {aside, normal, aside.cross(normal)}};
    V light = random.vector().normalized();
    if (light.dot(normal) < 0)
      light = light * -1.0f;
    if (light.dot(normal) < 0.15f)
      light = light + normal * 0.3f;
    Scene scene{.camera = camera_at(on + normal * random(1.5f, 4) + aside * random(-3, 3), on),
                .light = {.direction = light * random(0.1f, 10)},
                .shadows = {{.on = on + aside * random(-3, 3),
                             .normal = normal * random(0.1f, 10),
                             .opacity = random(0.2f, 1),
                             .color = static_cast<uint16_t>(random.below(4) == 0 ? 0x1084 : 0)}}};
    scene.things = {
        {.mesh = surface.mesh(), .frame = of_surface, .material = {.color = 0xbdf7, .lit = false}}};
    std::vector<Shape> shapes;
    shapes.reserve(3);
    for (size_t i = 1 + random.below(3); i > 0; i--) {
      shapes.push_back(random.below(2) == 0 ? espp::render3d::make_box(
                                                  V(random(0.1f, 0.6f), random(0.1f, 0.6f), 0.3f))
                                            : espp::render3d::make_ball(random(0.2f, 0.6f), {}, 9));
      const V at =
          on + normal * random(-0.2f, 1.2f) + aside * random() + normal.cross(aside) * random();
      scene.things.push_back({.mesh = shapes.back().mesh(),
                              .frame = random.frame(at),
                              .material = {.color = 0xf800, .lit = false},
                              .throws = true});
    }
    // (from within a thing nothing is seen of it)
    if (std::any_of(scene.things.begin() + 1, scene.things.end(), [&](const Thing &thing) {
          return (thing.frame.origin - scene.camera.frame.origin).magnitude() <
                 thing.mesh.radius + 0.2f;
        }))
      continue;
    Scene without = scene;
    without.shadows.clear();
    const auto picture = draw(scene), before = draw(without);
    // (once, however many of them are on each other)
    const double part = std::round(double(scene.shadows[0].opacity) * 32) / 32;
    std::vector<std::vector<std::array<D, 3>>> things;
    std::transform(scene.things.begin(), scene.things.end(), std::back_inserter(things),
                   triangles_of);
    const Camera &camera = scene.camera;
    const double slope = std::tan(double(camera.field_of_view) / 2) / 30;
    // (a line that passes a thing far away meets none of its triangles)
    const auto passes = [&](size_t i, const D &from, const D &way) {
      const D to = exact(scene.things[i].frame.to_world(scene.things[i].mesh.center)) - from;
      const D beside = to - way * (to.dot(way) / way.dot(way));
      return beside.magnitude() > 1.001 * double(scene.things[i].mesh.radius);
    };
    // (of what is in the surface as much may count that the shadow comes out by 1/32 of the size of
    // the thing)
    const auto deepest = [&](size_t i) {
      return double(scene.things[i].mesh.radius) / 32 / double(light.magnitude());
    };
    const auto is_dark = [&](double px, double py) -> std::optional<int> {
      const D way = exact(camera.frame.axes[0]) * ((px - 40) * slope) +
                    exact(camera.frame.axes[1]) * ((py - 30) * slope) + exact(camera.frame.axes[2]);
      const D eye = exact(camera.frame.origin);
      double nearest = 1e9, floor = 1e9;
      for (size_t i = 0; i < things.size(); i++) {
        if (passes(i, eye, way))
          continue;
        for (const auto &triangle : things[i]) {
          const auto ahead = meets(eye, way, triangle);
          if (ahead && *ahead > 0)
            (i == 0 ? floor : nearest) = std::min(i == 0 ? floor : nearest, *ahead);
        }
      }
      if (nearest < floor || floor > 1e8)
        return nearest < 1e8 && nearest > floor * 0.996 ? std::nullopt : std::optional(0);
      const D place = eye + way * floor;
      int over_it = 0;
      bool in_it = false;
      for (size_t i = 1; i < things.size(); i++) {
        if (passes(i, place, exact(light)))
          continue;
        const auto is_met = [&](double from, double to) {
          return std::any_of(things[i].begin(), things[i].end(), [&](const auto &triangle) {
            const auto ahead = meets(place, exact(light), triangle);
            return ahead && *ahead > from && *ahead < to;
          });
        };
        over_it += is_met(1e-6, 1e9);
        in_it = in_it || is_met(-deepest(i), 1e-6);
      }
      return over_it == 0 && in_it ? std::nullopt : std::optional(over_it);
    };
    for (int y = 0; y < 60; y++) {
      for (int x = 0; x < 80; x++) {
        const uint16_t was = before.at(x, y), is = picture.at(x, y);
        const auto from = channels(was), to = channels(scene.shadows[0].color), now = channels(is);
        bool is_darker = true;
        for (size_t c = 0; c < 3; c++)
          is_darker = is_darker && std::abs(from[c] + (to[c] - from[c]) * part - now[c]) <
                                       0.51 * (c == 1 ? 1 / 63.0 : 1 / 31.0);
        const auto fits = [&](double dx, double dy) {
          const auto dark = is_dark(x + 0.5 + dx, y + 0.5 + dy);
          return !dark || (*dark > 0 ? is_darker : is == was);
        };
        const auto dark = is_dark(x + 0.5, y + 0.5);
        shadowed += dark.value_or(0) > 0;
        on_each_other += dark.value_or(0) > 1;
        lit += dark == 0;
        if (!dark || (*dark > 0 ? is_darker : is == was))
          continue;
        bool good = false;
        for (const double far : {0.01, 0.05, 0.1}) // at its edge
          good = good || fits(far, 0) || fits(-far, 0) || fits(0, far) || fits(0, -far);
        wrong += !good;
      }
    }
  }
  MESSAGE(wrong << " of " << shadowed << " pixels in a shadow and " << lit << " others are wrong");
  CHECK(shadowed > 20000);
  CHECK(on_each_other > 1000);
  CHECK(wrong * 5000 < shadowed + lit);
}

TEST_CASE("in the corner of a room nothing is in two shadows") {
  // a floor and two walls that meet, and things that throw theirs on all of them
  Random random(80);
  const Shape side = espp::render3d::make_floor(4, 4),
              box = espp::render3d::make_box(V(0.5f, 0.4f, 0.3f)),
              ball = espp::render3d::make_ball(0.4f);
  size_t shadowed = 0, touching = 0;
  for (int run = 0; run < 100; run++) {
    CAPTURE(run);
    Scene scene{.camera =
                    camera_at(V(random(1, 5), random(1, 5), random(1, 5)), V(0.5f, 0.5f, 0.5f)),
                .light = {.direction = V(random(0.3f, 1), random(0.3f, 1), random(0.3f, 1))}};
    const Material white{.color = 0xffff, .lit = false};
    scene.things = {{.mesh = side.mesh(), .frame = {.origin = V(4, 0, 4)}, .material = white},
                    {.mesh = side.mesh(),
                     .frame = {.origin = V(0, 4, 4), .axes = {V(0, 0, 1), V(1, 0, 0), V(0, 1, 0)}},
                     .material = white},
                    {.mesh = side.mesh(),
                     .frame = {.origin = V(4, 4, 0), .axes = {V(0, 1, 0), V(0, 0, 1), V(1, 0, 0)}},
                     .material = white}};
    for (int i = 0; i < 3; i++)
      scene.things.push_back(
          {.mesh = i == 0 ? ball.mesh() : box.mesh(),
           .frame = random.frame(V(random(0.6f, 2), random(0.6f, 2), random(0.6f, 2))),
           .material = {.color = 0xf800, .lit = false},
           .throws = true});
    scene.shadows = {{.normal = V(0, 1, 0)}, {.normal = V(1, 0, 0)}, {.normal = V(0, 0, 1)}};
    std::swap(scene.shadows[random.below(3)], scene.shadows[random.below(3)]);
    const auto picture = draw(scene, config_of(320, 240, 48));
    size_t other = 0;
    for (const uint16_t pixel : picture.pixels) {
      const bool dark = pixel == rgb565(132, 130, 132);
      shadowed += dark;
      // (a thing that goes into a wall is as near there as the shadow on it)
      const bool touches = pixel == 0x8000;
      touching += touches;
      other += !dark && !touches && pixel != 0xffff && pixel != 0xf800 && pixel != kNothing;
    }
    CHECK(other == 0);
  }
  CHECK(shadowed > 100000);
  CHECK(touching < 20);
}

TEST_CASE("what can be seen through and lies on the floor is seen in a shadow as well") {
  // a puddle a hair above it, or the floor itself once more
  const Shape floor = espp::render3d::make_floor(4, 4),
              box = espp::render3d::make_box(V(1, 0.1f, 1)),
              puddle = espp::render3d::make_floor(1.5f, 1.5f);
  Renderer renderer(config_of(160, 120, 120));
  std::vector<uint16_t> pixels(renderer.strip_pixels()), depths = pixels;
  const auto picture = [&](bool has_shadow, float height, const Shape &shape) {
    renderer.begin(camera_at(V(0, 3, 4)), {.direction = V(0.3f, 1, 0.2f)});
    renderer.draw(floor.mesh(), {}, {.color = 0xffff, .lit = false});
    if (has_shadow)
      renderer.draw_shadow(box.mesh(), {.origin = V(0, 1, 0)}, {.opacity = 1});
    renderer.draw(shape.mesh(), {.origin = V(0, height, 0)},
                  {.color = 0x07e0, .lit = false, .blend = Blend::Mix, .opacity = 0.5f});
    REQUIRE(renderer.render(0, pixels, depths));
    return pixels;
  };
  const auto count = [](const std::vector<uint16_t> &all, uint16_t color) {
    return std::count(all.begin(), all.end(), color);
  };
  const uint16_t wet = rgb565(132, 255, 132), wet_and_dark = rgb565(0, 128, 0);
  const auto dry = count(picture(false, 0.008f, puddle), wet);
  CHECK(dry > 2000);
  const auto shadowed = picture(true, 0.008f, puddle);
  CHECK(count(shadowed, wet_and_dark) > 1000);
  CHECK(count(shadowed, wet) + count(shadowed, wet_and_dark) == dry);
  for (const bool has_shadow : {false, true}) {
    const auto twice = picture(has_shadow, 0, floor);
    CHECK(count(twice, wet) > 2000);
    CHECK(count(twice, 0xffff) + count(twice, 0) == 0);
    CHECK((count(twice, wet_and_dark) > 1000) == has_shadow);
  }
}

TEST_CASE("a shadow is the same wherever the buffers begin, and however small they are") {
  const Shape floor = espp::render3d::make_floor(4, 4),
              box = espp::render3d::make_box(V(0.5f, 0.2f, 0.5f));
  for (const int width : {1, 2, 3, 7, 16, 41}) {
    std::vector<uint16_t> expected;
    for (const int strip_height : {120, 1, 2, 5}) {
      for (const size_t off : {0, 1, 2, 3}) {
        CAPTURE(width);
        CAPTURE(strip_height);
        CAPTURE(off);
        Renderer renderer(config_of(width, 120, strip_height));
        Camera camera = camera_at(V(0, 3, 4));
        renderer.begin(camera, {.direction = V(0.1f, 1, 0.2f)});
        CHECK(renderer.draw(floor.mesh(), {}, {.color = 0xffff, .lit = false}));
        CHECK(renderer.draw_shadow(box.mesh(), {.origin = V(0, 0.6f, 0)}));
        std::vector<uint16_t> pixels(renderer.strip_pixels() + off), depths = pixels, all;
        for (size_t strip = 0; strip < renderer.strips(); strip++) {
          const auto count = static_cast<size_t>(renderer.lines(strip) * width);
          CHECK(renderer.render(strip, std::span(pixels).subspan(off, count),
                                std::span(depths).subspan(off, count)));
          all.insert(all.end(), pixels.begin() + static_cast<std::ptrdiff_t>(off),
                     pixels.begin() + static_cast<std::ptrdiff_t>(off + count));
        }
        if (expected.empty())
          expected = all;
        CHECK(all == expected);
      }
    }
    CHECK(std::count(expected.begin(), expected.end(), rgb565(132, 130, 132)) >= 5 * width);
  }
}

TEST_CASE("where there is no shadow") {
  const Shape ball = espp::render3d::make_ball(0.5f), floor = espp::render3d::make_floor(5, 5);
  Renderer renderer(config_of());
  const auto is_there = [&](const V &light, const Shadow &shadow, const V &at = V(0, 1, 0)) {
    renderer.begin(camera_at(V(0, 3, 5)), {.direction = light});
    const bool drawn = renderer.draw_shadow(ball.mesh(), {.origin = at}, shadow);
    CHECK(renderer.counts().meshes == 1);
    CHECK((renderer.counts().triangles_drawn > 0) == drawn);
    return drawn;
  };
  CHECK(is_there(V(0, 1, 0), {}));
  CHECK(is_there(V(1, 1, 1), {}));
  CHECK(is_there(V(1, 0.1f, 0), {}, V(1, 0.2f, 0)));
  CHECK(!is_there(V(0, -1, 0), {}));    // light from below
  CHECK(!is_there(V(1, 0.01f, 0), {})); // from beside it
  CHECK(!is_there(V(1, 0.04f, 0), {}, V(0, 0.5f, 0)));
  CHECK(is_there(V(1, 0.06f, 0), {}, V(0, 0.5f, 0)));
  CHECK(!is_there(V(1, 0, 0), {}));
  CHECK(!is_there(V(0, 1, 0), {.normal = V(0, -1, 0)})); // a ceiling
  CHECK(!is_there(V(0, 1, 0), {.normal = V()}));
  CHECK(!is_there(V(), {})); // no direction
  CHECK(!is_there(V(0, 1, 0), {.opacity = 0}));
  CHECK(!is_there(V(0, 1, 0), {.opacity = -1}));
  CHECK(!is_there(V(0, 1, 0), {}, V(0, -0.6f, 0))); // it is below the floor
  CHECK(is_there(V(0, 1, 0), {}, V(0, -0.4f, 0)));
  CHECK(!is_there(V(0, 1, 0), {.on = V(0, 2, 0)}));
  CHECK(!is_there(V(0, 1, 0), {}, V(0, 1, 9)));    // behind the camera
  CHECK(!is_there(V(1, 0.3f, 0), {}, V(0, 9, 0))); // far beside the picture
  // from behind what it falls on none is seen
  for (const float height : {3.0f, 0.8f, -0.8f, -3.0f}) {
    renderer.begin(camera_at(V(0, height, 5)), {.direction = V(0, 1, 0)});
    CHECK(renderer.draw_shadow(ball.mesh(), {.origin = V(0, 1, 0)}) == (height > 0));
    CHECK(!renderer.draw_shadow(ball.mesh(), {.origin = V(0, 1, 0)},
                                {.on = V(0, -5, 0), .normal = V(0, -1, 0)}));
  }
  // the thing may be out of the picture, and its shadow in it
  renderer.begin(camera_at(V(0, 1, 5)), {.direction = V(0, 1, 0)});
  CHECK(!renderer.draw(ball.mesh(), {.origin = V(0, 9, 0)}));
  CHECK(renderer.draw_shadow(ball.mesh(), {.origin = V(0, 9, 0)}));

  // where there is no room for it
  auto config = config_of();
  config.max_vertices = ball.vertices.size() - 1;
  Renderer small(config);
  small.begin(camera_at(V(0, 3, 5)));
  CHECK(!small.draw_shadow(ball.mesh(), {.origin = V(0, 1, 0)}));
  CHECK(small.counts().left_out == 1);
  config = config_of();
  config.max_meshes = 1;
  Renderer one(config);
  one.begin(camera_at(V(0, 3, 5)));
  CHECK(one.draw(floor.mesh(), {}));
  CHECK(!one.draw_shadow(ball.mesh(), {.origin = V(0, 1, 0)}));
  CHECK(one.counts().left_out == 1);

  // the shadow of a sheet, whichever side is up
  Shape leaf = espp::render3d::make_floor(0.5f, 0.5f);
  for (const float up : {1.0f, -1.0f}) {
    const Frame frame{.origin = V(0, 1, 0), .axes = {V(up, 0, 0), V(0, up, 0), V(0, 0, 1)}};
    renderer.begin(camera_at(V(0, 3, 5)), {.direction = V(0, 1, 0)});
    CHECK(renderer.draw_shadow(leaf.mesh(), frame) == (up > 0));
    CHECK(renderer.draw_shadow(leaf.mesh(), frame, {.two_sided = true}));
  }
  // the colors of its vertices do not count
  leaf.vertices[0].position.y(0.1f);
  const std::vector<uint16_t> colors(leaf.vertices.size(), 0xffff);
  Mesh mesh = leaf.mesh();
  Scene scene{.camera = camera_at(V(0, 3, 5)),
              .light = {.direction = V(0, 1, 0)},
              .things = {{.mesh = floor.mesh(), .material = {.color = 0x7bef}},
                         {.mesh = mesh, .frame = {.origin = V(0, 1, 0)}, .throws = true}},
              .shadows = {{.opacity = 1}}};
  const auto expected = draw(scene);
  scene.things[1].mesh.colors = colors;
  const auto colored = draw(scene);
  CHECK(std::count(expected.pixels.begin(), expected.pixels.end(), 0) > 40);
  CHECK(std::count(colored.pixels.begin(), colored.pixels.end(), 0) ==
        std::count(expected.pixels.begin(), expected.pixels.end(), 0));
}

TEST_CASE("the shadow of a thing that is a little in the floor begins at the thing") {
  // a box that is 1 wide, seen from above, and light from its left
  const Shape floor = espp::render3d::make_floor(5, 5),
              box = espp::render3d::make_box(V(0.5f, 0.5f, 0.5f));
  for (const float high : {0.06f, 0.1f, 0.3f, 1.0f}) {
    for (const float part_in_it : {0.0f, 0.005f, 0.02f, 0.03f, 0.2f, 0.6f}) {
      CAPTURE(high);
      CAPTURE(part_in_it);
      Scene scene{.camera = camera_at(V(0, 6, 0.001f)),
                  .light = {.direction = V(-1, high, 0)},
                  .things = {{.mesh = floor.mesh(), .material = {.color = 0xffff, .lit = false}},
                             {.mesh = box.mesh(),
                              .frame = {.origin = V(0, 0.5f - part_in_it, 0)},
                              .material = {.color = 0xf800, .lit = false},
                              .throws = true}},
                  .shadows = {{.opacity = 1}}};
      const auto picture = draw(scene, config_of(200, 100, 50));
      int left = 200, right = -1, dark_left = 200, dark_right = -1;
      for (int x = 0; x < 200; x++) {
        if (picture.at(x, 50) == 0xf800) {
          left = std::min(left, x);
          right = std::max(right, x);
        } else if (picture.at(x, 50) == 0) {
          dark_left = std::min(dark_left, x);
          dark_right = std::max(dark_right, x);
        }
      }
      CHECK(right - left > 14);
      CHECK(dark_left >= left - 1); // (1/32 of its size is less than a pixel)
      // and goes on to where that of its upper edge is
      const float pixel = 12 * std::tan(0.5f) / 100, end = 0.5f + (1 - part_in_it) / high;
      CHECK(std::abs(static_cast<float>(std::min(dark_right, 199) - 100) * pixel -
                     std::min(end, 99 * pixel)) < 0.15f);
    }
  }
}

TEST_CASE("glass, smoke and glow go over a shadow, whenever they are drawn") {
  const Shape floor = espp::render3d::make_floor(5, 5), ball = espp::render3d::make_ball(0.5f),
              pane = espp::render3d::make_box(V(1.5f, 0.01f, 1.5f));
  const Camera camera = camera_at(V(0, 5, 0.1f));
  const Material clear{.color = 0x07e0, .lit = false, .blend = Blend::Mix, .opacity = 0.5f};
  Renderer renderer(config_of(80, 60, 60));
  std::vector<uint16_t> first(renderer.strip_pixels()), depths = first, second = first;
  for (const bool shadow_first : {true, false}) {
    renderer.begin(camera, {.direction = V(0, 1, 0)});
    renderer.draw(floor.mesh(), {}, {.color = 0xffff, .lit = false});
    if (shadow_first)
      renderer.draw_shadow(ball.mesh(), {.origin = V(0, 9, 0)}, {.opacity = 0.5f});
    renderer.draw(pane.mesh(), {.origin = V(0, 0.5f, 0)}, clear);
    if (!shadow_first)
      renderer.draw_shadow(ball.mesh(), {.origin = V(0, 9, 0)}, {.opacity = 0.5f});
    REQUIRE(renderer.render(0, shadow_first ? first : second, depths));
  }
  CHECK(first == second);
  const uint16_t middle = first[30 * 80 + 40];
  CHECK(middle == rgb565(64, 192, 64)); // half of a gray, and half of the green
}

namespace {
/// How much is left of something in fog, by its depth: 0 to 1, in steps of 1/32. (All depths whose
/// upper half is the same are in as much, and in none if one of them is nearer than where it
/// begins.)
double left_in(const Fog &fog, uint16_t depth, double nearest) {
  if (depth == 0)
    return fog.background ? 0 : 1;
  const int upper = depth >> 8;
  const auto ahead_at = [&](double part) {
    return nearest / std::ldexp(1 + (upper % 16 + part) / 16, upper / 16 - 15);
  };
  if (ahead_at(0) >= double(fog.to)) // (nothing is left of any that is that far away)
    return 0;
  if (ahead_at(255 / 256.0) < double(fog.from))
    return 1;
  const double left = (double(fog.to) - ahead_at(0.5)) / (double(fog.to) - double(fog.from));
  return left > 0 ? std::round(std::min(left * left, 1.0) * 32) / 32 : 1;
}
/// Whether that does not depend on how numbers are rounded.
bool is_clear_cut(const Fog &fog, double nearest) {
  Fog a = fog, b = fog;
  a.to *= 1 + 1e-5f;
  b.to *= 1 - 1e-5f;
  a.from += 1e-5f;
  b.from -= 1e-5f;
  for (int upper = 0; upper < 256; upper++) {
    const auto depth = static_cast<uint16_t>(upper << 8);
    if (left_in(a, depth, nearest) != left_in(b, depth, nearest))
      return false;
  }
  return true;
}
/// A picture with that in front of it.
Deep in_fog(const Deep &picture, const Fog &fog, uint16_t color, double nearest) {
  Deep all = picture;
  const auto of_fog = channels(color);
  for (size_t i = 0; i < all.pixels.size(); i++) {
    const double left = left_in(fog, picture.depths[i], nearest);
    const auto is = channels(picture.pixels[i]);
    std::array<int, 3> mixed;
    for (size_t c = 0; c < 3; c++) {
      const int most = c == 1 ? 63 : 31;
      mixed[c] = static_cast<int>(
          std::floor((of_fog[c] + (is[c] - of_fog[c]) * left) * most + 0.5 + 1e-9));
    }
    all.pixels[i] = static_cast<uint16_t>(mixed[0] << 11 | mixed[1] << 5 | mixed[2]);
  }
  return all;
}
Fog any_fog(Random &random, float nearest) {
  Fog fog;
  do {
    fog = {.color = static_cast<uint16_t>(random.below(65536)), .from = random(-1, 8)};
    fog.to = fog.from + random(0.2f, 12);
    fog.background = random.below(2) == 0;
  } while (!is_clear_cut(fog, double(nearest)));
  return fog;
}
} // namespace

TEST_CASE("the further away something is, the more it is in the fog") {
  Random random(76);
  size_t in_it = 0, clear = 0, hidden = 0;
  for (uint32_t run = 0; run < 300; run++) {
    CAPTURE(run);
    Room room(run);
    Scene &scene = room.scene;
    if (run % 3 == 0) // (this does not make it look any different, but its depths are others)
      scene.camera.nearest = random(0.02f, 0.3f);
    const Deep without = draw_deep(scene, 80, 60);
    const Fog fog = any_fog(random, scene.camera.nearest);
    scene.fog = fog;
    const Deep picture = draw_deep(scene, 80, 60);
    const Deep expected = in_fog(without, fog, fog.color, double(scene.camera.nearest));
    // (what is beyond it may not have been drawn at all)
    CHECK(differing(picture.pixels, expected.pixels) == 0);
    for (size_t i = 0; i < without.depths.size(); i++) {
      const double left = left_in(fog, without.depths[i], double(scene.camera.nearest));
      clear += left == 1;
      hidden += left == 0;
      in_it += left > 0 && left < 1;
    }
    CHECK(draw(scene, config_of(80, 60, 1 + int(random.below(60)))).pixels == picture.pixels);
  }
  CHECK(in_it > 200000);
  CHECK(clear > 100000);
  CHECK(hidden > 100000);
}

TEST_CASE("fog begins where it should, and gets thicker evenly") {
  // a floor from right before the camera to far away
  const Shape floor = espp::render3d::make_floor(100, 100, 1, 10);
  Scene scene{.camera = camera_at(V(0, 1, 0), V(0, 1, -1)),
              .things = {{.mesh = floor.mesh(), .material = {.color = 0, .lit = false}}}};
  constexpr int kHigh = 240;
  for (const auto &[from, to] : {std::pair{4.0f, 40.0f}, {0.0f, 20.0f}, {2.0f, 6.0f}}) {
    CAPTURE(from);
    scene.fog = Fog{.color = 0xffff, .from = from, .to = to};
    const auto picture = draw(scene, config_of(4, kHigh, 40));
    const double slope = std::tan(0.5) / (kHigh / 2.0);
    int before = 63, most = 0;
    for (int y = kHigh / 2 + 2; y < kHigh; y++) {
      const double ahead = 1 / ((y + 0.5 - kHigh / 2.0) * slope);
      const int is = picture.at(2, y) >> 5 & 63;
      const double share = std::clamp((ahead - double(from)) / double(to - from), 0.0, 1.0);
      // (32 steps, and one is as thick over 1/16 of the way there)
      const double around = 2 * (1 - share) * ahead / 32 / double(to - from) + 1.6 / 63;
      CHECK(std::abs(is / 63.0 - (1 - (1 - share) * (1 - share))) < around + 1 / 64.0);
      CHECK(is <= before); // the nearer, the less
      most = std::max(most, before - is);
      before = is;
    }
    CHECK((before == 0) == (from > 0)); // right before the camera
    CHECK(most <= (to > 10 ? 7 : 11));
  }
}

TEST_CASE("fog that never ends") {
  Room room(4);
  const auto clear = draw(room.scene);
  // the further it goes on the thinner it is, and in the end there is none
  room.scene.fog = Fog{.from = 1, .to = 1e9f};
  CHECK(differing(draw(room.scene), clear) == 0);
  room.scene.fog = Fog{.from = 1, .to = kInfinity};
  CHECK(differing(draw(room.scene), clear) == 0);
}

TEST_CASE("what can be seen through is in the fog as well") {
  Random random(77);
  size_t layers = 0, unsure = 0;
  for (int run = 0; run < 400; run++) {
    CAPTURE(run);
    Scene scene{.camera = camera_at(V(0, 0, 5), random.vector(0.5f)),
                .light = {.direction = random.vector(), .ambient = random(0, 1)}};
    Fog fog = any_fog(random, scene.camera.nearest);
    fog.background = true;
    const Shape wall = espp::render3d::make_box(V(3, 3, 0.1f)),
                box = espp::render3d::make_box(V(1, 0.6f, 0.4f)),
                ball = espp::render3d::make_ball(0.7f);
    if (run % 4 > 0)
      scene.things = {{.mesh = wall.mesh(),
                       .frame = {.origin = V(0, 0, random(-6, 0))},
                       .material = {.color = 0x5bcf}}};
    const double nearest = double(scene.camera.nearest);
    const Deep below = in_fog(draw_deep(scene), fog, fog.color, nearest);
    Layers expected(below);
    std::vector<Thing> clear;
    for (int i = 0; i < 2; i++) // the second one is nearer
      clear.push_back(
          {.mesh = random.below(2) == 0 ? box.mesh() : ball.mesh(),
           .frame = random.frame(V(random(), random(), i == 0 ? random(-5, 0) : random(1, 3))),
           .material = {.color = static_cast<uint16_t>(random.below(65536)),
                        .lit = random.below(2) == 0,
                        .blend = random.below(2) == 0 ? Blend::Add : Blend::Mix,
                        .opacity = random(0.1f, 0.98f)}});
    for (const Thing &thing : clear) {
      Scene alone = scene;
      alone.things = {thing};
      alone.things[0].material.blend = Blend::Cover;
      const Blend blend = thing.material.blend;
      const Deep clear_of_it = draw_deep(alone);
      // (it is a hair nearer, which can be the next step of the fog)
      const auto is_next = [&](size_t i) {
        const uint16_t depth = clear_of_it.depths[i];
        return left_in(fog, depth, nearest) !=
               left_in(fog, static_cast<uint16_t>(depth + 15), nearest);
      };
      expected.put(
          in_fog(clear_of_it, fog, blend == Blend::Mix ? fog.color : uint16_t(0), nearest), blend,
          [&](size_t) { return double(thing.material.opacity); }, is_next);
    }
    scene.things.insert(scene.things.end(), clear.begin(), clear.end());
    scene.fog = fog;
    CHECK(expected.wrong(draw_deep(scene), 2) == 0);
    layers += expected.layers();
    unsure += expected.unsure();
  }
  CHECK(layers > 100000);
  CHECK(unsure * 20 < layers);
}

TEST_CASE("what is beyond the fog is not drawn") {
  const Shape ball = espp::render3d::make_ball(1);
  Renderer renderer(config_of());
  const auto is_drawn = [&](float ahead, const std::optional<Fog> &fog) {
    renderer.begin(camera_at(V(0, 0, 0), V(0, 0, -1)), {}, {}, fog);
    return renderer.draw(ball.mesh(), {.origin = V(0, 0, -ahead)});
  };
  const Fog fog{.from = 2, .to = 10}, only_things{.from = 2, .to = 10, .background = false};
  CHECK(is_drawn(10.9f, fog));
  CHECK(!is_drawn(11.1f, fog));
  CHECK(is_drawn(11.1f, only_things)); // it hides the sky
  CHECK(is_drawn(11.1f, std::nullopt));
  CHECK(!is_drawn(202, only_things)); // (the camera sees 200 far)
  // and the fog of one picture is not in the next one
  renderer.begin(camera_at(V(0, 0, 0), V(0, 0, -1)), {}, {}, fog);
  Scene scene{.camera = camera_at(V(0, 0, 0), V(0, 0, -1)),
              .things = {{.mesh = ball.mesh(), .frame = {.origin = V(0, 0, -8)}}}};
  const auto clear = draw(scene);
  scene.fog = fog;
  const auto foggy = draw(scene, renderer);
  CHECK(differing(clear, foggy) == 80 * 60);
  scene.fog.reset();
  CHECK(differing(draw(scene, renderer), clear) == 0);
  // nor in one of a camera with which nothing can be drawn
  scene.fog = fog;
  draw(scene, renderer);
  scene.fog.reset();
  const Camera camera = scene.camera;
  scene.camera.field_of_view = 0;
  const auto nothing = draw(scene, renderer);
  CHECK(std::all_of(nothing.pixels.begin(), nothing.pixels.end(),
                    [](uint16_t p) { return p == kNothing; }));
  scene.camera = camera;
  // or another one is, or the same one from another camera
  // (one thing is other than before each time)
  Renderer another(config_of());
  scene.fog = fog;
  auto before = draw(scene, another);
  for (int change = 0; change < 4; change++) {
    CAPTURE(change);
    if (change == 0)
      scene.fog->from *= 1.5f;
    else if (change == 1)
      scene.fog->to *= 1.5f;
    else if (change == 2)
      scene.camera.nearest *= 1.5f;
    else
      scene.fog->background = false;
    const auto now = draw(scene, another);
    CHECK(differing(now, draw(scene)) == 0);
    CHECK(differing(now, before) > 0); // (also from another camera: its steps are elsewhere)
    before = now;
  }
}

TEST_CASE("sprites, shadows and fog are the same in strips of any height, in any order") {
  Random random(78);
  std::vector<uint8_t> indices(128);
  std::generate(indices.begin(), indices.end(),
                [&] { return static_cast<uint8_t>(random.below(256)); });
  const std::vector<uint16_t> colors = pattern(4, 0, 9);
  const std::vector<uint8_t> opacity{0, 40, 80, 120, 160, 200, 240};
  const Texture soft{.log2_width = 4,
                     .log2_height = 4,
                     .indices = indices.data(),
                     .bits = 4,
                     .palette = {.colors = colors, .opacity = opacity}};
  for (uint32_t run = 0; run < 40; run++) {
    CAPTURE(run);
    Room room(run);
    Scene &scene = room.scene;
    for (size_t i = 1; i < scene.things.size(); i++)
      scene.things[i].throws = true;
    scene.shadows = {{.on = V(0, -2, 0), .opacity = 0.4f}};
    if (run % 3 == 0)
      scene.shadows[0] = {.on = V(-3, 0, 0), .normal = V(1, 0, 0), .opacity = 0.4f};
    scene.fog = Fog{.from = 1, .to = 9, .background = run % 2 == 0};
    for (int kind = 0; kind < 3; kind++) {
      Sprites some{.material = {.texture = kind == 0 ? nullptr : &soft,
                                .blend = kind == 1 ? Blend::Mix : Blend::Add,
                                .opacity = 0.8f}};
      for (int i = 0; i < 30; i++)
        some.all.push_back(any_sprite(random, random.vector(3)));
      scene.sprites.push_back(some);
    }
    const auto whole = draw(scene, config_of(120, 90, 90));
    for (const int height : {1, 7, 32})
      CHECK(differing(draw(scene, config_of(120, 90, height)), whole) == 0);
    // (of shadows on each other the first one is seen, and here all are as dark)
    std::reverse(scene.things.begin(), scene.things.end());
    std::reverse(scene.sprites.begin(), scene.sprites.end());
    CHECK(differing(draw(scene, config_of(120, 90, 90)), whole) == 0);
  }
}

TEST_CASE("sprites, shadows and fog that make no sense do no harm") {
  Random random(79);
  const Room room(3);
  const std::array bad_ones{kNan, kInfinity, -kInfinity, 1e38f, -1e30f, 1e12f, 0.0f, -1.0f, 1e-30f};
  int drawn = 0;
  for (int run = 0; run < 3000; run++) {
    Scene scene = room.scene;
    scene.things.resize(2);
    scene.things[1].throws = true;
    Sprite sprite = any_sprite(random, random.vector(2));
    Shadow shadow{.on = V(0, -2, 0)};
    Fog fog{.from = 1, .to = 8};
    const float bad = bad_ones[random.below(bad_ones.size())];
    const size_t axis = random.below(3);
    switch (random.below(16)) {
    case 0:
      sprite.position[axis] = bad;
      break;
    case 1:
      sprite.width = bad;
      break;
    case 2:
      sprite.height = bad;
      break;
    case 3:
      sprite.turn = bad;
      break;
    case 4:
      sprite.along[axis] = bad;
      break;
    case 5:
      sprite.opacity = bad;
      break;
    case 6:
      (random.below(2) == 0 ? sprite.part.u : sprite.part.width) = bad;
      break;
    case 7:
      (random.below(2) == 0 ? sprite.part.v : sprite.part.height) = bad;
      break;
    case 8:
      shadow.on[axis] = bad;
      break;
    case 9:
      shadow.normal[axis] = bad;
      break;
    case 10:
      shadow.opacity = bad;
      break;
    case 11:
      scene.light.direction[axis] = bad;
      break;
    case 12:
      fog.from = bad;
      break;
    case 13:
      fog.to = bad;
      break;
    case 14:
      scene.things[1].frame.origin[axis] = bad;
      break;
    default:
      scene.lamps = {{.position = V(bad, 0, 0), .reach = bad, .brightness = bad}};
    }
    scene.fog = fog;
    scene.shadows = {shadow};
    scene.sprites = {{.all = {sprite},
                      .material = {.texture = random.below(2) == 0 ? &room.texture : nullptr,
                                   .blend = static_cast<Blend>(random.below(3))}}};
    drawn += draw(scene).counts.meshes_drawn > 1;
  }
  CHECK(drawn > 700);
  // fog that ends where it begins, or before that, is a wall
  Scene scene = room.scene;
  for (const float to : {4.0f, 3.0f}) {
    scene.fog = Fog{.color = 0x1111, .from = 4, .to = to};
    const auto picture = draw_deep(scene), clear = [&] {
      Scene without = scene;
      without.fog.reset();
      return draw_deep(without);
    }();
    size_t both = 0;
    for (size_t i = 0; i < picture.pixels.size(); i++)
      both += picture.pixels[i] == 0x1111 || picture.pixels[i] == clear.pixels[i];
    CHECK(both == picture.pixels.size());
  }
  // no sprites at all
  Renderer renderer(config_of());
  CHECK(!renderer.draw_sprites({})); // before begin()
  CHECK(!renderer.draw_shadow(room.ball.mesh(), {}));
  renderer.begin(scene.camera);
  CHECK(!renderer.draw_sprites({}));
  CHECK(renderer.counts().meshes_drawn == 0);
}

TEST_CASE("each vertex can have a color of its own") {
  constexpr uint16_t kRed = 0xf800, kBlue = 0x001f;
  const Shape box = espp::render3d::make_box(V(1, 1, 1));
  std::vector<uint16_t> colors;
  std::transform(box.vertices.begin(), box.vertices.end(), std::back_inserter(colors),
                 [](const Vertex &vertex) { return vertex.position.x() < 0 ? kRed : kBlue; });
  Scene scene{.camera = camera_at(V(0, 0, 4)),
              .things = {{.mesh = Mesh::of(box.vertices, box.triangles, colors),
                          .material = {.lit = false}}}};
  const auto picture = draw(scene, config_of(240, 180));
  int last = 32, first = 0;
  for (int x = 0; x < 240; x++) {
    const uint16_t pixel = picture.at(x, 90);
    if (pixel == kNothing)
      continue;
    const int red = pixel >> 11, blue = pixel & 31;
    CHECK(((pixel >> 5) & 63) == 0);
    CHECK(red <= last);
    CHECK(std::abs(red + blue - 31) <= 1);
    first = last == 32 ? red : first;
    last = red;
  }
  CHECK(first == 31);
  CHECK(last == 0);
}

namespace {
/// A display that is only sent the strips that have changed.
class Lazy {
public:
  explicit Lazy(Renderer &renderer)
      : renderer_(renderer)
      , pixels_(renderer.strip_pixels())
      , depths_(pixels_.size())
      , shown(static_cast<size_t>(renderer.config().width * renderer.config().height)) {}
  /// @return How many strips it took.
  size_t show(const Scene &scene) {
    put(scene, renderer_);
    size_t count = 0;
    for (size_t strip = 0; strip < renderer_.strips(); strip++) {
      if (!renderer_.has_changed(strip))
        continue;
      count++;
      REQUIRE(renderer_.render(strip, pixels_, depths_));
      REQUIRE(!renderer_.has_changed(strip));
      const auto width = static_cast<size_t>(renderer_.config().width);
      std::copy_n(pixels_.begin(), static_cast<size_t>(renderer_.lines(strip)) * width,
                  shown.begin() + static_cast<ptrdiff_t>(
                                      static_cast<size_t>(renderer_.first_line(strip)) * width));
    }
    return count;
  }

private:
  Renderer &renderer_;
  std::vector<uint16_t> pixels_, depths_;

public:
  std::vector<uint16_t> shown;
};
} // namespace

TEST_CASE("a strip that has not changed need not be rendered") {
  // Something in a scene changes at each step, whatever it may be. What is only rendered where it
  // has changed has to be the very same picture as one that is all new
  std::mt19937 random(7);
  const auto below = [&](size_t count) { return static_cast<size_t>(random() % count); };
  const auto any = [&](float low, float high) {
    return low + (high - low) * static_cast<float>(random() % 4096) / 4096;
  };
  const auto color = [&] { return static_cast<uint16_t>(random()); };
  const std::array shapes{espp::render3d::make_box(V(0.4f, 0.3f, 0.5f)),
                          espp::render3d::make_ball(0.5f, {}, 8),
                          espp::render3d::make_box(V(0.2f, 0.6f, 0.2f))};
  std::array<uint16_t, 64> texels{}, other_texels{};
  std::array<uint8_t, 32> indices{};
  std::array<uint16_t, 16> colors{}, other_colors{};
  std::array<uint8_t, 16> opacities{};
  for (size_t i = 0; i < 64; i++) {
    texels[i] = color();
    other_texels[i] = color();
    indices[i / 2] = static_cast<uint8_t>(random());
    colors[i / 4] = color();
    other_colors[i / 4] = color();
    opacities[i / 4] = static_cast<uint8_t>(random());
  }
  const std::array textures{
      Texture{.texels = texels.data(), .log2_width = 3, .log2_height = 3},
      Texture{.texels = other_texels.data(), .log2_width = 3, .log2_height = 3},
      Texture{.texels = texels.data(), .log2_width = 2, .log2_height = 4},
      Texture{.texels = texels.data(), .log2_width = 3, .log2_height = 3, .transparent = texels[9]},
      Texture{.log2_width = 3,
              .log2_height = 3,
              .indices = indices.data(),
              .bits = 4,
              .palette = {.colors = colors}},
      Texture{.log2_width = 3,
              .log2_height = 3,
              .indices = indices.data(),
              .bits = 4,
              .palette = {.colors = other_colors}},
      Texture{.log2_width = 3,
              .log2_height = 3,
              .indices = indices.data(),
              .bits = 4,
              .palette = {.colors = colors, .opacity = opacities}},
      Texture{.log2_width = 3,
              .log2_height = 3,
              .indices = indices.data(),
              .bits = 4,
              .palette = {.colors = colors, .opacity = std::span(opacities).first(3)}}};
  std::array<std::vector<uint16_t>, 2> of_vertices;
  for (auto &one : of_vertices)
    for (size_t i = 0; i < 400; i++)
      one.push_back(color());

  const auto place = [&] { return V(any(-3, 3), any(-2.5f, 2.5f), any(-3, 1)); };
  const auto turn = [&] {
    return Quaternion<float>::from_axis_angle(V(any(-1, 1), any(-1, 1), 0.3f), any(-3, 3));
  };
  const auto thing = [&] {
    return Thing{.mesh = shapes[below(shapes.size())].mesh(),
                 .frame = Frame::from(place(), turn()),
                 .material = {.color = color()},
                 .throws = below(3) == 0};
  };
  const auto sprite = [&] {
    return Sprite{.position = place(),
                  .width = any(0.1f, 1),
                  .height = any(0.1f, 1),
                  .color = color(),
                  .opacity = any(0.3f, 1)};
  };
  // the other ones have too little room for all of it, for triangles or for corners
  for (const auto &[triangles, vertices] :
       {std::pair<size_t, size_t>{4000, 4000}, {150, 4000}, {4000, 260}, {60, 200}}) {
    CAPTURE(triangles);
    CAPTURE(vertices);
    Scene scene{.camera = Camera::looking(V(0, 1, 6), V(0, 0, 0))};
    for (int i = 0; i < 6; i++)
      scene.things.push_back(thing());
    scene.sprites = {{.all = {sprite(), sprite(), sprite()}, .material = {.blend = Blend::Mix}}};
    scene.lamps = {{.position = V(1, 1, 1), .reach = 2}, {.position = V(-1, 0, 1), .reach = 3}};
    scene.shadows = {{.on = V(0, -2, 0)}};
    const Renderer::Config config{.width = 96,
                                  .height = 90,
                                  .strip_height = 8,
                                  .max_vertices = vertices,
                                  .max_triangles = triangles,
                                  .max_meshes = 64,
                                  .background = kNothing};
    Renderer renderer(config);
    Lazy lazy(renderer);
    size_t rendered = 0, needed = 0, all = 0;
    std::vector<uint16_t> before;
    // (one thing or several at a time, as these must not make up for each other)
    const auto change_something = [&] {
      auto &one = scene.things[below(scene.things.size())];
      auto &material = one.material;
      auto &of_it = scene.sprites[0];
      auto &a_sprite = of_it.all[below(of_it.all.size())];
      Lamp &lamp = scene.lamps[below(scene.lamps.size())];
      const size_t what = below(51);
      switch (what) {
      case 0:
        one.frame = Frame::from(place(), turn());
        break;
      case 1:
        one.frame.origin.x(one.frame.origin.x() + 0.02f);
        break;
      case 2:
        one.mesh = shapes[below(shapes.size())].mesh();
        break;
      case 3:
        material.color = color();
        break;
      case 4:
        material.lit = !material.lit;
        break;
      case 5:
        material.two_sided = !material.two_sided;
        break;
      case 6:
      case 7:
        material.blend = std::array{Blend::Cover, Blend::Mix, Blend::Add}[below(3)];
        break;
      case 8:
        material.opacity = any(0, 1);
        break;
      case 9:
      case 10:
        material.texture = below(3) == 0 ? nullptr : &textures[below(textures.size())];
        break;
      case 11:
        one.mesh.colors = below(3) == 0 ? std::span<const uint16_t>()
                                        : std::span<const uint16_t>(of_vertices[below(2)]);
        break;
      case 12:
        one.throws = !one.throws;
        break;
      case 13:
        colors[below(16)] = color();
        break;
      case 14:
        opacities[below(16)] = static_cast<uint8_t>(random());
        break;
      case 15:
        other_colors[below(16)] = color();
        break;
      case 16:
        a_sprite.position = place();
        break;
      case 17:
        a_sprite.width = any(0.1f, 1);
        break;
      case 18:
        a_sprite.height = any(0.1f, 1);
        break;
      case 19:
        a_sprite.turn = below(2) == 0 ? 0 : any(-3, 3);
        break;
      case 20:
        a_sprite.along = below(2) == 0 ? V() : V(any(-1, 1), any(-1, 1), 0);
        break;
      case 21:
        a_sprite.color = color();
        break;
      case 22:
        a_sprite.opacity = any(0, 1);
        break;
      case 23:
        a_sprite.part = {.u = any(0, 0.5f), .v = any(0, 0.5f), .width = 0.5f, .height = 0.5f};
        break;
      case 24:
        of_it.material.texture = below(3) == 0 ? nullptr : &textures[below(textures.size())];
        break;
      case 25:
        of_it.material.blend = std::array{Blend::Cover, Blend::Mix, Blend::Add}[below(3)];
        break;
      case 26:
        of_it.material.opacity = any(0, 1);
        break;
      case 27:
        of_it.material.lit = !of_it.material.lit;
        break;
      case 28:
        lamp.position = place();
        break;
      case 29:
        lamp.reach = any(0.5f, 4);
        break;
      case 30:
        lamp.color = color();
        break;
      case 31:
        lamp.brightness = any(0, 3);
        break;
      case 32:
        scene.light.direction = V(any(-1, 1), any(0.2f, 1), any(-1, 1));
        break;
      case 33:
        scene.light.ambient = any(0, 1);
        break;
      case 34:
        scene.light.color = color();
        break;
      case 35:
        scene.light.ambient_color = color();
        break;
      case 36:
        scene.shadows[0].opacity = any(0, 1);
        break;
      case 37:
        scene.shadows[0].on.y(any(-2.5f, -1));
        break;
      case 38:
        scene.shadows[0].normal = V(any(-0.3f, 0.3f), 1, any(-0.3f, 0.3f));
        break;
      case 39:
        scene.shadows[0].color = color();
        break;
      case 40:
        if (below(4) == 0)
          scene.fog = below(3) == 0 ? std::optional<Fog>() : Fog{.from = 4, .to = 9};
        break;
      case 41:
        if (scene.fog)
          scene.fog->color = color();
        break;
      case 42:
        if (scene.fog)
          (below(2) == 0 ? scene.fog->from : scene.fog->to) += any(-1, 1);
        break;
      case 43:
        if (scene.fog)
          scene.fog->background = !scene.fog->background;
        break;
      case 44:
        if (below(6) == 0)
          scene.camera = Camera::looking(V(any(-1, 1), 1, any(5, 7)), V(0, 0, 0));
        break;
      case 45:
        if (below(6) == 0)
          (below(2) == 0 ? scene.camera.field_of_view : scene.camera.nearest) = any(0.5f, 1.2f);
        break;
      case 46:
        if (scene.things.size() < 9 && below(2) == 0)
          scene.things.insert(scene.things.begin() +
                                  static_cast<ptrdiff_t>(below(scene.things.size() + 1)),
                              thing());
        else if (scene.things.size() > 3)
          scene.things.erase(scene.things.begin() +
                             static_cast<ptrdiff_t>(below(scene.things.size())));
        break;
      case 47:
      case 48: { // a part of a mesh
        const Shape &shape = shapes[below(shapes.size())];
        one.mesh.vertices = std::span(shape.vertices).first(3 + below(shape.vertices.size() - 2));
        one.mesh.triangles =
            std::span(shape.triangles).first(3 * (1 + below(shape.triangles.size() / 3)));
        break;
      }
      case 49:
        one.mesh.radius *= any(0.9f, 1.3f);
        break;
      default:
        std::swap(scene.things.front(), scene.things.back());
      }
    };
    for (int step = 0; step < 3000; step++) {
      for (size_t changes = 1 + below(3); changes > 0; changes--)
        change_something();
      CAPTURE(step);
      rendered += lazy.show(scene);
      Renderer anew(config);
      const Picture picture = draw(scene, anew);
      REQUIRE((lazy.shown == picture.pixels));
      // how many strips really are other ones
      for (size_t strip = 0; strip < renderer.strips() && !before.empty(); strip++) {
        const auto first = static_cast<ptrdiff_t>(renderer.first_line(strip) * config.width),
                   end = first + static_cast<ptrdiff_t>(renderer.lines(strip) * config.width);
        needed += !std::equal(before.begin() + first, before.begin() + end,
                              picture.pixels.begin() + first);
        all++;
      }
      before = picture.pixels;
    }
    MESSAGE(rendered << " strips of " << all << " were rendered, and " << needed << " had to be");
    CHECK(needed > all / 20);
    CHECK(rendered < all / 2);
  }
}

TEST_CASE("whatever is another one is a change, also if it is the only one") {
  using espp::render3d::make_box;
  const Shape box = make_box(V(0.5f, 0.5f, 0.5f)), other_box = make_box(V(0.7f, 0.3f, 0.4f));
  const std::array<Vertex, 4> corners{{{.position = V(-1, -1, 0), .u = 0, .v = 1},
                                       {.position = V(1, -1, 0), .u = 1, .v = 1},
                                       {.position = V(1, 1, 0), .u = 1, .v = 0},
                                       {.position = V(-1, 1, 0), .u = 0, .v = 0}}};
  const std::array<uint16_t, 6> two{0, 1, 2, 0, 2, 3};
  const Mesh sheet = Mesh::of(corners, two);
  std::array<uint16_t, 64> texels{};
  for (size_t i = 0; i < texels.size(); i++)
    texels[i] = i % 5 == 0 ? 0 : static_cast<uint16_t>(i * 1027);
  const Texture picture{.texels = texels.data(), .log2_width = 3, .log2_height = 3};

  const Frame flat =
      Frame::from(V(0, -1, 0), Quaternion<float>::from_axis_angle(V(1, 0, 0), -1.5f));
  const Scene base{.camera = {.frame = Camera::looking(V(0, 1, 5), V(0, 0, 0)).frame},
                   .things = {{.mesh = box.mesh(), .material = {.color = 0xf81f, .lit = false}}}};
  Renderer::Config config{.width = 96, .height = 90, .strip_height = 8, .background = kNothing};
  // Both ways, and each time only what there is to do is done
  const auto is_seen = [&](const char *what, const Scene &one, const Scene &other,
                           const Renderer::Config &of) {
    CAPTURE(what);
    const Picture a = draw(one, of), b = draw(other, of);
    CHECK(differing(a, b) > 0); // (else this pair is of no use)
    Renderer renderer(of);
    Lazy lazy(renderer);
    lazy.show(one);
    CHECK(lazy.show(one) == 0);
    for (const auto &[scene, wanted] : {std::pair{&other, &b}, {&one, &a}, {&other, &b}}) {
      CHECK(lazy.show(*scene) > 0);
      CHECK(differing(lazy.shown, wanted->pixels) == 0);
    }
  };
  /// The base with something else in it, and something other than that.
  const auto pair = [&](const char *what, const auto &with, const auto &then) {
    Scene one = base;
    with(one);
    Scene other = one;
    then(other);
    is_seen(what, one, other, config);
  };
  const auto nothing = [](Scene &) {};
  const auto to_sheet = [&](Scene &scene) { scene.things[0].mesh = sheet; };
  const auto to_picture = [&](Scene &scene) {
    scene.things[0].mesh = sheet;
    scene.things[0].material.texture = &picture;
  };

  // (each of these has as many triangles, that are seen as well, and is as large)
  Mesh one_box = box.mesh(), another_box = Mesh::of(other_box.vertices, box.triangles);
  one_box.radius = another_box.radius = 1;
  pair(
      "vertices", [&](Scene &scene) { scene.things[0].mesh = one_box; },
      [&](Scene &scene) { scene.things[0].mesh = another_box; });
  const std::array<uint16_t, 6> other_two{0, 1, 2, 0, 1, 3};
  pair("triangles", to_sheet, [&](Scene &scene) { scene.things[0].mesh.triangles = other_two; });
  pair("its place", nothing, [](Scene &scene) { scene.things[0].frame.origin.x(0.2f); });
  const auto turned = [](float angle) {
    return Frame::from(V(), Quaternion<float>::from_axis_angle(V(0, 1, 0), angle));
  };
  pair(
      "its turn", [&](Scene &scene) { scene.things[0].frame = turned(0.4f); },
      [&](Scene &scene) { scene.things[0].frame = turned(0.5f); });
  pair(
      "where the view ends",
      [&](Scene &scene) {
        scene.things[0] = {.mesh = sheet, .frame = flat, .material = {.lit = false}};
        scene.camera.furthest = 5;
      },
      [](Scene &scene) { scene.camera.furthest = 5.2f; });
  pair(
      "where it begins",
      [&](Scene &scene) {
        scene.things[0] = {.mesh = sheet, .frame = flat, .material = {.lit = false}};
        scene.camera.nearest = 4.8f;
      },
      [](Scene &scene) { scene.camera.nearest = 5.1f; });
  pair("how wide it is", nothing, [](Scene &scene) { scene.camera.field_of_view = 1.1f; });
  pair(
      "fog on a thing",
      [](Scene &scene) { scene.fog = Fog{.from = 1, .to = 12, .background = false}; },
      [](Scene &scene) { scene.fog->color = 0x07e0; });
  for (const bool is_width : {true, false}) {
    Texture less = picture;
    (is_width ? less.log2_width : less.log2_height) = 2;
    pair("the size of a texture", to_picture,
         [&](Scene &scene) { scene.things[0].material.texture = &less; });
  }
  Texture with_holes = picture, with_others = picture;
  with_holes.transparent = 0; // (as it is where there are none)
  with_others.transparent = texels[1];
  pair("holes in a texture", to_picture,
       [&](Scene &scene) { scene.things[0].material.texture = &with_holes; });
  pair(
      "which color is a hole",
      [&](Scene &scene) {
        to_picture(scene);
        scene.things[0].material.texture = &with_holes;
      },
      [&](Scene &scene) { scene.things[0].material.texture = &with_others; });

  // other numbers of the same colors
  std::array<uint8_t, 32> indices{}, other_indices{};
  for (size_t i = 0; i < indices.size(); i++) {
    indices[i] = static_cast<uint8_t>(i * 37);
    other_indices[i] = static_cast<uint8_t>(i * 91);
  }
  const Texture numbered{.log2_width = 3,
                         .log2_height = 3,
                         .indices = indices.data(),
                         .bits = 4,
                         .palette = {.colors = texels}};
  Texture other_numbers = numbered;
  other_numbers.indices = other_indices.data();
  pair(
      "the numbers in a texture",
      [&](Scene &scene) {
        to_picture(scene);
        scene.things[0].material.texture = &numbered;
      },
      [&](Scene &scene) { scene.things[0].material.texture = &other_numbers; });

  // Shadows, on a floor that no light falls on. What throws them is a sheet, or a box, that is not
  // to be seen itself
  const auto with_shadow = [&](Scene &scene) {
    scene.light.direction = V(0, 1, 0);
    scene.things[0] = {.mesh = sheet,
                       .frame =
                           Frame::from(V(), Quaternion<float>::from_axis_angle(V(1, 0, 0), -1.5f)),
                       .material = {.blend = Blend::Mix, .opacity = 0},
                       .throws = true};
    scene.things.push_back(
        {.mesh = sheet,
         .frame = {.origin = V(0, -1.2f, 0), .axes = {V(3, 0, 0), V(0, 0, -3), V(0, 3, 0)}},
         .material = {.color = 0xffff, .lit = false}});
    scene.shadows = {{.on = V(0, -1.2f, 0)}};
  };
  pair(
      "which way a shadow goes",
      [&](Scene &scene) {
        with_shadow(scene);
        scene.light.direction = V(0.3f, 1, 0);
      },
      [](Scene &scene) { scene.light.direction = V(-0.3f, 1, 0); });
  pair(
      "which way its surface faces",
      [&](Scene &scene) {
        with_shadow(scene);
        scene.shadows[0].on = V(0, -1.1f, 0);
        scene.shadows[0].normal = V(0.2f, 1, 0);
      },
      [](Scene &scene) { scene.shadows[0].normal = V(-0.2f, 1, 0); });
  // (with two of its corners a little below the surface it is one triangle, cut there or not)
  const std::array<uint16_t, 3> one_triangle{0, 1, 3};
  pair(
      "how deep a thing may be in the surface",
      [&](Scene &scene) {
        with_shadow(scene);
        scene.light.direction = V(0, 1, 1);
        scene.things[0].mesh.triangles = one_triangle;
        scene.things[0].frame = {.origin = V(0, -0.35f, 0)};
      },
      [](Scene &scene) { scene.things[0].mesh.radius *= 12; });

  // sprites
  const auto with_sprite = [&](Scene &scene) {
    scene.sprites = {{.all = {{.position = V(0, 0, 2),
                               .part = {.u = 0.2f, .v = 0.2f, .width = 0.5f, .height = 0.5f}}},
                      .material = {.texture = &picture, .lit = false}}};
  };
  const auto of_sprite = [&](const char *what, const auto &change) {
    pair(what, with_sprite, [&](Scene &scene) { change(scene.sprites[0].all[0]); });
  };
  of_sprite("the left of its part", [](Sprite &sprite) {
    sprite.part.u = 0;
    sprite.part.width = 0.7f;
  });
  of_sprite("the right of its part", [](Sprite &sprite) { sprite.part.width = 0.8f; });
  of_sprite("the top of its part", [](Sprite &sprite) {
    sprite.part.v = 0;
    sprite.part.height = 0.7f;
  });
  of_sprite("the bottom of its part", [](Sprite &sprite) { sprite.part.height = 0.8f; });
  of_sprite("its place", [](Sprite &sprite) { sprite.position.x(0.1f); });
  of_sprite("its width", [](Sprite &sprite) { sprite.width = 1.2f; });
  of_sprite("its height", [](Sprite &sprite) { sprite.height = 1.2f; });
  of_sprite("its red", [](Sprite &sprite) { sprite.color = 0x7fff; });
  of_sprite("its green", [](Sprite &sprite) { sprite.color = 0xfbff; });
  of_sprite("its blue", [](Sprite &sprite) { sprite.color = 0xfff0; });

  // each color of the light and of a lamp, and where that is
  const auto in_light = [&](Scene &scene) {
    scene.things[0].material = {};
    scene.things[0].frame = turned(0.6f);
    scene.light = {
        .direction = V(1, 1, 1), .ambient = 0.4f, .color = 0x8410, .ambient_color = 0x8410};
    scene.lamps = {{.position = V(1, 0.5f, 1.5f), .reach = 3, .color = 0x8410}};
  };
  for (const uint16_t other_color : {uint16_t(0xfc10), uint16_t(0x87f0), uint16_t(0x841f)}) {
    CAPTURE(other_color);
    pair("the color of the light", in_light,
         [&](Scene &scene) { scene.light.color = other_color; });
    pair("the color of what comes from all round", in_light,
         [&](Scene &scene) { scene.light.ambient_color = other_color; });
    pair("the color of a lamp", in_light,
         [&](Scene &scene) { scene.lamps[0].color = other_color; });
  }
  for (size_t axis = 0; axis < 3; axis++) {
    CAPTURE(axis);
    pair(
        "where a lamp is",
        [&](Scene &scene) {
          in_light(scene);
          scene.things[0].frame = {}; // (as it goes by where it is seen from the thing)
        },
        [&](Scene &scene) { scene.lamps[0].position[axis] -= 0.3f; });
  }

  // Two sheets at the same place: the one that is taken for nearer is seen
  pair(
      "which one is nearer",
      [&](Scene &scene) {
        to_sheet(scene);
        scene.things.push_back({.mesh = sheet, .material = {.color = 0x07e0, .lit = false}});
      },
      [](Scene &scene) { scene.things[1].mesh.radius *= 2; });
  // and one that is to be mixed is a hair nearer, also where nothing can be seen through it
  pair(
      "whether it is to be mixed",
      [&](Scene &scene) {
        to_sheet(scene);
        scene.things.push_back({.mesh = sheet, .material = {.color = 0x07e0, .lit = false}});
      },
      [](Scene &scene) { scene.things[1].material.blend = Blend::Mix; });

  // There is only room for some of the triangles, and the first thing gets another number of them.
  // It is elsewhere in the picture
  config.max_triangles = 8;
  pair(
      "how much room there is left",
      [&](Scene &scene) {
        scene.things[0].frame =
            Frame::from(V(0, 1.6f, 0), Quaternion<float>::from_axis_angle(V(1, 1, 0), 0.7f));
        scene.things.push_back(
            {.mesh = box.mesh(),
             .frame =
                 Frame::from(V(0, -1.2f, 0), Quaternion<float>::from_axis_angle(V(1, 1, 0), 0.7f)),
             .material = {.color = 0x07e0, .lit = false}});
      },
      [&](Scene &scene) { scene.things[0].mesh = sheet; });
  config.max_triangles = 2048;

  // A pane of glass that is a hair behind a wall, which is where it just about is not seen any
  // more: where there is any shadow in the picture, a little less of it is, though that is in other
  // strips
  const auto with_glass = [&](Scene &scene) {
    const auto turn = Quaternion<float>::from_axis_angle(V(1, 0.3f, 0), 0.6f);
    scene.things = {
        {.mesh = sheet,
         .frame = Frame::from(V(0, 1.2f, 0), turn),
         .material = {.color = 0xffff, .lit = false}},
        {.mesh = sheet,
         .frame = Frame::from(V(0, 1.2f, -0.0075f), turn),
         .material = {.color = 0xf800, .lit = false, .blend = Blend::Mix, .opacity = 0.5f}},
        {.mesh = box.mesh(), .frame = {.origin = V(0, -1.2f, 0)}, .material = {.lit = false}}};
    scene.light.direction = V(0, 1, 0);
    scene.shadows = {{.on = V(0, -1.9f, 0)}};
  };
  pair("a shadow elsewhere", with_glass, [](Scene &scene) { scene.things[2].throws = true; });

  // And what makes no difference is no change
  const auto is_same = [&](const char *what, const auto &with, const auto &then) {
    CAPTURE(what);
    Scene one = base;
    with(one);
    Scene other = one;
    then(other);
    Renderer renderer(config);
    Lazy lazy(renderer);
    lazy.show(one);
    CHECK(lazy.show(other) == 0);
    CHECK(differing(lazy.shown, draw(other, config).pixels) == 0);
  };
  is_same("light on what is not lit", nothing, [](Scene &scene) {
    scene.light = {.direction = V(1, 0, 0), .ambient = 0.9f, .color = 0x1234};
  });
  is_same("a color that a texture covers", to_picture,
          [](Scene &scene) { scene.things[0].material.color = 0x1234; });
  is_same(
      "a lamp that is too far away",
      [](Scene &scene) {
        scene.things[0].material.lit = true;
        scene.lamps = {{.position = V(5, 0, 0), .reach = 2}};
      },
      [](Scene &scene) { scene.lamps[0].position = V(-5, 0, 0); });
  is_same(
      "a thing that is not in view",
      [&](Scene &scene) {
        scene.things.push_back({.mesh = box.mesh(), .frame = {.origin = V(20, 0, 0)}});
      },
      [](Scene &scene) { scene.things[1].frame.origin.x(21); });
  // where there was glass a shadow elsewhere makes no difference any more
  Scene scene = base;
  with_glass(scene);
  Renderer renderer(config);
  Lazy lazy(renderer);
  lazy.show(scene);
  scene.things.erase(scene.things.begin() + 1);
  CHECK(lazy.show(scene) > 0);
  scene.things[1].throws = true;
  const size_t of_the_shadow = lazy.show(scene);
  CHECK(of_the_shadow > 0);
  CHECK(of_the_shadow <= 4);
}

TEST_CASE("several changes at a time do not make up for each other") {
  // A mesh of which only a part is drawn: so many vertices, so many triangles, from one side or
  // from both. Each of these takes some away or adds some, so there may be as many as before that
  // are other ones, and all at the same place in memory: as of a dome that is opened. From any such
  // mesh to any other one, the shadows as well, with enough room and with too little
  constexpr size_t kTriangles = 5;
  std::vector<Vertex> corners;
  std::vector<uint16_t> triangles;
  for (size_t i = 0; i < kTriangles; i++) {
    const float x = -2 + static_cast<float>(i);
    for (const V &at : {V(x - 0.4f, -0.4f, 0), V(x + 0.4f, -0.4f, 0), V(x, 0.5f, 0)})
      corners.push_back({.position = at});
  }
  // (two of them are seen from behind. And they are in another order than their vertices, so that
  // fewer vertices take away other ones than fewer triangles do)
  for (const size_t i : {3, 0, 4, 1, 2}) {
    const auto first = static_cast<uint16_t>(3 * i), a = static_cast<uint16_t>(first + 1),
               b = static_cast<uint16_t>(first + 2);
    triangles.insert(triangles.end(), {first, i % 2 == 0 ? a : b, i % 2 == 0 ? b : a});
  }
  struct State {
    Scene scene{};
    Picture picture{};
  };
  size_t pairs = 0, as_many = 0;
  for (const bool is_shadow : {false, true}) {
    for (const size_t room : {100, 2}) {
      const Renderer::Config config{.width = 48,
                                    .height = 16,
                                    .strip_height = 8,
                                    .max_vertices = 100,
                                    .max_triangles = room,
                                    .background = kNothing};
      std::vector<State> states;
      for (size_t vertices = 1; vertices <= kTriangles; vertices++) {
        for (size_t count = 1; count <= kTriangles; count++) {
          for (const bool two_sided : {false, true}) {
            Scene scene{.camera = Camera::looking(V(0, 0, 3), V(0, 0, 0)),
                        .light = {.direction = V(0.1f, 0.1f, 1)}};
            scene.things = {{.mesh = {.vertices = std::span(corners).first(3 * vertices),
                                      .triangles = std::span(triangles).first(3 * count),
                                      .radius = 3},
                             .material = {.lit = false, .two_sided = two_sided}}};
            if (is_shadow) { // (only that is to be seen)
              scene.things[0].material = {.blend = Blend::Mix, .opacity = 0};
              scene.things[0].throws = true;
              scene.shadows = {{.on = V(0, 0, -0.2f),
                                .normal = V(0, 0, 1),
                                .opacity = 1,
                                .two_sided = two_sided}};
            }
            states.push_back({.scene = scene, .picture = draw(scene, config)});
          }
        }
      }
      Renderer renderer(config);
      Lazy lazy(renderer);
      size_t wrong = 0;
      for (const State &from : states) {
        for (const State &to : states) {
          lazy.show(from.scene);
          lazy.show(to.scene);
          wrong += lazy.shown != to.picture.pixels;
          pairs++;
          as_many += from.picture.counts.triangles_drawn == to.picture.counts.triangles_drawn &&
                     from.picture.pixels != to.picture.pixels;
        }
      }
      CAPTURE(is_shadow);
      CAPTURE(room);
      CHECK(wrong == 0);
    }
  }
  CHECK(pairs == 4 * 2500);
  CHECK(as_many > 500); // (else they do not test that)
}

TEST_CASE("where room runs out it is a change if another part of a thing is left out") {
  // as many triangles are drawn of it before and after, but not the same ones
  const auto is_seen = [&](const char *what, const Scene &one, const Scene &other,
                           const Renderer::Config &config) {
    CAPTURE(what);
    const Picture a = draw(one, config), b = draw(other, config);
    CHECK(differing(a, b) > 0);
    CHECK(b.counts.left_out > 0);
    Renderer renderer(config);
    Lazy lazy(renderer);
    lazy.show(one);
    CHECK(lazy.show(one) == 0);
    for (const auto &[scene, wanted] : {std::pair{&other, &b}, {&one, &a}}) {
      lazy.show(*scene);
      CHECK(differing(lazy.shown, wanted->pixels) == 0);
    }
  };
  const Camera camera = Camera::looking(V(0, 0, 5), V(0, 0, 0));
  Renderer::Config config{.width = 64, .height = 64, .strip_height = 16, .background = kNothing};

  // The first triangle of this sheet is seen from behind. There is only room for one
  const std::array<Vertex, 4> corners{{{.position = V(-1, -1, 0)},
                                       {.position = V(1, -1, 0)},
                                       {.position = V(1, 1, 0)},
                                       {.position = V(-1, 1, 0)}}};
  const std::array<uint16_t, 6> triangles{0, 2, 1, 0, 2, 3};
  const Mesh sheet = Mesh::of(corners, triangles);
  config.max_triangles = 1;
  Scene scene{.camera = camera, .things = {{.mesh = sheet, .material = {.lit = false}}}},
      other = scene;
  other.things[0].material.two_sided = true;
  is_seen("from both sides", scene, other, config);
  // the shadow of it, on a wall behind
  scene.things[0].material = {.blend = Blend::Mix, .opacity = 0}; // (only that is to be seen)
  scene.things[0].throws = true;
  scene.light.direction = V(0.1f, 0.1f, 1);
  scene.shadows = {{.on = V(0, 0, -0.5f), .normal = V(0, 0, 1), .opacity = 1}};
  other = scene;
  other.shadows[0].two_sided = true;
  is_seen("a shadow from both sides", scene, other, config);

  // Of a thing that goes beyond the nearest that is seen what is cut off needs other corners. There
  // is room for those of one of its two triangles, and which one that is depends on how many are
  // left by another thing, which is elsewhere in the picture
  config.max_triangles = 100;
  config.max_vertices = 13;
  const std::array<Vertex, 4> small{{{.position = V(-0.2f, 1.8f, 0)},
                                     {.position = V(0.2f, 1.8f, 0)},
                                     {.position = V(0, 2.1f, 0)},
                                     {.position = V(0, 2, 0)}}};
  const std::array<uint16_t, 3> one_triangle{0, 1, 2};
  const std::array<Vertex, 6> near_by{{{.position = V(1, -0.6f, 4.7f)},
                                       {.position = V(0.8f, 0.6f, 5.9f)},
                                       {.position = V(-0.2f, 0, 4)},
                                       {.position = V(0.1f, 0.4f, 6)},
                                       {.position = V(-1, 0.7f, 6.4f)},
                                       {.position = V(0.8f, -0.4f, 3.2f)}}};
  const std::array<uint16_t, 6> two_triangles{0, 1, 2, 3, 4, 5};
  scene = {.camera = camera,
           .things = {{.mesh = Mesh::of(std::span(small).first(3), one_triangle),
                       .material = {.color = 0x07e0, .lit = false}},
                      {.mesh = Mesh::of(near_by, two_triangles), .material = {.lit = false}}}};
  other = scene;
  other.things[0].mesh = Mesh::of(small, one_triangle);
  is_seen("less room for corners", scene, other, config);
}

TEST_CASE("what is only told apart when it is asked") {
  const Shape box = espp::render3d::make_box(V(0.5f, 0.5f, 0.5f));
  Scene scene{
      .camera = Camera::looking(V(0, 0, 5), V(0, 0, 0)),
      .things = {{.mesh = box.mesh()}, {.mesh = box.mesh(), .frame = {.origin = V(0, 1.6f, 0)}}}};
  Renderer renderer({.width = 96, .height = 90, .strip_height = 8});
  // all of it is new at first, also before there was a picture
  for (size_t strip = 0; strip < renderer.strips(); strip++)
    CHECK(renderer.has_changed(strip));
  CHECK_FALSE(renderer.has_changed(renderer.strips()));
  Lazy lazy(renderer);
  CHECK(lazy.show(scene) == 12);
  CHECK(lazy.show(scene) == 0);
  // only the strips of the one that moves, where it was and where it is
  const size_t moved = [&] {
    scene.things[1].frame.origin.x(0.1f);
    return lazy.show(scene);
  }();
  CHECK(moved >= 2);
  CHECK(moved <= 5);
  // there and back again without being rendered is no change
  scene.things[0].frame.origin.x(0.1f);
  put(scene, renderer);
  size_t changed = 0;
  for (size_t strip = 0; strip < renderer.strips(); strip++)
    changed += renderer.has_changed(strip);
  CHECK(changed >= 2);
  scene.things[0].frame.origin.x(0);
  CHECK(lazy.show(scene) == 0);
  // what it cannot know it is told
  renderer.forget();
  CHECK(lazy.show(scene) == 12);
  // a camera that makes no sense shows nothing, which is another picture
  scene.camera.field_of_view = 0;
  CHECK(lazy.show(scene) > 0);
  CHECK(std::all_of(lazy.shown.begin(), lazy.shown.end(), [](uint16_t v) { return v == 0; }));
  CHECK(lazy.show(scene) == 0);
  // and one that is not valid has no strips
  Renderer none({.width = 0});
  CHECK_FALSE(none.has_changed(0));
  none.forget();
  none.begin({});
}

TEST_CASE("something that is as far away as a number can be, before a shadow and after it") {
  // Shadows come before all else that can be seen through, for which they change the depths a
  // little: not only in their own strips. There is one below, and glass that all but touches what
  // is behind it above. What says that it is so far away is sorted before the shadow
  const Renderer::Config config{
      .width = 64, .height = 64, .strip_height = 8, .background = uint16_t{0x1234}};
  const std::array<Vertex, 4> corners{Vertex{.position = V(-1, -1, 0)},
                                      {.position = V(1, -1, 0)},
                                      {.position = V(1, 1, 0)},
                                      {.position = V(-1, 1, 0)}};
  const std::array<uint16_t, 6> triangles{0, 1, 2, 0, 2, 3};
  const Mesh sheet{.vertices = corners, .triangles = triangles, .radius = 2};
  Mesh far_off = sheet;
  far_off.center = V(0, 0, -std::numeric_limits<float>::max());
  far_off.radius = std::numeric_limits<float>::max();
  const Material plain{.color = 0xffff, .lit = false, .two_sided = true};
  Material glass = plain;
  glass.color = 0xf800;
  glass.blend = Blend::Mix;
  glass.opacity = 0.5f;
  Material nothing = glass;
  nothing.opacity = 0;
  const auto turn = Quaternion<float>::from_axis_angle(V(1, 0.3f, 0), 0.6f);
  Scene scene{.camera = Camera::looking(V(0, 0, 5), V(0, 0, 0)),
              .light = {.direction = V(0, 0, 1)}};
  scene.things = {
      {.mesh = sheet, .frame = Frame::from(V(0, 1.2f, 0), turn), .material = plain},
      {.mesh = sheet, .frame = Frame::from(V(0, 1.2f, 0.001f), turn), .material = glass},
      {.mesh = sheet, .frame = {.origin = V(0, -1.5f, 0)}, .material = nothing, .throws = true},
      {.mesh = far_off, .frame = {.origin = V(0, -1.5f, 0)}, .material = glass}};
  scene.shadows = {{.on = V(0, 0, -0.5f), .normal = V(0, 0, 1), .two_sided = true}};
  Renderer renderer(config);
  Lazy lazy(renderer);
  for (int i = 0; i < 4; i++) {
    lazy.show(scene);
    CHECK(differing(lazy.shown, draw(scene, config).pixels) == 0);
    std::swap(scene.things[2], scene.things[3]);
  }
}

TEST_CASE("the display's byte order, and a picture that is drawn on") {
  const Room room(3);
  Scene scene = room.scene;
  scene.things.erase(scene.things.begin()); // without the walls
  auto config = config_of(75, 50, 11);
  const auto plain = draw(scene, config);
  config.swap_bytes = true;
  const auto swapped = draw(scene, config);
  bool same = true;
  for (size_t i = 0; i < plain.pixels.size(); i++)
    same = same && swapped.pixels[i] == uint16_t(plain.pixels[i] << 8 | plain.pixels[i] >> 8);
  CHECK(same);
  config = config_of(75, 50, 50);
  config.background.reset();
  Renderer renderer(config);
  std::vector<uint16_t> pixels(75 * 50), depths(75 * 50);
  for (size_t i = 0; i < pixels.size(); i++)
    pixels[i] = static_cast<uint16_t>(i);
  renderer.begin(scene.camera, scene.light, scene.lamps);
  for (const auto &thing : scene.things)
    renderer.draw(thing.mesh, thing.frame, thing.material);
  REQUIRE(renderer.render(0, pixels, depths));
  int kept = 0;
  for (size_t i = 0; i < pixels.size(); i++) {
    CHECK(pixels[i] == (plain.pixels[i] == kNothing ? uint16_t(i) : plain.pixels[i]));
    kept += plain.pixels[i] == kNothing;
  }
  CHECK(kept > 100);
}

TEST_CASE("what does not fit is left out, and counted") {
  const Shape ball = espp::render3d::make_ball(1);
  Scene scene{.camera = camera_at(V(0, 0, 5)), .things = {}};
  for (int i = 0; i < 10; i++)
    scene.things.push_back({.mesh = ball.mesh(), .frame = {.origin = V(0.1f * float(i), 0, 0)}});
  const size_t vertices = ball.vertices.size();
  auto config = config_of();
  config.max_vertices = 4 * vertices;
  auto counts = draw(scene, config).counts;
  CHECK(counts.meshes == 10);
  CHECK(counts.meshes_drawn == 4);
  CHECK(counts.left_out == 6);
  CHECK(counts.vertices == 4 * vertices);
  config = config_of();
  config.max_meshes = 3;
  counts = draw(scene, config).counts;
  CHECK(counts.meshes_drawn == 3);
  CHECK(counts.left_out == 7);
  config = config_of();
  config.max_triangles = 50;
  counts = draw(scene, config).counts;
  CHECK(counts.triangles_drawn == 50);
  CHECK(counts.left_out > 0);
  CHECK(draw(scene, config_of()).counts.left_out == 0);
  // a triangle that is cut takes a few vertices more, for which there may be no room either
  const Shape floor = espp::render3d::make_floor(50, 50, 1, 2);
  const Scene from_above{.camera = camera_at(V(0, 1, 0), V(0, 0, 3)),
                         .things = {{.mesh = floor.mesh()}}};
  const size_t all = draw(from_above, config_of()).counts.vertices;
  CHECK(all > floor.vertices.size() + 10);
  for (size_t room = floor.vertices.size(); room <= all; room++) {
    auto tight = config_of();
    tight.max_vertices = room;
    const auto found = draw(from_above, tight).counts;
    CHECK(found.vertices <= room);
    CHECK((found.left_out == 0) == (room == all));
  }
  // it begins anew each time
  Renderer renderer(config);
  for (int i = 0; i < 3; i++)
    CHECK(draw(scene, renderer).counts.triangles_drawn == 50);
  // what is not to be seen in the end counts for nothing: the floor from below, but for a box on it
  const Shape box = espp::render3d::make_box(V(1, 1, 1));
  const auto from_below = draw({.camera = camera_at(V(0, -5, 0.1f)),
                                .things = {{.mesh = box.mesh()}, {.mesh = floor.mesh()}}})
                              .counts;
  CHECK(from_below.meshes == 2);
  CHECK(from_below.meshes_drawn == 1);
  CHECK(from_below.triangles == 12);
  CHECK(from_below.vertices == 24);
  // and takes no room from what comes after it
  auto for_the_box = config_of();
  for_the_box.max_vertices = 24;
  const auto both = draw({.camera = camera_at(V(0, -5, 0.1f)),
                          .things = {{.mesh = floor.mesh()}, {.mesh = box.mesh()}}},
                         for_the_box)
                        .counts;
  CHECK(both.meshes_drawn == 1);
  CHECK(both.left_out == 0);
}

/// A part of a field of waves, seen from above: some of its rows, with their own vertices.
template <typename Number> struct Field {
  static constexpr int kSide = 300; ///< vertices, so there are 90000 in all
  std::vector<Vertex> vertices{};
  std::vector<Number> triangles{};
  std::vector<uint16_t> colors{};
  Field(int first, int last) {
    for (int row = first; row <= last; row++) {
      for (int i = 0; i < kSide; i++) {
        const float x = float(i) / (kSide - 1) * 2 - 1, z = float(row) / (kSide - 1) * 2 - 1;
        vertices.push_back({.position = V(x, 0.02f * std::sin(9 * x + 5 * z), z)});
        colors.push_back(static_cast<uint16_t>((row * 7 & 31) << 11 | (i * 5 & 63) << 5 | 1));
        if (i == 0 || row == first)
          continue;
        const auto d = static_cast<int>(vertices.size()) - 1, c = d - 1, b = d - kSide, a = b - 1;
        for (const int corner : {a, c, d, a, d, b})
          triangles.push_back(static_cast<Number>(corner));
      }
    }
  }
  Thing thing() const {
    return {.mesh = Mesh::of(vertices, triangles, colors), .material = {.lit = false}};
  }
};

TEST_CASE("more vertices than 16 bits can count") {
  constexpr bool kMany = espp::render3d::kManyVertices;
  auto config = config_of(120, 120, 25);
  config.max_vertices = kMany ? 100000 : 65536;
  config.max_triangles = 200000;
  Scene scene{.camera = camera_at(V(0, 2.5f, 0.3f))};
  const std::array<Field<uint16_t>, 3> pieces{Field<uint16_t>(0, 100), Field<uint16_t>(100, 200),
                                              Field<uint16_t>(200, 299)};
  // they are beside each other in the picture, so it is that of each of them by itself
  Picture expected;
  for (const auto &piece : pieces) {
    scene.things = {piece.thing()};
    const auto alone = draw(scene, config);
    CHECK(alone.counts.left_out == 0);
    if (expected.pixels.empty())
      expected = alone;
    for (size_t i = 0; i < alone.pixels.size(); i++) {
      if (alone.pixels[i] != kNothing)
        expected.pixels[i] = alone.pixels[i];
    }
  }
  const auto to_be_seen = std::count_if(expected.pixels.begin(), expected.pixels.end(),
                                        [](uint16_t p) { return p != kNothing; });
  CHECK(to_be_seen > 5000);
  scene.things = {pieces[0].thing(), pieces[1].thing(), pieces[2].thing()};
  const auto together = draw(scene, config);
  // what there is no room for is told
  CHECK(together.counts.left_out == (kMany ? 0 : 1));
  CHECK((differing(together, expected) == 0) == kMany);

  // and all of it in one mesh, which takes numbers of 32 bits
  const auto in_one = [&](const auto &field) {
    if constexpr (kMany) {
      CHECK(field.vertices.size() == 90000);
      scene.things = {field.thing()};
      const auto picture = draw(scene, config);
      CHECK(differing(picture, expected) == 0);
      CHECK(picture.counts.vertices == 90000);
      CHECK(picture.counts.triangles == 2 * 299 * 299);
      CHECK(picture.counts.left_out == 0);
      // it is a mesh as any other: with a number that there is not, and with those of 16 bits
      const auto &mesh = scene.things[0].mesh;
      CHECK(mesh.triangles.size() == field.triangles.size());
      CHECK(!mesh.triangles.empty());
      CHECK(std::equal(field.triangles.begin(), field.triangles.end(), mesh.triangles.begin()));
      auto wrong = field;
      wrong.triangles[4] = 90000;
      wrong.triangles[9] = ~0U;
      scene.things = {wrong.thing()};
      CHECK(draw(scene, config).counts.triangles == 2 * 299 * 299 - 2);
      const Field<uint32_t> piece(0, 100);
      scene.things = {piece.thing()};
      const auto with_32 = draw(scene, config);
      scene.things = {pieces[0].thing()};
      CHECK(differing(with_32, draw(scene, config)) == 0);
    }
  };
  in_one(Field<uint32_t>(0, 299));

  // What is cut at the edges of the view has more vertices, after all the others: a floor that goes
  // on behind the camera, before and after the rest.
  if (kMany) {
    const Shape floor = espp::render3d::make_floor(50, 50, 1, 4);
    const Thing cut{.mesh = floor.mesh(),
                    .frame = {.origin = V(0, -0.5f, 0)},
                    .material = {.color = 0x07e0, .lit = false}};
    scene.camera = camera_at(V(0, 0.4f, 1.6f), V(0, 0, 0));
    scene.things = {cut, pieces[0].thing(), pieces[1].thing(), pieces[2].thing()};
    const auto first = draw(scene, config);
    CHECK(first.counts.vertices > 90600 + floor.vertices.size());
    CHECK(first.counts.left_out == 0);
    CHECK(std::count(first.pixels.begin(), first.pixels.end(), 0x07e0) > 1000);
    std::rotate(scene.things.begin(), scene.things.begin() + 1, scene.things.end());
    CHECK(differing(draw(scene, config), first) == 0);
  }
  // however the numbers are given
  constexpr std::array<uint16_t, 3> kThree{0, 1, 2};
  CHECK(Mesh{.triangles = {kThree.data(), kThree.size()}}.triangles.size() == 3);
  CHECK(Mesh::of({}, {kThree.data(), 2}).triangles[1] == 1);
  CHECK(Mesh{}.triangles.empty());
  static_assert(std::ranges::forward_range<const espp::render3d::Triangles>);
  static_assert(std::ranges::sized_range<const espp::render3d::Triangles>);
}

TEST_CASE("the order of many things") {
  // The nearest is drawn first, but what comes first of those that are as far away. So with things
  // that are all in the same place it is the first that is to be seen, wherever the others are.
  const Shape box = espp::render3d::make_box(V(1, 1, 1));
  const auto config = config_of(40, 30, 10);
  for (const bool from_behind : {false, true}) {
    Scene scene{.camera = camera_at(V(3, 4, 5))};
    for (int i = 0; i < 100; i++) {
      const float away = float((from_behind ? 99 - i : i) / 10); // ten each
      scene.things.push_back({.mesh = box.mesh(),
                              .frame = {.origin = V(-3, -4, -5) * away},
                              .material = {.color = static_cast<uint16_t>(i), .lit = false}});
    }
    const auto all = draw(scene, config);
    CHECK(all.counts.meshes_drawn == 100);
    CHECK(all.at(20, 15) == (from_behind ? 90 : 0));
  }
  // more things than 16 bits can count, each a triangle: it is as if they were one
  const auto many = [&](const auto &numbers) {
    if constexpr (espp::render3d::kManyVertices) {
      const size_t count = numbers.size() / 3;
      std::vector<Vertex> vertices;
      std::vector<uint16_t> colors;
      for (size_t i = 0; i < count; i++) {
        const V at(0.01f * float(i % 260) - 1.3f, 0.01f * float(i / 260) - 1.3f, -1e-5f * float(i));
        for (const V &corner : {V(), V(0.01f, 0, 0), V(0, 0.01f, 0)}) {
          vertices.push_back({.position = at + corner});
          colors.push_back(static_cast<uint16_t>(i * 31));
        }
      }
      auto large = config_of(800, 800, 100); // (so large that each of them has a pixel)
      large.max_vertices = numbers.size();
      large.max_triangles = large.max_meshes = count;
      Scene scene{
          .camera = camera_at(V(0, 0, 2.4f)),
          .things = {{.mesh = Mesh::of(vertices, numbers, colors), .material = {.lit = false}}}};
      const auto expected = draw(scene, large);
      CHECK(expected.counts.triangles_drawn > 65536);
      scene.things.clear();
      constexpr std::array<uint16_t, 3> kOne{0, 1, 2};
      for (size_t i = 0; i < count; i++)
        scene.things.push_back({.mesh = Mesh::of(std::span(vertices).subspan(3 * i, 3), kOne,
                                                 std::span(colors).subspan(3 * i, 3)),
                                .material = {.lit = false}});
      const auto separate = draw(scene, large);
      CHECK(separate.counts.meshes == count);
      CHECK(separate.counts.meshes_drawn > 65536);
      CHECK(separate.counts.left_out == 0);
      CHECK(separate.counts.triangles_drawn == expected.counts.triangles_drawn);
      CHECK(differing(separate, expected) == 0);
    }
  };
  std::vector<uint32_t> numbers(3 * 67600);
  std::iota(numbers.begin(), numbers.end(), 0U);
  many(numbers);
}

TEST_CASE("a renderer in memory of one's own") {
  const Room room(1);
  const auto config = config_of(64, 48, 12);
  const size_t needed = Renderer::memory_needed(config);
  CHECK(needed > config.max_vertices * 24);
  const size_t each_triangle = espp::render3d::kManyVertices ? 16 : 8;
  CHECK(needed <
        config.max_vertices * 24 + config.max_triangles * each_triangle + config.max_meshes * 64);
  // (all of it is used, up to the last byte)
  auto full = config;
  full.max_meshes = draw(room.scene, config).counts.meshes_drawn;
  const size_t enough = Renderer::memory_needed(full);
  REQUIRE(full.max_meshes > 1);
  std::vector<std::byte> memory(needed + 64, std::byte{0x5a});
  for (size_t off = 0; off < 9; off++) { // however it is aligned
    Renderer renderer(config, std::span(memory).subspan(off, needed));
    REQUIRE(renderer.is_valid());
    CHECK(differing(draw(room.scene, renderer), draw(room.scene, config)) == 0);
    CHECK(std::all_of(memory.begin() + static_cast<std::ptrdiff_t>(off + needed), memory.end(),
                      [](std::byte b) { return b == std::byte{0x5a}; }));
    std::fill(memory.begin(), memory.end(), std::byte{0x5a});
    Renderer no_larger(full, std::span(memory).subspan(off, enough));
    CHECK(differing(draw(room.scene, no_larger), draw(room.scene, config)) == 0);
    CHECK(std::all_of(memory.begin() + static_cast<std::ptrdiff_t>(off + enough), memory.end(),
                      [](std::byte b) { return b == std::byte{0x5a}; }));
    std::fill(memory.begin(), memory.end(), std::byte{0x5a});
  }
  CHECK(!Renderer(config, std::span(memory).first(needed - 1)).is_valid());
  CHECK(!Renderer(config, {}).is_valid());
}

TEST_CASE("what makes no sense draws nothing, and does no harm") {
  const Room room(2);
  for (const auto &config :
       {Renderer::Config{.width = 0}, Renderer::Config{.height = -5},
        Renderer::Config{.width = 5000}, Renderer::Config{.strip_height = 0},
        Renderer::Config{.height = 2000, .strip_height = 2}, Renderer::Config{.max_vertices = 0},
        Renderer::Config{.max_vertices = kMostVertices + 1}, Renderer::Config{.max_triangles = 0},
        Renderer::Config{.max_triangles = (1 << 24) + 1}, Renderer::Config{.max_meshes = 0},
        Renderer::Config{.max_meshes = kMostVertices + 1}}) {
    CHECK(Renderer::memory_needed(config) == 0);
    Renderer renderer(config);
    CHECK(!renderer.is_valid());
    CHECK(renderer.strips() == 0);
    renderer.begin(room.scene.camera);
    CHECK(!renderer.draw(room.ball.mesh(), {}));
    std::vector<uint16_t> pixels(400000), depths(400000);
    CHECK(!renderer.render(0, pixels, depths));
  }
  Renderer renderer(config_of());
  std::vector<uint16_t> pixels(renderer.strip_pixels()), depths = pixels;
  CHECK(!renderer.draw(room.ball.mesh(), {})); // before begin()
  renderer.begin(room.scene.camera);
  CHECK(!renderer.render(renderer.strips(), pixels, depths));
  CHECK(!renderer.render(0, std::span(pixels).first(pixels.size() - 1), depths));
  CHECK(!renderer.render(0, pixels, std::span(depths).first(depths.size() - 1)));
  CHECK(renderer.render(0, pixels, depths));
  for (const size_t strip : {renderer.strips(), size_t(1000000000), ~size_t(0)}) {
    CHECK(renderer.first_line(strip) == 0);
    CHECK(renderer.lines(strip) == 0);
  }
  CHECK(renderer.lines(renderer.strips() - 1) == 60 - 3 * 16);
  CHECK(Renderer({.strip_height = -4}).lines(0) == 0);

  // cameras
  std::vector<Camera> cameras(11, room.scene.camera);
  cameras[0].nearest = 0;
  cameras[1].nearest = -1;
  cameras[2].furthest = cameras[2].nearest;
  cameras[3].furthest = cameras[3].nearest * 20000;
  cameras[4].field_of_view = 0;
  cameras[5].field_of_view = 3.2f;
  cameras[6].field_of_view = kNan;
  cameras[7].nearest = kNan;
  cameras[8].furthest = kInfinity;
  cameras[9] = Camera::looking(V(1, 2, 3), V(1, 2, 3)); // which way?
  cameras[10].frame.origin.y(kNan);
  for (const auto &camera : cameras) {
    CHECK(!camera.is_valid());
    Scene scene = room.scene;
    scene.camera = camera;
    CHECK(draw(scene).counts.triangles_drawn == 0);
  }
  // a triangle with a vertex that there is not
  for (const uint16_t which : {uint16_t(24), uint16_t(25), uint16_t(65535)}) {
    Shape shape = espp::render3d::make_box(V(1, 1, 1));
    shape.triangles[7] = which;
    CHECK(draw({.camera = camera_at(V(3, 3, 3)), .things = {{.mesh = shape.mesh()}}})
              .counts.triangles == 11);
    shape.triangles[7] = 0;
    shape.triangles[8] = which;
    CHECK(draw({.camera = camera_at(V(3, 3, 3)), .things = {{.mesh = shape.mesh()}}})
              .counts.triangles == 11);
  }
  // no texture, one that is too large, and fewer colors than vertices: as if there were none
  {
    const Shape box = espp::render3d::make_box(V(1, 1, 1));
    const std::vector<uint16_t> texels(512), few(box.vertices.size() - 1, 0x1234);
    const Texture none{}, large{.texels = texels.data(), .log2_width = 9, .log2_height = 0};
    // indices with too few colors, of an odd size, or without any
    const std::vector<uint8_t> indices(256);
    const auto with = [&](uint8_t bits, size_t colors, const uint8_t *from) {
      return Texture{.log2_width = 4,
                     .log2_height = 4,
                     .indices = from,
                     .bits = bits,
                     .palette = {.colors = std::span(texels).first(colors)}};
    };
    const std::array bad{with(8, 255, indices.data()),  with(4, 15, indices.data()),
                         with(5, 512, indices.data()),  with(0, 512, indices.data()),
                         with(16, 512, indices.data()), with(8, 256, nullptr)};
    CHECK(with(8, 256, indices.data()).is_valid());
    CHECK(with(4, 16, indices.data()).is_valid());
    Scene scene{.camera = camera_at(V(3, 3, 3)),
                .things = {{.mesh = box.mesh(), .material = {.color = 0x4321}}}};
    const auto plain = draw(scene);
    for (const Texture *texture : {&none, &large}) {
      scene.things[0].material.texture = texture;
      CHECK(differing(draw(scene), plain) == 0);
    }
    for (const Texture &texture : bad) {
      CHECK(!texture.is_valid());
      scene.things[0].material.texture = &texture;
      CHECK(differing(draw(scene), plain) == 0);
    }
    // its own pixels count, if there are both
    Texture both = with(8, 256, indices.data());
    both.palette = {};
    CHECK(!both.is_valid());
    both.texels = texels.data();
    CHECK(both.is_valid());
    scene.things[0].material.texture = &both;
    CHECK(draw(scene).at(40, 30) == 0);
    scene.things[0].material.texture = nullptr;
    scene.things[0].mesh.colors = few;
    CHECK(differing(draw(scene), plain) == 0);
    // and light from all round is from none to all of it
    scene.things[0].mesh.colors = {};
    for (const auto &[ambient, same] : {std::pair{-3.0f, 0.0f}, std::pair{7.0f, 1.0f}}) {
      scene.light.ambient = same;
      const auto expected = draw(scene);
      scene.light.ambient = ambient;
      CHECK(differing(draw(scene), expected) == 0);
    }
  }
  // numbers that are none, or endless, or huge, anywhere
  Random random(5);
  int drawn = 0;
  for (int n = 0; n < 1500; n++) {
    Shape shape = espp::render3d::make_box(V(1, 1, 1));
    Scene scene = room.scene;
    scene.things.resize(2);
    const float bad =
        std::array{kNan, kInfinity, -kInfinity, 1e38f, -1e30f, 1e12f}[random.below(6)];
    const size_t axis = random.below(3);
    switch (random.below(8)) {
    case 0:
      shape.vertices[random.below(24)].position[axis] = bad;
      break;
    case 1:
      shape.vertices[random.below(24)].normal[axis] = bad;
      break;
    case 2:
      shape.vertices[random.below(24)].u = bad;
      shape.vertices[random.below(24)].v = bad;
      break;
    case 3:
      scene.things[1].frame.origin[axis] = bad;
      break;
    case 4:
      scene.things[1].frame.axes[random.below(3)][axis] = bad;
      break;
    case 5:
      scene.camera.frame.origin[axis] = bad;
      break;
    case 6:
      (random.below(2) ? scene.light.direction[axis] : scene.light.ambient) = bad;
      break;
    default:
      shape.triangles[random.below(36)] = static_cast<uint16_t>(24 + random.below(65000));
    }
    scene.things[1].mesh = shape.mesh();
    if (random.below(2)) // whatever is known of its size
      scene.things[1].mesh.radius = 3;
    scene.things[1].material.texture = random.below(2) ? &room.texture : nullptr;
    drawn += draw(scene).counts.triangles_drawn > 0;
  }
  CHECK(drawn > 500);
}

TEST_CASE("shapes are closed, and their surfaces face out") {
  const auto closed = [](const Shape &shape) {
    // each edge once in either direction, by where its ends are
    const auto key = [&](uint16_t i) {
      const V &p = shape.vertices[i].position;
      return std::array{std::lround(p.x() * 1e4f), std::lround(p.y() * 1e4f),
                        std::lround(p.z() * 1e4f)};
    };
    std::map<std::pair<std::array<long, 3>, std::array<long, 3>>, int> edges;
    for (size_t i = 0; i + 2 < shape.triangles.size(); i += 3) {
      for (size_t k = 0; k < 3; k++)
        edges[{key(shape.triangles[i + k]), key(shape.triangles[i + (k + 1) % 3])}]++;
    }
    return !edges.empty() && std::all_of(edges.begin(), edges.end(), [&](const auto &edge) {
      const auto back = edges.find({edge.first.second, edge.first.first});
      return edge.second == 1 && edge.first.first != edge.first.second && back != edges.end() &&
             back->second == 1;
    });
  };
  const auto faces_out = [](const Shape &shape, const V &middle_from, const V &middle_to) {
    bool good = true;
    for (size_t i = 0; i + 2 < shape.triangles.size(); i += 3) {
      const Vertex &a = shape.vertices[shape.triangles[i]],
                   &b = shape.vertices[shape.triangles[i + 1]],
                   &c = shape.vertices[shape.triangles[i + 2]];
      const V square = (b.position - a.position).cross(c.position - a.position);
      const V at = (a.position + b.position + c.position) * (1 / 3.0f);
      const V way = middle_to - middle_from;
      const float along =
          way.magnitude_squared() > 0
              ? std::clamp((at - middle_from).dot(way) / way.magnitude_squared(), 0.0f, 1.0f)
              : 0;
      good = good && square.dot(at - (middle_from + way * along)) > 0;
      for (const Vertex *v : {&a, &b, &c})
        good = good && std::abs(v->normal.magnitude() - 1) < 1e-5f && square.dot(v->normal) > 0;
    }
    return good;
  };
  const V center(0.3f, -2, 1);
  const Shape box = espp::render3d::make_box(V(1, 2, 0.5f), center);
  CHECK(box.triangles.size() == 36);
  CHECK(closed(box));
  CHECK(faces_out(box, center, center));
  for (int around = 3; around <= 24; around++) {
    CAPTURE(around);
    const Shape ball = espp::render3d::make_ball(0.5f, center, around);
    CHECK(closed(ball));
    CHECK(faces_out(ball, center, center));
    for (const auto &vertex : ball.vertices)
      CHECK(vertex.position.distance(center) == doctest::Approx(0.5));
    const V to(1, 1, -1);
    const Shape bar = espp::render3d::make_capsule(center, to, 0.4f, around);
    CHECK(closed(bar));
    CHECK(faces_out(bar, center, to));
  }
  const Shape floor = espp::render3d::make_floor(2, 3, 1, 4);
  CHECK(floor.triangles.size() == 96);
  CHECK(faces_out(floor, V(0, -1, 0), V(0, -1, 0)));

  // and as large as what collides
  using espp::collision::Box3;
  using espp::collision::Capsule3;
  using espp::collision::Hull3;
  const auto size = [](const Shape &shape) {
    const Mesh mesh = shape.mesh();
    V low = mesh.vertices[0].position, high = low;
    for (const auto &vertex : mesh.vertices) {
      CHECK(vertex.position.distance(mesh.center) <= mesh.radius * 1.00001f);
      for (size_t i = 0; i < 3; i++) {
        low[i] = std::min(low[i], vertex.position[i]);
        high[i] = std::max(high[i], vertex.position[i]);
      }
    }
    return high - low;
  };
  const V of_box = size(espp::render3d::make_shape(
      Box3<float>{.half = V(1, 2, 3), .center = center, .radius = 0.5f}));
  CHECK(of_box.x() == doctest::Approx(3));
  CHECK(of_box.y() == doctest::Approx(5));
  CHECK(of_box.z() == doctest::Approx(7));
  const V of_ball = size(
      espp::render3d::make_shape(espp::collision::Ball3<float>{.center = center, .radius = 2}));
  CHECK(of_ball.y() == doctest::Approx(4));
  const V of_bar = size(espp::render3d::make_shape(
      Capsule3<float>{.from = V(0, 0, 0), .to = V(0, 3, 0), .radius = 0.5f}));
  CHECK(of_bar.y() == doctest::Approx(4));
}

TEST_CASE("the camera") {
  const Camera camera = Camera::looking(V(1, 2, 3), V(1, 2, 0));
  CHECK(camera.is_valid());
  CHECK(camera.frame.axes[0].distance(V(1, 0, 0)) < 1e-6f);  // right
  CHECK(camera.frame.axes[1].distance(V(0, -1, 0)) < 1e-6f); // down
  CHECK(camera.frame.axes[2].distance(V(0, 0, -1)) < 1e-6f); // ahead
  // straight up or down any way round will do
  for (const V &at : {V(0, 9, 0), V(0, -9, 0)}) {
    const auto [right, down, ahead] = Camera::looking(V(0, 0, 0), at).frame.axes;
    CHECK(right.magnitude() == doctest::Approx(1));
    CHECK(std::abs(right.dot(ahead)) < 1e-6f);
    CHECK(right.cross(down).distance(ahead) < 1e-6f);
  }
}
