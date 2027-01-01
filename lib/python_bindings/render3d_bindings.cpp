// Hand-written pybind11 bindings for the components that draw in 3D: `render3d`, `gltf` and `png`.
// Kept out of the generated pybind_espp.cpp because their C++ API looks at what the caller owns
// (std::span), which in python has to be copied or kept alive.
//
// Exposes
//   espp.render3d: Renderer, Blend, Camera, Lamp, Mesh, Texture, Counts, rgb565(), and
//                  make_box(), make_ball(), make_capsule(), make_floor(), make_shape()
//   espp.gltf:     Model, Part, Counts, load(), load_file()
//   espp.png:      Info, info(), decode(), decode_indices()
//
// Points are (x, y, z) tuples, and frames are espp.collision.Frame3f: what is drawn at one collides
// there as well. Pictures are bytes. What cannot be read raises, as there is no Result to look at.

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <span>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

#include <pybind11/functional.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/stl/filesystem.h> // std::filesystem::path <-> str / os.PathLike
#include <pybind11/typing.h>

#include "format.hpp"

#include "gltf.hpp"
#include "png.hpp"
#include "render3d.hpp"
#include "render3d_shapes.hpp"

#include "kept.h"
#include "pixel_data.h"

namespace py = pybind11;
namespace collision = espp::collision;
namespace gltf = espp::gltf;
namespace png = espp::png;
namespace render3d = espp::render3d;

// Not in an anonymous namespace: to pybind11 those of all modules are the same one, so another
// module with a Mesh of its own could not be imported along with this.
namespace espp::python {
/// A texture with its own pixels, or with indices and a palette.
struct Texture {
  std::vector<uint16_t> texels{};
  py_detail::Indexed indexed{};
  render3d::Texture look{};
};
/// A mesh with its own vertices.
struct Mesh {
  Mesh(std::vector<render3d::Vertex> vertices, std::vector<uint32_t> triangles,
       std::vector<uint16_t> colors)
      : vertices(std::move(vertices))
      , triangles(std::move(triangles))
      , colors(std::move(colors))
      , look(render3d::Mesh::of(this->vertices, this->triangles, this->colors)) {}
  Mesh(const Mesh &) = delete;
  Mesh &operator=(const Mesh &) = delete;

  const std::vector<render3d::Vertex> vertices;
  const std::vector<uint32_t> triangles;
  const std::vector<uint16_t> colors;
  const render3d::Mesh look; ///< it looks at those
};
/// A renderer, and what it looks at until the next picture begins.
struct Renderer {
  render3d::Renderer renderer;
  py_detail::Kept kept{};
  std::vector<render3d::Lamp> lamps{};
  /// Strips are made without python's lock, so another thread could begin the next picture
  /// meanwhile: begin() and draw() have to wait for this one. Who has this one must never wait for
  /// python's, or two threads would wait for each other: see to_change().
  std::shared_mutex in_use{};
  explicit Renderer(const render3d::Renderer::Config &config)
      : renderer(config) {}

  /// Keep what is drawn until the next picture begins.
  void keep(const std::shared_ptr<const void> &owner) {
    if (kept.keep(owner))
      renderer.forget();
  }
};
} // namespace espp::python

namespace {
using espp::py_detail::Bytes;
using espp::py_detail::Data;
using espp::py_detail::empty_bytes;
using espp::py_detail::writable;
using espp::python::Mesh;
using espp::python::Renderer;
using espp::python::Texture;
using Vector = render3d::Vector;
using Frame = render3d::Frame;
using Point = std::tuple<float, float, float>;
using Place = std::pair<float, float>;

Vector from(const Point &p) { return Vector(std::get<0>(p), std::get<1>(p), std::get<2>(p)); }
Point to(const Vector &v) { return {v.x(), v.y(), v.z()}; }

render3d::Palette look_of(const espp::py_detail::Indexed::Colors &palette) {
  return {.colors = palette.colors, .opacity = palette.opacity};
}
/// The same with other colors.
std::shared_ptr<Texture> with_palette(const std::shared_ptr<Texture> &texture,
                                      const py::buffer &palette) {
  if (texture->indexed.palette == nullptr)
    throw std::invalid_argument("it is a texture without a palette");
  const Data data(palette);
  auto other = std::make_shared<Texture>(*texture);
  other->indexed.palette = espp::py_detail::palette_from(data.view(), other->look.bits);
  other->look.palette = look_of(*other->indexed.palette);
  return other;
}
std::shared_ptr<Texture> make_texture(int width, int height, Bytes pixels, bool holes,
                                      const std::optional<Data> &palette, int bits) {
  const auto log2_of = [](int size) {
    int log2 = 0;
    while (log2 <= 8 && 1 << log2 != size)
      log2++;
    if (log2 > 8)
      throw std::invalid_argument(
          fmt::format("a texture has a power of two pixels each way, up to 256, and not {}", size));
    return static_cast<uint8_t>(log2);
  };
  auto texture = std::make_shared<Texture>();
  texture->look.log2_width = log2_of(width);
  texture->look.log2_height = log2_of(height);
  if (palette) {
    texture->indexed =
        espp::py_detail::indexed_from(width, height, pixels, palette->view(), bits, holes);
    texture->look.indices = texture->indexed.indices->data();
    texture->look.bits = static_cast<uint8_t>(bits);
    texture->look.palette = look_of(*texture->indexed.palette);
    return texture;
  }
  espp::py_detail::check_no_indices(bits);
  const size_t count = static_cast<size_t>(width) * static_cast<size_t>(height);
  if (pixels.size() != 4 * count)
    throw std::invalid_argument(
        fmt::format("{} x {} pixels are {} bytes, four for each, and not {}", width, height,
                    4 * count, pixels.size()));
  auto made = espp::py_detail::from_rgba(pixels, holes);
  texture->texels = std::move(made.colors);
  texture->look.transparent = made.transparent;
  texture->look.texels = texture->texels.data();
  return texture;
}

std::shared_ptr<Mesh> make_mesh(const std::vector<Point> &vertices,
                                const std::vector<uint32_t> &triangles,
                                const std::optional<std::vector<Point>> &normals,
                                const std::optional<std::vector<Place>> &places,
                                const std::optional<std::vector<uint16_t>> &colors) {
  const auto check = [&](const auto &values, const char *what) {
    if (values && values->size() != vertices.size())
      throw std::invalid_argument(
          fmt::format("there are {} {} for {} vertices", values->size(), what, vertices.size()));
  };
  check(normals, "normals");
  check(places, "places on the texture");
  check(colors, "colors");
  if (vertices.size() > render3d::kMostVertices)
    throw std::invalid_argument(
        fmt::format("a mesh has up to {} vertices", render3d::kMostVertices));
  if (triangles.size() % 3 != 0)
    throw std::invalid_argument("each triangle has three corners");
  if (std::any_of(triangles.begin(), triangles.end(),
                  [&](uint32_t i) { return i >= vertices.size(); }))
    throw std::invalid_argument("a triangle has a corner that is no vertex");
  std::vector<render3d::Vertex> made(vertices.size());
  for (size_t i = 0; i < vertices.size(); i++) {
    render3d::Vertex &vertex = made[i];
    vertex.position = from(vertices[i]);
    if (normals)
      vertex.normal = from((*normals)[i]);
    if (places)
      std::tie(vertex.u, vertex.v) = (*places)[i];
  }
  return std::make_shared<Mesh>(std::move(made), triangles,
                                colors.value_or(std::vector<uint16_t>{}));
}
std::shared_ptr<Mesh> mesh_of(render3d::Shape shape) {
  return std::make_shared<Mesh>(
      std::move(shape.vertices),
      std::vector<uint32_t>(shape.triangles.begin(), shape.triangles.end()),
      std::vector<uint16_t>{});
}

/// Something of each vertex.
template <typename T> std::vector<T> values_of(const Mesh &mesh, const auto &what) {
  std::vector<T> values(mesh.vertices.size());
  std::transform(mesh.vertices.begin(), mesh.vertices.end(), values.begin(), what);
  return values;
}

/// Wait until no strips of a renderer are made any more, with python's lock before and after that,
/// but not meanwhile, so that other threads go on.
std::unique_lock<std::shared_mutex> to_change(Renderer &r) {
  std::unique_lock lock(r.in_use, std::try_to_lock);
  while (!lock.owns_lock()) {
    {
      const py::gil_scoped_release release;
      const std::unique_lock wait(r.in_use); // (and let it go before python's lock is taken)
    }
    lock.try_lock();
  }
  return lock;
}

/// The same for only looking at it, for which nobody has to wait who makes a strip.
std::shared_lock<std::shared_mutex> to_look(Renderer &r) {
  std::shared_lock lock(r.in_use, std::defer_lock);
  while (!lock.try_lock()) {
    const py::gil_scoped_release release;
    std::this_thread::yield();
  }
  return lock;
}

/// A strip as a microcontroller has it in its memory: the low byte first.
py::bytes render(Renderer &r, size_t strip) {
  const render3d::Renderer &renderer = r.renderer;
  if (strip >= renderer.strips())
    throw py::index_error(fmt::format("there are {} strips", renderer.strips()));
  const size_t count =
      static_cast<size_t>(renderer.lines(strip)) * static_cast<size_t>(renderer.config().width);
  auto bytes = empty_bytes(2 * count);
  uint8_t *const to = writable(bytes);
  {
    const py::gil_scoped_release release;
    std::vector<uint16_t> pixels(count), depths(count);
    {
      const std::shared_lock lock(r.in_use);
      r.kept.shown();
      renderer.render(strip, pixels, depths);
    }
    for (size_t i = 0; i < count; i++) {
      to[2 * i] = static_cast<uint8_t>(pixels[i] & 0xff);
      to[2 * i + 1] = static_cast<uint8_t>(pixels[i] >> 8);
    }
  }
  return bytes;
}

/// How many threads it takes to make a picture.
size_t threads_for(const render3d::Renderer &renderer, int wanted) {
  if (wanted < 0)
    throw std::invalid_argument("there cannot be fewer than no threads");
  auto threads = static_cast<size_t>(wanted);
  if (threads == 0) {
    // (it takes about 0.02 ms to start one, in which another makes some 10000 pixels)
    constexpr size_t kWorthIt = 40000;
    const auto &config = renderer.config();
    const size_t pixels = static_cast<size_t>(config.width) * static_cast<size_t>(config.height);
    threads = std::min<size_t>(std::thread::hardware_concurrency(), 1 + pixels / kWorthIt);
  }
  return std::clamp<size_t>(threads, 1, renderer.strips());
}
/// All of it, with a byte for each color.
py::bytes picture_of(Renderer &r, int wanted_threads) {
  const render3d::Renderer &renderer = r.renderer;
  const auto &config = renderer.config();
  const size_t threads = threads_for(renderer, wanted_threads), size = renderer.strip_pixels(),
               width = static_cast<size_t>(config.width);
  auto bytes = empty_bytes(3 * width * static_cast<size_t>(config.height));
  uint8_t *const to = writable(bytes);
  {
    const py::gil_scoped_release release;
    std::vector<uint16_t> buffers(2 * threads * size); // (a thread must not run out of memory)
    std::atomic<size_t> next{0};
    const auto work = [&](size_t which) {
      const auto pixels = std::span(buffers).subspan(2 * which * size, size),
                 depths = std::span(buffers).subspan((2 * which + 1) * size, size);
      for (size_t strip = next++; strip < renderer.strips(); strip = next++) {
        if (!config.background) // what is in there from the strip before would be seen
          std::fill(pixels.begin(), pixels.end(), uint16_t(0));
        renderer.render(strip, pixels, depths);
        const size_t count = static_cast<size_t>(renderer.lines(strip)) * width;
        uint8_t *at = to + 3 * static_cast<size_t>(renderer.first_line(strip)) * width;
        for (size_t i = 0; i < count; i++, at += 3) {
          const auto pixel = static_cast<uint16_t>(
              config.swap_bytes ? (pixels[i] << 8 | pixels[i] >> 8) & 0xffff : pixels[i]);
          espp::py_detail::to_rgb(pixel, at);
        }
      }
    };
    std::vector<std::thread> others;
    others.reserve(threads - 1);
    const std::shared_lock lock(r.in_use);
    r.kept.shown();
    try {
      while (others.size() + 1 < threads)
        others.emplace_back(work, others.size() + 1);
    } catch (...) {
      // there can be no more, so those that there are do it all
    }
    work(0);
    for (std::thread &other : others)
      other.join();
  }
  return bytes;
}

void bind_blend(py::module &m) {
  using render3d::Blend;
  py::enum_<Blend>(m, "Blend", "How a thing goes over what is behind it.")
      .value("Cover", Blend::Cover, "It hides it")
      .value(
          "Mix", Blend::Mix,
          "It lets some of it be seen, by its opacity: for glass, water or smoke. With a palette "
          "each color can be more or less opaque as well")
      .value("Add", Blend::Add,
             "Its color is added to it, so that it gets brighter: for fire, a beam or a glow");
}

void bind_render3d(py::module &m) {
  using render3d::Blend;
  m.def("rgb565", &render3d::rgb565, py::arg("red"), py::arg("green"), py::arg("blue"),
        "A color as displays take it: 5 bits of red, 6 of green and 5 of blue. Each is 0 to 255.");

  using render3d::Lamp;
  py::class_<Lamp>(m, "Lamp",
                   "A light at a place, such as a lamp or a fire: all round it, and less the "
                   "further away something is.")
      .def(py::init([](const Point &position, float reach, uint16_t color, float brightness) {
             if (!(reach > 0) || !(brightness >= 0))
               throw std::invalid_argument(
                   "a lamp reaches further than 0, and is no less bright than that");
             return Lamp{.position = from(position),
                         .reach = reach,
                         .color = color,
                         .brightness = brightness};
           }),
           py::arg("position"), py::kw_only(), py::arg("reach") = 3.0f,
           py::arg("color") = uint16_t(0xffff), py::arg("brightness") = 1.0f,
           "reach: from there on there is nothing of it. color: as rgb565() makes it. brightness: "
           "next to it, 1 as the light, or more. What is near one has to be of triangles that are "
           "not much larger than it reaches, as it is worked out at their corners.")
      .def_property_readonly("position", [](const Lamp &lamp) { return to(lamp.position); })
      .def_readonly("reach", &Lamp::reach)
      .def_readonly("color", &Lamp::color)
      .def_readonly("brightness", &Lamp::brightness)
      .def("__repr__", [](const Lamp &lamp) {
        return fmt::format("<render3d.Lamp: at ({:g}, {:g}, {:g}), reaches {:g}>",
                           lamp.position.x(), lamp.position.y(), lamp.position.z(), lamp.reach);
      });

  using render3d::Fog;
  py::class_<Fog>(
      m, "Fog",
      "Fog, or haze, dust or deep water: the further away something is, the more it has "
      "its color.")
      .def(py::init([](float start, float end, uint16_t color, bool background) {
             if (!(start < end))
               throw std::invalid_argument("fog ends further away than it begins");
             return Fog{.color = color, .from = start, .to = end, .background = background};
           }),
           py::arg("start") = 5.0f, py::arg("end") = 30.0f, py::kw_only(),
           py::arg("color") = Fog{}.color, py::arg("background") = true,
           "start: how far ahead it begins. end: from there on there is nothing else to be seen. "
           "color: as rgb565() makes it. background: whether it is all that there is to be seen "
           "where nothing was drawn.")
      .def_readonly("start", &Fog::from)
      .def_readonly("end", &Fog::to)
      .def_readonly("color", &Fog::color)
      .def_readonly("background", &Fog::background)
      .def("__repr__", [](const Fog &fog) {
        return fmt::format("<render3d.Fog: from {:g} to {:g}>", fog.from, fog.to);
      });

  using render3d::Sprite;
  using Part = std::tuple<float, float, float, float>;
  py::class_<Sprite>(
      m, "Sprite",
      "A picture that always faces the camera, such as a spark, a puff of smoke or a "
      "tree.")
      .def(py::init([](const Point &position, float width, float height, float turn,
                       const Point &along, uint16_t color, float opacity, const Part &part) {
             if (!(width > 0) || !(height > 0))
               throw std::invalid_argument("a sprite is larger than 0");
             const auto &[u, v, part_width, part_height] = part;
             return Sprite{.position = from(position),
                           .width = width,
                           .height = height,
                           .turn = turn,
                           .along = from(along),
                           .color = color,
                           .opacity = opacity,
                           .part = {.u = u, .v = v, .width = part_width, .height = part_height}};
           }),
           py::arg("position"), py::kw_only(), py::arg("width") = 1.0f, py::arg("height") = 1.0f,
           py::arg("turn") = 0.0f, py::arg("along") = Point{}, py::arg("color") = uint16_t(0xffff),
           py::arg("opacity") = 1.0f, py::arg("part") = Part{0, 0, 1, 1},
           "position: its middle. turn: in the picture, counter-clockwise, rad. along: which way "
           "its top is, and then it only turns round that to face the camera: up for a tree, or "
           "the way that a spark flies. color: with a texture its colors are times this one. "
           "opacity: where it is drawn with a blend. part: of the texture, as (left, top, width, "
           "height), 0 to 1 each. With a width or a height of less than 0 it is the other way "
           "round.")
      .def_property_readonly("position", [](const Sprite &sprite) { return to(sprite.position); })
      .def_readonly("width", &Sprite::width)
      .def_readonly("height", &Sprite::height)
      .def_readonly("turn", &Sprite::turn)
      .def_property_readonly("along", [](const Sprite &sprite) { return to(sprite.along); })
      .def_readonly("color", &Sprite::color)
      .def_readonly("opacity", &Sprite::opacity)
      .def_property_readonly("part",
                             [](const Sprite &sprite) {
                               const auto &[u, v, width, height] = sprite.part;
                               return Part{u, v, width, height};
                             })
      .def("__repr__", [](const Sprite &sprite) {
        return fmt::format("<render3d.Sprite: {:g} x {:g} at ({:g}, {:g}, {:g})>", sprite.width,
                           sprite.height, sprite.position.x(), sprite.position.y(),
                           sprite.position.z());
      });

  py::class_<Texture, std::shared_ptr<Texture>>(
      m, "Texture",
      "A picture to put on a mesh: a power of two pixels each way, up to 256, and it repeats.")
      .def(py::init([](int width, int height, const py::buffer &pixels, bool holes,
                       const std::optional<py::buffer> &palette, int bits) {
             const Data data(pixels);
             const auto colors = palette ? std::optional<Data>(*palette) : std::nullopt;
             return make_texture(width, height, data.view(), holes, colors, bits);
           }),
           py::arg("width"), py::arg("height"), py::arg("pixels"), py::kw_only(),
           py::arg("holes") = false, py::arg("palette") = py::none(), py::arg("bits") = 8,
           "pixels: red, green, blue and how opaque, a byte each, row by row, as png.decode() "
           "gives them. holes: leave out those that are less than half opaque. palette: up to 256 "
           "colors, four such bytes for each, of which those are always left out, but with "
           "Blend.Mix and Blend.Add each can be more or less opaque; those that there are not are "
           "black. Then pixels are the numbers of them, a byte each, or with bits=4 and up to 16 "
           "colors two in a byte, the left one in its upper half, and without a gap between the "
           "rows.")
      .def("with_palette", &with_palette, py::arg("palette"),
           "The same texture with other colors. It takes no pixels of its own.")
      .def_property_readonly("width", [](const Texture &t) { return t.look.width(); })
      .def_property_readonly("height", [](const Texture &t) { return t.look.height(); })
      .def("__repr__", [](const Texture &t) {
        return fmt::format("<render3d.Texture: {} x {}>", t.look.width(), t.look.height());
      });

  py::class_<Mesh, std::shared_ptr<Mesh>>(
      m, "Mesh", "The surface of a thing: triangles, counter-clockwise when seen from outside.")
      .def(py::init(&make_mesh), py::arg("vertices"), py::arg("triangles"), py::kw_only(),
           py::arg("normals") = py::none(), py::arg("places") = py::none(),
           py::arg("colors") = py::none(),
           "vertices: up to 16777216 points, and 65536 if it is to be drawn on a microcontroller "
           "as well. triangles: the numbers of three of them for each. For "
           "each vertex there can be its normal, a unit vector, its place on a texture, 0 to 1 "
           "each way, "
           "and its color, as rgb565() makes it. Without normals the light does not reach it, so "
           "draw it with lit=False.")
      .def_property_readonly(
          "vertices",
          [](const Mesh &mesh) {
            return values_of<Point>(mesh, [](const auto &v) { return to(v.position); });
          },
          "Where its vertices are (a copy)")
      .def_property_readonly(
          "triangles", [](const Mesh &mesh) { return mesh.triangles; },
          "Three vertices for each (a copy)")
      .def_property_readonly(
          "normals",
          [](const Mesh &mesh) {
            return values_of<Point>(mesh, [](const auto &v) { return to(v.normal); });
          },
          "The normal of each vertex (a copy)")
      .def_property_readonly(
          "places",
          [](const Mesh &mesh) {
            return values_of<Place>(mesh, [](const auto &v) { return Place(v.u, v.v); });
          },
          "The place of each vertex on a texture (a copy)")
      .def_property_readonly(
          "colors",
          [](const Mesh &mesh) {
            return mesh.colors.empty() ? std::nullopt : std::optional(mesh.colors);
          },
          "The color of each vertex (a copy), or None")
      .def_property_readonly(
          "center", [](const Mesh &mesh) { return to(mesh.look.center); },
          "The middle of a sphere round it")
      .def_property_readonly(
          "radius", [](const Mesh &mesh) { return mesh.look.radius; }, "And how large that is")
      .def("__repr__", [](const Mesh &mesh) {
        return fmt::format("<render3d.Mesh: {} vertices, {} triangles>", mesh.vertices.size(),
                           mesh.triangles.size() / 3);
      });

  m.def(
      "make_box",
      [](const Point &half, const Point &center, float repeat) {
        return mesh_of(render3d::make_box(from(half), from(center), repeat));
      },
      py::arg("half"), py::kw_only(), py::arg("center") = Point{}, py::arg("repeat") = 1.0f,
      "A box. half: half its size along each axis. repeat: how often a texture is on each side.");
  m.def(
      "make_ball",
      [](float radius, const Point &center, int around) {
        return mesh_of(render3d::make_ball(radius, from(center), around));
      },
      py::arg("radius"), py::kw_only(), py::arg("center") = Point{}, py::arg("around") = 16,
      "A ball. around: how many corners it has round its middle, 3 to 64.");
  m.def(
      "make_capsule",
      [](const Point &start, const Point &end, float radius, int around) {
        return mesh_of(render3d::make_capsule(from(start), from(end), radius, around));
      },
      py::arg("start"), py::arg("end"), py::arg("radius"), py::kw_only(), py::arg("around") = 12,
      "A bar with round ends. around: how many corners it has round it, 3 to 64.");
  m.def(
      "make_floor",
      [](float half_x, float half_z, float repeat, int pieces) {
        return mesh_of(render3d::make_floor(half_x, half_z, repeat, pieces));
      },
      py::arg("half_x"), py::arg("half_z"), py::kw_only(), py::arg("repeat") = 1.0f,
      py::arg("pieces") = 1,
      "A flat floor, seen from above. pieces: how many squares it is made of to a side, 1 to 64.");
  using Solid = std::variant<const collision::Box3<float> *, const collision::Ball3<float> *,
                             const collision::Capsule3<float> *>;
  m.def(
      "make_shape",
      [](const Solid &shape) {
        return std::visit([](const auto *one) { return mesh_of(render3d::make_shape(*one)); },
                          shape);
      },
      py::arg("shape").none(false),
      "What a shape of espp.collision looks like: a box, a ball or a capsule.");

  py::class_<render3d::Camera> camera(m, "Camera", "Where the scene is seen from.");
  camera
      .def(
          py::init([](const Point &eye, const Point &at, const Point &up, float field_of_view,
                      float nearest, float furthest) {
            render3d::Camera made = render3d::Camera::looking(from(eye), from(at), from(up));
            made.field_of_view = field_of_view;
            made.nearest = nearest;
            made.furthest = furthest;
            if (!made.is_valid())
              throw std::invalid_argument("nothing can be seen with this camera");
            return made;
          }),
          py::arg("eye"), py::arg("at"), py::kw_only(), py::arg("up") = Point{0.0f, 1.0f, 0.0f},
          py::arg("field_of_view") = 1.0f, py::arg("nearest") = 0.1f, py::arg("furthest") = 1000.0f,
          "eye: where it is. at: what is in the middle of the picture. field_of_view: from its top "
          "to its bottom, rad. nearest, furthest: nothing nearer or further away is drawn. The "
          "furthest is up to 16384 times as far as the nearest.")
      .def_readonly("frame", &render3d::Camera::frame, "x is to the right in the picture, y down")
      .def_readonly("field_of_view", &render3d::Camera::field_of_view)
      .def_readonly("nearest", &render3d::Camera::nearest)
      .def_readonly("furthest", &render3d::Camera::furthest);

  using Counts = render3d::Renderer::Counts;
  py::class_<Counts>(m, "Counts", "What there was to do for a picture.")
      .def_readonly("meshes", &Counts::meshes, "The calls of draw()")
      .def_readonly("meshes_drawn", &Counts::meshes_drawn, "Those that are at least partly in view")
      .def_readonly("triangles", &Counts::triangles, "How many triangles those have")
      .def_readonly("triangles_drawn", &Counts::triangles_drawn, "Those that face the camera")
      .def_readonly("vertices", &Counts::vertices, "How many vertices they took")
      .def_readonly("left_out", &Counts::left_out, "What there was no room for");

  py::class_<Renderer>(m, "Renderer",
                       "Draws meshes with the code that runs on a microcontroller: begin() a "
                       "picture, draw() what is in it, and get the picture() or one strip after "
                       "another. What there is no room for is left out: see counts.")
      .def(py::init([](int width, int height, int strip_height, size_t max_vertices,
                       size_t max_triangles, size_t max_meshes, std::optional<uint16_t> background,
                       bool swap_bytes) {
             auto made = std::make_unique<Renderer>(
                 render3d::Renderer::Config{.width = width,
                                            .height = height,
                                            .strip_height = strip_height,
                                            .max_vertices = max_vertices,
                                            .max_triangles = max_triangles,
                                            .max_meshes = max_meshes,
                                            .background = background,
                                            .swap_bytes = swap_bytes});
             if (!made->renderer.is_valid())
               throw std::invalid_argument(
                   "the sizes make no sense: 1 to 2048 pixels each way, in up to 250 strips, "
                   "with 3 to 16777216 vertices, and 1 to as many triangles and meshes");
             return made;
           }),
           py::arg("width") = 320, py::arg("height") = 240, py::kw_only(),
           py::arg("strip_height") = 40, py::arg("max_vertices") = 2048,
           py::arg("max_triangles") = 2048, py::arg("max_meshes") = 128,
           py::arg("background") = std::optional<uint16_t>(uint16_t(0)),
           py::arg("swap_bytes") = false,
           "background: the color where there is nothing, or None, which is black here. "
           "swap_bytes: whether render() "
           "gives the high byte of a pixel first, as most displays want it.")
      .def(
          "begin",
          [](Renderer &r, const render3d::Camera &camera, const Point &light, float ambient,
             uint16_t light_color, uint16_t ambient_color, std::vector<render3d::Lamp> lamps,
             const std::optional<Fog> &fog) {
            const auto lock = to_change(r);
            r.lamps = std::move(lamps);
            r.renderer.begin(camera,
                             {.direction = from(light),
                              .ambient = ambient,
                              .color = light_color,
                              .ambient_color = ambient_color},
                             r.lamps, fog);
            r.kept.begin();
          },
          py::arg("camera").none(false), py::kw_only(), py::arg("light") = Point{0.4f, 0.8f, 0.45f},
          py::arg("ambient") = 0.35f, py::arg("light_color") = uint16_t(0xffff),
          py::arg("ambient_color") = uint16_t(0xffff),
          py::arg("lamps") = std::vector<render3d::Lamp>{}, py::arg("fog") = py::none(),
          "Begin a new picture. light: toward the light. ambient: how bright what it does not "
          "reach is, 0 to 1. light_color, ambient_color: of both, as rgb565() makes them. lamps: "
          "any number of Lamp, of which the first eight that reach a mesh count for it. fog: a "
          "Fog, or None.")
      .def(
          "draw",
          [](Renderer &r, const std::shared_ptr<Mesh> &mesh, const std::optional<Frame> &frame,
             const std::shared_ptr<Texture> &texture, uint16_t color, bool lit, bool two_sided,
             Blend blend, float opacity) {
            const auto lock = to_change(r);
            r.keep(mesh);
            r.keep(texture); // (it is looked at when the strips are made as well)
            return r.renderer.draw(mesh->look, frame.value_or(Frame{}),
                                   {.texture = texture != nullptr ? &texture->look : nullptr,
                                    .color = color,
                                    .lit = lit,
                                    .two_sided = two_sided,
                                    .blend = blend,
                                    .opacity = opacity});
          },
          py::arg("mesh").none(false), py::arg("frame") = py::none(), py::kw_only(),
          py::arg("texture") = py::none(), py::arg("color") = 0xffff, py::arg("lit") = true,
          py::arg("two_sided") = false, py::arg("blend") = Blend::Cover, py::arg("opacity") = 1.0f,
          "Put a thing into the picture. color: of all of it, if it has no texture and no colors "
          "of its own. blend: whether it can be seen through, and opacity how much of its color "
          "there is then, 0 to 1. Such things are drawn after all others, the furthest first. "
          "Returns whether any of it is to be seen.")
      .def(
          "draw",
          [](Renderer &r, const std::shared_ptr<gltf::Model> &model,
             const std::optional<Frame> &frame) {
            const auto lock = to_change(r);
            r.keep(model);
            return model->draw(r.renderer, frame.value_or(Frame{}));
          },
          py::arg("model").none(false), py::arg("frame") = py::none(),
          "Put a model into the picture.")
      .def(
          "draw_sprites",
          [](Renderer &r, const std::vector<Sprite> &sprites,
             const std::shared_ptr<Texture> &texture, bool lit, Blend blend, float opacity) {
            const auto lock = to_change(r);
            r.keep(texture);
            return r.renderer.draw_sprites(
                sprites, {.texture = texture != nullptr ? &texture->look : nullptr,
                          .lit = lit,
                          .blend = blend,
                          .opacity = opacity});
          },
          py::arg("sprites"), py::kw_only(), py::arg("texture") = py::none(), py::arg("lit") = true,
          py::arg("blend") = Blend::Cover, py::arg("opacity") = 1.0f,
          "Put pictures that face the camera into it, any number of Sprite, with the same texture. "
          "lit: all light counts, wherever it comes from. With Blend.Mix they go over each other "
          "the furthest first, and over others by how far away they are on average. Returns "
          "whether "
          "any of them is to be seen.")
      .def(
          "draw_shadow",
          [](Renderer &r, const std::shared_ptr<Mesh> &mesh, const std::optional<Frame> &frame,
             const Point &on, const Point &normal, float opacity, uint16_t color, bool two_sided) {
            const auto lock = to_change(r);
            r.keep(mesh);
            return r.renderer.draw_shadow(mesh->look, frame.value_or(Frame{}),
                                          {.on = from(on),
                                           .normal = from(normal),
                                           .opacity = opacity,
                                           .color = color,
                                           .two_sided = two_sided});
          },
          py::arg("mesh").none(false), py::arg("frame") = py::none(), py::kw_only(),
          py::arg("on") = Point{}, py::arg("normal") = Point{0.0f, 1.0f, 0.0f},
          py::arg("opacity") = 0.5f, py::arg("color") = uint16_t(0), py::arg("two_sided") = false,
          "Put the shadow of a thing on something flat, away from the light. on: a place on that. "
          "normal: which way it faces. opacity: how dark the shadow is, 0 to 1. two_sided: for a "
          "thing that has only one side. Returns whether any of it is to be seen.")
      .def(
          "draw_shadow",
          [](Renderer &r, const std::shared_ptr<gltf::Model> &model,
             const std::optional<Frame> &frame, const Point &on, const Point &normal, float opacity,
             uint16_t color) {
            const auto lock = to_change(r);
            r.keep(model);
            return model->draw_shadow(
                r.renderer, frame.value_or(Frame{}),
                {.on = from(on), .normal = from(normal), .opacity = opacity, .color = color});
          },
          py::arg("model").none(false), py::arg("frame") = py::none(), py::kw_only(),
          py::arg("on") = Point{}, py::arg("normal") = Point{0.0f, 1.0f, 0.0f},
          py::arg("opacity") = 0.5f, py::arg("color") = uint16_t(0),
          "Put the shadow of a model on something flat.")
      .def(
          "has_changed",
          [](Renderer &r, size_t strip) {
            const auto lock = to_look(r);
            return r.renderer.has_changed(strip);
          },
          py::arg("strip"),
          "Whether anything in a strip is not as it was when that was rendered the last time, by "
          "render() or by picture(). Keep the meshes, textures and models that you draw again: "
          "once one that was drawn is gone, all strips count as changed when the next new one is "
          "drawn.")
      .def(
          "forget",
          [](Renderer &r) {
            const auto lock = to_change(r);
            r.renderer.forget();
          },
          "Take all strips as changed until they are rendered again.")
      .def_property_readonly("strips", [](const Renderer &r) { return r.renderer.strips(); })
      .def(
          "first_line",
          [](const Renderer &r, size_t strip) { return r.renderer.first_line(strip); },
          py::arg("strip"), "The first line of a strip")
      .def(
          "lines", [](const Renderer &r, size_t strip) { return r.renderer.lines(strip); },
          py::arg("strip"), "How many lines a strip has")
      .def("render", &render, py::arg("strip"),
           "One strip of the picture: two bytes for each pixel, as rgb565() has it. Other threads "
           "of python go on meanwhile, and can each make another strip.")
      .def("picture", &picture_of, py::kw_only(), py::arg("threads") = 0,
           "All of the picture: red, green and blue for each pixel, a byte each. threads: how many "
           "make it, or 0 for as many as it is worth. Other threads of python go on meanwhile.")
      .def_property_readonly(
          "counts", [](const Renderer &r) { return r.renderer.counts(); },
          "What there was to do since begin()")
      .def_property_readonly("width", [](const Renderer &r) { return r.renderer.config().width; })
      .def_property_readonly("height",
                             [](const Renderer &r) { return r.renderer.config().height; });
}

/// How a picture of another kind is decoded in python: its width and height, and its pixels.
using Decoded = py::typing::Optional<py::typing::Tuple<int, int, py::buffer>>;
using DecodePicture = std::function<Decoded(py::bytes)>;
struct Picture {
  int width, height;
  Data pixels;
};
Picture picture_from(const Decoded &decoded) {
  try {
    const auto [width, height, pixels] =
        py::cast<std::tuple<int, int, py::buffer>>(static_cast<const py::object &>(decoded));
    return {width, height, Data(pixels)};
  } catch (const py::cast_error &) {
    throw py::type_error("decode_picture returns a width, a height and the bytes of the pixels, or "
                         "None");
  }
}

gltf::Model::Config config_of(int largest_texture, int texture_bits, float scale, bool to_middle,
                              std::optional<size_t> most_bytes, int largest_picture,
                              const DecodePicture &decode_picture) {
  if (!std::isfinite(scale) || scale == 0)
    throw std::invalid_argument("the scale has to be a number, and not 0");
  if (texture_bits != 16 && texture_bits != 8 && texture_bits != 4)
    throw std::invalid_argument(
        fmt::format("a pixel of a texture has 16 bits, or 8 or 4, and not {}", texture_bits));
  gltf::Model::Config config{.largest_texture = largest_texture,
                             .texture_bits = texture_bits,
                             .scale = scale,
                             .to_middle = to_middle,
                             .largest_picture = largest_picture};
  if (most_bytes)
    config.most_bytes = *most_bytes;
  if (decode_picture) {
    config.decode_picture = [&decode_picture](Bytes file, const auto &size, const auto &row) {
      const Decoded decoded =
          decode_picture(py::bytes(reinterpret_cast<const char *>(file.data()), file.size()));
      if (decoded.is_none())
        return false;
      const auto [width, height, pixels] = picture_from(decoded);
      const Bytes all = pixels.view();
      if (width < 1 || height < 1 ||
          all.size() != 4 * static_cast<size_t>(width) * static_cast<size_t>(height))
        throw std::invalid_argument("a picture is its width, its height, and four bytes for each "
                                    "pixel");
      if (!size(width, height))
        return false;
      const size_t row_size = 4 * static_cast<size_t>(width);
      for (int y = 0; y < height; y++) {
        if (!row(y, all.subspan(static_cast<size_t>(y) * row_size, row_size)))
          return false;
      }
      return true;
    };
  }
  return config;
}
/// Raise what python's open() does of a file that cannot be read.
[[noreturn]] void raise_no_file(const std::filesystem::path &path) {
  py::module_::import("io").attr("open")(path, "rb").attr("close")();
  const auto error = py::make_tuple(ENOENT, "a file that the model refers to cannot be read", path);
  PyErr_SetObject(PyExc_FileNotFoundError, error.ptr());
  throw py::error_already_set();
}
void check(gltf::Result result, const std::string &what) {
  switch (result) {
  case gltf::Result::Good:
    return;
  case gltf::Result::NoFile:
    throw std::invalid_argument(what + ": it refers to another file, so it takes load_file()");
  case gltf::Result::NoMemory:
    PyErr_SetString(PyExc_MemoryError, (what + ": it takes more memory than it may").c_str());
    throw py::error_already_set();
  case gltf::Result::NotGltf:
    throw std::invalid_argument(what + ": this is not glTF 2.0");
  case gltf::Result::Damaged:
    throw std::invalid_argument(what + ": it ends too early, or it contradicts itself");
  case gltf::Result::Unsupported:
    throw std::invalid_argument(what + ": it needs an extension that is not known here");
  case gltf::Result::Empty:
    throw std::invalid_argument(what + ": there is nothing in it that can be drawn");
  }
}

/// The name of a part, whatever bytes the file has there.
py::str name_of(const gltf::Part &part) {
  auto name = py::reinterpret_steal<py::str>(PyUnicode_DecodeUTF8(
      part.name.data(), static_cast<py::ssize_t>(part.name.size()), "replace"));
  if (!name)
    throw py::error_already_set();
  return name;
}

void bind_gltf(py::module &m) {
  using Model = gltf::Model;
  py::class_<gltf::Part>(m, "Part", "A piece of a model that looks the same all over.")
      .def_property_readonly("name", &name_of, "Of the node it is from, or of its mesh")
      .def_property_readonly(
          "triangles", [](const gltf::Part &p) { return p.mesh.triangles.size() / 3; },
          "How many triangles it has")
      .def_property_readonly(
          "vertices", [](const gltf::Part &p) { return p.mesh.vertices.size(); }, "And vertices")
      .def_property_readonly(
          "textured", [](const gltf::Part &p) { return p.material.texture != nullptr; },
          "Whether it has a texture")
      .def_property_readonly(
          "color", [](const gltf::Part &p) { return p.material.color; },
          "The color of it all, as rgb565() makes it, without a texture")
      .def_property_readonly(
          "lit", [](const gltf::Part &p) { return p.material.lit; }, "Whether the light counts")
      .def_property_readonly(
          "two_sided", [](const gltf::Part &p) { return p.material.two_sided; },
          "Whether it is seen from behind as well")
      .def_property_readonly(
          "blend", [](const gltf::Part &p) { return p.material.blend; },
          "Whether it can be seen through: then it is Blend.Mix")
      .def_property_readonly(
          "opacity", [](const gltf::Part &p) { return p.material.opacity; },
          "How much of its color there is then, 0 to 1. Each color of its texture may have less")
      .def("__repr__", [](const gltf::Part &p) {
        return py::str("<gltf.Part: {!r}, {} triangles>")
            .format(name_of(p), p.mesh.triangles.size() / 3);
      });

  py::class_<Model::Counts>(m, "Counts", "What there was in a file.")
      .def_readonly("vertices", &Model::Counts::vertices)
      .def_readonly("triangles", &Model::Counts::triangles)
      .def_readonly("textures", &Model::Counts::textures)
      .def_readonly("bytes", &Model::Counts::bytes, "How much memory it takes on this computer")
      .def_readonly("left_out", &Model::Counts::left_out, "Pieces that cannot be drawn")
      .def_readonly("pictures_left_out", &Model::Counts::pictures_left_out,
                    "Pictures that could not be read");

  py::class_<Model, std::shared_ptr<Model>>(m, "Model",
                                            "A model from a glTF 2.0 file, ready to be drawn by a "
                                            "render3d.Renderer. load() and load_file() make one.")
      .def_property_readonly(
          "parts",
          [](const std::shared_ptr<Model> &model) {
            py::list parts;
            for (const gltf::Part &part : model->parts())
              parts.append(
                  py::cast(&part, py::return_value_policy::reference_internal, py::cast(model)));
            return py::typing::List<gltf::Part>(parts);
          },
          "The pieces of it")
      .def_property_readonly("counts", &Model::counts, "What there was in the file")
      .def_property_readonly(
          "center", [](const Model &model) { return to(model.center()); },
          "The middle of the smallest box round it all")
      .def_property_readonly(
          "half", [](const Model &model) { return to(model.half()); }, "Half the size of that box")
      .def("__repr__", [](const Model &model) {
        return fmt::format("<gltf.Model: {} parts, {} triangles>", model.parts().size(),
                           model.counts().triangles);
      });

  constexpr const char *kLoad =
      "largest_texture: how many pixels a texture has at the most each way: a power of two up to "
      "256, or the next one below. texture_bits: how many each of them may take: 16, or 8 or 4 "
      "with "
      "a palette for each texture, of the 256 or 16 colors that do best for it. scale: how much "
      "larger it is than in the file; below 0 mirrors "
      "it. to_middle: whether to put its middle at its origin. "
      "most_bytes: how much memory it may take. largest_picture: how many pixels a picture in the "
      "file may have each way. decode_picture: for pictures that are not PNG: it is given the "
      "bytes of one, and returns its width, its height and four bytes for each pixel, or None. "
      "Raises "
      "ValueError for what cannot be read, and MemoryError for what is too large.";
  m.def(
      "load",
      [](const py::buffer &data, int largest_texture, int texture_bits, float scale, bool to_middle,
         std::optional<size_t> most_bytes, int largest_picture,
         const DecodePicture &decode_picture) {
        auto model = std::make_shared<Model>();
        check(model->load(Data(data).view(),
                          config_of(largest_texture, texture_bits, scale, to_middle, most_bytes,
                                    largest_picture, decode_picture)),
              "the data");
        return model;
      },
      py::arg("data"), py::kw_only(), py::arg("largest_texture") = 128,
      py::arg("texture_bits") = 16, py::arg("scale") = 1.0f, py::arg("to_middle") = false,
      py::arg("most_bytes") = py::none(), py::arg("largest_picture") = 4096,
      py::arg("decode_picture") = py::none(),
      (std::string("Read the bytes of a file, with all that it needs in it. ") + kLoad).c_str());
  m.def(
      "load_file",
      [](const std::filesystem::path &path, int largest_texture, int texture_bits, float scale,
         bool to_middle, std::optional<size_t> most_bytes, int largest_picture,
         const DecodePicture &decode_picture) {
        auto model = std::make_shared<Model>();
        const auto result = model->load_file(
            path.string(), config_of(largest_texture, texture_bits, scale, to_middle, most_bytes,
                                     largest_picture, decode_picture));
        if (result == gltf::Result::NoFile)
          raise_no_file(path);
        check(result, py::str(py::repr(py::str(py::cast(path)))));
        return model;
      },
      py::arg("path"), py::kw_only(), py::arg("largest_texture") = 128,
      py::arg("texture_bits") = 16, py::arg("scale") = 1.0f, py::arg("to_middle") = false,
      py::arg("most_bytes") = py::none(), py::arg("largest_picture") = 4096,
      py::arg("decode_picture") = py::none(),
      (std::string("Read a .glb or .gltf file, and what it refers to beside it. ") + kLoad +
       " A file that cannot be read raises what open() does.")
          .c_str());
}

/// Raise what a picture that is not Result::Good is.
void check(png::Result result) {
  switch (result) {
  case png::Result::Good:
    return;
  case png::Result::NotPng:
    throw std::invalid_argument("this is no PNG");
  case png::Result::Unsupported:
    throw std::invalid_argument("it is interlaced, or larger than 32767 pixels");
  case png::Result::NoMemory:
    throw std::bad_alloc();
  default:
    throw std::invalid_argument("it is damaged");
  }
}
/// A picture's width and height, the numbers of its colors, and those.
std::optional<std::tuple<int, int, py::bytes, py::bytes>> decode_indices(const py::buffer &data) {
  const Data file(data);
  const auto info = png::info(file.view());
  const auto palette = png::palette(file.view());
  std::string indices;
  const auto result = png::decode_indices(file.view(), [&](int, Bytes row) {
    indices.append(reinterpret_cast<const char *>(row.data()), row.size());
    return true;
  });
  if (!palette) { // (if that is all that it lacks)
    check(png::decode(file.view(), [](int, Bytes) { return true; }));
    return std::nullopt;
  }
  check(result);
  // (a file may say how opaque colors are that there are not, which are black)
  const size_t count = std::max(palette->count, palette->opacities);
  std::vector<uint8_t> colors(4 * count);
  for (size_t i = 0; i < count; i++) {
    espp::py_detail::to_rgb(palette->colors[i], &colors[4 * i]);
    colors[4 * i + 3] = palette->opacity[i];
  }
  return std::make_tuple(info->width, info->height, py::bytes(indices),
                         py::bytes(reinterpret_cast<const char *>(colors.data()), colors.size()));
}

void bind_png(py::module &m) {
  py::class_<png::Info>(m, "Info", "What there is to know of a picture before it is decoded.")
      .def_readonly("width", &png::Info::width, "Pixels")
      .def_readonly("height", &png::Info::height, "Pixels")
      .def_readonly("transparent", &png::Info::transparent, "Whether some pixels may be")
      .def("__repr__", [](const png::Info &info) {
        return fmt::format("<png.Info: {} x {}{}>", info.width, info.height,
                           info.transparent ? ", transparent" : "");
      });
  m.def(
      "info", [](const py::buffer &data) { return png::info(Data(data).view()); }, py::arg("data"),
      "Look at the beginning of a file. None if it is no PNG.");
  m.def(
      "decode",
      [](const py::buffer &data) {
        const Data file(data);
        const auto info = png::info(file.view());
        std::string pixels;
        const auto result = png::decode(file.view(), [&](int, Bytes row) {
          pixels.append(reinterpret_cast<const char *>(row.data()), row.size());
          return true;
        });
        check(result);
        return std::make_tuple(info->width, info->height, py::bytes(pixels));
      },
      py::arg("data"),
      "Decode a picture: its width, its height, and red, green, blue and how opaque it is for each "
      "pixel, a byte each. Raises ValueError for what cannot be read.");
  m.def(
      "decode_indices", &decode_indices, py::arg("data"),
      "Decode a picture that has a palette: its width, its height, the number of the color of each "
      "pixel, a byte each, and the colors, red, green, blue and how opaque, a byte each, as a "
      "display takes them. render2d.Image and render3d.Texture take the last two as pixels and "
      "palette. None if it has no palette. Raises ValueError for what cannot be read.");
}
} // namespace

void py_init_render3d(py::module &m) {
  py::module png_module = m.def_submodule("png", "Reads PNG pictures.");
  bind_png(png_module);
  // (Each of these two names something of the other one in its signatures, so that comes first)
  py::module gltf_module = m.def_submodule("gltf", "Reads 3D models from glTF 2.0 files.");
  py::module render_module =
      m.def_submodule("render3d", "A small 3D renderer that needs no frame buffer.");
  bind_blend(render_module);
  bind_gltf(gltf_module);
  bind_render3d(render_module);
}
