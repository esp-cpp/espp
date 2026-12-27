// Hand-written pybind11 bindings for the components that draw in 3D: `render3d`, `gltf` and `png`.
// Kept out of the generated pybind_espp.cpp because their C++ API looks at what the caller owns
// (std::span), which in python has to be copied or kept alive.
//
// Exposes
//   espp.render3d: Renderer, Camera, Mesh, Texture, Counts, rgb565(), and make_box(), make_ball(),
//                  make_capsule(), make_floor(), make_shape()
//   espp.gltf:     Model, Part, Counts, load(), load_file()
//   espp.png:      Info, info(), decode()
//
// Points are (x, y, z) tuples, and frames are espp.collision.Frame3f: what is drawn at one collides
// there as well. Pictures are bytes. What cannot be read raises, as there is no Result to look at.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

#include <pybind11/functional.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <pybind11/stl/filesystem.h> // std::filesystem::path <-> str / os.PathLike

#include "format.hpp"

#include "gltf.hpp"
#include "png.hpp"
#include "render3d.hpp"
#include "render3d_shapes.hpp"

namespace py = pybind11;
namespace collision = espp::collision;
namespace gltf = espp::gltf;
namespace png = espp::png;
namespace render3d = espp::render3d;

namespace {
using Vector = render3d::Vector;
using Frame = render3d::Frame;
using Point = std::tuple<float, float, float>;
using Bytes = std::span<const uint8_t>;

Vector from(const Point &p) { return Vector(std::get<0>(p), std::get<1>(p), std::get<2>(p)); }
Point to(const Vector &v) { return {v.x(), v.y(), v.z()}; }

/// The bytes are python's, and stay as they are.
Bytes view_of(const py::bytes &data) {
  const std::string_view view(data);
  return Bytes(reinterpret_cast<const uint8_t *>(view.data()), view.size());
}

/// A texture with its own pixels.
struct Texture {
  std::vector<uint16_t> texels{};
  render3d::Texture look{};
};
/// A mesh with its own vertices.
struct Mesh {
  render3d::Shape shape{};
  std::vector<uint16_t> colors{};
  render3d::Mesh mesh() const {
    return render3d::Mesh::of(shape.vertices, shape.triangles, colors);
  }
};
/// A renderer, and what it looks at until the next picture begins.
struct Renderer {
  render3d::Renderer renderer;
  std::vector<std::shared_ptr<const void>> kept{};
  explicit Renderer(const render3d::Renderer::Config &config)
      : renderer(config) {}
};

std::shared_ptr<Texture> make_texture(int width, int height, Bytes pixels, bool holes) {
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
  const size_t count = static_cast<size_t>(width) * static_cast<size_t>(height);
  if (pixels.size() != 4 * count)
    throw std::invalid_argument(
        fmt::format("{} x {} pixels are {} bytes, four for each, and not {}", width, height,
                    4 * count, pixels.size()));
  constexpr uint16_t kHole = 0xf81f;
  texture->texels.resize(count);
  for (size_t i = 0; i < count; i++) {
    const uint8_t *pixel = &pixels[4 * i];
    uint16_t &texel = texture->texels[i];
    texel = render3d::rgb565(pixel[0], pixel[1], pixel[2]);
    if (!holes)
      continue;
    if (pixel[3] < 128) {
      texel = kHole;
      texture->look.transparent = kHole;
    } else if (texel == kHole) {
      texel--; // (one that is there must not look like one that is not)
    }
  }
  texture->look.texels = texture->texels.data();
  return texture;
}

std::shared_ptr<Mesh> make_mesh(const std::vector<Point> &vertices,
                                const std::vector<uint16_t> &triangles,
                                const std::optional<std::vector<Point>> &normals,
                                const std::optional<std::vector<std::pair<float, float>>> &places,
                                const std::optional<std::vector<uint16_t>> &colors) {
  const auto check = [&](const auto &values, const char *what) {
    if (values && values->size() != vertices.size())
      throw std::invalid_argument(
          fmt::format("there are {} {} for {} vertices", values->size(), what, vertices.size()));
  };
  check(normals, "normals");
  check(places, "places on the texture");
  check(colors, "colors");
  if (vertices.size() > 65536)
    throw std::invalid_argument("a mesh has up to 65536 vertices");
  if (triangles.size() % 3 != 0)
    throw std::invalid_argument("each triangle has three corners");
  if (std::any_of(triangles.begin(), triangles.end(),
                  [&](uint16_t i) { return i >= vertices.size(); }))
    throw std::invalid_argument("a triangle has a corner that is no vertex");
  auto mesh = std::make_shared<Mesh>();
  mesh->shape.vertices.resize(vertices.size());
  mesh->shape.triangles = triangles;
  if (colors)
    mesh->colors = *colors;
  for (size_t i = 0; i < vertices.size(); i++) {
    render3d::Vertex &vertex = mesh->shape.vertices[i];
    vertex.position = from(vertices[i]);
    if (normals)
      vertex.normal = from((*normals)[i]);
    if (places)
      std::tie(vertex.u, vertex.v) = (*places)[i];
  }
  return mesh;
}
std::shared_ptr<Mesh> mesh_of(render3d::Shape shape) {
  auto mesh = std::make_shared<Mesh>();
  mesh->shape = std::move(shape);
  return mesh;
}

/// Low byte first, as they are in the memory of a microcontroller.
py::bytes bytes_of(std::span<const uint16_t> pixels) {
  std::string bytes;
  bytes.reserve(2 * pixels.size());
  for (const uint16_t pixel : pixels) {
    bytes += static_cast<char>(pixel & 0xff);
    bytes += static_cast<char>(pixel >> 8);
  }
  return bytes;
}
std::vector<uint16_t> render(const render3d::Renderer &renderer, size_t strip) {
  if (strip >= renderer.strips())
    throw py::index_error(fmt::format("there are {} strips", renderer.strips()));
  const size_t count =
      static_cast<size_t>(renderer.lines(strip)) * static_cast<size_t>(renderer.config().width);
  std::vector<uint16_t> pixels(count), depths(count);
  renderer.render(strip, pixels, depths);
  return pixels;
}
py::bytes picture_of(const render3d::Renderer &renderer) {
  std::string bytes;
  bytes.reserve(renderer.strips() * renderer.strip_pixels() * 3);
  for (size_t strip = 0; strip < renderer.strips(); strip++) {
    for (uint16_t pixel : render(renderer, strip)) {
      if (renderer.config().swap_bytes)
        pixel = static_cast<uint16_t>(pixel << 8 | pixel >> 8);
      bytes += static_cast<char>((pixel >> 11) * 255 / 31);
      bytes += static_cast<char>((pixel >> 5 & 63) * 255 / 63);
      bytes += static_cast<char>((pixel & 31) * 255 / 31);
    }
  }
  return bytes;
}

void bind_render3d(py::module &m) {
  m.def("rgb565", &render3d::rgb565, py::arg("red"), py::arg("green"), py::arg("blue"),
        "A color as displays take it: 5 bits of red, 6 of green and 5 of blue. Each is 0 to 255.");

  py::class_<Texture, std::shared_ptr<Texture>>(
      m, "Texture",
      "A picture to put on a mesh: a power of two pixels each way, up to 256, and it repeats.")
      .def(py::init([](int width, int height, const py::bytes &pixels, bool holes) {
             return make_texture(width, height, view_of(pixels), holes);
           }),
           py::arg("width"), py::arg("height"), py::arg("pixels"), py::kw_only(),
           py::arg("holes") = false,
           "pixels: red, green, blue and how opaque, a byte each, row by row, as png.decode() "
           "gives them. holes: leave out those that are less than half opaque.")
      .def_property_readonly("width", [](const Texture &t) { return t.look.width(); })
      .def_property_readonly("height", [](const Texture &t) { return t.look.height(); })
      .def("__repr__", [](const Texture &t) {
        return fmt::format("<render3d.Texture: {} x {}>", t.look.width(), t.look.height());
      });

  py::class_<Mesh, std::shared_ptr<Mesh>>(
      m, "Mesh", "The surface of a thing: triangles, counter-clockwise when seen from outside.")
      .def(
          py::init(&make_mesh), py::arg("vertices"), py::arg("triangles"), py::kw_only(),
          py::arg("normals") = py::none(), py::arg("places") = py::none(),
          py::arg("colors") = py::none(),
          "vertices: up to 65536 points. triangles: the numbers of three of them for each. For "
          "each "
          "vertex there can be its normal, a unit vector, its place on a texture, 0 to 1 each way, "
          "and its color, as rgb565() makes it.")
      .def_property_readonly(
          "vertices",
          [](const Mesh &mesh) {
            std::vector<Point> points(mesh.shape.vertices.size());
            std::transform(mesh.shape.vertices.begin(), mesh.shape.vertices.end(), points.begin(),
                           [](const auto &v) { return to(v.position); });
            return points;
          },
          "Where its vertices are (a copy)")
      .def_property_readonly(
          "triangles", [](const Mesh &mesh) { return mesh.shape.triangles; },
          "Three vertices for each (a copy)")
      .def_property_readonly(
          "center", [](const Mesh &mesh) { return to(mesh.mesh().center); },
          "The middle of a sphere round it")
      .def_property_readonly(
          "radius", [](const Mesh &mesh) { return mesh.mesh().radius; }, "And how large that is")
      .def("__repr__", [](const Mesh &mesh) {
        return fmt::format("<render3d.Mesh: {} vertices, {} triangles>", mesh.shape.vertices.size(),
                           mesh.shape.triangles.size() / 3);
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
      "A ball. around: how many corners it has round its middle.");
  m.def(
      "make_capsule",
      [](const Point &start, const Point &end, float radius, int around) {
        return mesh_of(render3d::make_capsule(from(start), from(end), radius, around));
      },
      py::arg("start"), py::arg("end"), py::arg("radius"), py::kw_only(), py::arg("around") = 16,
      "A bar with round ends.");
  m.def(
      "make_floor",
      [](float half_x, float half_z, float repeat, int pieces) {
        return mesh_of(render3d::make_floor(half_x, half_z, repeat, pieces));
      },
      py::arg("half_x"), py::arg("half_z"), py::kw_only(), py::arg("repeat") = 1.0f,
      py::arg("pieces") = 1,
      "A flat floor, seen from above. pieces: how many squares it is made of to a side.");
  using Solid = std::variant<const collision::Box3<float> *, const collision::Ball3<float> *,
                             const collision::Capsule3<float> *>;
  m.def(
      "make_shape",
      [](const Solid &shape) {
        return std::visit([](const auto *one) { return mesh_of(render3d::make_shape(*one)); },
                          shape);
      },
      py::arg("shape").none(false), "What a shape of espp.collision looks like.");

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
          "to its bottom, rad. nearest, furthest: nothing nearer or further away is drawn; the one "
          "is up to 16384 times the other.")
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
                       "Draws meshes as a microcontroller does, with the same pixels: begin() a "
                       "picture, draw() what is in it, and get the picture() or one strip after "
                       "another.")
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
                   "with 3 to 65536 vertices, and 1 to 16777216 triangles and 65536 meshes");
             return made;
           }),
           py::arg("width") = 320, py::arg("height") = 240, py::kw_only(),
           py::arg("strip_height") = 40, py::arg("max_vertices") = 2048,
           py::arg("max_triangles") = 2048, py::arg("max_meshes") = 128,
           py::arg("background") = std::optional<uint16_t>(uint16_t(0)),
           py::arg("swap_bytes") = false,
           "background: the color where there is nothing, or None. swap_bytes: whether render() "
           "gives the high byte of a pixel first, as most displays want it.")
      .def(
          "begin",
          [](Renderer &r, const render3d::Camera &camera, const Point &light, float ambient) {
            r.renderer.begin(camera, {.direction = from(light), .ambient = ambient});
            r.kept.clear();
          },
          py::arg("camera").none(false), py::kw_only(), py::arg("light") = Point{0.4f, 0.8f, 0.45f},
          py::arg("ambient") = 0.35f,
          "Begin a new picture. light: toward the light. ambient: how bright what it does not "
          "reach "
          "is, 0 to 1.")
      .def(
          "draw",
          [](Renderer &r, const Mesh &mesh, const std::optional<Frame> &frame,
             const std::shared_ptr<Texture> &texture, uint16_t color, bool lit, bool two_sided) {
            if (texture != nullptr)
              r.kept.push_back(texture); // it is looked at when the strips are made
            return r.renderer.draw(mesh.mesh(), frame.value_or(Frame{}),
                                   {.texture = texture != nullptr ? &texture->look : nullptr,
                                    .color = color,
                                    .lit = lit,
                                    .two_sided = two_sided});
          },
          py::arg("mesh").none(false), py::arg("frame") = py::none(), py::kw_only(),
          py::arg("texture") = py::none(), py::arg("color") = 0xffff, py::arg("lit") = true,
          py::arg("two_sided") = false,
          "Put a thing into the picture. color: of all of it, if it has no texture and no colors "
          "of "
          "its own. Returns whether any of it is to be seen.")
      .def(
          "draw",
          [](Renderer &r, const std::shared_ptr<gltf::Model> &model,
             const std::optional<Frame> &frame) {
            r.kept.push_back(model);
            return model->draw(r.renderer, frame.value_or(Frame{}));
          },
          py::arg("model").none(false), py::arg("frame") = py::none(),
          "Put a model into the picture.")
      .def_property_readonly("strips", [](const Renderer &r) { return r.renderer.strips(); })
      .def(
          "first_line",
          [](const Renderer &r, size_t strip) { return r.renderer.first_line(strip); },
          py::arg("strip"), "The first line of a strip")
      .def(
          "lines", [](const Renderer &r, size_t strip) { return r.renderer.lines(strip); },
          py::arg("strip"), "How many lines a strip has")
      .def(
          "render",
          [](const Renderer &r, size_t strip) { return bytes_of(render(r.renderer, strip)); },
          py::arg("strip"),
          "One strip of the picture: two bytes for each pixel, as rgb565() has it.")
      .def(
          "picture", [](const Renderer &r) { return picture_of(r.renderer); },
          "All of the picture: red, green and blue for each pixel, a byte each.")
      .def_property_readonly(
          "counts", [](const Renderer &r) { return r.renderer.counts(); },
          "What there was to do since begin()")
      .def_property_readonly("width", [](const Renderer &r) { return r.renderer.config().width; })
      .def_property_readonly("height",
                             [](const Renderer &r) { return r.renderer.config().height; });
}

/// How a picture of another kind is decoded in python: its width and height, and its pixels.
using Decoded = std::optional<std::tuple<int, int, py::bytes>>;
using DecodePicture = std::function<Decoded(py::bytes)>;

gltf::Model::Config config_of(int largest_texture, float scale, bool to_middle,
                              std::optional<size_t> most_bytes, int largest_picture,
                              const DecodePicture &decode_picture) {
  if (!std::isfinite(scale))
    throw std::invalid_argument("scale is not a number");
  gltf::Model::Config config{.largest_texture = largest_texture,
                             .scale = scale,
                             .to_middle = to_middle,
                             .largest_picture = largest_picture};
  if (most_bytes)
    config.most_bytes = *most_bytes;
  if (decode_picture) {
    config.decode_picture = [&decode_picture](Bytes file, const auto &size, const auto &row) {
      const Decoded decoded =
          decode_picture(py::bytes(reinterpret_cast<const char *>(file.data()), file.size()));
      if (!decoded)
        return false;
      const auto &[width, height, pixels] = *decoded;
      const Bytes all = view_of(pixels);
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
void check(gltf::Result result, const std::string &what) {
  switch (result) {
  case gltf::Result::Good:
    return;
  case gltf::Result::NoFile:
    PyErr_SetString(PyExc_FileNotFoundError,
                    (what + ": it is not there, or something that belongs to it").c_str());
    throw py::error_already_set();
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

void bind_gltf(py::module &m) {
  using Model = gltf::Model;
  py::class_<gltf::Part>(m, "Part", "A piece of a model that looks the same all over.")
      .def_property_readonly(
          "name", [](const gltf::Part &p) { return py::str(p.name.data(), p.name.size()); },
          "Of the node it is from, or of its mesh")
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
      .def("__repr__", [](const gltf::Part &p) {
        return fmt::format("<gltf.Part: '{}', {} triangles>", p.name, p.mesh.triangles.size() / 3);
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
      "largest_texture: how many pixels a texture has at the most each way, up to 256. scale: how "
      "much larger it is than in the file. to_middle: whether to put its middle at its origin. "
      "most_bytes: how much memory it may take. largest_picture: how many pixels a picture in the "
      "file may have each way. decode_picture: for pictures that are not PNG: it is given the "
      "bytes "
      "of one, and returns its width, its height and four bytes for each pixel, or None. Raises "
      "ValueError for what cannot be read, and MemoryError for what is too large.";
  m.def(
      "load",
      [](const py::bytes &data, int largest_texture, float scale, bool to_middle,
         std::optional<size_t> most_bytes, int largest_picture,
         const DecodePicture &decode_picture) {
        auto model = std::make_shared<Model>();
        check(model->load(view_of(data), config_of(largest_texture, scale, to_middle, most_bytes,
                                                   largest_picture, decode_picture)),
              "the data");
        return model;
      },
      py::arg("data"), py::kw_only(), py::arg("largest_texture") = 128, py::arg("scale") = 1.0f,
      py::arg("to_middle") = false, py::arg("most_bytes") = py::none(),
      py::arg("largest_picture") = 4096, py::arg("decode_picture") = py::none(),
      (std::string("Read the bytes of a file, with all that it needs in it. ") + kLoad).c_str());
  m.def(
      "load_file",
      [](const std::filesystem::path &path, int largest_texture, float scale, bool to_middle,
         std::optional<size_t> most_bytes, int largest_picture,
         const DecodePicture &decode_picture) {
        auto model = std::make_shared<Model>();
        check(
            model->load_file(path.string(), config_of(largest_texture, scale, to_middle, most_bytes,
                                                      largest_picture, decode_picture)),
            path.string());
        return model;
      },
      py::arg("path"), py::kw_only(), py::arg("largest_texture") = 128, py::arg("scale") = 1.0f,
      py::arg("to_middle") = false, py::arg("most_bytes") = py::none(),
      py::arg("largest_picture") = 4096, py::arg("decode_picture") = py::none(),
      (std::string("Read a .glb or .gltf file, and what it refers to beside it. ") + kLoad)
          .c_str());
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
      "info", [](const py::bytes &data) { return png::info(view_of(data)); }, py::arg("data"),
      "Look at the beginning of a file. None if it is no PNG.");
  m.def(
      "decode",
      [](const py::bytes &data) {
        const auto info = png::info(view_of(data));
        std::string pixels;
        const auto result = png::decode(view_of(data), [&](int, Bytes row) {
          pixels.append(reinterpret_cast<const char *>(row.data()), row.size());
          return true;
        });
        switch (result) {
        case png::Result::Good:
          break;
        case png::Result::NotPng:
          throw std::invalid_argument("this is no PNG");
        case png::Result::Unsupported:
          throw std::invalid_argument("it is interlaced, or larger than 32767 pixels");
        case png::Result::NoMemory:
          throw std::bad_alloc();
        default:
          throw std::invalid_argument("it is damaged");
        }
        return std::make_tuple(info->width, info->height, py::bytes(pixels));
      },
      py::arg("data"),
      "Decode a picture: its width, its height, and red, green, blue and how opaque it is for each "
      "pixel, a byte each. Raises ValueError for what cannot be read.");
}
} // namespace

void py_init_render3d(py::module &m) {
  py::module png_module = m.def_submodule("png", "Reads PNG pictures.");
  bind_png(png_module);
  // (its Model is named in the signatures of render3d, so it comes first)
  py::module gltf_module = m.def_submodule("gltf", "Reads 3D models from glTF 2.0 files.");
  bind_gltf(gltf_module);
  py::module render_module =
      m.def_submodule("render3d", "A small 3D renderer that needs no frame buffer.");
  bind_render3d(render_module);
}
