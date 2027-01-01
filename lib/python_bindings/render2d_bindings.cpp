// Hand-written pybind11 bindings for the `render2d` component. Kept out of the generated
// pybind_espp.cpp because its C++ API looks at what the caller owns (pixels, tiles and fonts),
// which in python has to be copied or kept alive.
//
// Exposes
//   espp.render2d: Renderer, Camera, Image, TileMap, Font, Arc, Counts, small_font, font16, font24,
//                  font32, digits48, rgb565()
//
// Points are (x, y) tuples, and frames and shapes are those of espp.collision, such as Frame2f and
// Box2f: what is drawn at a frame collides there as well. Pictures are bytes.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "format.hpp"

#include "render2d.hpp"
#include "render2d_fonts.hpp"

#include "kept.h"
#include "pixel_data.h"

namespace py = pybind11;
namespace collision = espp::collision;
namespace render2d = espp::render2d;

// Not in an anonymous namespace: to pybind11 those of all modules are the same one, so another
// module with an Image of its own could not be imported along with this.
namespace espp::python_2d {
/// An image, and the pixels it looks at, or the indices and the palette. Its parts have the same
/// ones.
struct Image {
  std::shared_ptr<const std::vector<uint16_t>> pixels{};
  py_detail::Indexed indexed{};
  render2d::Image look{};
};
/// A tile map, and what it looks at.
struct TileMap {
  std::shared_ptr<const std::vector<uint8_t>> tiles{};
  Image sheet{};
  render2d::TileMap look{};
};
/// A font, and its lines, but for those that are built in.
struct Font {
  std::shared_ptr<const std::vector<uint8_t>> lines{};
  render2d::Font look{};
};
/// A renderer, and what it looks at until the next picture begins.
class Renderer {
public:
  explicit Renderer(const render2d::Renderer::Config &config)
      : renderer(config) {}

  render2d::Renderer renderer;

  void begin(const render2d::Camera &camera) {
    renderer.begin(camera);
    kept_.begin();
  }
  /// Keep an image until the next picture begins.
  void keep(const Image &image) {
    keep(image.pixels);
    keep(image.indexed.indices);
    kept_.hold(image.indexed.palette); // (has_changed() looks at what is in it)
  }
  /// Keep what is drawn until the next picture begins.
  void keep(const std::shared_ptr<const void> &owner) {
    if (kept_.keep(owner))
      renderer.forget();
  }

  /// Some of it is rendered now.
  void shown() { kept_.shown(); }

private:
  py_detail::Kept kept_{};
};
} // namespace espp::python_2d

namespace {
using espp::py_detail::Bytes;
using espp::py_detail::Data;
using espp::python_2d::Font;
using espp::python_2d::Image;
using espp::python_2d::Renderer;
using espp::python_2d::TileMap;
using Vector = render2d::Vector;
using Frame = render2d::Frame;
using Point = std::pair<float, float>;
using Area = std::tuple<int, int, int, int>; ///< x, y, width, height

Vector from(const Point &p) { return Vector(p.first, p.second); }
Point to(const Vector &v) { return {v.x(), v.y()}; }
render2d::Rect from(const Area &a) {
  return {std::get<0>(a), std::get<1>(a), std::get<2>(a), std::get<3>(a)};
}

constexpr int kMostPixels = 32767; ///< of an image, each way

render2d::Palette look_of(const espp::py_detail::Indexed::Colors &palette) {
  return {.colors = palette.colors, .opacity = palette.opacity};
}
Image make_image(int width, int height, Bytes pixels, bool holes,
                 const std::optional<Data> &palette, int bits) {
  if (width < 1 || height < 1 || width > kMostPixels || height > kMostPixels)
    throw std::invalid_argument(fmt::format("an image has 1 to {} pixels each way, and not {} x {}",
                                            kMostPixels, width, height));
  if (palette) {
    Image image{.indexed = espp::py_detail::indexed_from(width, height, pixels, palette->view(),
                                                         bits, holes)};
    image.look = {.width = width,
                  .height = height,
                  .indices = image.indexed.indices->data(),
                  .bits = bits,
                  .palette = look_of(*image.indexed.palette)};
    return image;
  }
  espp::py_detail::check_no_indices(bits);
  const size_t size = 4 * static_cast<size_t>(width) * static_cast<size_t>(height);
  if (pixels.size() != size)
    throw std::invalid_argument(
        fmt::format("{} x {} pixels are {} bytes, four for each, and not {}", width, height, size,
                    pixels.size()));
  auto made = espp::py_detail::from_rgba(pixels, holes);
  Image image{.pixels = std::make_shared<const std::vector<uint16_t>>(std::move(made.colors))};
  image.look = {.pixels = image.pixels->data(),
                .width = width,
                .height = height,
                .transparent = made.transparent};
  return image;
}

/// The same with other colors.
Image with_palette(const std::shared_ptr<Image> &image, const py::buffer &palette) {
  if (image->indexed.palette == nullptr)
    throw std::invalid_argument("it is an image without a palette");
  const Data data(palette);
  Image other = *image;
  other.indexed.palette = espp::py_detail::palette_from(data.view(), other.look.bits);
  other.look.palette = look_of(*other.indexed.palette);
  return other;
}

Image part_of(const std::shared_ptr<Image> &image, int x, int y, int width, int height) {
  const Image part{.pixels = image->pixels,
                   .indexed = image->indexed,
                   .look = image->look.part(x, y, width, height)};
  if (!part.look.is_valid())
    throw std::invalid_argument(
        fmt::format("{} x {} pixels at ({}, {}) are not in an image of {} x {}", width, height, x,
                    y, image->look.width, image->look.height));
  return part;
}

TileMap make_map(int columns, int rows, Bytes tiles, const Image &sheet, int tile_width,
                 int tile_height, std::optional<uint8_t> empty, bool repeat) {
  if (columns < 1 || rows < 1 || columns > kMostPixels || rows > kMostPixels)
    throw std::invalid_argument(fmt::format("a map has 1 to {} tiles each way, and not {} x {}",
                                            kMostPixels, columns, rows));
  const size_t count = static_cast<size_t>(columns) * static_cast<size_t>(rows);
  if (tiles.size() != count)
    throw std::invalid_argument(fmt::format("{} x {} tiles are {} bytes, one for each, and not {}",
                                            columns, rows, count, tiles.size()));
  TileMap map{.tiles = std::make_shared<const std::vector<uint8_t>>(tiles.begin(), tiles.end()),
              .sheet = sheet};
  map.look = {.tiles = *map.tiles,
              .columns = columns,
              .rows = rows,
              .sheet = sheet.look,
              .tile_width = tile_width,
              .tile_height = tile_height,
              .empty = empty,
              .repeat = repeat};
  if (!map.look.is_valid())
    throw std::invalid_argument(fmt::format(
        "tiles of {} x {} are not on a sheet of {} x {}, or the map has more than {} pixels",
        tile_width, tile_height, sheet.look.width, sheet.look.height, kMostPixels));
  return map;
}

Font make_font(int width, int height, Bytes lines, char first) {
  constexpr int kMost = 64;
  if (width < 1 || height < 1 || width > kMost || height > kMost)
    throw std::invalid_argument(
        fmt::format("a letter has 1 to {} pixels each way, and not {} x {}", kMost, width, height));
  if (lines.empty() || lines.size() % static_cast<size_t>(height) != 0)
    throw std::invalid_argument(
        fmt::format("each letter has {} bytes, one for each line, so there cannot be {}", height,
                    lines.size()));
  if (static_cast<unsigned char>(first) > 0x7f)
    throw std::invalid_argument("the first letter is one of ASCII");
  Font font{.lines = std::make_shared<const std::vector<uint8_t>>(lines.begin(), lines.end())};
  font.look = {.lines = *font.lines, .width = width, .height = height, .first = first};
  return font;
}

/// How large a text is written.
void check_size(int size) {
  if (size < 1 || size > 2048)
    throw std::invalid_argument("a text is written 1 to 2048 times as large");
}

size_t pixels_in(const render2d::Renderer &renderer, size_t strip) {
  return static_cast<size_t>(renderer.lines(strip)) * static_cast<size_t>(renderer.config().width);
}
/// What is to be drawn over, or nothing.
std::optional<Data> below(const render2d::Renderer &renderer, const std::optional<py::buffer> &over,
                          size_t size) {
  if (!over)
    return std::nullopt;
  if (renderer.config().background)
    throw std::invalid_argument("it draws over something only if it has no background");
  Data data(*over);
  if (data.view().size() != size)
    throw std::invalid_argument(
        fmt::format("what is below has {} bytes, and not {}", size, data.view().size()));
  return data;
}

/// A strip as a microcontroller has it in its memory: the low byte first.
py::bytes render(Renderer &r, size_t strip, const std::optional<py::buffer> &over) {
  render2d::Renderer &renderer = r.renderer;
  if (strip >= renderer.strips())
    throw py::index_error(fmt::format("there are {} strips", renderer.strips()));
  std::vector<uint16_t> pixels(pixels_in(renderer, strip));
  if (const auto data = below(renderer, over, 2 * pixels.size())) {
    const Bytes bytes = data->view();
    for (size_t i = 0; i < pixels.size(); i++)
      pixels[i] = static_cast<uint16_t>(bytes[2 * i] | bytes[2 * i + 1] << 8);
  }
  auto made = espp::py_detail::empty_bytes(2 * pixels.size());
  r.shown(); // (what is below may have been made by python, which can draw meanwhile)
  renderer.render(strip, pixels);
  uint8_t *at = espp::py_detail::writable(made);
  for (const uint16_t pixel : pixels) {
    *at++ = static_cast<uint8_t>(pixel & 0xff);
    *at++ = static_cast<uint8_t>(pixel >> 8);
  }
  return made;
}

/// All of it, with a byte for each color.
py::bytes picture_of(Renderer &r, const std::optional<py::buffer> &over) {
  render2d::Renderer &renderer = r.renderer;
  const size_t size = 3 * static_cast<size_t>(renderer.config().width) *
                      static_cast<size_t>(renderer.config().height);
  const auto data = below(renderer, over, size);
  const uint8_t *from = data ? data->view().data() : nullptr;
  auto made = espp::py_detail::empty_bytes(size);
  uint8_t *at = espp::py_detail::writable(made);
  std::vector<uint16_t> buffer(renderer.strip_pixels());
  r.shown();
  for (size_t strip = 0; strip < renderer.strips(); strip++) {
    const auto pixels = std::span(buffer).first(pixels_in(renderer, strip));
    for (uint16_t &pixel : pixels) {
      // (without anything below it is black, and not what is in there from the strip before)
      pixel = from != nullptr ? render2d::rgb565(from[0], from[1], from[2]) : uint16_t(0);
      from += from != nullptr ? 3 : 0;
    }
    renderer.render(strip, pixels);
    for (const uint16_t pixel : pixels) {
      espp::py_detail::to_rgb(pixel, at);
      at += 3;
    }
  }
  return made;
}

// Texts are taken as a std::string, which is a copy, and not as a std::string_view: to make numbers
// of the arguments after it can run python, and that could change a text that is a bytearray.

void bind_what_is_drawn(py::module &m) {
  // (held by a shared_ptr, and taken as one: so what was made without its __init__ is refused)
  py::class_<Image, std::shared_ptr<Image>>(m, "Image", "A picture of any size.")
      .def(
          py::init([](int width, int height, const py::buffer &pixels, bool holes,
                      const std::optional<py::buffer> &palette, int bits) {
            const Data data(pixels);
            const auto colors = palette ? std::optional<Data>(*palette) : std::nullopt;
            return make_image(width, height, data.view(), holes, colors, bits);
          }),
          py::arg("width"), py::arg("height"), py::arg("pixels"), py::kw_only(),
          py::arg("holes") = false, py::arg("palette") = py::none(), py::arg("bits") = 8,
          "pixels: red, green, blue and how opaque, a byte each, row by row, as png.decode() "
          "gives them. holes: leave out those that are less than half opaque. palette: up to 256 "
          "colors, four such bytes for each, which can be more or less transparent; those that "
          "there are not are black. Then pixels are the numbers of them, a byte each, or with "
          "bits=4 and up to 16 colors two in a byte, the left one in its upper half, and without a "
          "gap between the rows.")
      .def("with_palette", &with_palette, py::arg("palette"),
           "The same image with other colors. It takes no pixels of its own.")
      .def("part", &part_of, py::arg("x"), py::arg("y"), py::arg("width"), py::arg("height"),
           "A part of it, such as one of the many pictures on a sheet. x, y: its top left pixel.")
      .def_property_readonly("width", [](const Image &i) { return i.look.width; })
      .def_property_readonly("height", [](const Image &i) { return i.look.height; })
      .def("__repr__", [](const Image &i) {
        return fmt::format("<render2d.Image: {} x {}>", i.look.width, i.look.height);
      });

  py::class_<TileMap, std::shared_ptr<TileMap>>(
      m, "TileMap",
      "A large picture that is made of small ones: each number in the map is one of the tiles on "
      "a sheet.")
      .def(py::init([](int columns, int rows, const py::buffer &tiles,
                       const std::shared_ptr<Image> &sheet, int tile_width, int tile_height,
                       std::optional<uint8_t> empty, bool repeat) {
             return make_map(columns, rows, Data(tiles).view(), *sheet, tile_width, tile_height,
                             empty, repeat);
           }),
           py::arg("columns"), py::arg("rows"), py::arg("tiles"), py::arg("sheet").none(false),
           py::kw_only(), py::arg("tile_width") = 16, py::arg("tile_height") = 16,
           py::arg("empty") = py::none(), py::arg("repeat") = false,
           "tiles: which tile, a byte for each, row by row from the top. sheet: the tiles, side by "
           "side and then row by row; number 0 is at the top left. empty: the number for which "
           "there is nothing. repeat: whether it goes on for ever, each way.")
      .def_property_readonly(
          "columns", [](const TileMap &map) { return map.look.columns; },
          "How many tiles there are next to each other")
      .def_property_readonly(
          "rows", [](const TileMap &map) { return map.look.rows; }, "And one below the other")
      .def_property_readonly(
          "width", [](const TileMap &map) { return map.look.width(); }, "Pixels")
      .def_property_readonly(
          "height", [](const TileMap &map) { return map.look.height(); }, "Pixels")
      .def("__repr__", [](const TileMap &map) {
        return fmt::format("<render2d.TileMap: {} x {} tiles of {} x {}>", map.look.columns,
                           map.look.rows, map.look.tile_width, map.look.tile_height);
      });

  py::class_<Font, std::shared_ptr<Font>>(m, "Font",
                                          "A font. One of your own has letters that are all as "
                                          "wide, up to 8 pixels.")
      .def(
          py::init([](int width, int height, const py::buffer &lines, char first) {
            return make_font(width, height, Data(lines).view(), first);
          }),
          py::arg("width"), py::arg("height"), py::arg("lines"), py::kw_only(),
          py::arg("first") = ' ',
          "width: from one letter to the next. height: from one line of text to the next. lines: a "
          "byte for each line of a letter, with its leftmost pixel in the highest bit, and one "
          "letter after the other. first: the first letter that it has, one of ASCII. For one that "
          "it has not it takes this one.")
      .def(
          "size_of",
          [](const std::shared_ptr<Font> &font, const std::string &text, int size) {
            check_size(size);
            return to(font->look.size_of(text, size));
          },
          py::arg("text"), py::arg("size") = 1,
          "The width of the longest line of a text and the height of all, pixels. size: how large "
          "it is written, 2 is twice as wide and high.")
      .def_property_readonly(
          "width", [](const Font &font) { return font.look.width; },
          "From one letter to the next, or 0 if they are not all as wide: see size_of().")
      .def_property_readonly(
          "height", [](const Font &font) { return font.look.height; },
          "From one line of text to the next.")
      .def("__repr__", [](const Font &font) {
        return font.look.glyphs.empty()
                   ? fmt::format("<render2d.Font: {} x {}>", font.look.width, font.look.height)
                   : fmt::format("<render2d.Font: {} letters, {} high>", font.look.glyphs.size(),
                                 font.look.height);
      });
  using Arc = render2d::Arc;
  py::class_<Arc>(m, "Arc",
                  "A ring or a disk, or the part of one that is between two angles, such as for a "
                  "gauge.")
      .def(py::init([](float inner, float outer, float start, float sweep, const Point &center) {
             return Arc{.center = from(center),
                        .inner = inner,
                        .outer = outer,
                        .start = start,
                        .sweep = sweep};
           }),
           py::kw_only(), py::arg("inner") = 0.0f, py::arg("outer") = 1.0f, py::arg("start") = 0.0f,
           py::arg("sweep") = render2d::kTau, py::arg("center") = Point{},
           "inner: the radius of the hole in the middle, 0 if there is none. outer: the radius of "
           "all of it. start: where it begins, clockwise from the right, rad. sweep: how far it "
           "goes on clockwise, or the other way if it is less than 0, rad; a full turn or more is "
           "all the way round. center: where its middle is in the body that has it.")
      .def_readonly("inner", &Arc::inner)
      .def_readonly("outer", &Arc::outer)
      .def_readonly("start", &Arc::start)
      .def_readonly("sweep", &Arc::sweep)
      .def_property_readonly("center", [](const Arc &arc) { return to(arc.center); })
      .def("__repr__", [](const Arc &arc) {
        return fmt::format("render2d.Arc(inner={}, outer={}, start={}, sweep={}, center=({}, {}))",
                           arc.inner, arc.outer, arc.start, arc.sweep, arc.center.x(),
                           arc.center.y());
      });

  m.attr("small_font") = std::make_shared<Font>(Font{.look = render2d::kSmallFont});
  m.attr("font16") = std::make_shared<Font>(Font{.look = render2d::kFont16});
  m.attr("font24") = std::make_shared<Font>(Font{.look = render2d::kFont24});
  m.attr("font32") = std::make_shared<Font>(Font{.look = render2d::kFont32});
  m.attr("digits48") = std::make_shared<Font>(Font{.look = render2d::kDigits48});
}

void bind_camera(py::module &m) {
  using Camera = render2d::Camera;
  py::class_<Camera>(
      m, "Camera",
      "Where the scene is seen from. As it is at first, one unit of the world is one "
      "pixel, and its (0, 0) is the top left corner of the picture.")
      .def(py::init([](const Point &at, const Point &on, float zoom, float angle) {
             const Camera camera{.at = from(at), .on = from(on), .zoom = zoom, .angle = angle};
             if (!camera.is_valid())
               throw std::invalid_argument("nothing can be seen with this camera");
             return camera;
           }),
           py::arg("at") = Point{}, py::arg("on") = Point{}, py::kw_only(), py::arg("zoom") = 1.0f,
           py::arg("angle") = 0.0f,
           "at: a place in the world. on: where in the picture that is, pixels from its top left "
           "corner. zoom: how many pixels one unit of the world has. angle: how far the camera is "
           "turned about that place, clockwise, rad.")
      .def_property_readonly("at", [](const Camera &c) { return to(c.at); })
      .def_property_readonly("on", [](const Camera &c) { return to(c.on); })
      .def_readonly("zoom", &Camera::zoom)
      .def_readonly("angle", &Camera::angle)
      .def("__repr__", [](const Camera &c) {
        return fmt::format("render2d.Camera(({}, {}), ({}, {}), zoom={}, angle={})", c.at.x(),
                           c.at.y(), c.on.x(), c.on.y(), c.zoom, c.angle);
      });
}

void bind_renderer(py::module &m) {
  using Camera = render2d::Camera;
  using Counts = render2d::Renderer::Counts;
  py::class_<Counts>(m, "Counts", "What there was to do for a picture.")
      .def_readonly("things", &Counts::things,
                    "The calls of draw() and those that begin with draw_")
      .def_readonly("drawn", &Counts::drawn, "Those of things that are in the picture")
      .def_readonly("left_out", &Counts::left_out,
                    "Those for which there was no room, or that have too many corners");

  using Shape = std::variant<const collision::Ball2<float> *, const collision::Capsule2<float> *,
                             const collision::Box2<float> *, const collision::Hull2<float> *,
                             const render2d::Arc *>;
  py::class_<Renderer>(
      m, "Renderer",
      "Draws with the code that runs on a microcontroller: begin() a picture, draw() what is in "
      "it, "
      "and get the picture() or one strip after another. What is drawn later covers what was drawn "
      "before. What there is no room for is left out: see counts.")
      .def(py::init([](int width, int height, int strip_height, size_t max_things,
                       size_t max_corners, size_t max_letters, std::optional<uint16_t> background) {
             constexpr size_t kMost = size_t{1} << 24;
             if (max_things > kMost || max_corners > kMost || max_letters > kMost)
               throw std::invalid_argument(
                   fmt::format("there is room for up to {} things, corners and letters", kMost));
             auto made =
                 std::make_unique<Renderer>(render2d::Renderer::Config{.width = width,
                                                                       .height = height,
                                                                       .strip_height = strip_height,
                                                                       .max_things = max_things,
                                                                       .max_corners = max_corners,
                                                                       .max_letters = max_letters,
                                                                       .background = background});
             if (!made->renderer.is_valid())
               throw std::invalid_argument(
                   "a picture has 1 to 2048 pixels each way, and a strip one line at least");
             return made;
           }),
           py::arg("width") = 320, py::arg("height") = 240, py::kw_only(),
           py::arg("strip_height") = 40, py::arg("max_things") = 128, py::arg("max_corners") = 256,
           py::arg("max_letters") = 256,
           py::arg("background") = std::optional<uint16_t>(uint16_t(0)),
           "max_things, max_corners, max_letters: how much there is room for in a picture, up to "
           "16777216 of each. A box has 4 corners, a line 2, a part of a ring 3, and a polyline as "
           "many as it has points. background: the color where there is nothing, or None to draw "
           "over something else.")
      .def(
          "begin",
          [](Renderer &r, const std::optional<Camera> &camera) {
            r.begin(camera.value_or(Camera{}));
          },
          py::arg("camera") = py::none(), "Begin a new picture: nothing is in it.")
      .def(
          "look",
          [](Renderer &r, const std::optional<Camera> &camera) {
            r.renderer.look(camera.value_or(Camera{}));
          },
          py::arg("camera") = py::none(),
          "Go on with another camera, for what is drawn from now on: such as none for a score that "
          "stays where it is while the scene moves.")
      .def(
          "clip",
          [](Renderer &r, const std::optional<Area> &area) {
            const auto &config = r.renderer.config();
            r.renderer.clip(from(area.value_or(Area{0, 0, config.width, config.height})));
          },
          py::arg("area") = py::none(),
          "Draw only in a part of the picture from now on, until the next begin(): x, y, width and "
          "height in pixels of the picture, whatever the camera, or None for all of it.")
      .def_property_readonly(
          "clip_area",
          [](const Renderer &r) {
            const render2d::Rect &area = r.renderer.clip();
            return Area{area.x, area.y, area.width, area.height};
          },
          "The part of the picture that is drawn in. Keep it to go back to it with clip().")
      .def(
          "to_picture",
          [](const Renderer &r, const Point &place) {
            return to(r.renderer.to_picture(from(place)));
          },
          py::arg("place"),
          "Where a place in the world is in the picture, pixels from its top left corner.")
      .def(
          "to_world",
          [](const Renderer &r, const Point &place) {
            return to(r.renderer.to_world(from(place)));
          },
          py::arg("place"),
          "Which place in the world is seen at one in the picture, such as where it is touched.")
      .def(
          "draw",
          [](Renderer &r, const std::shared_ptr<Image> &image, const std::optional<Frame> &frame,
             float scale, bool flip_x, bool flip_y, float opacity) {
            r.keep(*image);
            return r.renderer.draw(
                image->look, frame.value_or(Frame{}),
                {.scale = scale, .flip_x = flip_x, .flip_y = flip_y, .opacity = opacity});
          },
          py::arg("image").none(false), py::arg("frame") = py::none(), py::kw_only(),
          py::arg("scale") = 1.0f, py::arg("flip_x") = false, py::arg("flip_y") = false,
          py::arg("opacity") = 1.0f,
          "Draw an image. frame: where its middle is, and how it is turned. flip_x: left and right "
          "the other way round. Returns whether any of it is to be seen.")
      .def(
          "draw",
          [](Renderer &r, const std::shared_ptr<TileMap> &map, const Point &at, float scale,
             float opacity) {
            r.keep(map->tiles);
            r.keep(map->sheet);
            return r.renderer.draw(map->look, from(at), {.scale = scale, .opacity = opacity});
          },
          py::arg("map").none(false), py::arg("at") = Point{}, py::kw_only(),
          py::arg("scale") = 1.0f, py::arg("opacity") = 1.0f,
          "Draw a tile map. at: where its top left corner is.")
      .def(
          "draw",
          [](Renderer &r, const Shape &shape, const std::optional<Frame> &frame, uint16_t color,
             float opacity, float outline) {
            const render2d::Paint paint{.color = color, .opacity = opacity, .outline = outline};
            return std::visit(
                [&](const auto *one) {
                  return r.renderer.draw(*one, frame.value_or(Frame{}), paint);
                },
                shape);
          },
          py::arg("shape").none(false), py::arg("frame") = py::none(), py::kw_only(),
          py::arg("color") = 0xffff, py::arg("opacity") = 1.0f, py::arg("outline") = 0.0f,
          "Draw a shape of espp.collision, with smooth edges: a ball, a capsule, a box, or a hull "
          "of up to 16 points; or an Arc. frame: where the body is that has it. outline: how wide "
          "a "
          "line along its edge is drawn, on its inner side, or 0 for all of it. (It does not count "
          "for an Arc.)")
      .def(
          "draw_line",
          [](Renderer &r, const Point &start, const Point &end, float width, uint16_t color,
             float opacity) {
            return r.renderer.draw_line(from(start), from(end), width,
                                        {.color = color, .opacity = opacity});
          },
          py::arg("start"), py::arg("end"), py::arg("width") = 1.0f, py::kw_only(),
          py::arg("color") = 0xffff, py::arg("opacity") = 1.0f,
          "Draw a line with round ends. Whole numbers are between two pixels: one along y = 10.5 "
          "that is 1 wide is one row.")
      .def(
          "draw_polyline",
          [](Renderer &r, const std::vector<Point> &points, float width,
             const std::optional<Frame> &frame, uint16_t color, float opacity) {
            std::vector<Vector> places;
            places.reserve(points.size());
            for (const Point &point : points)
              places.push_back(from(point));
            return r.renderer.draw_polyline(places, width, {.color = color, .opacity = opacity},
                                            frame.value_or(Frame{}));
          },
          py::arg("points"), py::arg("width") = 1.0f, py::arg("frame") = py::none(), py::kw_only(),
          py::arg("color") = 0xffff, py::arg("opacity") = 1.0f,
          "Draw lines from each point to the next, with round ends and corners, as one thing. For "
          "one that is closed the last point is the first one. frame: where the body is that has "
          "the points.")
      .def(
          "draw_gradient",
          [](Renderer &r, const Area &area, uint16_t top, uint16_t bottom, float opacity) {
            return r.renderer.draw_gradient(from(area), top, bottom, opacity);
          },
          py::arg("area"), py::arg("top"), py::arg("bottom"), py::kw_only(),
          py::arg("opacity") = 1.0f,
          "Fill a rectangle with colors from one at its top to one at its bottom, such as a sky. "
          "area: x, y, width and height in pixels of the picture, whatever the camera.")
      .def(
          "draw_text",
          [](Renderer &r, const std::string &text, const Point &at, uint16_t color, float opacity,
             int size, const std::shared_ptr<Font> &font) {
            check_size(size);
            if (font != nullptr)
              r.keep(font->lines);
            return r.renderer.draw_text(text, from(at), {.color = color, .opacity = opacity}, size,
                                        font != nullptr ? font->look : render2d::kSmallFont);
          },
          py::arg("text"), py::arg("at"), py::kw_only(), py::arg("color") = 0xffff,
          py::arg("opacity") = 1.0f, py::arg("size") = 1, py::arg("font") = py::none(),
          "Write a text, which can have several lines. It is always upright, and as large as size "
          "says, whatever the camera. at: where its top left corner is. font: small_font if it is "
          "None, which has the letters of ASCII. font16, font24 and font32 have smooth edges, and "
          "also signs such as those for degrees, micro and arrows. digits48 has only digits and "
          "what goes with them. (Any letter that is not ASCII counts as two or more for "
          "max_letters, as it has that many bytes.)")
      .def(
          "has_changed",
          [](const Renderer &r, size_t strip) { return r.renderer.has_changed(strip); },
          py::arg("strip"),
          "Whether anything in a strip is not as it was when that was rendered the last time, by "
          "render() or by picture(). Keep the images that you draw again: once one that was drawn "
          "is gone, all strips count as changed when the next new one is drawn. It says nothing of "
          "what the picture is drawn over.")
      .def(
          "forget", [](Renderer &r) { r.renderer.forget(); },
          "Take all strips as changed until they are rendered again.")
      .def_property_readonly("strips", [](const Renderer &r) { return r.renderer.strips(); })
      .def(
          "first_line",
          [](const Renderer &r, size_t strip) { return r.renderer.first_line(strip); },
          py::arg("strip"), "The first line of a strip")
      .def(
          "lines", [](const Renderer &r, size_t strip) { return r.renderer.lines(strip); },
          py::arg("strip"), "How many lines a strip has")
      .def("render", &render, py::arg("strip"), py::arg("over") = py::none(),
           "One strip of the picture: two bytes for each pixel, as rgb565() has it, with the low "
           "one first. over: what to draw over, if there is no background: such a strip, as that "
           "of a render3d.Renderer. Without it that is black.")
      .def(
          "picture", &picture_of, py::arg("over") = py::none(),
          "All of the picture: red, green and blue for each pixel, a byte each. over: what to draw "
          "over, if there is no background: such a picture, as that of a render3d.Renderer. "
          "Without it that is black.")
      .def_property_readonly(
          "counts", [](const Renderer &r) { return r.renderer.counts(); },
          "What there was to do since begin()")
      .def_property_readonly("width", [](const Renderer &r) { return r.renderer.config().width; })
      .def_property_readonly("height",
                             [](const Renderer &r) { return r.renderer.config().height; });
}
} // namespace

void py_init_render2d(py::module &m) {
  py::module render_module = m.def_submodule(
      "render2d",
      "A small 2D renderer that needs no frame buffer. x is to the right and y down, so "
      "angles are clockwise.");
  render_module.def(
      "rgb565", &render2d::rgb565, py::arg("red"), py::arg("green"), py::arg("blue"),
      "A color as displays take it: 5 bits of red, 6 of green and 5 of blue. Each is 0 to 255.");
  bind_what_is_drawn(render_module);
  bind_camera(render_module);
  bind_renderer(render_module);
}
