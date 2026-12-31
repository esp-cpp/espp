#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include "render2d.hpp"

#include "kept.h"
#include "pixel_data.h"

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
/// A font, and its lines, but for the one that is built in.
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
