#pragma once

// What the bindings that draw have in common (render2d_bindings.cpp, render3d_bindings.cpp): bytes
// from python, and pixels as python has them, a byte for each color.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

#include <pybind11/pybind11.h>

#include "render2d_types.hpp"

namespace espp {
namespace py_detail {

using Bytes = std::span<const uint8_t>;

/// Bytes that stay as they are: python's own, or a copy of what is not of that kind.
class Data {
public:
  explicit Data(const pybind11::buffer &data)
      : bytes_(PyBytes_Check(data.ptr())
                   ? pybind11::reinterpret_borrow<pybind11::bytes>(data)
                   : pybind11::reinterpret_steal<pybind11::bytes>(PyBytes_FromObject(data.ptr()))) {
    if (!bytes_)
      throw pybind11::error_already_set();
  }
  Bytes view() const {
    const std::string_view view(bytes_);
    return Bytes(reinterpret_cast<const uint8_t *>(view.data()), view.size());
  }

private:
  pybind11::bytes bytes_;
};

/// Bytes that are still to be written, which only who has just made them may do.
inline pybind11::bytes empty_bytes(size_t size) {
  return pybind11::bytes(static_cast<const char *>(nullptr), size);
}
inline uint8_t *writable(const pybind11::bytes &bytes) {
  return reinterpret_cast<uint8_t *>(PyBytes_AS_STRING(bytes.ptr()));
}

/// Pixels as a display takes them, and the color that says that one is left out, if any is.
struct Pixels {
  std::vector<uint16_t> colors{};
  std::optional<uint16_t> transparent{};
};
/// From red, green, blue and how opaque, a byte each.
/// @param rgba Four bytes for each pixel.
/// @param holes Whether to leave out those that are less than half opaque.
inline Pixels from_rgba(Bytes rgba, bool holes) {
  constexpr uint16_t kHole = 0xf81f;
  Pixels pixels{.colors = std::vector<uint16_t>(rgba.size() / 4)};
  for (size_t i = 0; i < pixels.colors.size(); i++) {
    const uint8_t *const from = &rgba[4 * i];
    uint16_t &color = pixels.colors[i];
    color = render2d::rgb565(from[0], from[1], from[2]);
    if (!holes)
      continue;
    if (from[3] < 128) {
      color = kHole;
      pixels.transparent = kHole;
    } else if (color == kHole) {
      color--; // (one that is there must not look like one that is not)
    }
  }
  return pixels;
}

/// Red, green and blue of a pixel, a byte each.
inline void to_rgb(uint16_t color, uint8_t *to) {
  to[0] = static_cast<uint8_t>((color >> 11) * 255 / 31);
  to[1] = static_cast<uint8_t>((color >> 5 & 63) * 255 / 63);
  to[2] = static_cast<uint8_t>((color & 31) * 255 / 31);
}

} // namespace py_detail
} // namespace espp
