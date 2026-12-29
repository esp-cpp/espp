#pragma once

// What the bindings that draw have in common (render2d_bindings.cpp, render3d_bindings.cpp): bytes
// from python, and pixels as python has them, a byte for each color.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string_view>
#include <vector>

#include <pybind11/pybind11.h>

#include "format.hpp"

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
/// Without a palette there are no indices that could have fewer than 8 bits.
inline void check_no_indices(int bits) {
  if (bits != 8)
    throw std::invalid_argument("without a palette each pixel has four bytes, and no other bits");
}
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

/// Pixels that are the numbers of colors in a palette, and the palette.
struct Indexed {
  struct Colors {
    std::vector<uint16_t> colors{};
    std::vector<uint8_t> opacity{};
  };
  std::shared_ptr<const std::vector<uint8_t>> indices{};
  std::shared_ptr<const Colors> palette{};
};
/// @param rgba Four bytes for each color: red, green, blue and how opaque.
/// @param bits How many an index has.
inline std::shared_ptr<const Indexed::Colors> palette_from(Bytes rgba, int bits) {
  const size_t most = size_t{1} << bits, count = rgba.size() / 4;
  if (count == 0 || count > most || rgba.size() % 4 != 0)
    throw std::invalid_argument(fmt::format(
        "a palette has 1 to {} colors, four bytes for each, and not {} bytes", most, rgba.size()));
  auto palette = std::make_shared<Indexed::Colors>();
  palette->colors.resize(most); // (what an index may say has to be there)
  for (size_t i = 0; i < count; i++) {
    const uint8_t *const from = &rgba[4 * i];
    palette->colors[i] = render2d::rgb565(from[0], from[1], from[2]);
    if (from[3] < 255) {
      palette->opacity.resize(i + 1, 255);
      palette->opacity[i] = from[3];
    }
  }
  return palette;
}
inline Indexed indexed_from(int width, int height, Bytes indices, Bytes palette, int bits,
                            bool holes) {
  if (bits != 4 && bits != 8)
    throw std::invalid_argument(fmt::format("an index has 8 bits or 4, and not {}", bits));
  if (holes)
    throw std::invalid_argument("with a palette it is its colors that say what is left out");
  const size_t count = static_cast<size_t>(width) * static_cast<size_t>(height),
               size = bits == 8 ? count : (count + 1) / 2;
  if (indices.size() != size)
    throw std::invalid_argument(fmt::format("{} x {} indices of {} bits are {} bytes, and not {}",
                                            width, height, bits, size, indices.size()));
  return {.indices = std::make_shared<const std::vector<uint8_t>>(indices.begin(), indices.end()),
          .palette = palette_from(palette, bits)};
}

/// Red, green and blue of a pixel, a byte each.
inline void to_rgb(uint16_t color, uint8_t *to) {
  to[0] = static_cast<uint8_t>((color >> 11) * 255 / 31);
  to[1] = static_cast<uint8_t>((color >> 5 & 63) * 255 / 63);
  to[2] = static_cast<uint8_t>((color & 31) * 255 / 31);
}

} // namespace py_detail
} // namespace espp
