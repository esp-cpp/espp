#pragma once

// The display of the Scene Lab. As with a real one, only what has changed since the last picture is
// sent to it: see the DirtyRegions of dirty_regions. So the page shows what would be seen there,
// and can tell how much had to be sent for it.

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "dirty_regions.hpp"

#include "saying.hpp"

namespace espp::scene_lab {
class Shown {
public:
  /// Take a display of another size, on which there is nothing yet.
  void resize(int wide, int high, int strip_height) {
    width_ = static_cast<size_t>(wide);
    dirty_ = DirtyRegions({.width = wide, .height = high, .strip_height = strip_height});
    rgba_.assign(4 * width_ * static_cast<size_t>(high), 255);
    begin();
  }
  /// The picture: red, green, blue and 255 for each pixel.
  const std::vector<uint8_t> &rgba() const { return rgba_; }

  /// Begin the next picture.
  void begin() {
    regions_.clear();
    strips_ = 0;
  }
  /// A strip of it was made. Send what has changed in it.
  /// @param pixels All of its pixels, which are moved about.
  void take(size_t strip, std::span<uint16_t> pixels) {
    strips_++;
    for (const auto &region : dirty_.take(strip, pixels)) {
      regions_.push_back(region);
      const uint16_t *from = region.pixels;
      for (int y = region.y; y < region.y + region.height; y++) {
        uint8_t *to = &rgba_[4 * (static_cast<size_t>(y) * width_ + static_cast<size_t>(region.x))];
        for (int x = 0; x < region.width; x++, to += 4) {
          const uint32_t pixel = *from++;
          to[0] = static_cast<uint8_t>((pixel >> 11) * 255 / 31);
          to[1] = static_cast<uint8_t>((pixel >> 5 & 63) * 255 / 63);
          to[2] = static_cast<uint8_t>((pixel & 31) * 255 / 31);
        }
      }
    }
  }
  /// Tell what was sent for this picture: [x, y, width, height] of each part, and of how many
  /// strips that is.
  void tell(Json &json) const {
    json.key("strips_made").number(strips_).key("strips").number(dirty_.strips());
    json.key("sent").open('[');
    for (const auto &region : regions_)
      json.open('[')
          .number(region.x)
          .number(region.y)
          .number(region.width)
          .number(region.height)
          .close(']');
    json.close(']');
  }

private:
  size_t width_{0}, strips_{0};
  DirtyRegions dirty_{{}};
  std::vector<uint8_t> rgba_{};
  std::vector<DirtyRegions::Region> regions_{};
};
} // namespace espp::scene_lab
