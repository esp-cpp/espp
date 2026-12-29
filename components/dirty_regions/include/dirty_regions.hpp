#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <numeric>
#include <span>
#include <vector>

namespace espp {
/**
 * @brief Finds out which parts of a picture are not as they were in the last
 * one, so that only those are sent to the display.
 *
 * The bus to a display is often slower than what makes the picture: one of 320
 * x 240 pixels takes 31 ms on SPI at 40 MHz. Where only a few things move, most
 * of that is for pixels that the display already has.
 *
 * It takes a picture in strips of a few lines, in RGB565, whatever they are
 * made with, and needs no memory for the picture before: it keeps a checksum of
 * 4 bytes for each tile of 16 x 8 pixels (2.4 KB for 320 x 240). What has
 * changed becomes a few rectangles, as each of them costs some time of its own:
 * two that are near each other go as one.
 *
 * Two tasks can use it at once, each for other strips.
 *
 * \section dirty_regions_ex1 Example
 * \snippet dirty_regions_example.cpp dirty regions example
 */
class DirtyRegions {
public:
  static constexpr int kTileWidth = 16;     ///< what is compared as one: that many pixels wide
  static constexpr int kTileHeight = 8;     ///< and that many high
  static constexpr size_t kMostRegions = 8; ///< there are no more than that in one strip

  /// What it is made for.
  struct Config {
    int width{320};       ///< of the picture, pixels, up to 2048
    int height{240};      ///< of the picture, pixels, up to 2048
    int strip_height{40}; ///< lines in a strip; the last one may have fewer
    /// How many pixels more to send are worth it to have one region less. Each
    /// takes some time besides that for its pixels: on SPI at 40 MHz the
    /// commands before them take as long as 600 pixels, and what sends them may
    /// have to wait for the one before. 1500 was the fastest with that.
    int region_cost{1500};
    /// Whether take() turns the two bytes of the pixels that are to be sent
    /// round: most displays on SPI want the high one first. Not where what
    /// draws the picture does that already.
    bool swap_bytes{false};
  };

  /// A rectangle that has changed.
  struct Region {
    int x{0};      ///< its first column
    int y{0};      ///< its first line, in the picture
    int width{0};  ///< how many columns
    int height{0}; ///< how many lines
    /// From take(): its pixels, line by line with none between. From find()
    /// there are none.
    const uint16_t *pixels{nullptr};

    /// @brief How many pixels it has.
    size_t count() const { return static_cast<size_t>(width) * static_cast<size_t>(height); }
    /// @brief From take(): its pixels as the bytes that go to the display,
    /// count() * 2 of them.
    const uint8_t *bytes() const { return reinterpret_cast<const uint8_t *>(pixels); }
    bool operator==(const Region &) const = default;
  };

  /// The regions of a strip, from the left to the right: no two share a column.
  class Regions {
  public:
    const Region *begin() const { return regions_.data(); }       ///< the first one
    const Region *end() const { return regions_.data() + size_; } ///< the one after the last
    size_t size() const { return size_; }                         ///< how many there are
    bool empty() const { return size_ == 0; }                     ///< whether nothing has changed
    const Region &operator[](size_t i) const { return regions_[i]; } ///< one of them
    /// @brief How many pixels there are in all of them.
    size_t count() const {
      return std::accumulate(begin(), end(), size_t{0},
                             [](size_t sum, const Region &region) { return sum + region.count(); });
    }

  private:
    friend class DirtyRegions;
    std::array<Region, kMostRegions> regions_{};
    size_t size_{0};
  };

  /// @brief Make one, which allocates the memory that it needs. All of the
  /// first picture is new.
  /// @param config What it is made for.
  explicit DirtyRegions(const Config &config);

  /// @brief Whether the sizes make sense. Without that there are no strips, and
  /// nothing is found.
  bool is_valid() const { return !sums_.empty(); }
  /// @brief What it was made for, with what is too large or too small put
  /// right.
  const Config &config() const { return config_; }
  /// @brief How many strips there are to a picture.
  size_t strips() const {
    return is_valid() ? static_cast<size_t>((config_.height + config_.strip_height - 1) /
                                            config_.strip_height)
                      : 0;
  }

  /// @brief Compare a strip with what was there the last time, and remember it.
  ///
  /// The pixels stay as they are. That is for a picture that is kept, such as
  /// in a frame buffer: give it the lines of one strip after another. (The
  /// lines of a region are not next to each other there.)
  /// @param strip Which one, from 0 at the top.
  /// @param pixels All of its pixels, line by line. What there is behind them
  /// does not count.
  /// @return What has changed, with no `pixels`. Nothing if there is no such
  /// strip, or too few
  ///         pixels.
  Regions find(size_t strip, std::span<const uint16_t> pixels);

  /// @brief The same, and move the pixels of each region together, so that it
  /// can be sent as it is.
  ///
  /// It needs no other memory for that, so the strip is not a picture any more
  /// afterwards. Each region begins at a multiple of 32 bytes from the first
  /// pixel of the strip.
  ///
  /// The regions are in the strip's own memory, so it has to stay as it is
  /// until they are sent. Many displays are still being sent to when the call
  /// for that has returned: then draw the next strip into another buffer, and
  /// take this one again only after something from the other was sent. Where
  /// there are no regions nothing is on its way, and the same buffer can be
  /// used again.
  /// @param strip Which one, from 0 at the top.
  /// @param pixels All of its pixels, line by line. What there is behind them
  /// stays as it is.
  /// @return What has to be sent. Nothing if there is no such strip, or too few
  /// pixels.
  Regions take(size_t strip, std::span<uint16_t> pixels);

  /// @brief Take all of the next picture as new: when something else has drawn
  /// on the display, it
  ///        was off, or a region was not sent. Not while another task is in
  ///        find() or take().
  void forget();
  /// @brief Take a part of the next picture as new. Not while another task is
  /// in find() or take().
  /// @param x The first column of it.
  /// @param y The first line of it, in the picture.
  /// @param width How many columns.
  /// @param height How many lines.
  void forget(int x, int y, int width, int height);

private:
  struct Found; ///< what compare() has found

  int lines(size_t strip) const;
  bool has(size_t strip, size_t pixels) const;
  Found compare(size_t strip, const uint16_t *pixels);
  Regions regions_of(const Found &found, size_t strip) const;

  Config config_;
  size_t across_{0};             ///< how many tiles there are next to each other
  size_t rows_{0};               ///< and rows of them in a strip
  std::vector<uint32_t> sums_{}; ///< of each tile, strip by strip and row by row; 0 is not known
};
} // namespace espp
