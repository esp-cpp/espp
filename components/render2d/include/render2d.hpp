#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string_view>

#include "render2d_font.hpp"
#include "render2d_types.hpp"
#include "strip_checksum.hpp"

namespace espp {
namespace render2d {
/**
 * @brief Draws images, tile maps, shapes and text, in strips of a few lines at a time.
 *
 * A picture of 320 x 240 takes 150 KB, which a microcontroller mostly has only in slow external
 * memory. A strip of 40 lines takes 25 KB, which fits into its internal memory, and can go to the
 * display as soon as it is done. So it needs no frame buffer.
 *
 * For each picture call begin(), then draw() for each thing in it, and then render() for each of
 * the strips. What is drawn later covers what was drawn before.
 *
 * Often most of a picture is as it was in the last one. has_changed() tells for each strip whether
 * anything in it is not, without drawing it. A strip in which nothing has changed needs neither be
 * drawn nor sent. In one that has, the DirtyRegions of the dirty_regions component finds the part
 * to send.
 *
 * Two tasks, one on each core, can each do some of the strips. Both have to be done before the next
 * begin(), look() or draw().
 *
 * What reaches a million pixels beyond the picture is not drawn, and what is round and larger than
 * some ten thousand pixels may be a little off.
 *
 * It allocates only when it is made. What does not fit into the memory that Config says is left
 * out, and counted in Counts::left_out.
 *
 * \section render2d_ex1 Example
 * \snippet render2d_example.cpp render2d example
 */
class Renderer {
public:
  /// What a renderer is made for.
  struct Config {
    int width{320};         ///< of the picture, pixels, up to 2048
    int height{240};        ///< of the picture, pixels, up to 2048
    int strip_height{40};   ///< lines in a strip; the last one may have fewer
    size_t max_things{128}; ///< how many things there are in view, 112 bytes each
    /// Of all shapes in view, 8 bytes each: a box has 4, a line 2, a ring 1, a part of one 3, and
    /// a polyline as many as it has points. An upright box that has whole pixels only, and neither
    /// round corners nor an outline, takes none.
    size_t max_corners{256};
    size_t max_letters{256}; ///< of all texts in view, 1 byte each
    /// The color where there is nothing. Without one the strip is drawn over what is in it, such as
    /// a strip that render3d has made, with the low byte of a pixel first.
    std::optional<uint16_t> background{0};
  };

  /// What there was to do for a picture.
  struct Counts {
    size_t things{0};   ///< the calls of draw() and those that begin with draw_
    size_t drawn{0};    ///< those of things that are in the picture
    size_t left_out{0}; ///< those for which there was no room, or that have too many corners
  };

  /// @brief Make a renderer, which allocates the memory it needs.
  /// @param config What it is made for.
  explicit Renderer(const Config &config);
  ~Renderer();
  Renderer(const Renderer &) = delete;
  Renderer &operator=(const Renderer &) = delete;

  /// @brief Whether it can draw: the sizes make sense.
  bool is_valid() const { return valid_; }
  /// @brief What it was made for.
  const Config &config() const { return config_; }
  /// @brief How many strips there are to a picture.
  size_t strips() const {
    return valid_ ? static_cast<size_t>((config_.height + config_.strip_height - 1) /
                                        config_.strip_height)
                  : 0;
  }
  /// @brief How many pixels there are in a full strip: the size of the buffer that render() takes.
  size_t strip_pixels() const {
    return valid_ ? static_cast<size_t>(config_.width) * static_cast<size_t>(config_.strip_height)
                  : 0;
  }
  /// @brief The first line of a strip.
  /// @param strip Which one, from 0 at the top.
  /// @return The line, or 0 if there is no such strip.
  int first_line(size_t strip) const {
    return strip < strips() ? static_cast<int>(strip) * config_.strip_height : 0;
  }
  /// @brief How many lines there are in a strip.
  /// @param strip Which one.
  /// @return That many, or 0 if there is no such strip.
  int lines(size_t strip) const {
    return strip < strips() ? std::min(config_.height - first_line(strip), config_.strip_height)
                            : 0;
  }

  /// @brief Begin a new picture: nothing is in it, and clip() is all of it.
  /// @param camera Where it is seen from. With one that is not valid nothing is drawn.
  void begin(const Camera &camera = {});
  /// @brief Go on with another camera, for what is drawn from now on: such as Camera{} for a score
  ///        that stays where it is while the scene moves.
  /// @param camera Where that is seen from.
  void look(const Camera &camera);
  /// @brief Draw only in a part of the picture from now on, until the next begin().
  /// @param area The part, in pixels of the picture, whatever the camera. It may reach beyond it.
  void clip(const Rect &area);
  /// @brief The part of the picture that is drawn in: all of it, or that of clip(). Keep it to go
  ///        back to it.
  const Rect &clip() const { return clip_; }
  /// @brief Where a place in the world is in the picture, with the camera of begin() or look().
  /// @param place The place.
  /// @return Pixels, from the top left corner of the picture.
  Vector to_picture(const Vector &place) const;
  /// @brief Which place in the world is seen at one in the picture, such as where it is touched.
  /// @param place Pixels, from the top left corner of the picture.
  /// @return The place, with the camera of begin() or look(), if that is valid.
  Vector to_world(const Vector &place) const;

  /// @brief Draw an image. Upright and as large as it is, it takes a third of the time.
  /// @param image The image. Its pixels have to stay where they are.
  /// @param frame Where its middle is, and how it is turned.
  /// @param how How large it is, and so on.
  /// @return Whether any of it is to be seen: it is in view, and there was room for it.
  bool draw(const Image &image, const Frame &frame, const Sprite &how = {});
  /// @brief Draw a tile map. One pixel of it is one unit of the world.
  /// @param map The map. Its numbers and the sheet have to stay where they are.
  /// @param at Where its top left corner is.
  /// @param how How large it is, and so on.
  /// @return Whether any of it is to be seen: it is in view, and there was room for it.
  bool draw(const TileMap &map, const Vector &at = {}, const Layer &how = {});

  /// @brief Draw a ball, a bar, a box or a polygon of the collision component, with smooth edges.
  /// @param shape The shape, whose frame is that of the body that has it.
  /// @param frame Where the body is.
  /// @param paint Its color.
  /// @return Whether any of it is to be seen: it is in view, and there was room for it.
  bool draw(const collision::Ball2<float> &shape, const Frame &frame, const Paint &paint);
  /// @brief Draw a bar with round ends, as above.
  bool draw(const collision::Capsule2<float> &shape, const Frame &frame, const Paint &paint);
  /// @brief Draw a box, as above. A radius makes its corners round, and is added to its size.
  bool draw(const collision::Box2<float> &shape, const Frame &frame, const Paint &paint);
  /// @brief Draw a polygon without hollows, as above. Its points can be in any order, up to 16 of
  ///        them. Another one can be made of several.
  bool draw(const collision::HullView2<float> &shape, const Frame &frame, const Paint &paint);
  /// @brief Draw a polygon that has its own points, as above.
  bool draw(const collision::Hull2<float> &shape, const Frame &frame, const Paint &paint) {
    return draw(collision::HullView2<float>{shape.points, shape.radius}, frame, paint);
  }
  /// @brief Draw a ring, a disk or a part of one, with smooth edges.
  /// @param arc What there is of it.
  /// @param frame Where the body is that has it, and how it is turned.
  /// @param paint Its color.
  /// @return Whether any of it is to be seen: it is in view, and there was room for it.
  bool draw(const Arc &arc, const Frame &frame, const Paint &paint);
  /// @brief Draw a line with round ends.
  ///
  /// Whole numbers are between two pixels, and the middle of the first one is at 0.5. So a line
  /// along y = 10 that is 1 wide is half in one row and half in the next, and one along y = 10.5 is
  /// one row.
  /// @param from Where it begins.
  /// @param to Where it ends.
  /// @param width How wide it is, in the world's units.
  /// @param paint Its color.
  /// @return Whether any of it is to be seen: it is in view, and there was room for it.
  bool draw_line(const Vector &from, const Vector &to, float width, const Paint &paint);
  /// @brief Draw lines from each point to the next, with round ends and corners, as one thing: such
  ///        as a signal, or the outline of something that has hollows.
  /// @param points The points, which are copied. For one that is closed the last is the first one.
  /// @param width How wide the lines are, in the world's units.
  /// @param paint Their color.
  /// @param frame Where the body is that has the points.
  /// @return Whether any of it is to be seen: it is in view, and there was room for it.
  bool draw_polyline(std::span<const Vector> points, float width, const Paint &paint,
                     const Frame &frame = {});
  /// @brief Fill a rectangle with colors from one at its top to one at its bottom, such as a sky.
  /// @param area Where it is, in pixels of the picture, whatever the camera.
  /// @param top The color of its first line, RGB565.
  /// @param bottom The color of its last line, RGB565.
  /// @param opacity From 0, not to be seen, to 1.
  /// @return Whether any of it is to be seen: it is in view, and there was room for it.
  bool draw_gradient(const Rect &area, uint16_t top, uint16_t bottom, float opacity = 1.0f);

  /// @brief Write a text. It is always upright, and as large as `size` says, whatever the camera.
  /// @param text The text, which is copied. It can have several lines.
  /// @param at Where its top left corner is.
  /// @param paint Its color.
  /// @param size How large it is: 2 is twice as wide and high.
  /// @param font The font, whose lines have to stay where they are.
  /// @return Whether any of it is to be seen: it is in view, and there was room for it.
  bool draw_text(std::string_view text, const Vector &at, const Paint &paint, int size = 1,
                 const Font &font = kSmallFont);

  /// @brief Whether anything in a strip is not as it was when that was rendered the last time.
  ///
  /// It compares what draw() was told, and the colors of palettes, and does not know of anything
  /// else. So call forget() when the pixels of an image have changed, or its indices, or the
  /// numbers of a tile map, and when a strip that was rendered did not get to the display, or that
  /// was off. And without a background it says nothing of what is below: when that changes too,
  /// render every strip.
  /// @param strip Which one, from 0 at the top.
  /// @return Whether it has to be rendered. Not if there is no such strip.
  bool has_changed(size_t strip) const { return strip < strips() && now_[strip] != shown_[strip]; }
  /// @brief Take all strips as changed until they are rendered again.
  void forget();

  /// @brief Make one strip of the picture.
  /// @param strip Which one, from 0 at the top.
  /// @param pixels Where to: as many as there are in the strip, line by line. RGB565, with the low
  ///        byte first: see swap_bytes(), or DirtyRegions::Config::swap_bytes, for a display that
  ///        wants the high one first.
  /// @return Whether it did: not when the buffer is too small or there is no such strip.
  bool render(size_t strip, std::span<uint16_t> pixels);

  /// @brief What there was to do since begin().
  const Counts &counts() const { return counts_; }

private:
  struct Thing; ///< what a call of draw() put in
  struct Picture;
  struct Tiles;
  struct Outlined;
  struct Letters;
  struct Area;
  struct Placed; ///< where pixels of an image are in the picture
  struct Around; ///< a rectangle
  struct Lines;
  struct Strip; ///< what render() works with

  Rect in_view(const Rect &area) const;
  Thing *put(int left, int top, int right, int bottom, float opacity);
  Thing *put(const Around &around, float opacity);
  Thing *put_shape(const Vector &low, const Vector &high, float radius, float opacity);
  bool put_area(Thing &thing, const Rect &area, uint16_t top, uint16_t bottom);
  void add_to(espp::detail::Checksum &hash, const Image &image);
  void done(const Thing &thing, const espp::detail::Checksum &hash);
  static bool place(const Vector &middle, const Vector &along, float width, float height,
                    float scale_x, float scale_y, float reach, Placed &placed, Around &around);
  bool draw_corners(std::span<const Vector> corners, float radius, const Frame &frame,
                    const Paint &paint);

  static void draw_image(const Thing &thing, const Picture &picture, const Strip &strip);
  static void draw_tiles(const Thing &thing, const Tiles &map, const Strip &strip);
  void draw_shape(const Thing &thing, const Strip &strip) const;
  void draw_plain(const Thing &thing, const Outlined &shape, const Lines &lines,
                  const Strip &strip) const;
  void draw_edges(const Thing &thing, const Outlined &shape, const Lines &lines,
                  const Strip &strip) const;
  template <typename Shape>
  static void draw_outline(const Shape &outline, const Thing &thing, uint16_t color,
                           const Lines &lines, const Strip &strip);
  template <typename Shape>
  static void draw_part(const Shape &shape, const Thing &thing, uint16_t color, const Lines &lines,
                        const Strip &strip);
  void draw_path(const Thing &thing, const Strip &strip) const;
  static void draw_area(const Thing &thing, const Area &area, const Strip &strip);
  void draw_letters(const Thing &thing, const Strip &strip) const;

  Config config_;
  bool valid_{false};
  std::unique_ptr<Thing[]> things_;
  std::unique_ptr<Vector[]> corners_;
  std::unique_ptr<char[]> letters_;
  std::unique_ptr<uint64_t[]> now_;   ///< what is in each strip, as a number
  std::unique_ptr<uint64_t[]> shown_; ///< and what was in it when it was rendered
  espp::detail::PaletteChecksums palettes_{};
  size_t things_used_{0}, corners_used_{0}, letters_used_{0};
  Counts counts_{};

  bool seeing_{false}; ///< whether the camera is valid
  Frame camera_{};
  Vector on_{};
  float zoom_{1};
  Rect clip_{};
};
} // namespace render2d
} // namespace espp
