#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>

#include "render3d_types.hpp"
#include "strip_checksum.hpp"

namespace espp {
namespace render3d {
/**
 * @brief Draws meshes, with textures and light, in strips of a few lines at a time.
 *
 * A picture of 320 x 240 with its depths takes 300 KB, which a microcontroller has only in slow
 * external memory. A strip of 40 lines with its depths takes 50 KB, which fits into its internal
 * memory, and can go to the display as soon as it is done. So it needs no frame buffer, and is a
 * lot faster than with one.
 *
 * For each picture call begin(), then draw() for each thing in it, and then render() for each of
 * the strips, into the same buffers again and again or into two by turns, one of which is on its
 * way to the display meanwhile. render() changes nothing of the renderer, but for which strip was
 * made: two tasks, one on each core, can each do some of the strips, with buffers of their own,
 * which takes little more than half the time. Both have to be done before the next begin() or
 * draw(), which do change it.
 *
 * Light can have a color, and there can be lamps. That costs something for each vertex, and with a
 * texture also for each pixel on which a light falls that is not white or gray.
 *
 * What is nearer hides what is further away, whatever the order they are drawn in, or it can be
 * seen through: see Material::blend. Things that reach out of the picture or behind the camera are
 * cut off where they do.
 *
 * It allocates only when it is made, and takes the memory that Config says, or what it is given.
 * What does not fit into that is left out, and counted in Counts::left_out.
 *
 * On a computer it is the same, but there can be more in a picture, for which Config has to say so.
 *
 * \section render3d_ex1 Example
 * \snippet render3d_example.cpp render3d example
 */
class Renderer {
public:
  /// What a renderer is made for.
  struct Config {
    int width{320};       ///< of the picture, pixels, up to 2048
    int height{240};      ///< of the picture, pixels, up to 2048
    int strip_height{40}; ///< lines in a strip, for up to 250 strips; the last may have fewer
    /// Of all that is in view, 24 bytes each, up to 65536, or 16 million on a computer.
    size_t max_vertices{2048};
    /// Of all that is in view and faces the camera, 8 bytes each, or 16 on a computer.
    size_t max_triangles{2048};
    /// How many things there are in view, 38 bytes each, or some more. A shadow is one as well, and
    /// so are all sprites of a call.
    size_t max_meshes{128};
    /// The color where there is nothing. Without one the strip is drawn over what is in it, with
    /// the low byte of a pixel first.
    std::optional<uint16_t> background{0};
    /// Whether the display wants the high byte of a pixel first, as most of those on SPI do.
    bool swap_bytes{false};
  };

  /// What there was to do for a picture.
  struct Counts {
    size_t meshes{0};          ///< the calls of draw(), draw_sprites() and draw_shadow()
    size_t meshes_drawn{0};    ///< those of things that are at least partly in view
    size_t triangles{0};       ///< how many triangles those have
    size_t triangles_drawn{0}; ///< those that are in view and face the camera
    size_t vertices{0};        ///< how many vertices they took
    size_t left_out{0};        ///< the meshes, sprites and triangles for which there was no room
  };

  /// @brief Make a renderer, which allocates the memory it needs.
  /// @param config What it is made for.
  explicit Renderer(const Config &config);
  /// @brief Make a renderer in memory of your own: internal memory, for which it is worth it.
  /// @param config What it is made for.
  /// @param memory memory_needed() bytes, which have to outlive it.
  Renderer(const Config &config, std::span<std::byte> memory);
  ~Renderer();
  Renderer(const Renderer &) = delete;
  Renderer &operator=(const Renderer &) = delete;

  /// @brief How much memory a renderer takes.
  /// @param config What it is made for.
  /// @return Bytes.
  static size_t memory_needed(const Config &config);

  /// @brief Whether it can draw: the sizes make sense, and the memory is enough.
  bool is_valid() const { return valid_; }
  /// @brief What it was made for.
  const Config &config() const { return config_; }
  /// @brief How many strips there are to a picture.
  size_t strips() const {
    return valid_ ? static_cast<size_t>((config_.height + config_.strip_height - 1) /
                                        config_.strip_height)
                  : 0;
  }
  /// @brief How many pixels there are in a full strip: the size of the buffers that render() takes.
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

  /// The most lamps that shine on a thing at a time.
  static constexpr size_t kMostLamps = 8;

  /// @brief Begin a new picture: nothing is in it.
  /// @param camera Where it is seen from. With one that is not valid nothing is drawn.
  /// @param light The light that falls on it.
  /// @param lamps And others that are at a place, as many as you like. They have to stay where they
  ///        are, and as they are, until the last draw(). If more than kMostLamps of them reach a
  ///        thing the first ones count for it.
  /// @param fog What is in the air, or nothing.
  void begin(const Camera &camera, const Light &light = {}, std::span<const Lamp> lamps = {},
             const std::optional<Fog> &fog = {});

  /// @brief Put a thing into the picture.
  /// @param mesh Its surface.
  /// @param frame Where it is.
  /// @param material What it looks like. It and its texture are copied, but the pixels and the
  /// palette
  ///        of that have to stay where they are until the last render().
  /// @return Whether any of it is to be seen: it is in view, and there was room for it.
  bool draw(const Mesh &mesh, const Frame &frame, const Material &material = {});

  /// @brief Put pictures that face the camera into it: sparks, puffs of smoke or trees.
  ///
  /// They have no side that is away from the light, so with Material::lit all of it counts wherever
  /// it comes from. All of a call are one thing: with Blend::Mix they go over each other the
  /// furthest first by where their middles are, and of those that are as far away the last one is
  /// on top. Over other things they go by how far away they are on average.
  ///
  /// Each takes 2 triangles and 4 vertices, or 5 with Blend::Mix, and a few more if it reaches
  /// right before the camera.
  /// @param sprites Where they are, how large, and of which color. They are only looked at now.
  /// @param material What they look like: its color does not count, as each has its own.
  /// @return Whether any of them is to be seen.
  bool draw_sprites(std::span<const Sprite> sprites, const Material &material = {});

  /// @brief Put the shadow of a thing on something flat, such as a floor. It is drawn over all that
  ///        cannot be seen through, and where several of them are on each other it is no darker:
  ///        there it is as dark as the first of them.
  ///
  /// What it falls on has to be drawn as well, and hides it where it ends if there is something in
  /// front. It takes as many vertices and triangles as the thing does, so a simpler mesh may do.
  /// @param mesh The surface of the thing. It is best closed: see Shadow::two_sided.
  /// @param frame Where it is.
  /// @param shadow What it falls on, and how dark it is.
  /// @return Whether any of it is to be seen. There is none if the Light or the camera is behind
  ///         what it would fall on, or the light comes from right beside it.
  bool draw_shadow(const Mesh &mesh, const Frame &frame, const Shadow &shadow = {});

  /// @brief Whether anything in a strip is not as it was when that was rendered the last time.
  ///
  /// It tells that from what draw() was given, and the colors of palettes, which takes next to no
  /// time, and does not look at any pixels. So call forget() when anything else has changed: the
  /// vertices, the triangles or the colors of a mesh that stays at the same place in memory, or of
  /// another one that is where a former one was, and the pixels of a texture likewise. Also when a
  /// strip that was rendered did not get to the display, or that was off. And without a background
  /// it says nothing of what is below: when that changes too, render every strip.
  ///
  /// It goes by what was rendered last, so with two frame buffers that take turns it is of no use:
  /// each of them has only every other picture. Two tasks can call it at a time, as render(), each
  /// for the strips that it makes.
  /// @param strip Which one, from 0 at the top.
  /// @return Whether it has to be rendered. Not if there is no such strip.
  bool has_changed(size_t strip) const {
    return strip < strips() && sum_of(strip) != sums_[strip].shown();
  }
  /// @brief Take all strips as changed until they are rendered again. Not while another task is in
  ///        render().
  void forget();

  /// @brief Make one strip of the picture.
  /// @param strip Which one, from 0 at the top.
  /// @param pixels Where to: strip_pixels() of them, line by line.
  /// @param depths As many, for its own use.
  /// @return Whether it did: not when a buffer is too small or there is no such strip.
  bool render(size_t strip, std::span<uint16_t> pixels, std::span<uint16_t> depths) const;

  /// @brief What there was to do since begin().
  const Counts &counts() const { return counts_; }

private:
  /// A corner on the screen. `inverse` is the nearest that is drawn / how far ahead it is, and 0
  /// where it is not in view, or so far beside it that it is not known well enough: then its
  /// triangles have to be cut.
  struct Point {
    float x{0}, y{0}, inverse{0};
    float u{0}, v{0}; ///< in pixels of the texture
    /// Red, green and blue: the color, or with a texture how much of each falls on it. And how much
    /// of it there is, if it does not cover what is behind it.
    std::array<uint8_t, 4> shade{};
  };
  /// The same in the camera's frame, for what has to be cut.
  struct Corner {
    Vector at{};
    float u{0}, v{0};
    std::array<float, 3> shade{};
  };
  struct Triangle {
    std::array<detail::Number, 3> points{};
    uint8_t first{0}, last{0}; ///< the strips it is in
  };
  /// What a call of draw() put in.
  struct Batch {
    const uint16_t *colors{nullptr}; ///< the texture's own ones, or those of its palette
    const uint8_t *indices{nullptr};
    const uint8_t *opacity{nullptr};
    uint16_t opacities{0}; ///< how many of the palette's colors have one
    uint16_t left_out{0};  ///< a color that is
    bool transparent : 1 = false;
    bool is_raised : 1 = false; ///< whether it is a hair nearer than it is: see fill()
    /// Of a pixel of the texture: its color, or an index of 8 or 4. Or 0 if there is no texture.
    uint8_t bits{0};
    uint8_t log2_width{0}, log2_height{0};
    Blend blend{Blend::Cover};
    enum class Kind : uint8_t { Mesh, Sprites, Shadow } kind{Kind::Mesh};
    uint8_t first{255}, last{0}; ///< the strips it is in
    float nearest{0};            ///< how far away it is at the least, or its middle
    uint32_t triangles{0}, count{0};
  };
  /// What is in a strip, as a number.
  struct Sum {
    uint64_t now{0};
    /// And what was in it when it was rendered, or 0. (Two tasks may render the same strip, and set
    /// this to the same number. In halves, as a microcontroller has 32 bits)
    std::array<std::atomic<uint32_t>, 2> halves{};
    bool over{false}; ///< whether there is anything but shadows that can be seen through

    uint64_t shown() const {
      return halves[0].load(std::memory_order_relaxed) |
             uint64_t{halves[1].load(std::memory_order_relaxed)} << 32;
    }
    void set_shown(uint64_t sum) {
      halves[0].store(static_cast<uint32_t>(sum), std::memory_order_relaxed);
      halves[1].store(static_cast<uint32_t>(sum >> 32), std::memory_order_relaxed);
    }
  };
  struct Drawing; ///< what draw() works with
  struct Strip;   ///< and render()
  struct Surface;
  struct Line;

  using Checksum = espp::detail::Checksum;

  void set_up(std::span<std::byte> memory);
  uint64_t sum_of(size_t strip) const;
  void add_look(Checksum &sum, const Drawing &drawing);
  Checksum sum_of(const Drawing &drawing);
  void set_fog(const Fog &fog);
  bool is_in_view(const Vector &center, float radius) const;
  std::array<float, 3> light_round(const Vector &place) const;
  Batch *new_batch(const Material &material, Blend blend);
  void add(const Drawing &drawing);
  bool finish(const Drawing &drawing, const Checksum &sum);
  Corner corner(const Drawing &drawing, size_t vertex) const;
  Point project(const Drawing &drawing, const Corner &from, float most_beside) const;
  void locate(Point &point, const Vector &at, float most_beside) const;
  void cut(const Drawing &drawing, std::span<const detail::Number> shape);
  bool put(const Drawing &drawing, const std::array<detail::Number, 3> &points);
  void sort_triangles(Triangle *first, Triangle *last, bool two_sided) const;
  void sort_sprites(Triangle *first, Triangle *last) const;
  void fill(const Batch &batch, const Triangle &triangle, const Strip &strip) const;
  /// What draws some lines of a triangle.
  using DrawLines = void (*)(const Surface &surface, const Line *line, const Line *last);
  template <bool kShaded>
  static void draw_colored(const Surface &surface, const Line *line, const Line *last);
  template <int kBits, detail::Shine kShine, detail::Holes kHoles>
  static void draw_textured_line(const Surface &surface, const Line &line);
  static void light_up(const Surface &surface, const Line &line, const uint16_t *colors);
  static void call_light_up(const Surface &surface, const Line &line, const uint16_t *colors);
  template <int kBits, detail::Shine kShine, detail::Holes kHoles>
  static void draw_textured(const Surface &surface, const Line *line, const Line *last);
  static void draw_even(const Surface &surface, const Line &line);
  static void draw_over(const Surface &surface, const Line *line, const Line *last);

  Config config_;
  bool valid_{false};
  std::unique_ptr<std::byte[]> own_{};
  Point *points_{nullptr};
  Triangle *triangles_{nullptr};
  Batch *batches_{nullptr};
  Sum *sums_{nullptr}; ///< of each strip
  /// The batches: the nearest first, and then those that can be seen through, the furthest first.
  detail::Number *order_{nullptr};
  size_t points_used_{0}, triangles_used_{0}, batches_used_{0};
  size_t covering_{0}; ///< how many of the batches cannot be seen through
  Counts counts_{};

  bool seeing_{false}; ///< whether the camera is valid
  Frame camera_{};
  float nearest_{0}, furthest_{0};
  float scale_{0}; ///< how large something of 1 is on the screen, 1 ahead
  float middle_x_{0}, middle_y_{0};
  float slope_x_{0}, slope_y_{0}; ///< the sides of the view: x <= slope * z
  float across_x_{0},
      across_y_{0}; ///< and how far something is beyond them, for each x - slope * z
  Vector light_{};
  std::array<float, 3> sun_{}, ambient_{}; ///< how much there is of red, green and blue
  std::span<const Lamp> lamps_{};
  bool foggy_{false};
  float seen_to_{0}; ///< what is further away than that is not to be seen
  Fog fog_{};
  float fog_nearest_{0}; ///< the camera's when that was set
  bool shadows_{false};  ///< whether there is any in the picture
  Checksum view_{};      ///< how it is seen: what counts for all things
  espp::detail::PaletteChecksums palettes_{};
  std::array<uint8_t, 256> clearer_{}; ///< what is left in it, of 32, by the upper half of a depth
};
} // namespace render3d
} // namespace espp
