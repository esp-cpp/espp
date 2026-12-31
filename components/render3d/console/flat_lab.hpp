#pragma once

// What the 2D tab of the Scene Lab page (../web/scene_lab.html) asks of render2d. As scene_lab.hpp
// it is compiled to WebAssembly for the page, and to a host test as it is.
//
// There are two things to look at. A scene that is put together on the page, of images, shapes and
// texts, with the program that draws it. And the table of render2d's pinball example, to play on.
//
// What it says is JSON. Places are pixels, angles rad.

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "render2d.hpp"

#include "shown.hpp"
#include "table.hpp" // of render2d's pinball example

namespace espp::scene_lab {
class FlatLab {
public:
  using Vector = render2d::Vector;
  static constexpr size_t kMostThings = 48, kMostLetters = 64;
  static constexpr int kMostPixels = 1024; ///< how wide and how high an image can be

  enum class Kind : uint8_t { Image, Ball, Box, Bar, Text };

  /// How a thing is.
  struct Look {
    Vector at{};    ///< its middle, or the top left corner of a text
    float angle{0}; ///< how far it is turned, clockwise. Not a text
    /// How large it is. An image and a text: how many times as large as it is. A ball: its radius.
    /// A box: half its width, half its height, and the radius of its corners, which is a part of
    /// both. A bar: half its length, and its radius, which is a part of that.
    std::array<float, 3> size{};
    uint16_t color{0xffff}; ///< not of an image
    float opacity{1};
    bool flip_x{false}, flip_y{false}; ///< an image
  };
  /// Where it is all seen from.
  struct View {
    std::optional<Vector> middle{}; ///< what is in the middle of the picture, if not what is there
                                    ///< when a unit is a pixel and (0, 0) the top left corner
    float zoom{1};
    float angle{0};
  };

  FlatLab();

  /// Make the picture as large as a display: up to 2048 x 2048.
  bool set_display(int wide, int high);
  /// The picture: red, green, blue and 255 for each pixel.
  const std::vector<uint8_t> &rgba() const { return shown_.rgba(); }

  // ---- an image ----

  /// Take an image, which is the one that is put in from now on. One that is in the scene already,
  /// pixel by pixel, is that one again.
  /// @param name What its file is called: a program calls it after that.
  /// @param bytes Four for each pixel: red, green, blue and how opaque it is.
  /// @param colors 16 or 256 for a palette of that many, or 0 for any.
  /// @param soft Whether pixels can be half transparent, with a palette. If not, they are there or
  ///        not.
  /// @param again Whether it is the same as the one before, but for how large it is and its colors:
  ///        then the things that are made of it change as well.
  /// @return Whether it did: not if its size makes no sense.
  bool set_image(std::string_view name, int wide, int high, std::span<const uint8_t> bytes,
                 int colors, bool soft, bool again);
  /// How large it is, and what it takes.
  std::string tell_image() const;
  /// A header with it, for a program.
  std::string image_header() const;
  /// And one with all images that program() draws.
  std::string images_header() const;

  // ---- a scene ----

  /// Take everything out, or begin with some things.
  void reset(bool with_things);
  /// Put something in.
  /// @return What it is known by, or -1 if there is no room, or no image.
  int add(Kind kind, const Vector &at);
  bool remove(int id);
  bool change(int id, const Look &look);
  bool write(int id, std::string_view text);
  /// Put it before all others, or behind them.
  bool move(int id, bool to_front);
  void set_ground(bool there) { ground_ = there; }
  void set_view(const View &view);
  /// All that there is, from behind to the front.
  std::string things() const;

  /// What is there in the picture, as it was drawn last. It is held until release().
  /// @return What it is known by, or -1.
  int grab(float x, float y);
  /// Bring what is held there.
  bool drag(float x, float y);
  void release() { held_.reset(); }

  /// Draw the scene, and tell what that takes.
  std::string draw();
  /// The program that draws the same picture.
  std::string program() const;

  // ---- the pinball table ----

  /// Begin again, with another ball.
  void new_table() { table_ = std::make_unique<pinball::Table>(); }
  /// Let time go on, and draw the table. The display has to be as large as that is.
  std::string play(float seconds, const pinball::Controls &controls);

private:
  /// An image, as it would be in the flash of a microcontroller.
  struct Picture {
    std::string name{};
    int width{0}, height{0};
    std::vector<uint16_t> pixels{};
    std::optional<uint16_t> transparent{};
    int bits{0};                    ///< of an index, if there is a palette
    std::vector<uint8_t> indices{}; ///< and then these, and no pixels
    std::vector<uint16_t> colors{};
    std::vector<uint8_t> opacity{};

    render2d::Image image() const;
    size_t bytes() const;
    bool operator==(const Picture &) const = default;
  };
  static std::string header_of(const std::vector<const Picture *> &pictures);
  /// The images in the scene, each of them once.
  std::vector<const Picture *> pictures() const;
  struct Thing {
    int id{0};
    Kind kind{Kind::Ball};
    Look look{};
    std::string text{};
    std::shared_ptr<Picture> picture{}; ///< of an image
  };
  struct Held {
    int id{0};
    Vector offset{}; ///< from where it was grabbed to its place
  };
  /// What a renderer has to have room for.
  struct Room {
    size_t things{0}, corners{0}, letters{0};
  };

  static void take_colors(Picture &to, std::span<const uint8_t> bytes, bool soft);
  std::optional<size_t> index_of(int id) const;
  bool is_there(const Thing &thing, const Vector &place, const Vector &in_picture) const;
  std::array<Vector, 4> corners_of(const Thing &thing) const;
  Room room() const;
  void put_in(const Thing &thing);
  /// Make the strips in which anything has changed, and send that.
  void make_strips();
  bool is_moved() const { return view_.middle || view_.zoom != 1 || view_.angle != 0; }
  render2d::Camera camera() const;

  int width_{0}, height_{0};
  std::unique_ptr<render2d::Renderer> renderer_{};
  std::vector<uint16_t> pixels_{};
  Shown shown_{};

  std::shared_ptr<Picture> picture_{}; ///< the image that is put in from now on
  std::vector<Thing> things_{};
  int next_id_{1};
  bool ground_{true};
  View view_{};
  std::optional<Held> held_{};
  std::unique_ptr<pinball::Table> table_{};
};
} // namespace espp::scene_lab
