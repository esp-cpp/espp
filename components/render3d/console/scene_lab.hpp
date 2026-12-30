#pragma once

// What the Scene Lab page (../web/scene_lab.html) asks of gltf, collision and render3d. It is
// compiled to WebAssembly for the page (scene_lab_wasm.cpp), and to a host test as it is.
//
// There are two things to look at. A model from a glTF file, as a display shows it, with what it
// takes on a microcontroller. And a scene: the room of the crates example (../crates_example), with
// the simulation of that example, in which there can be boxes, balls, capsules and models, that can
// be moved about to see how far they are apart and where they touch.
//
// What it says is JSON. Lengths are m, angles rad, and places in the picture are pixels.

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "gltf.hpp"
#include "render3d.hpp"
#include "render3d_shapes.hpp"

#include "effects.hpp" // of the crates example
#include "shown.hpp"
#include "world.hpp" // of the crates example

namespace espp::scene_lab {
using render3d::Frame;
using render3d::Vector;

/// Where the picture is seen from: round a middle.
struct View {
  float turn{0};  ///< round the vertical, rad
  float above{0}; ///< how high, rad
  float away{1};  ///< how far, as a multiple of where it is all in the picture
  Vector shift{}; ///< the middle, from that of the model or the room
};

/// What a thing in the scene is.
enum class Kind : uint8_t { Box, Ball, Capsule, Model, ModelInBall };

/// What there is in the scene besides the things.
struct Effects {
  bool dark{false};   ///< without the light: then the balls are lamps, and what is hit gives sparks
  bool shadows{true}; ///< from the light
  bool bits{true};    ///< dust, or sparks in the dark
  bool fog{false};
  float sight{8}; ///< how far one can see in the fog, m
};

class Lab {
public:
  static constexpr size_t kMostThings = 48;

  /// Tells how much memory was allocated at the most since it was called with true, beyond what
  /// there was then. Where there is none, how much reading a model takes is not told.
  using MostMemory = size_t (*)(bool begin);

  explicit Lab(MostMemory most_memory = nullptr);
  Lab(const Lab &) = delete; // (what is drawn looks at what it holds)
  Lab &operator=(const Lab &) = delete;

  // ---- the picture ----

  /// Make the picture as large as a display: up to 2048 x 2048.
  bool set_display(int wide, int high);
  int width() const { return width_; }
  int height() const { return height_; }
  /// The picture: red, green, blue and 255 for each pixel.
  const std::vector<uint8_t> &rgba() const { return shown_.rgba(); }

  // ---- a model ----

  /// Read a file, whose bytes it keeps. What it says has what there is in it, or why not, and the
  /// pictures that it could not read as they are no PNG: give those with set_picture(), and then
  /// reopen().
  /// @param beside If it was put together from a .gltf and files beside it: how many bytes the
  ///        .gltf has, which has to be in memory as well while it is read. Else 0.
  std::string open(std::vector<uint8_t> file, int largest_texture, size_t beside = 0);
  /// Read the same file again, with other textures.
  std::string reopen(int largest_texture);
  /// The bytes of a picture that open() asked for.
  std::span<const uint8_t> picture_file(size_t picture) const;
  /// What a picture looks like: four bytes for each pixel.
  bool set_picture(size_t picture, int wide, int high, std::span<const uint8_t> pixels);
  /// Draw the model, and tell what that takes: a renderer with room for what was in view at the
  /// most since it was opened or the display was changed, and some more.
  std::string draw_model(const View &view);
  /// The program that draws the same picture.
  std::string program() const;

  // ---- a scene ----

  /// Begin with an empty room, or with the crates of the example.
  void reset(bool with_crates);
  /// Put something in.
  /// @param size Half the size of a box along each axis; the radius of a ball; the radius of a
  ///        capsule, and half the length of its straight part; half the longest side of a model.
  /// @return What it is known by, or -1 if there is no room, or no model.
  int add(Kind kind, const Vector &size);
  bool remove(int id);
  bool resize(int id, const Vector &size);
  bool place(int id, const Vector &position);
  /// Turn it a little further about an axis of the room.
  bool turn(int id, const Vector &axis, float angle);
  /// How it looks: what is in a file stays as it is there.
  /// @param opacity Of what can be seen through, or adds its light.
  bool paint(int id, uint16_t color, render3d::Blend blend, float opacity);
  /// Make a box of wood again, as it is at first.
  bool make_wooden(int id);
  /// All that there is.
  std::string things() const;

  /// What is there in the picture, seen as it was drawn last. It is held until release().
  /// @return What it is known by, or -1.
  int grab(float x, float y);
  /// Bring what is held there: as far away as it was, or on the level that it is on. While time
  /// goes on it is pulled there, by step(). If not, `settle` puts it there.
  bool drag(float x, float y, bool level, bool settle);
  void release() { held_.reset(); }

  void set_gravity(const Vector &gravity);
  /// Push everything a little up, since without gravity nothing moves by itself.
  void stir();
  /// Throw a ball toward a place in the picture.
  void throw_ball(float x, float y);
  void set_effects(const Effects &effects);
  /// Let time go on.
  void step(float seconds);

  /// Draw the scene, and tell what that takes.
  std::string draw_scene(const View &view);
  /// How a program draws all of that: not each thing, but one of each kind.
  /// @param id The thing whose looks it has.
  std::string scene_program(int id) const;
  /// Where things touch, how far the one that is asked about is from the others, and where all of
  /// that is in the picture that was drawn last.
  std::string look(int id) const;

private:
  struct Picture {
    std::vector<uint8_t> file{}, pixels{};
    int width{0}, height{0};
  };
  /// What a model is made of.
  struct Source {
    std::vector<uint8_t> file{};
    std::vector<Picture> pictures{}; ///< those in it that are no PNG
    size_t beside{0};
  };
  struct Thing {
    int id{0};
    Kind kind{Kind::Box};
    Vector size{};
    render3d::Shape shape{};
    render3d::Material material{};
    std::shared_ptr<Source> source{}; ///< of a model
    float natural{0};                 ///< half its longest side in the file
    std::unique_ptr<const gltf::Model> model{};
    bool thrown{false};
    render3d::Shape disc{}; ///< of a ball: what its shadow is that of
  };
  struct Held {
    int id{0};
    float ahead{0};  ///< how far in front of the camera it was grabbed, m
    float height{0}; ///< and how high up
    Vector offset{}; ///< from there to its middle
    std::optional<Vector> to{};
  };

  gltf::Result read(Source &source, gltf::Model &model, float scale) const;
  std::string tell_model(gltf::Result result) const;
  /// @param begin Begins a picture with the camera, and puts into it what there is.
  void draw(const render3d::Camera &camera, const auto &begin);
  std::string tell_drawn(size_t renderer_bytes) const;
  /// The camera that looks from a place at another, and what a program says to have it.
  struct Seen {
    std::string text{};
    render3d::Camera camera{};
  };
  static Seen seen(const Vector &from, const Vector &at, float away, float beside);

  size_t walls() const { return walls_.size(); }
  std::optional<size_t> index_of(int id) const;
  crates::Body &body(size_t index) { return world_->bodies()[walls() + index]; }
  const crates::Body &body(size_t index) const { return world_->bodies()[walls() + index]; }
  /// What a thing collides as, there.
  crates::Body body_of(const Thing &thing, const Vector &position) const;
  /// @param source What to make a model of, and how large it is there.
  std::unique_ptr<Thing> make(Kind kind, const Vector &size, std::shared_ptr<Source> source,
                              float natural) const;
  void build_world(std::span<const crates::Body> bodies);
  void put(crates::Body &one, const Vector &position) const;
  void draw_shadows(render3d::Renderer &renderer) const;
  std::optional<Vector> ray(float x, float y) const;
  std::optional<std::array<float, 2>> in_picture(const Vector &point) const;

  int width_{0}, height_{0};
  std::unique_ptr<render3d::Renderer> renderer_{};
  std::vector<uint16_t> pixels_{}, depths_{};
  Shown shown_{};
  render3d::Camera camera_{};

  std::shared_ptr<Source> source_{};
  int largest_texture_{128};
  std::unique_ptr<gltf::Model> model_{};
  MostMemory most_memory_{nullptr};
  size_t reading_bytes_{0};
  render3d::Renderer::Counts most_{}; ///< in view, of the model
  std::string seen_{};                ///< how a program says what it is seen by

  std::unique_ptr<crates::World> world_{};
  std::vector<crates::Body> walls_{};
  Vector half_{}; ///< half the room's size: its middle is above the floor by as much
  render3d::Shape room_{};
  std::array<std::vector<uint16_t>, 2> inward_{};
  std::array<render3d::Shape, 2> fine_room_{}; ///< the same of small pieces, for the lamps
  Effects effects_{};
  crates::Bits bits_{};
  std::vector<std::unique_ptr<Thing>> things_{};
  int next_id_{1};
  size_t next_thrown_{0};
  std::optional<Held> held_{};
};
} // namespace espp::scene_lab
