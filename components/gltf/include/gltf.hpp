#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <limits>
#include <memory>
#include <new>
#include <span>
#include <string>
#include <string_view>

#include "render3d.hpp"

namespace espp {
/// Reads models from glTF 2.0 files.
namespace gltf {
/// @brief How it went.
enum class Result {
  Good,        ///< there it is; Model::Counts tells whether something of it is left out
  NoFile,      ///< the file, or one that belongs to it, is not there
  NotGltf,     ///< the file is of another kind, or of another version
  Damaged,     ///< it ends too early, or it contradicts itself
  NoMemory,    ///< there is not enough for it, or it takes more than it may
  Unsupported, ///< it says that it cannot be read without something that this does not know
  Empty, ///< there is nothing in it that can be drawn: Model::counts() tells whether some is left
         ///< out
};

namespace detail {
/// Memory for some of the same, as in a std::vector, but it says so when there is none. (Without
/// exceptions, as programs for these chips mostly are, a std::vector ends the program then.)
template <typename T> class Buffer {
public:
  /// Make new ones, as they are by default. What was in it before is gone.
  /// @return Whether there was room.
  bool make(size_t count) {
    items_.reset();
    if (count == 0)
      return true;
    if (count > std::numeric_limits<size_t>::max() / sizeof(T))
      return false;
    static_assert(alignof(T) <= alignof(std::max_align_t));
    T *const items = static_cast<T *>(std::malloc(count * sizeof(T)));
    if (items == nullptr)
      return false;
    std::uninitialized_value_construct_n(items, count);
    items_ = std::unique_ptr<T[], Free>(items, Free{count});
    return true;
  }
  size_t size() const { return items_ == nullptr ? 0 : items_.get_deleter().count; }
  T *begin() { return items_.get(); }
  T *end() { return items_.get() + size(); }
  const T *begin() const { return items_.get(); }
  const T *end() const { return items_.get() + size(); }
  T &operator[](size_t i) { return items_[i]; }
  const T &operator[](size_t i) const { return items_[i]; }
  operator std::span<const T>() const { return {begin(), size()}; }

private:
  struct Free {
    size_t count{0};
    void operator()(T *items) const {
      std::destroy_n(items, count);
      std::free(items);
    }
  };
  std::unique_ptr<T[], Free> items_{};
};
} // namespace detail

/// @brief A piece of a model that looks the same all over.
struct Part {
  render3d::Mesh mesh{};
  render3d::Material material{};
  std::string_view name{}; ///< of the node it is from, or of its mesh
};

/// @brief Takes a row of a picture: four bytes for each pixel, red, green, blue and how opaque.
using RowFunction = std::function<bool(int y, std::span<const uint8_t> pixels)>;
/// @brief Decodes a picture that is not a PNG.
/// @param file Its bytes.
/// @param size To call first, with how many pixels wide and high it is. If that says no, stop.
/// @param row To call with each of its rows, from the top. If that says no, stop.
/// @return Whether it did.
using PictureFunction = std::function<bool(std::span<const uint8_t> file,
                                           const std::function<bool(int width, int height)> &size,
                                           const RowFunction &row)>;

/**
 * @brief A model from a glTF 2.0 file (.glb or .gltf), ready to be drawn by render3d.
 *
 * It takes the shapes of a file's scene with their places in it, the colors and textures of their
 * materials, and makes render3d::Mesh and render3d::Material of them. Those look at what the model
 * holds, so it has to stay where it is as long as they are used. The file is not needed any more.
 *
 * What render3d can do is what counts, so a texture becomes one of a power of two pixels each way.
 * What can be seen through has a render3d::Blend::Mix. Where that is only a part of something, such
 * as the windows of a car, it is a part of its own. But what is only cut out hides what is behind
 * it, whatever the file says, and is left out where it is less than half opaque. There are no skins
 * and animations.
 *
 * What it is given can be anything: a damaged file is told as one, and does no harm. Nor does one
 * that there is not enough memory for. It takes 2 to 3 KB of stack.
 *
 * \section gltf_ex1 Example
 * \snippet gltf_example.cpp gltf example
 */
class Model {
public:
  /// What to make of a file.
  struct Config {
    /// How many pixels a texture has at the most each way, up to 256. Larger ones are made smaller.
    int largest_texture{128};
    /// How many bits each pixel of a texture may take: 16, or 8 or 4. With 8 or 4 each texture has
    /// a palette of its own, of the 256 or 16 colors that do best for it. It takes a half or a
    /// quarter of the memory then. (Where fewer do as well, or a palette would not make it smaller,
    /// it has those.) To make it takes some time, and for a moment more memory than the texture has
    /// with 16 bits: 12 KB and 4 bytes for each of its colors, or the new pixels beside the old
    /// ones. A texture that can be seen through in part always has one, of 256 colors also with 16.
    int texture_bits{16};
    float scale{1}; ///< how much larger it is than in the file; below 0 mirrors it, 0 is no size
    bool to_middle{false}; ///< whether to put its middle at its origin, wherever it is in the file
    /// How much memory the model may take, bytes. (While it is read it takes some more.)
    size_t most_bytes{std::numeric_limits<size_t>::max()};
    /// How many pixels a picture may have each way. Larger ones are left out, since to decode one
    /// takes a second for some millions of them, however small its file is.
    int largest_picture{4096};
    /// For pictures that are not PNG. Without it their materials have only their color.
    PictureFunction decode_picture{nullptr};
  };

  /// What there was in it.
  struct Counts {
    size_t vertices{0};
    size_t triangles{0};
    size_t textures{0};
    size_t bytes{0}; ///< how much memory all of that takes
    /// Pieces that cannot be drawn: lines and points, ones with more than 65536 vertices (on a
    /// computer 16 million), ones that are packed in a way it does not know, and ones whose numbers
    /// are not all there, or are none.
    size_t left_out{0};
    /// Pictures that it could not read, or not in all of their colors: one with very much that is
    /// no pixel is not read again and again for materials that differ in color.
    size_t pictures_left_out{0};
  };

  Model() = default;
  Model(Model &&) = default;
  Model &operator=(Model &&) = default;
  Model(const Model &) = delete; // (the parts look at what it holds)
  Model &operator=(const Model &) = delete;

  /// @brief Read a file that is in memory, or in flash.
  /// @param file Its bytes. What it needs has to be in it, as it is in a .glb.
  /// @param config What to make of it.
  /// @return How it went. If it is not Result::Good, the model is empty.
  Result load(std::span<const uint8_t> file, const Config &config);
  /// @brief Read a file that is in memory, or in flash.
  /// @param file Its bytes. What it needs has to be in it, as it is in a .glb.
  /// @return How it went. If it is not Result::Good, the model is empty.
  Result load(std::span<const uint8_t> file) { return load(file, Config{}); }

  /// @brief Read a file from a file system. It takes as much memory as the file has until it is
  /// done.
  /// @param path Where it is. What it refers to is looked for beside it.
  /// @param config What to make of it.
  /// @return How it went. If it is not Result::Good, the model is empty.
  Result load_file(const std::string &path, const Config &config);
  /// @brief Read a file from a file system. It takes as much memory as the file has until it is
  /// done.
  /// @param path Where it is. What it refers to is looked for beside it.
  /// @return How it went. If it is not Result::Good, the model is empty.
  Result load_file(const std::string &path) { return load_file(path, Config{}); }

  /// @brief The pieces of it.
  std::span<const Part> parts() const { return parts_; }
  /// @brief What there was in the file.
  const Counts &counts() const { return counts_; }
  /// @brief The middle of the smallest box round it all.
  const render3d::Vector &center() const { return center_; }
  /// @brief Half the size of that box.
  const render3d::Vector &half() const { return half_; }

  /// @brief Put all of it into a picture.
  /// @param renderer The renderer, after its begin().
  /// @param frame Where the model is.
  /// @return Whether any of it is to be seen.
  bool draw(render3d::Renderer &renderer, const render3d::Frame &frame) const;

  /// @brief Put its shadow into a picture. All of its pieces throw one, which is as dark as they
  /// are opaque. (Of a picture on one that can be seen through that is its mean: the shadow of
  /// smoke is a faint one all over it.)
  /// @param renderer The renderer, after its begin().
  /// @param frame Where the model is.
  /// @param shadow What it falls on, and how dark that of an opaque piece is. What is seen from
  /// both sides in the file
  ///        throws one from both as well.
  /// @return Whether any of it is to be seen.
  bool draw_shadow(render3d::Renderer &renderer, const render3d::Frame &frame,
                   const render3d::Shadow &shadow = {}) const;

private:
  class Loader;
  Result give_up(Result why);
  /// What the mesh of a part looks at.
  struct Shape {
    detail::Buffer<render3d::Vertex> vertices{};
    detail::Buffer<uint16_t> triangles{};
    detail::Buffer<uint32_t> many_triangles{}; ///< or these, if there are more than 65536 vertices
    detail::Buffer<uint16_t> colors{};
    float there{1}; ///< how much of it there is, by its texture, if something can be seen through
  };
  struct Picture {
    detail::Buffer<uint16_t> texels{}; ///< or the colors of a palette
    detail::Buffer<uint8_t> indices{};
    detail::Buffer<uint8_t> opacity{}; ///< of the colors of a palette, if some are there in part
    float opacity_of_all{1};
    render3d::Texture texture{};
  };

  detail::Buffer<Part> parts_{};
  detail::Buffer<Shape> shapes_{};
  detail::Buffer<Picture> pictures_{};
  detail::Buffer<char> names_{};
  Counts counts_{};
  render3d::Vector center_{}, half_{};
};
} // namespace gltf
} // namespace espp
