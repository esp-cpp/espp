#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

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
  Unsupported, ///< it says that it cannot be read without something that this does not know
  Empty,       ///< there is nothing to draw in it
};

/// @brief A piece of a model that looks the same all over.
struct Part {
  render3d::Mesh mesh{};
  render3d::Material material{};
  std::string name{}; ///< of the node it is from, or of its mesh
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
 * What render3d can do is what counts, so a texture becomes one of a power of two pixels each way,
 * and what is less than half opaque is left out of it. There are no skins and animations.
 *
 * What it is given can be anything: a damaged file is told as one, and does no harm.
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
    float scale{1};        ///< how much larger it is than in the file
    bool to_middle{false}; ///< whether to put its middle at its origin, wherever it is in the file
    /// For pictures that are not PNG. Without it their materials have only their color.
    PictureFunction decode_picture{nullptr};
  };

  /// What there was in it.
  struct Counts {
    size_t vertices{0};
    size_t triangles{0};
    size_t textures{0};
    size_t bytes{0}; ///< how much memory all of that takes
    /// Pieces that cannot be drawn: lines and points, ones with more than 65536 vertices, or that
    /// are packed in a way it does not know.
    size_t left_out{0};
    size_t pictures_left_out{0}; ///< pictures that it could not read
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
  const std::vector<Part> &parts() const { return parts_; }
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

private:
  class Loader;
  /// What the mesh of a part looks at.
  struct Shape {
    std::vector<render3d::Vertex> vertices{};
    std::vector<uint16_t> triangles{};
    std::vector<uint16_t> colors{};
  };
  struct Picture {
    std::vector<uint16_t> texels{};
    render3d::Texture texture{};
  };

  std::vector<Part> parts_{};
  std::vector<Shape> shapes_{};
  std::vector<std::unique_ptr<Picture>> pictures_{};
  Counts counts_{};
  render3d::Vector center_{}, half_{};
};
} // namespace gltf
} // namespace espp
