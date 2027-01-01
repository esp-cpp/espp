#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <span>
#include <type_traits>
#include <variant>

#include "collision_shapes.hpp"
#include "vector3d.hpp"

namespace espp {
/// A small 3D renderer that needs no frame buffer.
namespace render3d {
using Vector = Vector3d<float>; ///< a point or a direction
/// Where a thing is, and how it is turned. It is the type that collision uses, so what is drawn at
/// a frame collides there as well.
using Frame = collision::Frame3<float>;

/// Whether there may be more than 65536 vertices, in a mesh and in a picture: on a computer, but
/// not on a microcontroller, where numbers of 16 bits take half as much memory.
#if defined(ESP_PLATFORM) || defined(ESPP_RENDER3D_AS_ON_A_MICROCONTROLLER)
inline constexpr bool kManyVertices = false;
#else
inline constexpr bool kManyVertices = true;
#endif
/// How many vertices there can be in a mesh, or in a picture.
inline constexpr size_t kMostVertices = kManyVertices ? size_t(1) << 24 : 65536;

namespace detail {
/// The light on a texture: none that changes it, or as much of each color, or of each another. Or
/// it is put on them later, or was put on the palette.
enum class Shine : uint8_t { Full, Gray, Colored, Later, Ready };
/// What of a texture is left out: nothing, or what is not opaque enough, or a part of each pixel.
enum class Holes : uint8_t { None, Cut, Soft };

/// The number of a vertex in a picture.
using Number = std::conditional_t<kManyVertices, uint32_t, uint16_t>;

/// A look at numbers of 16 bits or of 32, whichever they are: it is made of what a span of either
/// can be made of, such as a vector or an array.
class EitherNumbers : public std::variant<std::span<const uint16_t>, std::span<const uint32_t>> {
public:
  using variant::variant;
  constexpr EitherNumbers() = default;
  constexpr EitherNumbers(const uint16_t *numbers, size_t count)
      : variant(std::span(numbers, count)) {}
  constexpr EitherNumbers(const uint32_t *numbers, size_t count)
      : variant(std::span(numbers, count)) {}
  constexpr size_t size() const {
    const auto *const with_16 = std::get_if<0>(this);
    return with_16 != nullptr ? with_16->size() : std::get_if<1>(this)->size();
  }
  constexpr bool empty() const { return size() == 0; }
  constexpr const void *data() const {
    const auto *const with_16 = std::get_if<0>(this);
    return with_16 != nullptr ? static_cast<const void *>(with_16->data())
                              : static_cast<const void *>(std::get_if<1>(this)->data());
  }
  constexpr uint32_t operator[](size_t i) const {
    const auto *const with_16 = std::get_if<0>(this);
    return with_16 != nullptr ? (*with_16)[i] : (*std::get_if<1>(this))[i];
  }

  class Iterator {
  public:
    using iterator_concept = std::forward_iterator_tag;
    using iterator_category = std::input_iterator_tag; // (it gives values, and no references)
    using value_type = uint32_t;
    using difference_type = std::ptrdiff_t;
    using pointer = void;
    using reference = uint32_t;
    constexpr Iterator() = default;
    constexpr Iterator(const EitherNumbers &of, size_t at)
        : of_(&of)
        , at_(at) {}
    constexpr uint32_t operator*() const { return (*of_)[at_]; }
    constexpr Iterator &operator++() {
      at_++;
      return *this;
    }
    constexpr Iterator operator++(int) {
      const Iterator before = *this;
      ++*this;
      return before;
    }
    constexpr bool operator==(const Iterator &) const = default;

  private:
    const EitherNumbers *of_{nullptr};
    size_t at_{0};
  };
  constexpr Iterator begin() const { return {*this, 0}; }
  constexpr Iterator end() const { return {*this, size()}; }
};
} // namespace detail

/// Which vertices the corners of triangles are, three for each: an array of `uint16_t`. On a
/// computer it can be one of `uint32_t` as well.
using Triangles =
    std::conditional_t<kManyVertices, detail::EitherNumbers, std::span<const uint16_t>>;

/// @brief A color as displays take it: 5 bits of red, 6 of green and 5 of blue.
/// @param red Red, 0 to 255.
/// @param green Green, 0 to 255.
/// @param blue Blue, 0 to 255.
/// @return The color, RGB565.
constexpr uint16_t rgb565(uint8_t red, uint8_t green, uint8_t blue) {
  return static_cast<uint16_t>((red >> 3) << 11 | (green >> 2) << 5 | blue >> 3);
}

/// @brief The colors of a texture whose pixels are only the numbers of them.
///
/// It looks at them, so they can be in flash, and have to stay where they are.
struct Palette {
  std::span<const uint16_t> colors{}; ///< RGB565: 256 of them, or 16 with Texture::bits of 4
  /// How opaque the first of them are, 0 to 255: those that are less than 128 are left out, but
  /// with Material::blend each is as opaque as it says. The colors for which there is none are
  /// opaque, so those with holes are best the first ones.
  std::span<const uint8_t> opacity{};
};

/// @brief A picture to put on a mesh. Its width and height are powers of two, up to 256 each, and
///        it repeats beyond its edges.
///
/// The pixels stay where they are, such as in flash. In one triangle a texture of 256 x 256 may
/// repeat up to 15 times, and a smaller one more often: beyond that it is wrong.
///
/// They are either `texels`, or `indices` with a `palette`, which take a half or a quarter of the
/// memory.
struct Texture {
  const uint16_t *texels{nullptr}; ///< RGB565, row by row from the top
  uint8_t log2_width{0};           ///< 6 for 64 pixels
  uint8_t log2_height{0};          ///< 6 for 64 pixels
  /// Those of `texels` that have this color are left out: for a leaf, a fence, or a sprite.
  std::optional<uint16_t> transparent{};
  /// Which color of the palette each pixel has, row by row from the top. It counts where there are
  /// no `texels`.
  const uint8_t *indices{nullptr};
  /// How many bits each of `indices` has: 8, or 4. With 4 there are two pixels in a byte, the left
  /// one in its upper half.
  uint8_t bits{8};
  Palette palette{}; ///< the colors of `indices`, all that such a number can say

  /// @brief How wide it is, pixels.
  int width() const { return 1 << log2_width; }
  /// @brief How high it is, pixels.
  int height() const { return 1 << log2_height; }
  /// @brief Whether there are pixels, and not too many each way, and a color for each number.
  bool is_valid() const {
    const bool indexed = indices != nullptr && (bits == 4 || bits == 8) &&
                         palette.colors.size() >= size_t(1) << bits;
    return (texels != nullptr || indexed) && log2_width <= 8 && log2_height <= 8;
  }
};

/// @brief A corner of a mesh.
struct Vertex {
  Vector position{}; ///< in the mesh's own frame
  Vector normal{};   ///< out of the surface, a unit vector: how it is lit
  float u{0};        ///< where it is on the texture, 0 at its left edge and 1 at its right one
  float v{0};        ///< and 0 at the top, 1 at the bottom
};

#if defined(ESPP_RENDER3D_AS_ON_A_MICROCONTROLLER)
// A mesh is not as large then, so what is compiled without that must not link with it.
inline namespace as_on_a_microcontroller {
#endif
/**
 * @brief The surface of a thing: triangles between its vertices. It only looks at them, so they
 *        can be in flash, and have to stay where they are while it is drawn.
 *
 * The corners of a triangle go counter-clockwise when it is seen from outside.
 */
struct Mesh {
  std::span<const Vertex> vertices{}; ///< up to 65536, or 16 million on a computer
  Triangles triangles{};              ///< three vertices for each
  /// The color of each vertex, or none: then Material::color is that of all of them, as it is with
  /// fewer than there are vertices. It counts only where there is no texture.
  std::span<const uint16_t> colors{};
  Vector center{}; ///< the middle of a sphere round it
  float radius{0}; ///< that sphere's radius: what is out of view is told by it

  /// @brief A mesh, with the sphere round it worked out.
  /// @param vertices Its vertices.
  /// @param triangles Three of them for each triangle.
  /// @param colors A color for each vertex, or none.
  /// @return The mesh.
  static Mesh of(std::span<const Vertex> vertices, Triangles triangles,
                 std::span<const uint16_t> colors = {}) {
    Mesh mesh{.vertices = vertices, .triangles = triangles, .colors = colors};
    if (vertices.empty())
      return mesh;
    Vector low = vertices[0].position, high = low;
    for (const auto &vertex : vertices) {
      for (size_t i = 0; i < 3; i++) {
        low[i] = std::min(low[i], vertex.position[i]);
        high[i] = std::max(high[i], vertex.position[i]);
      }
    }
    mesh.center = (low + high) * 0.5f;
    const auto away = [&](const Vertex &vertex) {
      return (vertex.position - mesh.center).magnitude_squared();
    };
    mesh.radius = std::sqrt(away(
        *std::max_element(vertices.begin(), vertices.end(),
                          [&](const Vertex &a, const Vertex &b) { return away(a) < away(b); })));
    return mesh;
  }
};

#if defined(ESPP_RENDER3D_AS_ON_A_MICROCONTROLLER)
} // namespace as_on_a_microcontroller
#endif

/// @brief How a thing goes over what is behind it.
enum class Blend : uint8_t {
  Cover, ///< it hides it
  /// It lets some of it be seen, by Material::opacity: for glass, water or smoke. With a palette
  /// each color has an opacity of its own as well, for a soft edge.
  Mix,
  Add, ///< its color is added to it, so that it gets brighter: for fire, a beam or a glow
};

/// @brief What a mesh looks like.
struct Material {
  /// A picture on it, or none. It is copied, but not what it looks at: its pixels and palette.
  const Texture *texture{nullptr};
  uint16_t color{0xffff}; ///< the color of it all, without a texture or Mesh::colors
  bool lit{true};         ///< whether the light counts, or it is as bright everywhere
  /// Whether its triangles are seen from behind as well. A closed thing has no need of that, and
  /// takes half as long without it.
  bool two_sided{false};
  /// Whether it can be seen through. Such things are drawn after all others, the furthest first by
  /// where their middles are. So where two of them go through each other, or one is round another
  /// one, they may be drawn the wrong way round. Within a thing its triangles are drawn the
  /// furthest first too, but with `two_sided` those that are seen from behind before all others, as
  /// they are the far side of a closed one. So make several things of a sheet that lies in folds.
  /// It is also seen where it lies on something, such as a footprint.
  Blend blend{Blend::Cover};
  /// With Blend::Mix and Blend::Add how much of its color there is, from 0, not to be seen, to 1.
  float opacity{1};
};

/// @brief The light: from far away, so the same direction everywhere, and some from all round.
struct Light {
  Vector direction{0.4f, 0.8f, 0.45f}; ///< toward the light, of any length
  float ambient{0.35f};                ///< how bright what it does not reach is, 0 to 1
  uint16_t color{0xffff};              ///< its color, RGB565: a gray is less of it, and 0 is none
  uint16_t ambient_color{0xffff};      ///< and that of the light from all round
};

/// @brief A light at a place, such as a lamp, a fire or an explosion: all round it, and less the
///        further away something is. There can be many of them.
///
/// What it adds is worked out at each vertex, as all light is. So what is near a lamp has to be of
/// triangles that are not much larger than it reaches: see make_floor().
///
/// All light together makes a thing no brighter than it is in white light, as if it were not
/// Material::lit. So by day a lamp is hardly seen.
struct Lamp {
  Vector position{};      ///< where it is, in the world
  float reach{3};         ///< how far it shines: from there on there is nothing of it, > 0
  uint16_t color{0xffff}; ///< its color, RGB565
  float brightness{1};    ///< next to it, 1 as the light, or more: then it is seen further away
};

/// @brief A picture that always faces the camera, such as a spark, a puff of smoke or a tree.
struct Sprite {
  /// @brief A part of a texture, for one that has several pictures. All of it is from 0 to 1 each
  ///        way. With a width or a height of less than 0 it is the other way round.
  struct Part {
    float u{0};      ///< where it begins, from the left
    float v{0};      ///< and from the top
    float width{1};  ///< how wide it is
    float height{1}; ///< and how high
  };
  Vector position{}; ///< its middle, in the world
  float width{1};    ///< how large it is there, > 0
  float height{1};   ///< and how high, > 0
  float turn{0};     ///< how far it is turned in the picture, counter-clockwise, rad
  /// Which way its top is, in the world: then it only turns round that to face the camera. That is
  /// up for a tree, which stays upright, or the way that a spark flies. Of any length, or nothing:
  /// then it is upright in the picture, but for `turn`.
  Vector along{};
  /// Its color, RGB565. With a texture this is how much there is of the color of each pixel, so the
  /// same one of white can have any.
  uint16_t color{0xffff};
  float opacity{1}; ///< times Material::opacity, where there is a Material::blend
  Part part{};      ///< of the texture
};

/// @brief The shadow of a thing on something flat, such as a floor, a wall or a table: away from
///        the Light, and not from a Lamp.
struct Shadow {
  Vector on{};            ///< a place on what it falls on
  Vector normal{0, 1, 0}; ///< which way that faces, of any length
  float opacity{0.5f};    ///< how much of its color there is, from 0, not to be seen, to 1
  uint16_t color{0};      ///< what is black gets darker, and nothing else
  bool two_sided{false};  ///< for a thing that has only one side, such as a leaf
};

/// @brief Fog, or haze, dust or deep water: the further away something is, the more it has this
///        color.
struct Fog {
  uint16_t color{rgb565(190, 200, 210)}; ///< RGB565
  float from{5};                         ///< how far ahead it begins: nothing nearer has any
  float to{30};                          ///< and from there on there is nothing else to be seen
  /// Whether it is all that there is to be seen where nothing was drawn. Without that the
  /// background stays as it is there, such as a sky.
  bool background{true};
};

/// @brief Where the scene is seen from.
struct Camera {
  /// Where it is: x is to the right in the picture, y down and z ahead.
  Frame frame{};
  float field_of_view{1.0f}; ///< from the top of the picture to the bottom, rad, 0.01 to 3.1
  float nearest{0.1f};       ///< nothing nearer than this is drawn, > 0
  float furthest{1000.0f};   ///< and nothing further away, up to 16384 times `nearest`

  /// @brief A camera at a place that looks at another.
  /// @param from Where it is.
  /// @param at What is in the middle of the picture.
  /// @param up The direction that is up in it. If it looks that way, any other is taken.
  /// @return The camera, with the other values as they are by default.
  static Camera looking(const Vector &from, const Vector &at, const Vector &up = Vector(0, 1, 0)) {
    const Vector ahead = (at - from).normalized();
    Vector right = ahead.cross(up).normalized();
    if (!(right.magnitude_squared() > 0.5f))
      right = ahead.cross(std::abs(ahead.x()) < 0.7f ? Vector::unit_x() : Vector::unit_z())
                  .normalized();
    return {.frame = {.origin = from, .axes = {right, ahead.cross(right), ahead}}};
  }

  /// @brief Whether a picture can be made with it: not if it looks at the place where it is.
  bool is_valid() const {
    return field_of_view > 0.01f && field_of_view < 3.1f && nearest > 0 && furthest > nearest &&
           furthest <= 16384 * nearest && frame.axes[2].magnitude_squared() > 0.5f &&
           std::isfinite(frame.origin.magnitude_squared());
  }
};
} // namespace render3d
} // namespace espp
