#include "gltf.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <optional>

#include "cgltf.h"
#include "png.hpp"

using namespace espp::gltf;
namespace render3d = espp::render3d;
using render3d::Vector;

namespace {
using Bytes = std::span<const uint8_t>;

/// The file gives colors as amounts of light, and displays take them as they look.
float to_look(float light) {
  light = std::clamp(light, 0.0f, 1.0f);
  return light <= 0.0031308f ? 12.92f * light : 1.055f * std::pow(light, 1 / 2.4f) - 0.055f;
}
float to_light(float look) {
  return look <= 0.04045f ? look / 12.92f : std::pow((look + 0.055f) / 1.055f, 2.4f);
}
uint8_t to_byte(float share) {
  return static_cast<uint8_t>(std::clamp(share, 0.0f, 1.0f) * 255 + 0.5f);
}
uint16_t to_color(float red, float green, float blue) {
  return render3d::rgb565(to_byte(to_look(red)), to_byte(to_look(green)), to_byte(to_look(blue)));
}

/// What a part of the file holds, if all of it is there.
std::optional<Bytes> bytes_of(const cgltf_buffer_view *view) {
  if (view == nullptr || view->buffer == nullptr || view->buffer->data == nullptr ||
      view->has_meshopt_compression || view->offset > view->buffer->size ||
      view->size > view->buffer->size - view->offset)
    return std::nullopt;
  return Bytes(static_cast<const uint8_t *>(view->buffer->data) + view->offset, view->size);
}

/// Numbers from the file: the positions of all vertices, or the like. (cgltf reads them as well,
/// but only from where they are aligned, and it does not see all that is wrong.)
class Numbers {
public:
  /// They are there only if all of them are. `size` is how many belong together.
  static std::optional<Numbers> of(const cgltf_accessor *from, size_t size) {
    if (from == nullptr || from->is_sparse || from->count == 0)
      return std::nullopt;
    const auto bytes = bytes_of(from->buffer_view);
    const size_t each = cgltf_component_size(from->component_type);
    if (!bytes || each == 0 || cgltf_num_components(from->type) < size)
      return std::nullopt;
    const uint64_t needed =
        uint64_t(from->offset) + uint64_t(from->stride) * (uint64_t(from->count) - 1) + size * each;
    if (from->stride > 0xffff || from->offset > bytes->size() || needed > bytes->size())
      return std::nullopt;
    Numbers numbers;
    numbers.data_ = bytes->data() + from->offset;
    numbers.stride_ = from->stride;
    numbers.count_ = from->count;
    numbers.each_ = each;
    numbers.type_ = from->component_type;
    numbers.normalized_ = from->normalized != 0;
    return numbers;
  }
  size_t count() const { return count_; }

  float number(size_t index, size_t which) const {
    const uint8_t *at = data_ + index * stride_ + which * each_;
    switch (type_) {
    case cgltf_component_type_r_32f:
      return read<float>(at);
    case cgltf_component_type_r_8:
      return part_of(read<int8_t>(at), 127);
    case cgltf_component_type_r_8u:
      return part_of(read<uint8_t>(at), 255);
    case cgltf_component_type_r_16:
      return part_of(read<int16_t>(at), 32767);
    case cgltf_component_type_r_16u:
      return part_of(read<uint16_t>(at), 65535);
    default:
      return static_cast<float>(read<uint32_t>(at));
    }
  }
  Vector vector(size_t index) const {
    return Vector(number(index, 0), number(index, 1), number(index, 2));
  }
  /// Which vertex it is: for the triangles.
  uint32_t index(size_t index) const {
    const uint8_t *at = data_ + index * stride_;
    return each_ == 1 ? *at : each_ == 2 ? read<uint16_t>(at) : read<uint32_t>(at);
  }

private:
  template <typename T> static T read(const uint8_t *at) {
    T value;
    std::memcpy(&value, at, sizeof(value));
    return value;
  }
  float part_of(int value, float most) const {
    return normalized_ ? std::max(static_cast<float>(value) / most, -1.0f)
                       : static_cast<float>(value);
  }

  const uint8_t *data_{nullptr};
  size_t stride_{0}, count_{0}, each_{0};
  cgltf_component_type type_{cgltf_component_type_invalid};
  bool normalized_{false};
};

/// Where a node puts what it has: three axes, which may be of any length, and a place.
struct Placement {
  std::array<Vector, 3> axes{};
  Vector origin{};
  std::array<Vector, 3> normal_axes{}; ///< square to two of the axes each, for the normals
  bool mirrors{false};

  explicit Placement(const std::array<float, 16> &m) {
    for (size_t i = 0; i < 3; i++)
      axes[i] = Vector(m[4 * i], m[4 * i + 1], m[4 * i + 2]);
    origin = Vector(m[12], m[13], m[14]);
    for (size_t i = 0; i < 3; i++)
      normal_axes[i] = axes[(i + 1) % 3].cross(axes[(i + 2) % 3]);
    mirrors = axes[0].dot(normal_axes[0]) < 0;
  }
  Vector place(const Vector &p) const {
    return origin + axes[0] * p.x() + axes[1] * p.y() + axes[2] * p.z();
  }
  Vector turn_normal(const Vector &n) const {
    const Vector turned = normal_axes[0] * n.x() + normal_axes[1] * n.y() + normal_axes[2] * n.z();
    return (mirrors ? turned * -1.0f : turned).normalized();
  }
};

/// Makes a texture out of the rows of a picture of any size.
class Shrinker {
public:
  /// What each channel of a pixel becomes, and how opaque it has to be to be there.
  struct Look {
    std::array<float, 4> factor{1, 1, 1, 1};
    bool holes{false};
    float least{0.5f};
  };

  Shrinker(int width, int height, int largest, const Look &look)
      : from_width_(width)
      , from_height_(height)
      , width_(near_power(width, largest))
      , height_(near_power(height, largest))
      , holes_(look.holes)
      , least_(static_cast<uint32_t>(std::clamp(look.least, 0.0f, 1.0f) * 255))
      , opaque_(look.factor[3])
      , sums_(static_cast<size_t>(width_) * 4)
      , texels_(static_cast<size_t>(width_) * static_cast<size_t>(height_)) {
    for (size_t c = 0; c < 3; c++) {
      for (size_t i = 0; i < 256; i++) {
        const auto light = static_cast<uint8_t>(i);
        looks_[c][i] =
            look.factor[c] == 1
                ? light
                : to_byte(to_look(to_light(static_cast<float>(i) / 255) * look.factor[c]));
      }
    }
  }

  /// Take the next row.
  bool add(int y, Bytes pixels) {
    if (y != rows_ || y >= from_height_ || pixels.size() < 4 * static_cast<size_t>(from_width_))
      return false;
    rows_++;
    for (int x = 0; x < width_; x++) {
      const int begin = first(x, from_width_, width_);
      const int end = std::max(first(x + 1, from_width_, width_), begin + 1);
      uint64_t *sum = &sums_[4 * static_cast<size_t>(x)];
      for (int from = begin; from < end; from++) {
        const uint8_t *pixel = &pixels[4 * static_cast<size_t>(from)];
        // (what is not there has no color)
        const uint32_t weight = holes_ ? pixel[3] : 255;
        sum[0] += pixel[0] * weight;
        sum[1] += pixel[1] * weight;
        sum[2] += pixel[2] * weight;
        sum[3] += weight;
      }
    }
    summed_++;
    // the rows that end with this one: more than one, if there are fewer in the picture
    for (; made_ < height_ && std::max(first(made_ + 1, from_height_, height_),
                                       first(made_, from_height_, height_) + 1) <= rows_;
         made_++) {
      make_row();
      const bool again = made_ + 1 < height_ && first(made_ + 1, from_height_, height_) < rows_;
      if (!again) {
        std::fill(sums_.begin(), sums_.end(), 0);
        summed_ = 0;
      }
    }
    return true;
  }
  bool is_done() const { return made_ == height_; }

  std::vector<uint16_t> take() { return std::move(texels_); }
  render3d::Texture texture() const {
    render3d::Texture texture{
        .texels = nullptr,
        .log2_width = static_cast<uint8_t>(std::countr_zero(static_cast<uint32_t>(width_))),
        .log2_height = static_cast<uint8_t>(std::countr_zero(static_cast<uint32_t>(height_)))};
    if (has_holes_)
      texture.transparent = kHole;
    return texture;
  }

private:
  static constexpr uint16_t kHole = 0xf81f;

  /// The power of two that is the nearest, but no more than there may be.
  static int near_power(int size, int largest) {
    const auto below = std::bit_floor(static_cast<uint32_t>(size));
    const bool up = 2 * uint64_t(size) > 3 * uint64_t(below);
    return static_cast<int>(std::min(up ? 2 * below : below, static_cast<uint32_t>(largest)));
  }
  /// The first pixel of the picture that is in one of the texture.
  static int first(int to, int from_size, int to_size) {
    return static_cast<int>(int64_t(to) * from_size / to_size);
  }
  void make_row() {
    uint16_t *to = &texels_[static_cast<size_t>(made_) * static_cast<size_t>(width_)];
    for (int x = 0; x < width_; x++) {
      const uint64_t *sum = &sums_[4 * static_cast<size_t>(x)];
      const int begin = first(x, from_width_, width_);
      const int count = std::max(first(x + 1, from_width_, width_) - begin, 1);
      const auto pixels = static_cast<uint64_t>(count) * static_cast<uint64_t>(summed_);
      const float opaque = static_cast<float>(sum[3]) / static_cast<float>(pixels) * opaque_;
      if (holes_ && (sum[3] == 0 || opaque < static_cast<float>(least_))) {
        to[x] = kHole;
        has_holes_ = true;
        continue;
      }
      const auto channel = [&](size_t c) {
        return looks_[c][static_cast<size_t>((sum[c] + sum[3] / 2) / sum[3])];
      };
      const uint16_t color = render3d::rgb565(channel(0), channel(1), channel(2));
      // (one that is there must not look like one that is not)
      to[x] = holes_ && color == kHole ? static_cast<uint16_t>(kHole - 1) : color;
    }
  }

  int from_width_, from_height_, width_, height_;
  bool holes_, has_holes_{false};
  uint32_t least_;
  float opaque_;
  int rows_{0};   ///< how many there were
  int summed_{0}; ///< and how many of those are in the sums
  int made_{0};
  std::vector<uint64_t> sums_;
  std::vector<uint16_t> texels_;
  std::array<std::array<uint8_t, 256>, 3> looks_{};
};
} // namespace

/// Reads a file into a model.
class Model::Loader {
public:
  Loader(Model &model, const Config &config)
      : model_(model)
      , config_(config) {
    const int largest = std::clamp(config.largest_texture, 1, 256);
    config_.largest_texture = static_cast<int>(std::bit_floor(static_cast<uint32_t>(largest)));
  }
  ~Loader() { cgltf_free(data_); }
  Loader(const Loader &) = delete;
  Loader &operator=(const Loader &) = delete;

  Result load(Bytes file, const std::string &path) {
    path_ = path;
    cgltf_options options{};
    const cgltf_result parsed = cgltf_parse(&options, file.data(), file.size(), &data_);
    if (parsed != cgltf_result_success) {
      data_ = nullptr;
      return parsed == cgltf_result_data_too_short || parsed == cgltf_result_invalid_gltf
                 ? Result::Damaged
                 : Result::NotGltf;
    }
    for (size_t i = 0; i < data_->extensions_required_count; i++) {
      if (!knows(data_->extensions_required[i]))
        return Result::Unsupported;
    }
    const cgltf_result loaded =
        cgltf_load_buffers(&options, data_, path.empty() ? nullptr : path.c_str());
    if (loaded != cgltf_result_success)
      return loaded == cgltf_result_file_not_found || loaded == cgltf_result_unknown_format
                 ? Result::NoFile
                 : Result::Damaged;
    if (!nodes_are_a_tree())
      return Result::Damaged;
    for (size_t i = 0; i < data_->nodes_count; i++) {
      const cgltf_node &node = data_->nodes[i];
      if (node.mesh == nullptr || !is_in_scene(node))
        continue;
      std::array<float, 16> matrix{};
      cgltf_node_transform_world(&node, matrix.data());
      const Placement placement(matrix);
      for (size_t p = 0; p < node.mesh->primitives_count; p++) {
        if (!add(node, node.mesh->primitives[p], placement))
          model_.counts_.left_out++;
      }
    }
    return finish();
  }

private:
  static bool knows(const char *extension) {
    constexpr std::array<std::string_view, 5> kKnown{"KHR_mesh_quantization",
                                                     "KHR_texture_transform", "KHR_materials_unlit",
                                                     "KHR_materials_specular", "KHR_materials_ior"};
    return std::find(kKnown.begin(), kKnown.end(), extension) != kKnown.end();
  }
  bool nodes_are_a_tree() const {
    for (size_t i = 0; i < data_->nodes_count; i++) {
      size_t up = 0;
      for (const cgltf_node *node = &data_->nodes[i]; node != nullptr; node = node->parent) {
        if (up++ > data_->nodes_count)
          return false;
      }
    }
    return true;
  }
  bool is_in_scene(const cgltf_node &node) const {
    const cgltf_scene *scene = data_->scene != nullptr   ? data_->scene
                               : data_->scenes_count > 0 ? data_->scenes
                                                         : nullptr;
    if (scene == nullptr)
      return true;
    const cgltf_node *top = &node;
    while (top->parent != nullptr)
      top = top->parent;
    return std::find(scene->nodes, scene->nodes + scene->nodes_count, top) !=
           scene->nodes + scene->nodes_count;
  }

  /// The three corners of each triangle.
  static bool triangles_of(const cgltf_primitive &from, size_t vertices,
                           std::vector<uint16_t> &triangles) {
    std::optional<Numbers> indices;
    if (from.indices != nullptr) {
      indices = Numbers::of(from.indices, 1);
      if (!indices || from.indices->component_type == cgltf_component_type_r_32f)
        return false;
    }
    const size_t count = indices ? indices->count() : vertices;
    const auto add = [&](size_t a, size_t b, size_t c) {
      const std::array<size_t, 3> of{indices ? indices->index(a) : a,
                                     indices ? indices->index(b) : b,
                                     indices ? indices->index(c) : c};
      if (*std::max_element(of.begin(), of.end()) >= vertices)
        return false;
      if (of[0] != of[1] && of[1] != of[2] && of[2] != of[0]) // (strips have some that are none)
        std::for_each(of.begin(), of.end(),
                      [&](size_t i) { triangles.push_back(static_cast<uint16_t>(i)); });
      return true;
    };
    const bool list = from.type == cgltf_primitive_type_triangles,
               strip = from.type == cgltf_primitive_type_triangle_strip,
               fan = from.type == cgltf_primitive_type_triangle_fan;
    if (!list && !strip && !fan)
      return false;
    triangles.reserve(list ? count : count < 3 ? 0 : 3 * (count - 2));
    for (size_t i = 0; i + 2 < count; i += list ? 3 : 1) {
      const size_t odd = strip ? i % 2 : 0;
      if (!add(fan ? 0 : i + odd, i + 1 - odd, i + 2))
        return false;
    }
    return !triangles.empty();
  }

  /// Something that is one mesh with one material.
  bool add(const cgltf_node &node, const cgltf_primitive &from, const Placement &placement) {
    if (from.has_draco_mesh_compression)
      return false;
    const auto find = [&](cgltf_attribute_type type, int which, size_t size) {
      return Numbers::of(cgltf_find_accessor(&from, type, which), size);
    };
    const auto positions = find(cgltf_attribute_type_position, 0, 3);
    if (!positions || positions->count() > 65536)
      return false;
    const size_t count = positions->count();
    Shape shape;
    if (!triangles_of(from, count, shape.triangles))
      return false;

    render3d::Material material{.color = 0xffff};
    std::array<float, 4> factor{1, 1, 1, 1};
    const cgltf_texture_view *view = nullptr;
    if (const cgltf_material *of = from.material; of != nullptr) {
      material.two_sided = of->double_sided != 0;
      material.lit = of->unlit == 0;
      if (of->has_pbr_metallic_roughness) {
        const auto &surface = of->pbr_metallic_roughness;
        std::copy_n(surface.base_color_factor, 4, factor.begin());
        view = &surface.base_color_texture;
      }
      const bool holes = of->alpha_mode != cgltf_alpha_mode_opaque;
      const float least = of->alpha_mode == cgltf_alpha_mode_mask ? of->alpha_cutoff : 0.5f;
      if (view != nullptr && view->texture != nullptr)
        material.texture = texture_of(view->texture->image, {factor, holes, least});
      if (holes && material.texture == nullptr && factor[3] < least)
        return true; // it is not to be seen
    }
    material.color = to_color(factor[0], factor[1], factor[2]);

    const auto normals = find(cgltf_attribute_type_normal, 0, 3);
    const auto colors = find(cgltf_attribute_type_color, 0, 3);
    int which = view != nullptr ? view->texcoord : 0;
    if (view != nullptr && view->has_transform && view->transform.has_texcoord)
      which = view->transform.texcoord;
    const auto places = find(cgltf_attribute_type_texcoord, which, 2);
    shape.vertices.resize(count);
    for (size_t i = 0; i < count; i++) {
      render3d::Vertex &vertex = shape.vertices[i];
      vertex.position = placement.place(positions->vector(i)) * config_.scale;
      if (normals && i < normals->count())
        vertex.normal = placement.turn_normal(normals->vector(i));
      if (places && i < places->count() && material.texture != nullptr) {
        vertex.u = places->number(i, 0);
        vertex.v = places->number(i, 1);
        if (view->has_transform)
          move_on_texture(view->transform, vertex);
      }
    }
    if (colors && colors->count() >= count && material.texture == nullptr) {
      shape.colors.resize(count);
      for (size_t i = 0; i < count; i++)
        shape.colors[i] =
            to_color(colors->number(i, 0) * factor[0], colors->number(i, 1) * factor[1],
                     colors->number(i, 2) * factor[2]);
    }
    if (placement.mirrors) { // then it goes round the other way
      for (size_t i = 0; i + 2 < shape.triangles.size(); i += 3)
        std::swap(shape.triangles[i + 1], shape.triangles[i + 2]);
    }
    if (!normals && material.lit)
      make_flat(shape);

    const char *name = node.name != nullptr ? node.name : node.mesh->name;
    model_.parts_.push_back(
        {.mesh = {}, .material = material, .name = name != nullptr ? name : ""});
    model_.shapes_.push_back(std::move(shape));
    return true;
  }
  static void move_on_texture(const cgltf_texture_transform &by, render3d::Vertex &vertex) {
    const float u = vertex.u * by.scale[0], v = vertex.v * by.scale[1];
    const float cosine = std::cos(by.rotation), sine = std::sin(by.rotation);
    vertex.u = cosine * u + sine * v + by.offset[0];
    vertex.v = -sine * u + cosine * v + by.offset[1];
  }
  /// Without normals each triangle is flat, so it has corners of its own, as long as there is room.
  static void make_flat(Shape &shape) {
    const size_t count = shape.triangles.size();
    if (count > 65536)
      return;
    Shape flat;
    flat.vertices.resize(count);
    flat.triangles.resize(count);
    if (!shape.colors.empty())
      flat.colors.resize(count);
    for (size_t i = 0; i + 2 < count; i += 3) {
      const auto corner = [&](size_t c) { return shape.vertices[shape.triangles[i + c]]; };
      const Vector a = corner(0).position;
      const Vector out = (corner(1).position - a).cross(corner(2).position - a).normalized();
      for (size_t c = 0; c < 3; c++) {
        flat.vertices[i + c] = corner(c);
        flat.vertices[i + c].normal = out;
        flat.triangles[i + c] = static_cast<uint16_t>(i + c);
        if (!shape.colors.empty())
          flat.colors[i + c] = shape.colors[shape.triangles[i + c]];
      }
    }
    shape = std::move(flat);
  }

  /// The texture that a picture makes, which is made once for all that have it with the same look.
  const render3d::Texture *texture_of(const cgltf_image *image, const Shrinker::Look &look) {
    if (image == nullptr)
      return nullptr;
    for (const auto &[of, with, texture] : made_) {
      if (of == image && with.factor == look.factor && with.holes == look.holes &&
          (!look.holes || with.least == look.least))
        return texture;
    }
    const render3d::Texture *texture = make_texture(*image, look);
    if (texture == nullptr)
      model_.counts_.pictures_left_out++;
    made_.push_back({image, look, texture});
    return texture;
  }
  const render3d::Texture *make_texture(const cgltf_image &image, const Shrinker::Look &look) {
    std::vector<uint8_t> own;
    Bytes file;
    if (const auto bytes = bytes_of(image.buffer_view)) {
      file = *bytes;
    } else if (image.uri != nullptr) {
      own = read_uri(image.uri);
      file = own;
    }
    if (file.empty())
      return nullptr;
    std::optional<Shrinker> shrinker;
    const auto size = [&](int width, int height) {
      if (width < 1 || height < 1 || width > 32767 || height > 32767)
        return false;
      shrinker.emplace(width, height, config_.largest_texture, look);
      return true;
    };
    const auto row = [&](int y, Bytes pixels) {
      return shrinker.has_value() && shrinker->add(y, pixels);
    };
    if (const auto info = png::info(file)) {
      if (!size(info->width, info->height) || png::decode(file, row) != png::Result::Good)
        return nullptr;
    } else if (config_.decode_picture == nullptr || !config_.decode_picture(file, size, row)) {
      return nullptr;
    }
    if (!shrinker || !shrinker->is_done())
      return nullptr;
    auto picture = std::make_unique<Picture>();
    picture->texels = shrinker->take();
    picture->texture = shrinker->texture();
    picture->texture.texels = picture->texels.data();
    model_.pictures_.push_back(std::move(picture));
    return &model_.pictures_.back()->texture;
  }
  /// What is at an address: in the address itself, or in a file beside this one.
  std::vector<uint8_t> read_uri(const char *uri) const {
    const std::string_view at(uri);
    if (at.starts_with("data:")) {
      const size_t comma = at.find(',');
      if (comma == std::string_view::npos || !at.substr(0, comma).ends_with(";base64"))
        return {};
      return from_base64(at.substr(comma + 1));
    }
    if (path_.empty() || at.find("://") != std::string_view::npos)
      return {};
    std::string name(at);
    name.resize(cgltf_decode_uri(name.data()));
    const size_t slash = path_.find_last_of("/\\");
    std::vector<uint8_t> file;
    read_file(slash == std::string::npos ? name : path_.substr(0, slash + 1) + name, file);
    return file;
  }
  static std::vector<uint8_t> from_base64(std::string_view text) {
    std::vector<uint8_t> bytes;
    bytes.reserve(text.size() * 3 / 4);
    uint32_t bits = 0;
    int filled = 0;
    for (const char c : text) {
      int value = 0;
      if (c >= 'A' && c <= 'Z')
        value = c - 'A';
      else if (c >= 'a' && c <= 'z')
        value = c - 'a' + 26;
      else if (c >= '0' && c <= '9')
        value = c - '0' + 52;
      else if (c == '+')
        value = 62;
      else if (c == '/')
        value = 63;
      else
        break;
      bits = bits << 6 | static_cast<uint32_t>(value);
      filled += 6;
      if (filled >= 8) {
        filled -= 8;
        bytes.push_back(static_cast<uint8_t>(bits >> filled));
      }
    }
    return bytes;
  }

  /// Put it to its place, and make the meshes, now that nothing of it moves any more.
  Result finish() {
    if (model_.parts_.empty())
      return Result::Empty;
    constexpr float kFar = std::numeric_limits<float>::max();
    Vector low(kFar, kFar, kFar), high(-kFar, -kFar, -kFar);
    for (const Shape &shape : model_.shapes_) {
      for (const auto &vertex : shape.vertices) {
        for (size_t i = 0; i < 3; i++) {
          low[i] = std::min(low[i], vertex.position[i]);
          high[i] = std::max(high[i], vertex.position[i]);
        }
      }
    }
    model_.half_ = high * 0.5f - low * 0.5f;
    model_.center_ = high * 0.5f + low * 0.5f;
    if (config_.to_middle) {
      for (Shape &shape : model_.shapes_) {
        for (auto &vertex : shape.vertices)
          vertex.position = vertex.position - model_.center_;
      }
      model_.center_ = {};
    }
    auto &counts = model_.counts_;
    for (size_t i = 0; i < model_.parts_.size(); i++) {
      Shape &shape = model_.shapes_[i];
      shape.triangles.shrink_to_fit();
      model_.parts_[i].mesh = render3d::Mesh::of(shape.vertices, shape.triangles, shape.colors);
      counts.vertices += shape.vertices.size();
      counts.triangles += shape.triangles.size() / 3;
      counts.bytes += shape.vertices.size() * sizeof(render3d::Vertex) +
                      (shape.triangles.size() + shape.colors.size()) * sizeof(uint16_t);
    }
    counts.textures = model_.pictures_.size();
    for (const auto &picture : model_.pictures_)
      counts.bytes += picture->texels.size() * sizeof(uint16_t);
    return Result::Good;
  }

  struct Made {
    const cgltf_image *image{nullptr};
    Shrinker::Look look{};
    const render3d::Texture *texture{nullptr};
  };

  Model &model_;
  Config config_;
  std::string path_{};
  cgltf_data *data_{nullptr};
  std::vector<Made> made_{};

public:
  static bool read_file(const std::string &path, std::vector<uint8_t> &bytes) {
    const std::unique_ptr<std::FILE, int (*)(std::FILE *)> file(std::fopen(path.c_str(), "rb"),
                                                                std::fclose);
    if (file == nullptr || std::fseek(file.get(), 0, SEEK_END) != 0)
      return false;
    const long size = std::ftell(file.get());
    if (size < 0 || std::fseek(file.get(), 0, SEEK_SET) != 0)
      return false;
    bytes.resize(static_cast<size_t>(size));
    return std::fread(bytes.data(), 1, bytes.size(), file.get()) == bytes.size();
  }
};

Result Model::load(std::span<const uint8_t> file, const Config &config) {
  *this = Model();
  const Result result = Loader(*this, config).load(file, "");
  if (result != Result::Good)
    *this = Model();
  return result;
}

Result Model::load_file(const std::string &path, const Config &config) {
  *this = Model();
  std::vector<uint8_t> file;
  if (!Loader::read_file(path, file))
    return Result::NoFile;
  const Result result = Loader(*this, config).load(file, path);
  if (result != Result::Good)
    *this = Model();
  return result;
}

bool Model::draw(render3d::Renderer &renderer, const render3d::Frame &frame) const {
  bool seen = false;
  for (const Part &part : parts_)
    seen = renderer.draw(part.mesh, frame, part.material) || seen;
  return seen;
}
