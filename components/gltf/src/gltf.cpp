#include "gltf.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <new>
#include <numeric>
#include <optional>
#include <utility>

#include "fewer_colors.hpp"
#include "parser.hpp"
#include "png.hpp"

using namespace espp::gltf;
using espp::gltf::detail::Buffer;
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
uint8_t to_byte(float share) { // (0 for what is no number)
  return share > 0 ? static_cast<uint8_t>(std::min(share, 1.0f) * 255 + 0.5f) : uint8_t(0);
}
uint16_t to_color(float red, float green, float blue) {
  return render3d::rgb565(to_byte(to_look(red)), to_byte(to_look(green)), to_byte(to_look(blue)));
}

/// What a part of the file holds, if all of it is there.
std::optional<Bytes> bytes_of(const cgltf_buffer_view *view) {
  if (view == nullptr || view->buffer == nullptr || view->buffer->data == nullptr ||
      view->offset > view->buffer->size || view->size > view->buffer->size - view->offset)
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
    if (!bytes || from->count > bytes->size() || from->count > std::numeric_limits<uint32_t>::max())
      return std::nullopt;
    const size_t each = cgltf_component_size(from->component_type);
    if (each == 0 || cgltf_num_components(from->type) < size)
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

/// Whether a number can be a place. One that is further away than this is a mistake, and what is
/// worked out with it would soon be no number any more. (Nor is that one that is none.)
bool is_near(float number) { return std::abs(number) < 1e8f; }

/// Where a node puts what it has: three axes, which may be of any length, and a place.
struct Placement {
  std::array<Vector, 3> axes{};
  Vector origin{};
  std::array<Vector, 3> normal_axes{}; ///< square to two of the axes each, for the normals
  bool mirrors{false};

  /// Where it is in the file, with all of that so much larger, or nothing if that makes no sense.
  static std::optional<Placement> of(const cgltf_node &node, float scale) {
    std::array<float, 16> matrix{};
    cgltf_node_transform_world(&node, matrix.data());
    const auto is_good = [&](float number) { return is_near(number) && is_near(number * scale); };
    if (scale == 0 || !std::all_of(matrix.begin(), matrix.end(), is_good))
      return std::nullopt;
    Placement placement(matrix);
    auto &axes = placement.axes;
    axes = {axes[0] * scale, axes[1] * scale, axes[2] * scale};
    placement.origin = placement.origin * scale;
    if (scale < 0)
      placement.mirrors = !placement.mirrors;
    return placement;
  }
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

/// A bit for each pixel of a texture.
class Bits {
public:
  bool make(size_t count) { return words_.make((count + 31) / 32); }
  void set(size_t i) { words_[i / 32] |= 1U << i % 32; }
  bool operator[](size_t i) const { return (words_[i / 32] >> i % 32 & 1U) != 0; }
  /// How many of them are set, of so many from one on.
  uint32_t count(size_t from, size_t size) const {
    uint32_t sum = 0;
    while (size > 0) {
      const size_t first = from % 32, here = std::min(size, 32 - first);
      const uint32_t word = words_[from / 32] >> first;
      sum += static_cast<uint32_t>(std::popcount(here < 32 ? word & ((1U << here) - 1) : word));
      from += here;
      size -= here;
    }
    return sum;
  }

private:
  Buffer<uint32_t> words_{};
};

/// Makes a texture out of the rows of a picture of any size: each of its pixels is the mean of the
/// part of the picture that it covers, as amounts of light.
class Shrinker {
public:
  /// What a pixel becomes.
  struct Look {
    std::array<float, 4> factor{1, 1, 1, 1};
    cgltf_alpha_mode mode{cgltf_alpha_mode_opaque};
    float least{0.5f}; ///< how opaque it has to be to be there, if it can be a hole
    bool operator==(const Look &) const = default;
    bool has_holes() const { return mode != cgltf_alpha_mode_opaque; }
    bool can_be_soft() const { return mode == cgltf_alpha_mode_blend; }
  };

  /// It is of use only if it is_good(): there was room for it.
  Shrinker(int width, int height, int largest, const Look &look)
      : from_width_(width)
      , from_height_(height)
      , width_(near_power(width, largest))
      , height_(near_power(height, largest))
      , look_(look)
      , as_it_is_(width == width_ && height == height_ &&
                  look.factor == std::array<float, 4>{1, 1, 1, 1})
      , good_(texels_.make(static_cast<size_t>(width_) * static_cast<size_t>(height_)) &&
              (as_it_is_ || make_tables()) &&
              (!look.can_be_soft() ||
               (opacity_.make(texels_.size()) && between_.make(texels_.size()) &&
                patches_.make(texels_.size()) && runs_.make(static_cast<size_t>(width_))))) {}

  /// Take the next row.
  bool add(int y, Bytes pixels) {
    if (!good_ || y != rows_ || y >= from_height_ ||
        pixels.size() < 4 * static_cast<size_t>(from_width_))
      return false;
    rows_++;
    if (as_it_is_) {
      size_t to = static_cast<size_t>(made_++) * static_cast<size_t>(width_);
      for (const uint8_t *pixel = pixels.data(), *end = pixel + 4 * width_; pixel != end;
           pixel += 4)
        put(to++, render3d::rgb565(pixel[0], pixel[1], pixel[2]), pixel[3], is_between(pixel[3]));
      return true;
    }
    add_up(pixels);
    // it is a part of one row of the texture or of two, or of more if that has more of them
    while (made_ < height_) {
      const float row_end = edge(made_ + 1, from_height_, height_);
      const float begin = std::max(edge(made_, from_height_, height_), static_cast<float>(y));
      const float end = std::min(row_end, static_cast<float>(rows_));
      if (end > begin) {
        for (size_t x = 0; x < sums_.size(); x++)
          sums_[x].add(line_[x], end - begin);
      }
      if (row_end > static_cast<float>(rows_))
        break;
      make_row();
      made_++;
      std::fill(sums_.begin(), sums_.end(), Sum());
    }
    return true;
  }
  bool is_good() const { return good_; }
  bool is_done() const { return made_ == height_; }

  /// What there is to do when it is done. A picture that is not soft has only holes, and one that
  /// is as opaque everywhere needs no opacity for each pixel.
  void finish() {
    if (!look_.can_be_soft())
      return;
    find_patches();
    const auto [least, most] = std::minmax_element(opacity_.begin(), opacity_.end());
    const bool even = *most - *least < 8; // (render3d has no steps that are smaller)
    if (soft_ && !even)
      return;
    if (soft_) {
      opacity_of_all_ = static_cast<float>(*least + *most) / (2 * 255);
    } else {
      for (size_t i = 0; i < texels_.size(); i++)
        texels_[i] = or_hole(texels_[i], opacity_[i]);
    }
    opacity_.make(0);
  }
  Buffer<uint16_t> take() { return std::move(texels_); }
  /// How opaque each of them is, or nothing if the texture has only holes, or none.
  Buffer<uint8_t> take_opacity() { return std::move(opacity_); }
  /// Which of them are in a patch that is there only in part.
  Bits take_patches() { return std::move(patches_); }
  /// How opaque all of it is, 0 to 1.
  float opacity_of_all() const { return opacity_of_all_; }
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

  /// Some pixels together. What is not there has no color, so each counts by how opaque it is.
  struct Sum {
    float red{0}, green{0}, blue{0}, opaque{0}, all{0};
    float between{0}; ///< how many of them are there only in part
    void add(const Sum &other, float share) {
      red += other.red * share;
      green += other.green * share;
      blue += other.blue * share;
      opaque += other.opaque * share;
      between += other.between * share;
      all += other.all * share;
    }
  };
  /// How many pixels one over the other until here are there in part, and of how many of them the
  /// one to the left is as well, and by about as much.
  struct Run {
    uint16_t down{0}, even{0};
  };
  /// The pixels of a row that are in one of the texture. The first and the last may be so only in
  /// part.
  struct Column {
    int first{0}, last{0};
    float first_share{0}, last_share{0}, all{0};
  };

  /// See where there are patches that are there only in part: glass, smoke, a glow. Most pictures
  /// of materials that could be seen through have none. They are of something that is cut out, and
  /// only its edges are neither there nor not. Edges can be blurred, and so wide, but they are
  /// steep: from one pixel to the next there is a lot more of it or less. So a patch is of some
  /// pixels each way over which that is not so. (From one pixel to the third next one, as glass can
  /// be dirty.)
  void find_patches() {
    constexpr int kOver = 3;
    // in a small texture less has to do
    const auto least = [](int size) { return std::clamp(size / 8, 1, 6); };
    const auto steepest = [](int size) { return 24 * kOver * 32 / std::min(size, 32); };
    const int wide = least(width_), high = least(height_), steep_right = steepest(width_),
              steep_down = steepest(height_);
    const auto is_even = [&](size_t at, size_t before, int steep) {
      return std::abs(opacity_[at] - opacity_[before]) <= steep;
    };
    size_t at = 0;
    for (int y = 0; y < height_; y++) {
      int run = 0, beside = 0; // how many pixels until here are there in part, and do for a patch
      for (int x = 0; x < width_; x++, at++) {
        Run &here = runs_[static_cast<size_t>(x)];
        if (!between_[at] || !is_between(opacity_[at])) {
          here = {};
          run = beside = 0;
          continue;
        }
        const auto up = static_cast<size_t>(std::min<int>(here.down, kOver) * width_),
                   left = static_cast<size_t>(std::min(run++, kOver));
        here.down =
            is_even(at, at - up, steep_down) ? static_cast<uint16_t>(here.down + 1) : uint16_t(1);
        here.even = left > 0 && is_even(at, at - left, steep_right)
                        ? static_cast<uint16_t>(here.even + 1)
                        : uint16_t(0);
        beside = here.down < high ? 0 : beside > 0 && here.even >= high ? beside + 1 : 1;
        if (beside < wide)
          continue;
        soft_ = true;
        // (of the next one beside it only its last column is new)
        for (int row = 0; row < high; row++) {
          for (int column = beside == wide ? wide - 1 : 0; column >= 0; column--)
            patches_.set(at - static_cast<size_t>(row * width_ + column));
        }
      }
    }
    if (soft_)
      return;
    // Or nearly all that there is is there only in part, however rough it is: frosted glass, dust
    size_t there = 0, in_part = 0;
    for (size_t i = 0; i < opacity_.size(); i++) {
      there += opacity_[i] >= 16 ? 1 : 0;
      in_part += between_[i] && is_between(opacity_[i]) ? 1 : 0;
    }
    soft_ = in_part > 0 && 8 * in_part >= 7 * there;
    for (size_t i = 0; soft_ && i < opacity_.size(); i++) {
      if (between_[i] && is_between(opacity_[i]))
        patches_.set(i);
    }
  }
  /// Whether it is neither there nor not, 0 to 255.
  static bool is_between(uint8_t opaque) { return opaque >= 16 && opaque < 240; }

  bool make_tables() {
    const auto columns = static_cast<size_t>(width_);
    if (!columns_.make(columns) || !line_.make(columns) || !sums_.make(columns) ||
        !lights_.make(256) || !steps_.make(256) || !begins_.make(257))
      return false;
    for (int x = 0; x < width_; x++) {
      const float begin = edge(x, from_width_, width_), end = edge(x + 1, from_width_, width_);
      Column &column = columns_[static_cast<size_t>(x)];
      column.first = static_cast<int>(begin);
      column.last = std::min(static_cast<int>(std::ceil(end)), from_width_) - 1;
      const bool one = column.first == column.last;
      column.first_share = (one ? end : static_cast<float>(column.first + 1)) - begin;
      column.last_share = one ? 0 : end - static_cast<float>(column.last);
      column.all = end - begin;
    }
    for (size_t i = 0; i < 256; i++) {
      lights_[i] = to_light(static_cast<float>(i) / 255);
      steps_[i] = i < 255 ? to_light((static_cast<float>(i) + 0.5f) / 255)
                          : std::numeric_limits<float>::infinity();
    }
    for (size_t i = 0; i < begins_.size(); i++)
      begins_[i] = static_cast<uint8_t>(
          std::upper_bound(steps_.begin(), steps_.end(), static_cast<float>(i) / 256) -
          steps_.begin());
    return true;
  }

  /// The power of two that is the nearest, but no more than there may be.
  static int near_power(int size, int largest) {
    const auto below = std::bit_floor(static_cast<uint32_t>(size));
    const bool up = 2 * uint64_t(size) > 3 * uint64_t(below);
    return static_cast<int>(std::min(up ? 2 * below : below, static_cast<uint32_t>(largest)));
  }
  /// Where a pixel of the texture begins in the picture. (Neither has more than 2^15 of them, and
  /// the texture no more than 2^8.)
  static float edge(int to, int from_size, int to_size) {
    return static_cast<float>(to * from_size) / static_cast<float>(to_size);
  }
  /// Make a row of the picture as wide as the texture.
  void add_up(Bytes pixels) {
    const float *const lights = lights_.begin();
    const uint8_t *const row = pixels.data();
    Sum *to = line_.begin();
    for (const Column &column : columns_) {
      Sum sum;
      const auto count = [&](const uint8_t *pixel, float share) {
        const float opaque = look_.has_holes() ? share * static_cast<float>(pixel[3]) : share * 255;
        sum.red += lights[pixel[0]] * opaque;
        sum.green += lights[pixel[1]] * opaque;
        sum.blue += lights[pixel[2]] * opaque;
        sum.opaque += opaque;
        sum.between += look_.can_be_soft() && is_between(pixel[3]) ? share : 0;
      };
      const uint8_t *pixel = row + 4 * column.first;
      const uint8_t *const last = row + 4 * column.last;
      count(pixel, column.first_share);
      if (pixel != last) {
        for (pixel += 4; pixel != last; pixel += 4)
          count(pixel, 1);
        count(last, column.last_share);
      }
      sum.all = column.all;
      *to++ = sum;
    }
  }
  /// What looks the most like an amount of light, 0 to 255.
  uint8_t look_of(float light) const {
    light = std::min(light, 1.0f); // (a file may make it as bright as it likes, also infinitely)
    // its first digits say from where on to look
    uint8_t look = light > 0 ? begins_[static_cast<size_t>(light * 256)] : 0;
    while (light >= steps_[look])
      look++;
    return look;
  }
  void make_row() {
    size_t to = static_cast<size_t>(made_) * static_cast<size_t>(width_);
    const auto &factor = look_.factor;
    for (const Sum &sum : sums_) {
      if (!(sum.opaque > 0)) {
        put(to++, 0, 0, false);
        continue;
      }
      const float share = 1 / sum.opaque;
      const uint16_t color = render3d::rgb565(look_of(sum.red * share * factor[0]),
                                              look_of(sum.green * share * factor[1]),
                                              look_of(sum.blue * share * factor[2]));
      // (where most of the pixels are all there or not at all, such as of small leaves, it is not)
      put(to++, color, sum.opaque / sum.all * factor[3], sum.between > 0.75f * sum.all);
    }
  }
  /// Make a pixel of the texture, that is so opaque, 0 to 255.
  /// @param in_part Whether what it is of is neither there nor not.
  void put(size_t at, uint16_t color, float opaque, bool in_part) {
    if (look_.can_be_soft()) { // (until all of it is there nobody knows what it is)
      texels_[at] = color;
      if (in_part)
        between_.set(at);
      opacity_[at] = static_cast<uint8_t>(std::min(opaque, 255.0f) + 0.5f);
    } else {
      texels_[at] = look_.has_holes() ? or_hole(color, opaque) : color;
    }
  }
  /// A color, or that of a hole if it is not opaque enough. (A hair less will do, for what is
  /// rounded.)
  uint16_t or_hole(uint16_t color, float opaque) {
    if (!(opaque > 0) || opaque < look_.least * 255 - 0.01f) {
      has_holes_ = true;
      return kHole;
    }
    // (one that is there must not look like one that is not)
    return color == kHole ? static_cast<uint16_t>(kHole - 1) : color;
  }

  int from_width_, from_height_, width_, height_;
  Look look_;
  bool as_it_is_; ///< the picture is the texture already
  bool has_holes_{false};
  bool soft_{false}; ///< whether there is a patch in it that is there only in part
  float opacity_of_all_{1};
  int rows_{0}; ///< how many there were
  int made_{0}; ///< and how many of the texture are done
  Buffer<uint16_t> texels_{};
  Buffer<uint8_t> opacity_{}; ///< of each of them, if it could be soft
  Bits between_{};            ///< whether it is of something that is there only in part,
  Bits patches_{};            ///< and whether it is in a patch of that
  Buffer<Run> runs_{};        ///< of each column: see find_patches()
  Buffer<Column> columns_{};
  Buffer<Sum> line_{}, sums_{};
  Buffer<float> lights_{};   ///< how much light each byte is
  Buffer<float> steps_{};    ///< and from where on it is the next one
  Buffer<uint8_t> begins_{}; ///< which byte the light begins at, for each 1/256 of it
  bool good_;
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
    config_.largest_picture = std::clamp(config.largest_picture, 0, 32767);
  }
  ~Loader() { cgltf_free(data_); }
  Loader(const Loader &) = delete;
  Loader &operator=(const Loader &) = delete;

  Result load(Bytes file, const std::string &path) {
    path_ = path;
    const Result result = read(file);
    return no_memory_ ? Result::NoMemory : result;
  }
  Result load_file(const std::string &path) {
    Buffer<uint8_t> file;
    if (!read_file(path, file))
      return no_memory_ ? Result::NoMemory : Result::NoFile;
    return load(file, path);
  }

private:
  /// What there is to do with a piece of a mesh.
  enum class Use : uint8_t { Draw, Unseen, LeaveOut };
  /// What its numbers are, if all of them are there.
  struct Piece {
    std::optional<Numbers> positions{}, normals{}, places{}, colors{}, indices{};
  };
  /// Where they are in the file. A piece may have many others, so they are looked for only once.
  struct Sources {
    const cgltf_accessor *positions{nullptr}, *normals{nullptr}, *places{nullptr}, *colors{nullptr},
        *indices{nullptr};
  };
  /// A piece that is drawn.
  struct Drawn {
    const cgltf_primitive *from{nullptr};
    Sources sources{};
    size_t triangles{0};
    Buffer<uint32_t> corners{};  ///< of its triangles, if they are not just those in the file
    Buffer<uint32_t> vertices{}; ///< where its vertices are in the file, if it has not all of them
    bool is_clear{false};        ///< whether something can be seen through its texture
    float there{1};              ///< and how much of that there is, all over it
  };
  /// The pieces of a mesh: those that are drawn are beside each other in drawn_.
  struct Pieces {
    size_t first{0}, count{0};
    size_t left_out{0};
    size_t in_file{0};       ///< how many are drawn of those in the file, which can become more
    std::string_view name{}; ///< of the mesh
  };

  Result read(Bytes file) {
    cgltf_options options{};
    options.memory = {.alloc_func = allocate, .free_func = release, .user_data = this};
    const cgltf_result parsed = cgltf_parse(&options, file.data(), file.size(), &data_);
    if (parsed != cgltf_result_success) {
      data_ = nullptr;
      return parsed == cgltf_result_data_too_short || parsed == cgltf_result_invalid_gltf
                 ? Result::Damaged
                 : Result::NotGltf;
    }
    if (!is_of_version_2(data_->asset))
      return Result::NotGltf;
    for (size_t i = 0; i < data_->extensions_required_count; i++) {
      if (!knows(data_->extensions_required[i]))
        return Result::Unsupported;
    }
    undo_escapes();
    const cgltf_result loaded =
        cgltf_load_buffers(&options, data_, path_.empty() ? nullptr : path_.c_str());
    if (loaded != cgltf_result_success)
      return loaded == cgltf_result_file_not_found || loaded == cgltf_result_unknown_format
                 ? Result::NoFile
                 : Result::Damaged;
    // A file has its numbers for something, so there is a limit to how often they are looked at.
    work_ = 1000000 + 64 * uint64_t(file.size());
    for (size_t i = 0; i < data_->buffers_count; i++) {
      if (data_->buffers[i].data != nullptr) // (otherwise it may say any size)
        work_ += 64 * uint64_t(data_->buffers[i].size);
    }
    beside_ = 4000000 + 4 * uint64_t(file.size());
    const uint64_t side = static_cast<uint64_t>(config_.largest_picture);
    pixels_ = 4 * side * side;

    // first look at it all, and count, so that everything is made only once
    if (!nodes_are_a_tree())
      return Result::Damaged;
    if (!look_at_scene() || !look_at_meshes() || !make_pictures() || !look_through() ||
        !make_room())
      return Result::NoMemory;
    if (model_.parts_.size() == 0)
      return Result::Empty;
    size_t part = 0;
    char *name = model_.names_.begin();
    for (size_t i = 0; i < data_->nodes_count; i++) {
      const cgltf_node &node = data_->nodes[i];
      if (!is_to_draw(node))
        continue;
      const auto placement = place(node);
      if (!placement) // (there is no room for its name either: see make_room())
        continue;
      const std::string_view of = name_of(node);
      std::copy(of.begin(), of.end(), name);
      const Pieces &pieces = pieces_of(node);
      for (size_t p = 0; p < pieces.count; p++) {
        model_.parts_[part].name = {name, of.size()};
        if (!make(part++, drawn_[pieces.first + p], *placement))
          return Result::NoMemory;
      }
      name += of.size();
    }
    finish();
    return Result::Good;
  }

  // cgltf's memory. (It takes nothing for no memory, but malloc(0) may give that.)
  static void *allocate(void *loader, cgltf_size size) {
    void *const memory = std::malloc(std::max<size_t>(size, 1));
    if (memory == nullptr)
      static_cast<Loader *>(loader)->no_memory_ = true;
    return memory;
  }
  static void release(void *, void *memory) { std::free(memory); }
  /// Memory for the model, of which it may have so much.
  template <typename T> bool make_buffer(Buffer<T> &buffer, size_t count) {
    const uint64_t size = uint64_t(count) * sizeof(T);
    if (!is_room(size <= config_.most_bytes - bytes_ && buffer.make(count)))
      return false;
    bytes_ += static_cast<size_t>(size);
    return true;
  }

  static bool is_of_version_2(const cgltf_asset &asset) {
    // (a file may be of a later one, and say from which on it can be read)
    const char *const least = asset.min_version != nullptr ? asset.min_version : "2.0";
    return asset.version != nullptr && std::string_view(asset.version).starts_with("2.") &&
           std::string_view(least) == "2.0";
  }
  /// Names and addresses are as they are in the text, with "\\u00fc" and the like in them.
  void undo_escapes() {
    const auto undo = [](char *text) {
      if (text != nullptr)
        cgltf_decode_string(text);
    };
    for (size_t i = 0; i < data_->nodes_count; i++)
      undo(data_->nodes[i].name);
    for (size_t i = 0; i < data_->meshes_count; i++)
      undo(data_->meshes[i].name);
    for (size_t i = 0; i < data_->buffers_count; i++)
      undo(data_->buffers[i].uri);
    for (size_t i = 0; i < data_->images_count; i++)
      undo(data_->images[i].uri);
  }
  static bool knows(const char *extension) {
    constexpr std::array<std::string_view, 5> kKnown{"KHR_mesh_quantization",
                                                     "KHR_texture_transform", "KHR_materials_unlit",
                                                     "KHR_materials_specular", "KHR_materials_ior"};
    return std::find(kKnown.begin(), kKnown.end(), extension) != kKnown.end();
  }
  /// (and not one that goes deeper than any that is of use)
  bool nodes_are_a_tree() const {
    constexpr int kDeepest = 256;
    for (size_t i = 0; i < data_->nodes_count; i++) {
      int up = 0;
      for (const cgltf_node *node = &data_->nodes[i]; node != nullptr; node = node->parent) {
        if (up++ > kDeepest)
          return false;
      }
    }
    return true;
  }
  /// Remember which nodes are in the scene, which a node does not know.
  bool look_at_scene() {
    const cgltf_scene *scene = data_->scene != nullptr   ? data_->scene
                               : data_->scenes_count > 0 ? data_->scenes
                                                         : nullptr;
    if (!is_room(in_scene_.make(data_->nodes_count)))
      return false;
    if (scene == nullptr) {
      std::fill(in_scene_.begin(), in_scene_.end(), true);
      return true;
    }
    for (size_t i = 0; i < scene->nodes_count; i++)
      in_scene_[static_cast<size_t>(scene->nodes[i] - data_->nodes)] = true;
    return true;
  }
  /// Whether something has to be drawn for a node: it is in the scene, and has a mesh.
  bool is_to_draw(const cgltf_node &node) const {
    if (node.mesh == nullptr)
      return false;
    const cgltf_node *top = &node;
    while (top->parent != nullptr)
      top = top->parent;
    return in_scene_[static_cast<size_t>(top - data_->nodes)];
  }
  std::string_view name_of(const cgltf_node &node) const {
    return node.name != nullptr ? std::string_view(node.name) : pieces_of(node).name;
  }
  const Pieces &pieces_of(const cgltf_node &node) const {
    return pieces_[static_cast<size_t>(node.mesh - data_->meshes)];
  }

  /// See what there is to do with each piece of each mesh, which is the same wherever it is put.
  bool look_at_meshes() {
    size_t count = 0;
    for (size_t m = 0; m < data_->meshes_count; m++)
      count += data_->meshes[m].primitives_count;
    if (!is_room(pieces_.make(data_->meshes_count)) || !is_room(drawn_.make(count)))
      return false;
    size_t drawn = 0;
    for (size_t m = 0; m < data_->meshes_count; m++) {
      const cgltf_mesh &mesh = data_->meshes[m];
      Pieces &pieces = pieces_[m];
      pieces.first = drawn;
      if (mesh.name != nullptr)
        pieces.name = mesh.name;
      for (size_t p = 0; p < mesh.primitives_count; p++) {
        const Use use = look_at(mesh.primitives[p], drawn_[drawn]);
        pieces.left_out += use == Use::LeaveOut ? 1 : 0;
        drawn += use == Use::Draw ? 1 : 0;
      }
      pieces.count = pieces.in_file = drawn - pieces.first;
    }
    return true;
  }
  /// Where a node puts its pieces, or nothing if it has none, or if that makes no sense.
  std::optional<Placement> place(const cgltf_node &node) const {
    return pieces_of(node).count > 0 ? Placement::of(node, config_.scale) : std::nullopt;
  }
  /// Make room for all the parts, which are as many as pieces that are drawn at all the nodes.
  bool make_room() {
    uint64_t parts = 0, letters = 0, left_out = 0;
    for (size_t i = 0; i < data_->nodes_count; i++) {
      const cgltf_node &node = data_->nodes[i];
      if (!is_to_draw(node))
        continue;
      const Pieces &pieces = pieces_of(node);
      left_out += pieces.left_out;
      if (!place(node)) {
        left_out += pieces.in_file;
        continue;
      }
      parts += pieces.count;
      letters += name_of(node).size();
    }
    model_.counts_.left_out = static_cast<size_t>(left_out);
    if (!is_room(parts <= std::numeric_limits<uint32_t>::max() / sizeof(Part) &&
                 letters <= std::numeric_limits<uint32_t>::max()))
      return false;
    return make_buffer(model_.parts_, static_cast<size_t>(parts)) &&
           make_buffer(model_.shapes_, static_cast<size_t>(parts)) &&
           make_buffer(model_.names_, static_cast<size_t>(letters));
  }
  /// Make the pictures of all that is drawn.
  bool make_pictures() {
    if (!make_buffer(model_.pictures_, data_->materials_count) ||
        !is_room(made_.make(data_->materials_count)) ||
        !is_room(softs_.make(data_->materials_count)))
      return false;
    for (size_t i = 0; i < data_->nodes_count; i++) {
      const cgltf_node &node = data_->nodes[i];
      if (!is_to_draw(node) || !place(node))
        continue;
      const Pieces &pieces = pieces_of(node);
      for (size_t p = 0; p < pieces.count; p++) {
        const cgltf_material *const material = drawn_[pieces.first + p].from->material;
        if (material != nullptr && !make_picture(*material))
          return false;
      }
    }
    return true;
  }
  /// Its picture, if it has one that could be read.
  const Picture *picture_of(const cgltf_material *material) const {
    return material != nullptr ? made_[static_cast<size_t>(material - data_->materials)].picture
                               : nullptr;
  }

  /// How many pixels of a texture there are on a triangle, of each kind.
  struct Seen {
    uint32_t rows{0}; ///< that were looked at
    uint32_t pixels{0};
    uint32_t there{0};   ///< where there is anything,
    uint32_t loose{0};   ///< where that is so only in part, and it is no edge,
    uint32_t patches{0}; ///< and where it is glass
    uint32_t places{0};  ///< some of them,
    uint32_t opacity{0}; ///< and how opaque all of those are together
  };
  /// A texture that is there only in part at some places, and which pixels are of which kind.
  struct Soft {
    Bits there{}, loose{}, patches{};
    Seen whole{}; ///< of all of it
  };
  const Soft &soft_of(const Picture &picture) const {
    return softs_[static_cast<size_t>(&picture - model_.pictures_.begin())];
  }
  /// How opaque a pixel of a soft texture is.
  static uint8_t opacity_at(const Picture &picture, size_t at) {
    const render3d::Texture &texture = picture.texture;
    const size_t index = texture.bits == 8 ? texture.indices[at]
                         : at % 2 == 0     ? texture.indices[at / 2] >> 4
                                           : texture.indices[at / 2] & 15;
    return picture.opacity[index];
  }
  /// Count the pixels of a part of a row, which repeats beyond its edges.
  static void count_row(const Picture &picture, const Soft &soft, int row, int from, uint32_t count,
                        Seen &seen) {
    const render3d::Texture &texture = picture.texture;
    const auto width = static_cast<size_t>(texture.width());
    const size_t first = (static_cast<size_t>(row) & (texture.height() - 1U)) << texture.log2_width,
                 left = static_cast<size_t>(from) & (width - 1);
    const size_t part = count % width, until_edge = std::min(part, width - left);
    const auto of = [&](const Bits &kind) {
      const uint32_t of_all =
          count < width ? 0 : kind.count(first, width) * static_cast<uint32_t>(count / width);
      return of_all + kind.count(first + left, until_edge) + kind.count(first, part - until_edge);
    };
    seen.pixels += count;
    seen.there += of(soft.there);
    seen.loose += of(soft.loose);
    seen.patches += of(soft.patches);
    // (four of them, which are others in each row, so that they are not the same ones of a texture
    // that repeats)
    for (uint32_t i = 0; i < 4; i++) {
      const size_t at = (i * count / 4 + seen.rows * 37) % count;
      seen.opacity += opacity_at(picture, first + ((left + at) & (width - 1)));
      seen.places++;
    }
  }
  /// See which pixels of a soft texture are of which kind. False only if there is no room.
  static bool sort_pixels(const Picture &picture, Soft &soft) {
    const int width = picture.texture.width(), height = picture.texture.height();
    const size_t pixels = static_cast<size_t>(width) * static_cast<size_t>(height);
    Bits in_part;
    if (!soft.there.make(pixels) || !soft.loose.make(pixels) || !in_part.make(pixels))
      return false;
    for (size_t at = 0; at < pixels; at++) {
      const uint8_t opacity = opacity_at(picture, at);
      if (opacity > 0)
        soft.there.set(at);
      if (opacity > 0 && opacity < 240)
        in_part.set(at);
    }
    // The edge of something is a line of such pixels. But in hair, smoke or rough water there are
    // others all round: so of it and those beside it there are 6 of 9
    const auto in_column = [&](int column, int row) {
      int sum = 0;
      for (int y = row - 1; y <= row + 1; y++)
        sum += in_part[static_cast<size_t>((y & (height - 1)) * width + (column & (width - 1)))];
      return sum;
    };
    for (int y = 0; y < height; y++) {
      int left = in_column(-1, y), here = in_column(0, y);
      for (int x = 0; x < width; x++) {
        const int right = in_column(x + 1, y);
        const auto at = static_cast<size_t>(y * width + x);
        if (in_part[at] && left + here + right >= 6)
          soft.loose.set(at);
        left = here;
        here = right;
      }
      soft.whole.rows++;
      count_row(picture, soft, y, 0, static_cast<uint32_t>(width), soft.whole);
    }
    return true;
  }
  /// How many rows of a texture are looked at on a triangle. A taller one has only the first of
  /// every 3, 5 or more, but not the same ones each time it is repeated: their number is even.
  static constexpr int kMostRows = 1000;
  /// See what there is on a triangle.
  /// @param corners Where its corners are on the texture.
  /// @param step Of how many rows one was looked at.
  Seen look_at(const Picture &picture, const std::array<render3d::Vertex, 3> &corners,
               int &step) const {
    const render3d::Texture &texture = picture.texture;
    const Soft &soft = soft_of(picture);
    step = 1;
    // in pixels, from the first time on that it is there
    std::array<float, 3> x{}, y{};
    const float u = std::floor(std::min({corners[0].u, corners[1].u, corners[2].u})),
                v = std::floor(std::min({corners[0].v, corners[1].v, corners[2].v}));
    for (size_t i = 0; i < 3; i++) {
      x[i] = (corners[i].u - u) * static_cast<float>(texture.width());
      y[i] = (corners[i].v - v) * static_cast<float>(texture.height());
    }
    // (none is below 0, so if any is too far away or no number, all of them together are as well)
    if (!(x[0] + x[1] + x[2] + y[0] + y[1] + y[2] < 1e6f))
      return soft.whole;
    const float top = std::min({y[0], y[1], y[2]}), bottom = std::max({y[0], y[1], y[2]});
    step = static_cast<int>((bottom - top) / kMostRows) | 1;
    const auto first = [](float from) { return static_cast<int>(std::ceil(from - 0.5f)); };
    Seen seen;
    for (int row = first(top); static_cast<float>(row) + 0.5f < bottom; row += step) {
      seen.rows++; // (also those on which it is so narrow that it is between two pixels)
      const float middle = static_cast<float>(row) + 0.5f;
      float left = std::numeric_limits<float>::max(), right = -left;
      for (size_t i = 0, j = 2; i < 3; j = i++) {
        if ((y[i] <= middle) == (y[j] <= middle))
          continue;
        const float at = x[i] + (middle - y[i]) * (x[j] - x[i]) / (y[j] - y[i]);
        left = std::min(left, at);
        right = std::max(right, at);
      }
      const int from = first(left), to = first(right);
      if (to > from)
        count_row(picture, soft, row, from, static_cast<uint32_t>(to - from), seen);
    }
    if (seen.pixels == 0) // it is so small that it is between them
      count_row(picture, soft, static_cast<int>((y[0] + y[1] + y[2]) / 3),
                static_cast<int>((x[0] + x[1] + x[2]) / 3), 1, seen);
    return seen;
  }
  /// See what can be seen through of those pieces that have a texture that is there in part at some
  /// places: a car has windows, but the rest of it hides what is behind it. So such a piece becomes
  /// two of them. False only if there is no room.
  bool look_through() {
    const size_t count =
        std::accumulate(pieces_.begin(), pieces_.end(), size_t{0},
                        [](size_t sum, const Pieces &pieces) { return sum + pieces.count; });
    Buffer<Drawn> all; // (each could become two)
    size_t used = 0;
    for (Pieces &pieces : pieces_) {
      const size_t first = used;
      for (size_t p = 0; p < pieces.count; p++) {
        Drawn &drawn = drawn_[pieces.first + p];
        const Picture *const picture = picture_of(drawn.from->material);
        Drawn clear;
        if (picture != nullptr && picture->opacity.size() > 0) {
          if (all.size() == 0) { // (most models have none)
            if (!is_room(all.make(2 * count)))
              return false;
            for (size_t i = 0; i < pieces.first + p; i++)
              all[i] = std::move(drawn_[i]);
          }
          if (!split(drawn, *picture, clear))
            return false;
        }
        if (all.size() > 0) {
          if (drawn.triangles > 0)
            all[used++] = std::move(drawn);
          if (clear.triangles > 0)
            all[used++] = std::move(clear);
        } else {
          used++;
        }
      }
      pieces.first = first;
      pieces.count = used - first;
    }
    if (all.size() > 0)
      drawn_ = std::move(all);
    return true;
  }
  /// Take out of a piece what can be seen through.
  /// @param solid The piece, and then what is left of it: it may be nothing.
  /// @param clear What can be seen through, if there is any.
  bool split(Drawn &solid, const Picture &picture, Drawn &clear) {
    const auto piece = piece_of(solid.sources);
    if (!piece)
      return false; // (it was there before)
    const size_t count = piece->positions->count();
    const cgltf_texture_view *const view = view_of(solid.from->material);
    const auto everything = [&](float there) {
      clear = std::exchange(solid, Drawn());
      clear.is_clear = true;
      clear.there = there;
    };
    Buffer<uint8_t> is_clear;                // of each triangle
    Buffer<uint32_t> all_corners, new_place; // and its corners, and where a vertex is in its part
    if (!is_room(is_clear.make(solid.triangles) && all_corners.make(3 * solid.triangles)))
      return false;
    float opacity = 0, pixels = 0; // of all that is clear
    bool is_glass = false, is_done = true;
    size_t triangle = 0, clear_ones = 0;
    for_each_triangle(*solid.from, piece->indices, count, [&](const std::array<size_t, 3> &of) {
      std::array<render3d::Vertex, 3> corners;
      for (size_t c = 0; c < 3; c++) {
        all_corners[3 * triangle + c] = static_cast<uint32_t>(of[c]);
        if (piece->places)
          corners[c] = on_texture(*piece, view, of[c]);
      }
      is_done = is_done && work_ > 0;
      if (!is_done)
        return;
      int step = 1;
      const Seen here = look_at(picture, corners, step);
      work_ -= std::min<uint64_t>(work_, 2 * uint64_t{here.rows} + 8);
      // Of hair or rough water some triangles have no place that is as even as glass, and are
      // beside others that have. So they are clear as well, unless it is only edges that are there
      // in part
      const bool is_soft = here.patches > 0 || 16 * uint64_t{here.loose} > here.there;
      is_glass = is_glass || is_soft;
      if (is_soft || here.there == 0) { // (one with nothing on it hides nothing either)
        is_clear[triangle] = 1;
        clear_ones++;
        const float size = static_cast<float>(here.pixels) * static_cast<float>(step);
        opacity += size * static_cast<float>(here.opacity) / static_cast<float>(here.places);
        pixels += size;
      }
      triangle++;
    });
    if (!is_done) { // it is too much to look at all of it
      everything(1);
      return true;
    }
    if (!is_glass)
      return true;
    const float there = opacity / (255 * pixels);
    if (clear_ones == solid.triangles) {
      everything(there);
      return true;
    }
    clear = {.from = solid.from,
             .sources = solid.sources,
             .triangles = clear_ones,
             .is_clear = true,
             .there = there};
    solid.triangles -= clear_ones;
    if (!is_room(new_place.make(count)))
      return false;
    for (Drawn *part : {&solid, &clear}) { // each gets only the vertices that it has
      constexpr uint32_t kNone = std::numeric_limits<uint32_t>::max();
      std::fill(new_place.begin(), new_place.end(), kNone);
      if (!is_room(part->corners.make(3 * part->triangles)))
        return false;
      uint32_t used = 0;
      size_t corner = 0;
      for (size_t i = 0; i < all_corners.size(); i++) {
        if ((is_clear[i / 3] != 0) != part->is_clear)
          continue;
        uint32_t &vertex = new_place[all_corners[i]];
        if (vertex == kNone)
          vertex = used++;
        part->corners[corner++] = vertex;
      }
      if (!is_room(part->vertices.make(used)))
        return false;
      for (size_t i = 0; i < count; i++) {
        if (new_place[i] != kNone)
          part->vertices[new_place[i]] = static_cast<uint32_t>(i);
      }
    }
    return true;
  }
  /// Whether there was room for something. If not, that is what will be told in the end.
  bool is_room(bool there_was) {
    no_memory_ = no_memory_ || !there_was;
    return there_was;
  }

  /// Go through the corners of each triangle. It ends when `with` says so, or at one that there is
  /// not.
  static bool for_each_triangle(const cgltf_primitive &from, const std::optional<Numbers> &indices,
                                size_t vertices, const auto &with) {
    const size_t count = indices ? indices->count() : vertices;
    const auto corner = [&](size_t i) { return indices ? indices->index(i) : i; };
    const bool list = from.type == cgltf_primitive_type_triangles,
               strip = from.type == cgltf_primitive_type_triangle_strip,
               fan = from.type == cgltf_primitive_type_triangle_fan;
    if (!list && !strip && !fan)
      return false;
    for (size_t i = 0; i + 2 < count; i += list ? 3 : 1) {
      const size_t odd = strip ? i % 2 : 0;
      const std::array<size_t, 3> of{corner(fan ? 0 : i + odd), corner(i + 1 - odd), corner(i + 2)};
      if (*std::max_element(of.begin(), of.end()) >= vertices)
        return false;
      if (of[0] != of[1] && of[1] != of[2] && of[2] != of[0]) // (strips have some that are none)
        with(of);
    }
    return true;
  }
  static Sources sources_of(const cgltf_primitive &from) {
    int which = 0;
    if (const cgltf_texture_view *view = view_of(from.material))
      which = view->has_transform && view->transform.has_texcoord ? view->transform.texcoord
                                                                  : view->texcoord;
    return {.positions = cgltf_find_accessor(&from, cgltf_attribute_type_position, 0),
            .normals = cgltf_find_accessor(&from, cgltf_attribute_type_normal, 0),
            .places = cgltf_find_accessor(&from, cgltf_attribute_type_texcoord, which),
            .colors = cgltf_find_accessor(&from, cgltf_attribute_type_color, 0),
            .indices = from.indices};
  }
  /// Its numbers, if they can be read: none of them may be there and not be good.
  static std::optional<Piece> piece_of(const Sources &from) {
    Piece piece;
    piece.positions = Numbers::of(from.positions, 3);
    if (!piece.positions || piece.positions->count() > render3d::kMostVertices)
      return std::nullopt;
    bool good = true;
    const auto numbers_of = [&](const cgltf_accessor *numbers, size_t size) {
      const auto found = Numbers::of(numbers, size);
      good = good && (numbers == nullptr || (found && found->count() == piece.positions->count()));
      return found;
    };
    piece.normals = numbers_of(from.normals, 3);
    piece.colors = numbers_of(from.colors, 3);
    piece.places = numbers_of(from.places, 2);
    if (from.indices != nullptr) {
      piece.indices = Numbers::of(from.indices, 1);
      good = good && piece.indices && from.indices->component_type != cgltf_component_type_r_32f;
    }
    return good ? std::optional(piece) : std::nullopt;
  }
  static const cgltf_texture_view *view_of(const cgltf_material *material) {
    return material != nullptr && material->has_pbr_metallic_roughness &&
                   material->pbr_metallic_roughness.base_color_texture.texture != nullptr
               ? &material->pbr_metallic_roughness.base_color_texture
               : nullptr;
  }
  static Shrinker::Look look_of(const cgltf_material *material) {
    Shrinker::Look look;
    if (material == nullptr)
      return look;
    if (material->has_pbr_metallic_roughness)
      std::copy_n(material->pbr_metallic_roughness.base_color_factor, 4, look.factor.begin());
    look.mode = material->alpha_mode;
    if (look.mode == cgltf_alpha_mode_mask)
      look.least = material->alpha_cutoff;
    else
      look.factor[3] = 1; // (that of one that can be seen through is its opacity_of())
    return look;
  }
  /// How much there is of a material, 0 to 1, if it can be seen through. Its texture may have less.
  static float opacity_of(const cgltf_material *material) {
    if (material == nullptr || material->alpha_mode != cgltf_alpha_mode_blend ||
        !material->has_pbr_metallic_roughness)
      return 1;
    const float opacity = material->pbr_metallic_roughness.base_color_factor[3];
    return opacity > 0 ? std::min(opacity, 1.0f) : 0; // (0 for what is no number)
  }
  /// @param drawn What there is to know about it, when it is to be drawn.
  Use look_at(const cgltf_primitive &from, Drawn &drawn) {
    const Sources sources = sources_of(from);
    const auto piece = piece_of(sources);
    if (!piece)
      return Use::LeaveOut;
    const size_t count = piece->positions->count();
    const uint64_t work = count + (piece->indices ? piece->indices->count() : 0);
    if (work > work_)
      return Use::LeaveOut;
    work_ -= work;
    for (size_t i = 0; i < count; i++) {
      const Vector at = piece->positions->vector(i);
      if (!is_near(at.x()) || !is_near(at.y()) || !is_near(at.z()))
        return Use::LeaveOut;
    }
    size_t triangles = 0;
    if (!for_each_triangle(from, piece->indices, count, [&](const auto &) { triangles++; }) ||
        triangles == 0)
      return Use::LeaveOut;
    const Shrinker::Look look = look_of(from.material);
    if (look.mode == cgltf_alpha_mode_mask && view_of(from.material) == nullptr &&
        look.factor[3] < look.least)
      return Use::Unseen;
    if (opacity_of(from.material) == 0)
      return Use::Unseen;
    drawn = {.from = &from, .sources = sources, .triangles = triangles};
    return Use::Draw;
  }

  /// Make a part. False only if there is no room.
  bool make(size_t index, Drawn &drawn, const Placement &placement) {
    const cgltf_primitive &from = *drawn.from;
    const size_t triangles = drawn.triangles;
    const auto piece = piece_of(drawn.sources);
    if (!piece)
      return false; // (it was there before)
    Part &part = model_.parts_[index];
    Shape &shape = model_.shapes_[index];
    const Shrinker::Look look = look_of(from.material);
    const Picture *const picture = picture_of(from.material);
    render3d::Material &material = part.material;
    material.color = to_color(look.factor[0], look.factor[1], look.factor[2]);
    if (from.material != nullptr) {
      material.two_sided = from.material->double_sided != 0;
      material.lit = from.material->unlit == 0;
      material.opacity = opacity_of(from.material);
    }
    if (picture != nullptr) {
      material.texture = &picture->texture;
      material.opacity *= picture->opacity_of_all;
    }
    // What nothing can be seen through is drawn as what it is: that is faster, and hides what is
    // behind it. Many files say of such things that they can be seen through.
    if (material.opacity < 1 || drawn.is_clear)
      material.blend = render3d::Blend::Mix;
    shape.there = drawn.there;

    // (where its vertices are in the file)
    const auto in_file = [&](size_t i) {
      return drawn.vertices.size() > 0 ? size_t{drawn.vertices[i]} : i;
    };
    const size_t count =
        drawn.vertices.size() > 0 ? drawn.vertices.size() : piece->positions->count();
    // Without normals each triangle is flat, so it has corners of its own. Where a microcontroller
    // cannot have as many it is round, on a computer too, so that it looks the same.
    constexpr size_t kMostWith16Bits = 65536;
    const bool no_normals = !piece->normals && material.lit;
    const bool flat = no_normals && 3 * triangles <= kMostWith16Bits;
    const bool colored = piece->colors && material.texture == nullptr;
    const bool many = render3d::kManyVertices && !flat && count > kMostWith16Bits;
    if (!make_buffer(shape.vertices, flat ? 3 * triangles : count) ||
        !make_buffer(shape.triangles, many ? 0 : 3 * triangles) ||
        !make_buffer(shape.many_triangles, many ? 3 * triangles : 0) ||
        !make_buffer(shape.colors, colored ? shape.vertices.size() : 0))
      return false;
    const cgltf_texture_view *const view =
        material.texture != nullptr ? view_of(from.material) : nullptr;
    const auto put = [&](size_t vertex_of_it, size_t to) {
      const size_t i = in_file(vertex_of_it);
      render3d::Vertex &vertex = shape.vertices[to];
      if (view != nullptr && piece->places)
        vertex = on_texture(*piece, view, i);
      vertex.position = placement.place(piece->positions->vector(i));
      if (piece->normals)
        vertex.normal = placement.turn_normal(piece->normals->vector(i));
      if (colored)
        shape.colors[to] = to_color(piece->colors->number(i, 0) * look.factor[0],
                                    piece->colors->number(i, 1) * look.factor[1],
                                    piece->colors->number(i, 2) * look.factor[2]);
    };
    for (size_t i = 0; !flat && i < count; i++)
      put(i, i);
    // Corners that make no triangle take only time, and again wherever the piece is. So if they are
    // the most of them, it keeps the others.
    Buffer<uint32_t> &corners = drawn.corners;
    const bool kept = corners.size() > 0,
               keep = !kept && piece->indices && piece->indices->count() / 2 > 3 * triangles;
    if (keep && !is_room(corners.make(3 * triangles)))
      return false;
    size_t at = 0;
    const auto add = [&](std::array<size_t, 3> of) {
      for (size_t c = 0; keep && c < 3; c++)
        corners[at + c] = static_cast<uint32_t>(of[c]);
      if (placement.mirrors) // then it goes round the other way
        std::swap(of[1], of[2]);
      for (size_t c = 0; c < 3; c++) {
        if (flat) {
          put(of[c], at + c);
          of[c] = at + c;
        }
        if (many)
          shape.many_triangles[at + c] = static_cast<uint32_t>(of[c]);
        else
          shape.triangles[at + c] = static_cast<uint16_t>(of[c]);
      }
      if (no_normals) { // (that of a larger triangle counts for more, where they are added up)
        const auto corner = [&](size_t c) -> render3d::Vertex & { return shape.vertices[of[c]]; };
        const Vector out = (corner(1).position - corner(0).position)
                               .cross(corner(2).position - corner(0).position);
        for (size_t c = 0; c < 3; c++)
          corner(c).normal = corner(c).normal + out;
      }
      at += 3;
    };
    if (kept) {
      for (size_t i = 0; i < corners.size(); i += 3)
        add({corners[i], corners[i + 1], corners[i + 2]});
    } else {
      for_each_triangle(from, piece->indices, count, add);
    }
    for (size_t i = 0; no_normals && i < shape.vertices.size(); i++)
      shape.vertices[i].normal = shape.vertices[i].normal.normalized();
    return true;
  }
  /// A vertex that is only where one of a piece is on its texture.
  static render3d::Vertex on_texture(const Piece &piece, const cgltf_texture_view *view, size_t i) {
    render3d::Vertex vertex{.u = piece.places->number(i, 0), .v = piece.places->number(i, 1)};
    if (view->has_transform)
      move_on_texture(view->transform, vertex);
    return vertex;
  }
  static void move_on_texture(const cgltf_texture_transform &by, render3d::Vertex &vertex) {
    // (The matrix in the text of KHR_texture_transform turns the other way than its description. It
    // is as Khronos' own renderer and others do it.)
    const float u = vertex.u * by.scale[0], v = vertex.v * by.scale[1];
    const float cosine = std::cos(by.rotation), sine = std::sin(by.rotation);
    vertex.u = cosine * u + sine * v + by.offset[0];
    vertex.v = -sine * u + cosine * v + by.offset[1];
  }

  /// Make the picture of a material, which is made once for all that have the same one and the same
  /// look. False only if there is no room.
  bool make_picture(const cgltf_material &material) {
    Made &made = made_[static_cast<size_t>(&material - data_->materials)];
    const cgltf_texture_view *const view = view_of(&material);
    const cgltf_image *const image = view != nullptr ? image_of(*view->texture) : nullptr;
    if (image == nullptr || made.image != nullptr)
      return true;
    const Shrinker::Look look = look_of(&material);
    const Made *same = nullptr;
    for (const Made &other : made_) {
      if (other.image != image)
        continue;
      if (other.look == look) {
        same = &other;
        break;
      }
      if (other.picture == nullptr) // it cannot be read, and so not with another look either
        same = &other;
    }
    const Picture *found = nullptr;
    if (same != nullptr) {
      found = same->picture;
    } else {
      found = decode(*image, look);
      if (no_memory_)
        return false;
      model_.counts_.pictures_left_out += found == nullptr ? 1 : 0;
    }
    made = {image, look, found};
    return true;
  }
  /// The picture of a texture. One of a kind that glTF itself does not have goes to the function
  /// for the others.
  static const cgltf_image *image_of(const cgltf_texture &texture) {
    return texture.image != nullptr        ? texture.image
           : texture.webp_image != nullptr ? texture.webp_image
                                           : texture.basisu_image;
  }
  const Picture *decode(const cgltf_image &image, const Shrinker::Look &look) {
    if (beside_ == 0)
      return nullptr;
    const uint64_t pixels = pixels_;
    const Picture *picture = nullptr;
    uint64_t size = 0; // of what it is in the file
    if (const auto bytes = bytes_of(image.buffer_view)) {
      picture = decode(*bytes, look);
      size = bytes->size();
    } else if (image.uri != nullptr) {
      Buffer<uint8_t> own;
      if (read_uri(image.uri, own))
        picture = decode(own, look);
      size = is_data(image.uri) ? std::strlen(image.uri) : 0;
    }
    // There is a limit to its pixels, but it may have a lot beside them (none has more than 8
    // bytes, which are 11 letters), and all of that is gone through again for each look.
    const uint64_t of_use = 11 * (pixels - pixels_);
    beside_ -= std::min(beside_, size > of_use ? size - of_use : 0);
    return picture;
  }
  const Picture *decode(Bytes file, const Shrinker::Look &look) {
    if (file.empty())
      return nullptr;
    std::optional<Shrinker> shrinker;
    const auto size = [&](int width, int height) {
      const uint64_t pixels = uint64_t(uint32_t(width)) * uint32_t(height);
      if (shrinker || width < 1 || height < 1 || width > config_.largest_picture ||
          height > config_.largest_picture || pixels > pixels_)
        return false;
      pixels_ -= pixels;
      shrinker.emplace(width, height, config_.largest_texture, look);
      return is_room(shrinker->is_good());
    };
    const auto row = [&](int y, Bytes pixels) { return shrinker && shrinker->add(y, pixels); };
    auto result = png::decode(file, nullptr); // (is it one that can be read?)
    if (result == png::Result::Stopped) {
      const auto info = png::info(file);
      if (info && size(info->width, info->height))
        result = png::decode(file, row);
      is_room(result != png::Result::NoMemory);
      if (result != png::Result::Good)
        return nullptr;
    } else if (config_.decode_picture == nullptr || !config_.decode_picture(file, size, row)) {
      return nullptr;
    }
    if (no_memory_ || !shrinker || !shrinker->is_done())
      return nullptr;
    shrinker->finish();
    Buffer<uint8_t> opacity = shrinker->take_opacity();
    if (opacity.size() > soft_pixels_) // (its colors take longer to find than those of others)
      return nullptr;
    soft_pixels_ -= opacity.size();
    Picture &picture = model_.pictures_[model_.counts_.textures];
    Soft &soft = softs_[model_.counts_.textures++];
    soft.patches = shrinker->take_patches();
    picture.texture = shrinker->texture();
    picture.texels = shrinker->take();
    picture.opacity = std::move(opacity);
    picture.opacity_of_all = shrinker->opacity_of_all();
    picture.texture.texels = picture.texels.begin();
    shrinker.reset(); // (so that there is room for a palette)
    if ((config_.texture_bits < 16 || picture.opacity.size() > 0) &&
        !is_room(find_palette(picture)))
      return nullptr;
    bytes_ +=
        picture.texels.size() * sizeof(uint16_t) + picture.indices.size() + picture.opacity.size();
    if (!is_room(bytes_ <= config_.most_bytes))
      return nullptr;
    if (picture.opacity.size() > 0 && !is_room(sort_pixels(picture, soft)))
      return nullptr;
    return &picture;
  }
  /// Give a texture a palette, if it is smaller with one, or if it is soft: only a color of a
  /// palette can be there in part. False only if there is no room.
  bool find_palette(Picture &picture) const {
    using detail::FewerColors;
    render3d::Texture &texture = picture.texture;
    const Buffer<uint16_t> &texels = picture.texels;
    const Buffer<uint8_t> &opacity = picture.opacity; // of each pixel until now
    const bool soft = opacity.size() > 0;
    const auto hole = texture.transparent;
    const auto is_gone = [](uint8_t of) { return FewerColors::steps_of(of) == 0; };
    // (it is the first one)
    const size_t holes = hole || std::any_of(opacity.begin(), opacity.end(), is_gone) ? 1 : 0;
    const size_t most = (config_.texture_bits >= 8 ? 256 : 16) - holes;
    FewerColors found;
    if (!(soft ? found.make(texels, opacity, most) : found.make(texels, hole, most)))
      return false;
    const int bits = found.size() + holes <= 16 ? 4 : 8;
    const size_t colors = size_t{1} << bits,
                 bytes = (texels.size() * static_cast<size_t>(bits) + 7) / 8;
    if (!soft && bytes + colors * sizeof(uint16_t) >= texels.size() * sizeof(uint16_t))
      return true;
    Buffer<uint8_t> indices, opacities;
    Buffer<uint16_t> palette;
    if (!indices.make(bytes) || !palette.make(colors) ||
        !opacities.make(soft ? holes + found.size() : 0))
      return false;
    for (size_t i = 0; i < found.size(); i++) {
      palette[holes + i] = found[i];
      if (soft)
        opacities[holes + i] = static_cast<uint8_t>(std::min(found.opacity(i) * 8, 255));
    }
    for (size_t i = 0; i < texels.size(); i++) {
      const bool gone = soft ? is_gone(opacity[i]) : texels[i] == hole;
      const uint8_t steps = soft ? FewerColors::steps_of(opacity[i]) : FewerColors::kAll;
      const size_t index = gone ? 0 : holes + found.find(texels[i], steps);
      if (bits == 8)
        indices[i] = static_cast<uint8_t>(index);
      else // the left one of two is the upper half
        indices[i / 2] = static_cast<uint8_t>(indices[i / 2] | index << (i % 2 == 0 ? 4 : 0));
    }
    picture.indices = std::move(indices);
    picture.texels = std::move(palette);
    static constexpr std::array<uint8_t, 1> kFirstIsHole{0};
    texture.texels = nullptr;
    texture.transparent.reset();
    texture.indices = picture.indices.begin();
    texture.bits = static_cast<uint8_t>(bits);
    picture.opacity = std::move(opacities);
    texture.palette = {.colors = picture.texels, .opacity = picture.opacity};
    if (hole)
      texture.palette.opacity = kFirstIsHole;
    return true;
  }

  static bool is_data(std::string_view uri) { return uri.starts_with("data:"); }
  /// What is at an address: in the address itself, or in a file beside this one.
  bool read_uri(const char *uri, Buffer<uint8_t> &bytes) {
    const std::string_view at(uri);
    if (is_data(at)) {
      const size_t comma = at.find(',');
      return comma != std::string_view::npos && at.substr(0, comma).ends_with(";base64") &&
             from_base64(at.substr(comma + 1), bytes);
    }
    if (path_.empty() || at.find("://") != std::string_view::npos || at.size() > 1000)
      return false;
    std::string name(at);
    name.resize(cgltf_decode_uri(name.data()));
    const size_t slash = path_.find_last_of("/\\");
    return read_file(slash == std::string::npos ? name : path_.substr(0, slash + 1) + name, bytes);
  }
  bool from_base64(std::string_view text, Buffer<uint8_t> &bytes) {
    text = text.substr(0, text.find('='));
    if (!is_room(bytes.make(text.size() / 4 * 3 + text.size() % 4 * 3 / 4)))
      return false;
    uint32_t bits = 0;
    int filled = 0;
    size_t size = 0;
    for (const char c : text) {
      uint32_t value = 0;
      if (c >= 'A' && c <= 'Z')
        value = static_cast<uint32_t>(c - 'A');
      else if (c >= 'a' && c <= 'z')
        value = static_cast<uint32_t>(c - 'a' + 26);
      else if (c >= '0' && c <= '9')
        value = static_cast<uint32_t>(c - '0' + 52);
      else if (c == '+' || c == '/')
        value = c == '+' ? 62 : 63;
      else
        return false;
      bits = bits << 6 | value;
      filled += 6;
      if (filled >= 8) {
        filled -= 8;
        bytes[size++] = static_cast<uint8_t>(bits >> filled);
      }
    }
    return true;
  }
  bool read_file(const std::string &path, Buffer<uint8_t> &bytes) {
    struct Close {
      void operator()(std::FILE *file) const { std::fclose(file); }
    };
    const std::unique_ptr<std::FILE, Close> file(std::fopen(path.c_str(), "rb"));
    if (file == nullptr || std::fseek(file.get(), 0, SEEK_END) != 0)
      return false;
    const long size = std::ftell(file.get());
    if (size < 0 || size == std::numeric_limits<long>::max() ||
        std::fseek(file.get(), 0, SEEK_SET) != 0)
      return false; // (a directory may be opened as well, and have any size)
    if (!is_room(bytes.make(static_cast<size_t>(size))))
      return false;
    return std::fread(bytes.begin(), 1, bytes.size(), file.get()) == bytes.size();
  }

  /// Put it to its place, and make the meshes, now that nothing of it moves any more.
  void finish() {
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
    for (size_t i = 0; i < model_.parts_.size(); i++) {
      const Shape &shape = model_.shapes_[i];
      const render3d::Mesh mesh =
          render3d::Mesh::of(shape.vertices, triangles_of(shape), shape.colors);
      model_.parts_[i].mesh = mesh;
      model_.counts_.vertices += mesh.vertices.size();
      model_.counts_.triangles += mesh.triangles.size() / 3;
    }
    model_.counts_.bytes = bytes_;
  }
  /// (It is a template so that a microcontroller, which has no such meshes, leaves that part out.)
  static render3d::Triangles triangles_of(const auto &shape) {
    if constexpr (render3d::kManyVertices) {
      if (shape.many_triangles.size() > 0)
        return shape.many_triangles;
    }
    return shape.triangles;
  }

  struct Made {
    const cgltf_image *image{nullptr};
    Shrinker::Look look{};
    const Picture *picture{nullptr};
  };

  Model &model_;
  Config config_;
  std::string path_{};
  cgltf_data *data_{nullptr};
  Buffer<bool> in_scene_{}; ///< of each node
  Buffer<Pieces> pieces_{}; ///< of each mesh
  Buffer<Drawn> drawn_{};
  Buffer<Made> made_{};  ///< the picture of each material
  Buffer<Soft> softs_{}; ///< of each picture, if it is there only in part at some places
  size_t bytes_{0};      ///< how much the model takes until now
  uint64_t work_{0};     ///< how many numbers there still are to look at
  uint64_t pixels_{0};   ///< and pixels to decode
  uint64_t soft_pixels_{256 * 65536}; ///< and pixels of textures that are there in part
  uint64_t beside_{0};                ///< and bytes of pictures that are no pixels
  bool no_memory_{false};
};

Result Model::load(std::span<const uint8_t> file, const Config &config) {
  *this = Model();
  const Result result = Loader(*this, config).load(file, "");
  return result == Result::Good ? result : give_up(result);
}

Result Model::load_file(const std::string &path, const Config &config) {
  *this = Model();
  const Result result = Loader(*this, config).load_file(path);
  return result == Result::Good ? result : give_up(result);
}

Result Model::give_up(Result why) {
  const size_t left_out = counts_.left_out;
  *this = Model();
  if (why == Result::Empty)
    counts_.left_out = left_out; // that may be why
  return why;
}

bool Model::draw(render3d::Renderer &renderer, const render3d::Frame &frame) const {
  bool seen = false;
  for (const Part &part : parts_)
    seen = renderer.draw(part.mesh, frame, part.material) || seen;
  return seen;
}

bool Model::draw_shadow(render3d::Renderer &renderer, const render3d::Frame &frame,
                        const render3d::Shadow &shadow) const {
  // Where there is a shadow already another one makes it no darker, so the darkest come first. (As
  // render3d has only so many steps of them, they are gone through at most that often)
  constexpr int kSteps = 32;
  const auto dark = [&](size_t i) {
    return static_cast<int>(parts_[i].material.opacity * shapes_[i].there * kSteps + 0.5f);
  };
  bool seen = false;
  for (int now = kSteps, next = 0; now > 0; now = next, next = 0) {
    for (size_t i = 0; i < parts_.size(); i++) {
      const int of_part = dark(i);
      if (of_part < now)
        next = std::max(next, of_part);
      if (of_part != now)
        continue;
      render3d::Shadow its_own = shadow;
      its_own.two_sided = shadow.two_sided || parts_[i].material.two_sided;
      its_own.opacity = shadow.opacity * parts_[i].material.opacity * shapes_[i].there;
      seen = renderer.draw_shadow(parts_[i].mesh, frame, its_own) || seen;
    }
  }
  return seen;
}
