#include "flat_lab.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iterator>
#include <numeric>
#include <utility>

#include "fewer_colors.hpp" // of gltf

#include "art.hpp" // of render2d's example
#include "saying.hpp"

using namespace espp::scene_lab;
namespace collision = espp::collision;
namespace render2d = espp::render2d;
using render2d::rgb565;

namespace {
constexpr int kStripHeight = 40;
constexpr uint16_t kBackground = rgb565(32, 36, 48);
/// It stands for what is not there, in an image without a palette.
constexpr uint16_t kNotThere = rgb565(255, 0, 255);
constexpr float kFurthest = 4096; // from the middle of the world, pixels
constexpr float kLargest = 512;   // half a shape's size
constexpr float kFinger = 4;      // how far beside something a hand may be, pixels in the picture
constexpr std::array<uint16_t, 6> kColors{rgb565(230, 70, 60),   rgb565(70, 160, 230),
                                          rgb565(240, 190, 50),  rgb565(110, 200, 100),
                                          rgb565(190, 120, 230), rgb565(240, 140, 70)};
const render2d::TileMap kGround{
    .tiles = art::kMapNumbers, .columns = 20, .rows = 15, .sheet = art::kTileSheet, .repeat = true};

std::string_view name_of(FlatLab::Kind kind) {
  constexpr std::array<std::string_view, 5> kNames{"image", "ball", "box", "bar", "text"};
  return kNames[static_cast<size_t>(kind)];
}

/// What a program calls something from a file: "my picture-2.png" is kMyPicture2.
std::string identifier_of(std::string_view file) {
  if (const size_t dot = file.rfind('.'); dot != std::string_view::npos && dot > 0)
    file = file.substr(0, dot);
  std::string name = "k";
  bool begins = true;
  for (const char c : file) {
    const auto letter = static_cast<unsigned char>(c);
    if (letter < 128 && std::isalnum(letter)) {
      name += static_cast<char>(begins ? std::toupper(letter) : letter);
      begins = false;
    } else {
      begins = true;
    }
  }
  return name.size() > 1 ? name : "kImage";
}

/// What a program has between two quotes for a text.
std::string in_quotes(std::string_view text) {
  std::string found = "\"";
  for (const char c : text) {
    if (c == '\n') {
      found += "\\n";
      continue;
    }
    if (c == '"' || c == '\\')
      found += '\\';
    found += c;
  }
  return found + '"';
}

/// FewerColors takes up to 65536 pixels. Of more, leave out some of those of each color.
std::vector<uint16_t> thinned(std::vector<uint16_t> colors) {
  constexpr size_t kMost = 65536;
  if (colors.size() <= kMost)
    return colors;
  std::vector<size_t> times(65536);
  for (const uint16_t color : colors)
    times[color]++;
  for (size_t of = 2;; of *= 2) {
    const auto left = [&](size_t many) { return many == 0 ? 0 : std::max<size_t>(many / of, 1); };
    const size_t all = std::accumulate(times.begin(), times.end(), size_t{0},
                                       [&](size_t sum, size_t many) { return sum + left(many); });
    if (all > kMost)
      continue;
    colors.clear();
    for (size_t color = 0; color < times.size(); color++)
      colors.insert(colors.end(), left(times[color]), static_cast<uint16_t>(color));
    return colors;
  }
}

size_t rounded_up(size_t count, size_t step) { return (count + step - 1) / step * step; }

// How many digits a program has after the point. What is drawn is rounded to that as well, so that
// it is the very same picture.
constexpr int kPlaceDigits = 2, kSizeDigits = 3, kAngleDigits = 4, kZoomDigits = 4,
              kOpacityDigits = 2;
float rounded(float value, int digits) { return read_back(written(value, digits)); }
FlatLab::Vector rounded(const FlatLab::Vector &v, int digits) {
  return FlatLab::Vector(rounded(v.x(), digits), rounded(v.y(), digits));
}

/// Half the size of a shape or an image to a hand, without its round corners, and their radius.
struct Outline {
  FlatLab::Vector half{};
  float radius{0};
};
} // namespace

// ---- the picture ----

FlatLab::FlatLab() {
  set_display(320, 240);
  new_table();
}

bool FlatLab::set_display(int wide, int high) {
  auto renderer = std::make_unique<render2d::Renderer>(
      render2d::Renderer::Config{.width = wide,
                                 .height = high,
                                 .strip_height = kStripHeight,
                                 .max_things = 128, // (the table has up to 80)
                                 .max_corners = 4 * kMostThings,
                                 .max_letters = kMostThings * kMostLetters,
                                 .background = kBackground});
  if (!renderer->is_valid())
    return false;
  renderer_ = std::move(renderer);
  width_ = wide;
  height_ = high;
  pixels_.assign(renderer_->strip_pixels(), 0);
  shown_.resize(wide, high, kStripHeight);
  return true;
}

void FlatLab::make_strips() {
  shown_.begin();
  for (size_t strip = 0; strip < renderer_->strips(); strip++) {
    if (!renderer_->has_changed(strip))
      continue;
    renderer_->render(strip, pixels_);
    shown_.take(strip, pixels_);
  }
}

// ---- an image ----

render2d::Image FlatLab::Picture::image() const {
  if (bits == 0)
    return {.pixels = pixels.data(), .width = width, .height = height, .transparent = transparent};
  return {.width = width,
          .height = height,
          .indices = indices.data(),
          .bits = bits,
          .palette = {.colors = colors, .opacity = opacity}};
}

size_t FlatLab::Picture::bytes() const {
  return 2 * pixels.size() + indices.size() + 2 * colors.size() + opacity.size();
}

bool FlatLab::set_image(std::string_view name, int wide, int high, std::span<const uint8_t> bytes,
                        int colors, bool soft, bool again) {
  if (wide < 1 || high < 1 || wide > kMostPixels || high > kMostPixels ||
      bytes.size() != 4 * static_cast<size_t>(wide) * static_cast<size_t>(high))
    return false;
  Picture made{.name = identifier_of(name),
               .width = wide,
               .height = high,
               .bits = colors == 16    ? 4
                       : colors == 256 ? 8
                                       : 0};
  take_colors(made, bytes, soft);
  // It looks at where pixels are, and not at what they are. These may be where others were
  renderer_->forget();
  if (again && picture_ != nullptr) {
    made.name = picture_->name;
    *picture_ = std::move(made);
    return true;
  }
  // It may be there already, by its own name or by one with a number
  const std::string name_of_it = made.name;
  for (const Thing &thing : things_) {
    if (thing.picture == nullptr || !thing.picture->name.starts_with(name_of_it))
      continue;
    made.name = thing.picture->name;
    if (made == *thing.picture) {
      picture_ = thing.picture;
      return true;
    }
  }
  made.name = name_of_it;
  // and another one may have that name, or one that image_header() makes of it
  const auto is_taken = [&](const std::string &wanted) {
    constexpr std::array<std::string_view, 5> kEnds{"", "Pixels", "Colors", "Opacity", "Indices"};
    const auto there = pictures();
    // (render2d has something of that name itself)
    return wanted == "kSmallFont" ||
           std::any_of(there.begin(), there.end(), [&](const Picture *one) {
             return std::any_of(kEnds.begin(), kEnds.end(), [&](std::string_view end) {
               return one->name + std::string(end) == wanted ||
                      wanted + std::string(end) == one->name;
             });
           });
  };
  for (int number = 2; is_taken(made.name); number++)
    made.name = name_of_it + "_" + std::to_string(number);
  picture_ = std::make_shared<Picture>(std::move(made));
  return true;
}

std::vector<const FlatLab::Picture *> FlatLab::pictures() const {
  std::vector<const Picture *> found;
  for (const Thing &thing : things_) {
    if (thing.picture != nullptr &&
        std::find(found.begin(), found.end(), thing.picture.get()) == found.end())
      found.push_back(thing.picture.get());
  }
  return found;
}

void FlatLab::take_colors(Picture &to, std::span<const uint8_t> bytes, bool soft) {
  const size_t count = bytes.size() / 4;
  const auto color_at = [&](size_t i) {
    return rgb565(bytes[4 * i], bytes[4 * i + 1], bytes[4 * i + 2]);
  };
  if (to.bits == 0) {
    to.pixels.resize(count);
    for (size_t i = 0; i < count; i++) {
      const bool there = bytes[4 * i + 3] >= 128;
      // (what has that color but is there gets one that looks the same)
      to.pixels[i] = !there                     ? kNotThere
                     : color_at(i) == kNotThere ? static_cast<uint16_t>(kNotThere + (1U << 5))
                                                : color_at(i);
      if (!there)
        to.transparent = kNotThere;
    }
    return;
  }
  // Each step of how opaque a pixel is has some colors of its own, but for those that are not to be
  // seen: these are all one. The colors that are opaque come last, and get what is left. (That many
  // steps and colors did best, in pictures with edges of all kinds)
  constexpr size_t kMostSteps = 8;
  const size_t steps = !soft          ? 1
                       : to.bits == 4 ? 3
                                      : kMostSteps,
               for_each = to.bits == 4 ? 2 : 16, most = size_t{1} << to.bits;
  const auto step_at = [&](size_t i) { return (bytes[4 * i + 3] * steps + 127) / 255; };
  std::array<std::vector<uint16_t>, kMostSteps + 1> of_step;
  std::array<size_t, kMostSteps + 1> opacities{};
  for (size_t i = 0; i < count; i++) {
    of_step[step_at(i)].push_back(color_at(i));
    opacities[step_at(i)] += bytes[4 * i + 3];
  }
  // how many different ones there are of each
  std::array<size_t, kMostSteps + 1> different{};
  std::vector<size_t> half_transparent;
  size_t left = most - (of_step[0].empty() ? 0 : 1), reserved = 0;
  for (size_t step = 1; step <= steps; step++) {
    if (of_step[step].empty())
      continue;
    opacities[step] /= of_step[step].size();
    of_step[step] = thinned(std::move(of_step[step]));
    std::vector<bool> there(65536);
    for (const uint16_t color : of_step[step]) {
      different[step] += there[color] ? 0 : 1;
      there[color] = true;
    }
    if (step == steps)
      continue;
    half_transparent.push_back(step);
    reserved += std::min(different[step], for_each);
  }
  std::array<espp::gltf::detail::FewerColors, kMostSteps + 1> fewer;
  const auto make = [&](size_t step, size_t colors) {
    fewer[step].make(of_step[step], std::nullopt, colors);
    left -= fewer[step].size();
  };
  if (!of_step[steps].empty())
    make(steps, left - reserved);
  // What the opaque ones have no use for goes to the others, such as in a pane of glass, which has
  // none that are opaque: first to those with the fewest colors, which may have no use for it
  // either
  std::sort(half_transparent.begin(), half_transparent.end(),
            [&](size_t a, size_t b) { return different[a] < different[b]; });
  for (size_t i = 0; i < half_transparent.size(); i++)
    make(half_transparent[i], left / (half_transparent.size() - i));
  std::array<size_t, kMostSteps + 1> first{};
  if (!of_step[0].empty()) {
    to.colors.push_back(0);
    to.opacity.push_back(0);
  }
  for (size_t step = 1; step <= steps; step++) {
    first[step] = to.colors.size();
    for (size_t i = 0; i < fewer[step].size(); i++) {
      to.colors.push_back(fewer[step][i]);
      if (step < steps)
        to.opacity.push_back(static_cast<uint8_t>(opacities[step]));
    }
  }
  to.colors.resize(most);
  to.indices.resize(to.bits == 4 ? (count + 1) / 2 : count);
  for (size_t i = 0; i < count; i++) {
    const size_t step = step_at(i),
                 which = first[step] + (step == 0 ? 0 : fewer[step].find(color_at(i)));
    if (to.bits == 8)
      to.indices[i] = static_cast<uint8_t>(which);
    else // the left one of two is in the upper half
      to.indices[i / 2] = static_cast<uint8_t>(to.indices[i / 2] | which << (i % 2 == 0 ? 4 : 0));
  }
}

std::string FlatLab::tell_image() const {
  Json json;
  json.open('{');
  if (picture_ != nullptr) {
    json.key("name").text(picture_->name);
    json.key("width").number(picture_->width).key("height").number(picture_->height);
    json.key("bytes").number(picture_->bytes());
  }
  return json.close('}').take();
}

std::string FlatLab::image_header() const {
  return picture_ != nullptr ? header_of({picture_.get()}) : "";
}
std::string FlatLab::images_header() const { return header_of(pictures()); }

std::string FlatLab::header_of(const std::vector<const Picture *> &pictures) {
  std::string text = "#pragma once\n\n// Made by espp's Scene Lab\n\n"
                     "#include <array>\n#include <cstdint>\n\n#include \"render2d.hpp\"\n";
  const auto list = [&](const std::string &type, const std::string &name, const auto &values) {
    text += "inline constexpr std::array<" + type + ", " + std::to_string(values.size()) + "> " +
            name + "{";
    constexpr size_t kInLine = 16;
    for (size_t i = 0; i < values.size(); i++) {
      text += i % kInLine == 0 ? "\n    " : " ";
      text += std::to_string(values[i]) + ",";
    }
    text += "\n};\n";
  };
  for (const Picture *picture : pictures) {
    const Picture &one = *picture;
    const std::string width = std::to_string(one.width), height = std::to_string(one.height);
    text +=
        "\n// " + width + " x " + height + " pixels, " + std::to_string(one.bytes()) + " bytes\n";
    std::string fields;
    if (one.bits == 0) {
      list("uint16_t", one.name + "Pixels", one.pixels);
      fields = "    .pixels = " + one.name + "Pixels.data(),\n";
    } else {
      list("uint16_t", one.name + "Colors", one.colors);
      if (!one.opacity.empty())
        list("uint8_t", one.name + "Opacity", one.opacity);
      list("uint8_t", one.name + "Indices", one.indices);
    }
    fields += "    .width = " + width + ",\n    .height = " + height + ",\n";
    if (one.transparent)
      fields += "    .transparent = " + std::to_string(*one.transparent) + ",\n";
    if (one.bits != 0)
      fields += "    .indices = " + one.name +
                "Indices.data(),\n    .bits = " + std::to_string(one.bits) +
                ",\n    .palette = {.colors = " + one.name + "Colors" +
                (one.opacity.empty() ? "" : ", .opacity = " + one.name + "Opacity") + "},\n";
    text += "inline constexpr espp::render2d::Image " + one.name + "{\n" + fields + "};\n";
  }
  return text;
}

// ---- a scene ----

namespace {
Outline outline_of(FlatLab::Kind kind, const FlatLab::Look &look, const render2d::Image &image) {
  using Vector = FlatLab::Vector;
  const auto &size = look.size;
  switch (kind) {
  case FlatLab::Kind::Image:
    return {.half = Vector(static_cast<float>(image.width), static_cast<float>(image.height)) *
                    (size[0] / 2)};
  case FlatLab::Kind::Ball:
    return {.radius = size[0]};
  case FlatLab::Kind::Box:
    return {.half = rounded(Vector(size[0] - size[2], size[1] - size[2]), kSizeDigits),
            .radius = size[2]};
  case FlatLab::Kind::Bar:
    return {.half = rounded(Vector(size[0] - size[1], 0), kSizeDigits), .radius = size[1]};
  case FlatLab::Kind::Text:
    break;
  }
  return {};
}
} // namespace

std::optional<size_t> FlatLab::index_of(int id) const {
  const auto found =
      std::find_if(things_.begin(), things_.end(), [&](const Thing &one) { return one.id == id; });
  if (found == things_.end())
    return std::nullopt;
  return static_cast<size_t>(std::distance(things_.begin(), found));
}

void FlatLab::reset(bool with_things) {
  things_.clear();
  held_.reset();
  if (!with_things)
    return;
  // (what does not fit into a small display can be found by moving that)
  add(Kind::Box, Vector(70, 60));
  add(Kind::Bar, Vector(230, 60));
  things_.back().look.angle = -0.4f;
  add(Kind::Ball, Vector(100, 90));
  things_.back().look.opacity = 0.7f;
  if (add(Kind::Image, Vector(180, 130)) >= 0)
    things_.back().look.angle = 0.5f;
  add(Kind::Text, Vector(12, 212));
}

int FlatLab::add(Kind kind, const Vector &at) {
  if (things_.size() >= kMostThings || kind > Kind::Text ||
      (kind == Kind::Image && picture_ == nullptr))
    return -1;
  constexpr std::array<std::array<float, 3>, 5> kSizes{
      {{1, 0, 0}, {24, 0, 0}, {36, 24, 6}, {40, 8, 0}, {2, 0, 0}}};
  Thing thing{.id = next_id_++, .kind = kind};
  thing.look.size = kSizes[static_cast<size_t>(kind)];
  thing.look.color = kind == Kind::Text ? 0xffff : kColors[things_.size() % kColors.size()];
  if (kind == Kind::Text)
    thing.text = "RENDER2D";
  if (kind == Kind::Image) {
    thing.picture = picture_;
    // a small one is hardly to be seen
    const int side = std::max(picture_->width, picture_->height);
    thing.look.size[0] = side <= 16 ? 3.0f : side <= 32 ? 2.0f : 1.0f;
  }
  things_.push_back(std::move(thing));
  Look look = things_.back().look;
  look.at = at;
  change(things_.back().id, look);
  return things_.back().id;
}

bool FlatLab::remove(int id) {
  const auto index = index_of(id);
  if (!index)
    return false;
  things_.erase(things_.begin() + static_cast<std::ptrdiff_t>(*index));
  return true;
}

bool FlatLab::change(int id, const Look &look) {
  const auto index = index_of(id);
  if (!index)
    return false;
  Thing &thing = things_[*index];
  const Look before = std::exchange(thing.look, look);
  Look &now = thing.look;
  now.at = rounded(Vector(between(look.at.x(), -kFurthest, kFurthest, before.at.x()),
                          between(look.at.y(), -kFurthest, kFurthest, before.at.y())),
                   kPlaceDigits);
  now.angle = rounded(between(look.angle, -1000, 1000, before.angle), kAngleDigits);
  now.opacity = rounded(between(look.opacity, 0, 1, before.opacity), kOpacityDigits);
  now.size = {}; // (those that it has no use for)
  const auto size = [&](size_t i, float low, float high) {
    now.size[i] = rounded(between(look.size[i], low, high, std::clamp(before.size[i], low, high)),
                          kSizeDigits);
  };
  switch (thing.kind) {
  case Kind::Image:
    size(0, 0.05f, 32);
    break;
  case Kind::Ball:
    size(0, 1, kLargest);
    break;
  case Kind::Box:
    size(0, 1, kLargest);
    size(1, 1, kLargest);
    size(2, 0, std::min(now.size[0], now.size[1]));
    break;
  case Kind::Bar:
    size(0, 1, kLargest);
    size(1, 0.5f, now.size[0]);
    break;
  case Kind::Text:
    size(0, 1, 16);
    now.size[0] = std::round(now.size[0]);
    now.angle = 0;
    break;
  }
  return true;
}

bool FlatLab::write(int id, std::string_view text) {
  const auto index = index_of(id);
  if (!index || things_[*index].kind != Kind::Text)
    return false;
  std::string &to = things_[*index].text;
  to.clear();
  for (const char c : text) {
    if ((static_cast<unsigned char>(c) & 0xc0) == 0x80)
      continue; // (it goes with the one before: one letter in UTF-8 can have up to four of them)
    if (to.size() == kMostLetters)
      break;
    to += c == '\n' || (c >= ' ' && c <= '~') ? c : '?'; // the font has no others
  }
  return true;
}

bool FlatLab::move(int id, bool to_front) {
  const auto index = index_of(id);
  if (!index)
    return false;
  const auto one = things_.begin() + static_cast<std::ptrdiff_t>(*index);
  if (to_front)
    std::rotate(one, one + 1, things_.end());
  else
    std::rotate(things_.begin(), one, one + 1);
  return true;
}

void FlatLab::set_view(const View &view) {
  view_ = {.zoom = rounded(between(view.zoom, 0.1f, 16, 1), kZoomDigits),
           .angle = rounded(between(view.angle, -1000, 1000, 0), kAngleDigits)};
  if (view.middle)
    view_.middle = rounded(Vector(between(view.middle->x(), -kFurthest, kFurthest, 0),
                                  between(view.middle->y(), -kFurthest, kFurthest, 0)),
                           kPlaceDigits);
}

render2d::Camera FlatLab::camera() const {
  if (!is_moved())
    return {}; // (as the program has it: one round the middle may be off by a rounding)
  const Vector on(static_cast<float>(width_) / 2, static_cast<float>(height_) / 2);
  return {.at = view_.middle.value_or(on), .on = on, .zoom = view_.zoom, .angle = view_.angle};
}

std::array<FlatLab::Vector, 4> FlatLab::corners_of(const Thing &thing) const {
  if (thing.kind == Kind::Text) {
    const Vector at = renderer_->to_picture(thing.look.at),
                 size =
                     render2d::kSmallFont.size_of(thing.text, static_cast<int>(thing.look.size[0]));
    return {at, at + Vector(size.x(), 0), at + size, at + Vector(0, size.y())};
  }
  const auto [half, radius] =
      outline_of(thing.kind, thing.look,
                 thing.picture != nullptr ? thing.picture->image() : render2d::Image{});
  const Vector all = half + Vector(radius, radius);
  const auto frame = render2d::frame_at(thing.look.at, thing.look.angle);
  const auto corner = [&](float x, float y) {
    return renderer_->to_picture(frame.to_world(Vector(x * all.x(), y * all.y())));
  };
  return {corner(-1, -1), corner(1, -1), corner(1, 1), corner(-1, 1)};
}

bool FlatLab::is_there(const Thing &thing, const Vector &place, const Vector &in_picture) const {
  if (thing.kind == Kind::Text) {
    const auto corners = corners_of(thing);
    return in_picture.x() >= corners[0].x() - kFinger &&
           in_picture.x() <= corners[2].x() + kFinger &&
           in_picture.y() >= corners[0].y() - kFinger && in_picture.y() <= corners[2].y() + kFinger;
  }
  const auto [half, radius] =
      outline_of(thing.kind, thing.look,
                 thing.picture != nullptr ? thing.picture->image() : render2d::Image{});
  const Vector at = render2d::frame_at(thing.look.at, thing.look.angle).to_body(place);
  const float x = std::max(std::abs(at.x()) - half.x(), 0.0f),
              y = std::max(std::abs(at.y()) - half.y(), 0.0f);
  return std::hypot(x, y) <= radius + kFinger / view_.zoom;
}

int FlatLab::grab(float x, float y) {
  held_.reset();
  if (!std::isfinite(x) || !std::isfinite(y))
    return -1;
  const Vector in_picture(x, y), place = renderer_->to_world(in_picture);
  const auto found = std::find_if(things_.rbegin(), things_.rend(), [&](const Thing &thing) {
    return is_there(thing, place, in_picture);
  });
  if (found == things_.rend())
    return -1;
  held_ = Held{.id = found->id, .offset = found->look.at - place};
  return found->id;
}

bool FlatLab::drag(float x, float y) {
  const auto index = held_ ? index_of(held_->id) : std::nullopt;
  if (!index || !std::isfinite(x) || !std::isfinite(y))
    return false;
  Look look = things_[*index].look;
  look.at = renderer_->to_world(Vector(x, y)) + held_->offset;
  return change(held_->id, look);
}

std::string FlatLab::things() const {
  Json json;
  json.open('[');
  for (const Thing &thing : things_) {
    const Look &look = thing.look;
    json.open('{').key("id").number(thing.id).key("kind").text(name_of(thing.kind));
    json.key("at").numbers(std::array{look.at.x(), look.at.y()});
    json.key("angle").number(look.angle).key("size").numbers(look.size);
    json.key("color").text(hex_of(look.color)).key("opacity").number(look.opacity);
    json.key("flip_x").yes(look.flip_x).key("flip_y").yes(look.flip_y);
    json.key("text").text(thing.text);
    json.key("name").text(thing.picture != nullptr ? thing.picture->name : "");
    json.key("corners").open('[');
    for (const Vector &corner : corners_of(thing))
      json.numbers(std::array{corner.x(), corner.y()});
    json.close(']').close('}');
  }
  return json.close(']').take();
}

void FlatLab::put_in(const Thing &thing) {
  const Look &look = thing.look;
  const auto frame = render2d::frame_at(look.at, look.angle);
  const render2d::Paint paint{.color = look.color, .opacity = look.opacity};
  const auto [half, radius] = outline_of(thing.kind, look, {});
  switch (thing.kind) {
  case Kind::Image:
    renderer_->draw(thing.picture->image(), frame,
                    {.scale = look.size[0],
                     .flip_x = look.flip_x,
                     .flip_y = look.flip_y,
                     .opacity = look.opacity});
    break;
  case Kind::Ball:
    renderer_->draw(collision::Ball2<float>{.radius = radius}, frame, paint);
    break;
  case Kind::Box:
    renderer_->draw(collision::Box2<float>{.half = half, .radius = radius}, frame, paint);
    break;
  case Kind::Bar:
    renderer_->draw(collision::Capsule2<float>{.from = -half, .to = half, .radius = radius}, frame,
                    paint);
    break;
  case Kind::Text:
    renderer_->draw_text(thing.text, look.at, paint, static_cast<int>(look.size[0]));
    break;
  }
}

FlatLab::Room FlatLab::room() const {
  Room room{.things = things_.size() + 1}; // (and the ground)
  for (const Thing &thing : things_) {
    room.corners += thing.kind == Kind::Box ? 4 : thing.kind == Kind::Bar ? 2 : 1;
    room.letters += thing.text.size();
  }
  return {.things = rounded_up(room.things, 8),
          .corners = rounded_up(room.corners, 16),
          .letters = rounded_up(room.letters, 32)};
}

std::string FlatLab::draw() {
  renderer_->begin(camera());
  const bool on_ground = ground_ && renderer_->draw(kGround);
  for (const Thing &thing : things_)
    put_in(thing);
  make_strips();
  const auto &counts = renderer_->counts();
  const Room needed = room();
  Json json;
  json.open('{').key("drawn").number(counts.drawn - (on_ground ? 1U : 0U)); // of the things
  json.key("left_out").number(counts.left_out);
  json.key("renderer_bytes")
      .number(112 * needed.things + 8 * needed.corners + needed.letters +
              2 * sizeof(uint64_t) * renderer_->strips());
  // one that is made while the other is on its way to the display
  json.key("strip_bytes").number(2 * sizeof(uint16_t) * renderer_->strip_pixels());
  const auto there = pictures();
  size_t images =
      std::accumulate(there.begin(), there.end(), size_t{0},
                      [](size_t sum, const Picture *one) { return sum + one->bytes(); });
  if (ground_)
    images += sizeof(art::kTiles) + sizeof(art::kMapNumbers);
  json.key("image_bytes").number(images);
  shown_.tell(json);
  return json.close('}').take();
}

std::string FlatLab::program() const {
  const Room needed = room();
  const auto config = [&](const std::string &name, const std::string &value) {
    return ",\n                   ." + name + " = " + value;
  };
  const auto number = [](size_t value) { return std::to_string(value); };
  const auto vector = [](const Vector &v, int digits = kPlaceDigits) {
    return "Vector(" + written(v.x(), digits) + ", " + written(v.y(), digits) + ")";
  };
  std::string text = "using namespace espp::render2d;\nnamespace collision = espp::collision;\n\n"
                     "Renderer renderer({.width = " +
                     std::to_string(width_) + config("height", std::to_string(height_)) +
                     config("strip_height", std::to_string(kStripHeight)) +
                     config("max_things", number(needed.things)) +
                     config("max_corners", number(needed.corners)) +
                     config("max_letters", number(needed.letters)) +
                     config("background", written(kBackground)) + "});\n";
  if (is_moved()) {
    const auto seen = camera();
    text += "renderer.begin({.at = " + vector(seen.at) + ", .on = " + vector(seen.on) +
            ",\n                .zoom = " + written(seen.zoom, kZoomDigits) +
            ", .angle = " + written(seen.angle, kAngleDigits) + "});\n";
  } else {
    text += "renderer.begin();\n";
  }
  if (ground_)
    text += "// (the tiles are in art.hpp of render2d's example)\n"
            "renderer.draw(TileMap{.tiles = art::kMapNumbers, .columns = 20, .rows = 15,\n"
            "                      .sheet = art::kTileSheet, .repeat = true});\n";
  for (const Thing &thing : things_) {
    const Look &look = thing.look;
    const std::string opacity =
        look.opacity < 1 ? ", .opacity = " + written(look.opacity, kOpacityDigits) : std::string();
    const std::string paint = "{.color = " + written(look.color) + opacity + "}";
    if (thing.kind == Kind::Text) {
      text += "renderer.draw_text(" + in_quotes(thing.text) + ", " + vector(look.at) + ",\n" +
              "                   " + paint + ", " + number(static_cast<size_t>(look.size[0])) +
              ");\n";
      continue;
    }
    const auto [half, radius] = outline_of(thing.kind, look, {});
    const std::string round = ".radius = " + written(radius, kSizeDigits) + "}";
    text += "renderer.draw(";
    if (thing.kind == Kind::Image)
      text += thing.picture->name;
    else if (thing.kind == Kind::Ball)
      text += "collision::Ball2<float>{" + round;
    else if (thing.kind == Kind::Box)
      text += "collision::Box2<float>{.half = " + vector(half, kSizeDigits) + ", " + round;
    else
      text += "collision::Capsule2<float>{.from = " + vector(-half, kSizeDigits) +
              ", .to = " + vector(half, kSizeDigits) + ", " + round;
    text += ",\n              frame_at(" + vector(look.at) +
            (look.angle != 0 ? ", " + written(look.angle, kAngleDigits) : std::string()) + "), ";
    if (thing.kind == Kind::Image)
      text += "{.scale = " + written(look.size[0], kSizeDigits) +
              (look.flip_x ? ", .flip_x = true" : "") + (look.flip_y ? ", .flip_y = true" : "") +
              opacity + "}";
    else
      text += paint;
    text += ");\n";
  }
  return text + "// and then renderer.render() for each strip that has_changed()\n";
}

// ---- the pinball table ----

std::string FlatLab::play(float seconds, const pinball::Controls &controls) {
  if (seconds > 0) {
    pinball::Controls pressed = controls;
    pressed.tilt =
        Vector(between(controls.tilt.x(), -1, 1, 0), between(controls.tilt.y(), -1, 1, 0));
    table_->advance(std::min(seconds, 0.1f), pressed);
  }
  table_->draw(*renderer_);
  make_strips();
  Json json;
  json.open('{').key("score").number(static_cast<size_t>(table_->score()));
  json.key("best").number(static_cast<size_t>(table_->best()));
  json.key("balls").number(table_->balls_left()).key("waiting").yes(table_->is_waiting());
  json.key("drawn").number(renderer_->counts().drawn);
  shown_.tell(json);
  return json.close('}').take();
}
