#pragma once

// The functions of the Scene Lab's module (../console/scene_lab_wasm.cpp) that the page calls, and
// what the tests read their answers with.

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <map>
#include <string>

#include <doctest/doctest.h>

extern "C" {
int sl_display(int width, int height);
const uint8_t *sl_rgba();
const char *sl_open(const uint8_t *file, size_t size, int largest_texture, size_t beside);
const char *sl_reopen(int largest_texture);
const uint8_t *sl_picture_file(size_t picture);
size_t sl_picture_size(size_t picture);
int sl_picture(size_t picture, int width, int height, const uint8_t *pixels);
const char *sl_draw_model(float turn, float above, float away, float right, float up);
const char *sl_program();
void sl_reset(int crates);
int sl_add(int kind, float x, float y, float z);
int sl_remove(int id);
int sl_resize(int id, float x, float y, float z);
int sl_place(int id, float x, float y, float z);
int sl_turn(int id, float x, float y, float z, float angle);
int sl_paint(int id, int color, int blend, float opacity);
void sl_effects(int which, float sight);
const char *sl_scene_program(int id);
const char *sl_things();
int sl_grab(float x, float y);
int sl_drag(float x, float y, int level, int settle);
void sl_release();
void sl_gravity(float x, float y, float z);
void sl_stir();
void sl_throw(float x, float y);
void sl_step(float seconds);
const char *sl_draw_scene(float turn, float above, float away, float right, float up);
const char *sl_look(int id);

int sl_flat_display(int width, int height);
const uint8_t *sl_flat_rgba();
const uint8_t *sl_flat_sample();
int sl_flat_image(const char *name, int width, int height, const uint8_t *pixels, int how);
const char *sl_flat_tell_image();
const char *sl_flat_image_header();
const char *sl_flat_images_header();
void sl_flat_reset(int things);
int sl_flat_add(int kind, float x, float y);
int sl_flat_remove(int id);
int sl_flat_change(int id, const void *values, int color, int flips);
int sl_flat_write(int id, const char *text, size_t size);
int sl_flat_move(int id, int to_front);
void sl_flat_ground(int there);
void sl_flat_view(int moved, float x, float y, float zoom, float angle);
const char *sl_flat_things();
int sl_flat_grab(float x, float y);
int sl_flat_drag(float x, float y);
void sl_flat_release();
const char *sl_flat_draw();
const char *sl_flat_program();
void sl_flat_new_table();
const char *sl_flat_play(float seconds, int pressed, float tilt_x, float tilt_y);
}

/// What a text of JSON has: numbers by their path, such as "parts.0.vertices", and texts.
class Said {
public:
  explicit Said(const char *text)
      : at_(text) {
    value("");
    CHECK(*at_ == 0); // there is nothing after it
  }
  double number(const std::string &path) const {
    const auto found = numbers_.find(path);
    REQUIRE_MESSAGE(found != numbers_.end(), path);
    return found->second;
  }
  std::string text(const std::string &path) const {
    const auto found = texts_.find(path);
    REQUIRE_MESSAGE(found != texts_.end(), path);
    return found->second;
  }
  bool has(const std::string &path) const { return numbers_.contains(path); }
  /// How many there are in an array.
  size_t count(const std::string &path) const {
    const auto found = counts_.find(path);
    REQUIRE_MESSAGE(found != counts_.end(), path);
    return found->second;
  }

private:
  void value(const std::string &path) {
    const auto inside = [&](const std::string &name) {
      return path.empty() ? name : path + "." + name;
    };
    if (*at_ == '{' || *at_ == '[') {
      const char end = *at_ == '{' ? '}' : ']';
      size_t many = 0;
      for (at_++; *at_ != end; many++) {
        if (many > 0)
          expect(',');
        std::string name = std::to_string(many);
        if (end == '}') {
          name = quoted();
          expect(':');
        }
        value(inside(name));
      }
      at_++;
      counts_[path] = many;
    } else if (*at_ == '"') {
      texts_[path] = quoted();
    } else if (*at_ == 't' || *at_ == 'f') {
      numbers_[path] = *at_ == 't' ? 1 : 0;
      at_ += *at_ == 't' ? 4 : 5;
    } else {
      char *end = nullptr;
      numbers_[path] = std::strtod(at_, &end);
      REQUIRE_MESSAGE(end != at_, path);
      at_ = end;
    }
  }
  std::string quoted() {
    std::string found;
    expect('"');
    while (*at_ != '"') {
      REQUIRE(static_cast<unsigned char>(*at_) >= 0x20);
      if (*at_ == '\\' && *++at_ == 'u') {
        found += static_cast<char>(std::strtol(std::string(at_ + 1, 4).c_str(), nullptr, 16));
        at_ += 5;
        continue;
      }
      found += *at_++;
    }
    at_++;
    return found;
  }
  void expect(char c) {
    REQUIRE(*at_ == c);
    at_++;
  }

  const char *at_;
  std::map<std::string, double> numbers_{};
  std::map<std::string, std::string> texts_{};
  std::map<std::string, size_t> counts_{};
};

/// What a file of this test has in it, without the comments that it begins with.
inline std::string program_in(const std::string &name) {
  std::ifstream file(name);
  std::string text, line;
  while (std::getline(file, line)) {
    if (!line.empty() && line.back() == '\r')
      line.pop_back();
    if (!text.empty() || !line.starts_with("//"))
      text += line + "\n";
  }
  REQUIRE(!text.empty());
  return text;
}
