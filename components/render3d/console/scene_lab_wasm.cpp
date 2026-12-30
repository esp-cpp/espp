// WebAssembly entry points of the Scene Lab (scene_lab.hpp and flat_lab.hpp) for
// ../web/scene_lab.html. Built by build_wasm.sh. What returns a text returns JSON, which stays
// valid until the next call.

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <utility>

#include "art.hpp" // of render2d's example
#include "flat_lab.hpp"
#include "scene_lab.hpp"

using espp::scene_lab::FlatLab;
using espp::scene_lab::Kind;
using espp::scene_lab::Lab;
using espp::scene_lab::Vector;
using espp::scene_lab::View;

#if defined(__EMSCRIPTEN__)
// The linker puts these in the place of the module's malloc() and free() (see build_wasm.sh), so
// that it can tell how much memory it takes to read a model.
#include <malloc.h>
namespace {
size_t memory_now = 0, memory_most = 0;
void *counted(void *memory) {
  memory_now += malloc_usable_size(memory); // (0 for none)
  memory_most = memory_now > memory_most ? memory_now : memory_most;
  return memory;
}
size_t most_memory(bool begin) {
  static size_t before = 0;
  if (begin)
    before = memory_most = memory_now;
  return memory_most - before;
}
} // namespace
extern "C" {
void *__real_malloc(size_t size);
void *__real_calloc(size_t count, size_t size);
void *__real_realloc(void *memory, size_t size);
void __real_free(void *memory);
void *__wrap_malloc(size_t size) { return counted(__real_malloc(size)); }
void *__wrap_calloc(size_t count, size_t size) { return counted(__real_calloc(count, size)); }
void *__wrap_realloc(void *memory, size_t size) {
  const size_t before = malloc_usable_size(memory);
  void *const other = __real_realloc(memory, size);
  if (other != nullptr)
    memory_now -= before;
  return counted(other);
}
void __wrap_free(void *memory) {
  memory_now -= malloc_usable_size(memory);
  __real_free(memory);
}
}
#endif

namespace {
Lab &lab() {
#if defined(__EMSCRIPTEN__)
  static Lab the_one(&most_memory);
#else
  static Lab the_one;
#endif
  return the_one;
}
FlatLab &flat() {
  static FlatLab the_one;
  return the_one;
}
std::string page_text; // what the last call returned
const char *answer(std::string text) {
  page_text = std::move(text);
  return page_text.c_str();
}
#if defined(__EMSCRIPTEN__)
// what the page shows until it is given a file: the rocket of gltf's example
constexpr uint8_t kSample[] = {
#embed "rocket.glb"
};
#endif
} // namespace

extern "C" {
/// Memory for what the page gives, such as a file: null if there is not enough.
void *sl_take(size_t size) { return std::malloc(size); }
void sl_give_back(void *memory) { std::free(memory); }

int sl_display(int width, int height) { return lab().set_display(width, height); }
const uint8_t *sl_rgba() { return lab().rgba().data(); }

const char *sl_open(const uint8_t *file, size_t size, int largest_texture, size_t beside) {
  return answer(lab().open({file, file + size}, largest_texture, beside));
}
#if defined(__EMSCRIPTEN__)
const char *sl_open_sample(int largest_texture) {
  return sl_open(kSample, sizeof(kSample), largest_texture, 0);
}
int sl_sample_size() { return sizeof(kSample); }
#endif
const char *sl_reopen(int largest_texture) { return answer(lab().reopen(largest_texture)); }
const uint8_t *sl_picture_file(size_t picture) { return lab().picture_file(picture).data(); }
size_t sl_picture_size(size_t picture) { return lab().picture_file(picture).size(); }
int sl_picture(size_t picture, int width, int height, const uint8_t *pixels) {
  return width > 0 && height > 0 &&
         lab().set_picture(picture, width, height,
                           {pixels, 4 * static_cast<size_t>(width) * static_cast<size_t>(height)});
}
const char *sl_draw_model(float turn, float above, float away, float right, float up) {
  return answer(lab().draw_model(
      {.turn = turn, .above = above, .away = away, .shift = Vector(right, up, 0)}));
}

const char *sl_program() { return answer(lab().program()); }

void sl_reset(int crates) { lab().reset(crates != 0); }
int sl_add(int kind, float x, float y, float z) {
  return kind < 0 || kind > 4 ? -1 : lab().add(static_cast<Kind>(kind), Vector(x, y, z));
}
int sl_remove(int id) { return lab().remove(id); }
int sl_resize(int id, float x, float y, float z) { return lab().resize(id, Vector(x, y, z)); }
int sl_place(int id, float x, float y, float z) { return lab().place(id, Vector(x, y, z)); }
int sl_turn(int id, float x, float y, float z, float angle) {
  return lab().turn(id, Vector(x, y, z), angle);
}
/// @param blend 0 covers what is behind it, 1 lets it be seen, 2 adds its light to it. 3 is for a
/// box
///        that is of wood again.
int sl_paint(int id, int color, int blend, float opacity) {
  if (blend == 3)
    return lab().make_wooden(id);
  return blend >= 0 && blend <= 2 &&
         lab().paint(id, static_cast<uint16_t>(color), static_cast<espp::render3d::Blend>(blend),
                     opacity);
}
/// @param which 1 for the dark, 2 for shadows, 4 for dust and sparks and 8 for fog, added up.
/// @param sight How far one can see in the fog, m.
void sl_effects(int which, float sight) {
  lab().set_effects({.dark = (which & 1) != 0,
                     .shadows = (which & 2) != 0,
                     .bits = (which & 4) != 0,
                     .fog = (which & 8) != 0,
                     .sight = sight});
}
const char *sl_scene_program(int id) { return answer(lab().scene_program(id)); }
const char *sl_things() { return answer(lab().things()); }
int sl_grab(float x, float y) { return lab().grab(x, y); }
int sl_drag(float x, float y, int level, int settle) {
  return lab().drag(x, y, level != 0, settle != 0);
}
void sl_release() { lab().release(); }
void sl_gravity(float x, float y, float z) { lab().set_gravity(Vector(x, y, z)); }
void sl_stir() { lab().stir(); }
void sl_throw(float x, float y) { lab().throw_ball(x, y); }
void sl_step(float seconds) { lab().step(seconds); }
const char *sl_draw_scene(float turn, float above, float away, float right, float up) {
  return answer(lab().draw_scene(
      {.turn = turn, .above = above, .away = away, .shift = Vector(right, up, 0)}));
}
const char *sl_look(int id) { return answer(lab().look(id)); }

// ---- the 2D tab ----

int sl_flat_display(int width, int height) { return flat().set_display(width, height); }
const uint8_t *sl_flat_rgba() { return flat().rgba().data(); }

/// Four bytes for each pixel of the rocket of render2d's example: 15 x 24 of them.
const uint8_t *sl_flat_sample() {
  static const auto rgba = [] {
    std::array<uint8_t, 4 * art::kRocket.size()> bytes{};
    for (size_t i = 0; i < art::kRocket.size(); i++) {
      const uint32_t pixel = art::kRocket[i];
      if (pixel == art::kClear)
        continue;
      bytes[4 * i] = static_cast<uint8_t>((pixel >> 11) * 255 / 31);
      bytes[4 * i + 1] = static_cast<uint8_t>((pixel >> 5 & 63) * 255 / 63);
      bytes[4 * i + 2] = static_cast<uint8_t>((pixel & 31) * 255 / 31);
      bytes[4 * i + 3] = 255;
    }
    return bytes;
  }();
  return rgba.data();
}
/// @param how 16, 256 or 0 for any colors, and 1000 more for soft edges, and 2000 more if it is the
///        same image again.
int sl_flat_image(const char *name, int width, int height, const uint8_t *pixels, int how) {
  return width > 0 && height > 0 &&
         flat().set_image(name, width, height,
                          {pixels, 4 * static_cast<size_t>(width) * static_cast<size_t>(height)},
                          how % 1000, how / 1000 % 2 != 0, how / 2000 != 0);
}
const char *sl_flat_tell_image() { return answer(flat().tell_image()); }
const char *sl_flat_image_header() { return answer(flat().image_header()); }
const char *sl_flat_images_header() { return answer(flat().images_header()); }

void sl_flat_reset(int things) { flat().reset(things != 0); }
int sl_flat_add(int kind, float x, float y) {
  return kind < 0 || kind > 4 ? -1
                              : flat().add(static_cast<FlatLab::Kind>(kind), FlatLab::Vector(x, y));
}
int sl_flat_remove(int id) { return flat().remove(id); }
/// @param values Where it is, x and y, its angle, its three sizes, and its opacity.
/// @param flips 1 for left and right, 2 for top and bottom, added up.
int sl_flat_change(int id, const void *values, int color, int flips) {
  std::array<float, 7> v{};
  std::memcpy(v.data(), values, sizeof(v));
  return flat().change(id, {.at = FlatLab::Vector(v[0], v[1]),
                            .angle = v[2],
                            .size = {v[3], v[4], v[5]},
                            .color = static_cast<uint16_t>(color),
                            .opacity = v[6],
                            .flip_x = (flips & 1) != 0,
                            .flip_y = (flips & 2) != 0});
}
int sl_flat_write(int id, const char *text, size_t size) { return flat().write(id, {text, size}); }
int sl_flat_move(int id, int to_front) { return flat().move(id, to_front != 0); }
void sl_flat_ground(int there) { flat().set_ground(there != 0); }
/// @param moved Whether x and y are in the middle, or it is seen as it is at first.
void sl_flat_view(int moved, float x, float y, float zoom, float angle) {
  FlatLab::View view{.zoom = zoom, .angle = angle};
  if (moved != 0)
    view.middle = FlatLab::Vector(x, y);
  flat().set_view(view);
}
const char *sl_flat_things() { return answer(flat().things()); }
int sl_flat_grab(float x, float y) { return flat().grab(x, y); }
int sl_flat_drag(float x, float y) { return flat().drag(x, y); }
void sl_flat_release() { flat().release(); }
const char *sl_flat_draw() { return answer(flat().draw()); }
const char *sl_flat_program() { return answer(flat().program()); }

void sl_flat_new_table() { flat().new_table(); }
/// @param pressed 1 for the left flipper, 2 for the right one, 4 to shoot the ball, added up.
/// @param tilt How far the table is tilted to the right and down, -1 to 1.
const char *sl_flat_play(float seconds, int pressed, float tilt_x, float tilt_y) {
  return answer(flat().play(seconds, {.left = (pressed & 1) != 0,
                                      .right = (pressed & 2) != 0,
                                      .start = (pressed & 4) != 0,
                                      .tilt = pinball::Vector(tilt_x, tilt_y)}));
}
}
