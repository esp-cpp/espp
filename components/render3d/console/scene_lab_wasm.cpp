// WebAssembly entry points of the Scene Lab (scene_lab.hpp) for ../web/scene_lab.html. Built by
// build_wasm.sh. What returns a text returns JSON, which stays valid until the next call.

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <string>
#include <utility>

#include "scene_lab.hpp"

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
}
