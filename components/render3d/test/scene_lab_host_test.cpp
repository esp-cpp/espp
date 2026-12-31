// Host tests of the Scene Lab's C++ side (../console), which the web app runs in WebAssembly, by
// the functions that the page calls. That the renderer, the loader and the collisions are right
// is tested where they are.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <map>
#include <span>
#include <string>
#include <vector>

#include <doctest/doctest.h>

#include "scene_lab.hpp"
#include "scene_lab_module.hpp"

namespace {
std::vector<uint8_t> rocket() {
  std::ifstream file("../../gltf/example/main/rocket.glb", std::ios::binary);
  std::vector<uint8_t> bytes{std::istreambuf_iterator<char>(file), {}};
  REQUIRE(bytes.size() > 10000);
  return bytes;
}
Said open(const std::vector<uint8_t> &file, int texture = 64, size_t beside = 0) {
  return Said(sl_open(file.data(), file.size(), texture, beside));
}
Said open(const std::string &text) { return open(std::vector<uint8_t>(text.begin(), text.end())); }

/// All of a picture that a renderer makes, as the page has it.
std::vector<uint8_t> picture_of(const espp::render3d::Renderer &renderer) {
  std::vector<uint8_t> rgba;
  std::vector<uint16_t> pixels(renderer.strip_pixels()), depths = pixels;
  for (size_t strip = 0; strip < renderer.strips(); strip++) {
    REQUIRE(renderer.render(strip, pixels, depths));
    const auto count = static_cast<size_t>(renderer.lines(strip) * renderer.config().width);
    for (size_t i = 0; i < count; i++) {
      const int color = pixels[i];
      for (const int part :
           {(color >> 11) * 255 / 31, (color >> 5 & 63) * 255 / 63, (color & 31) * 255 / 31, 255})
        rgba.push_back(static_cast<uint8_t>(part));
    }
  }
  return rgba;
}
/// The program that the page shows, as it is: it is compiled here.
std::vector<uint8_t> as_the_program_draws(std::span<const uint8_t> file) {
#include "scene_lab_program.inc"
  CHECK(renderer.counts().left_out == 0);
  return picture_of(renderer);
}
/// And that for files beside each other, with a picture that is no PNG.
[[maybe_unused]] std::vector<uint8_t>
as_the_program_draws(const std::string &path, const espp::gltf::PictureFunction &decode_picture) {
#include "scene_lab_program_of_files.inc"
  return picture_of(renderer);
}

/// The programs of the effects, in all that they need. They are compiled here, and not run.
[[maybe_unused]] void as_the_programs_draw(
    espp::render3d::Renderer &renderer, const espp::render3d::Camera &camera,
    const espp::render3d::Mesh &mesh, const espp::render3d::Frame &frame,
    const espp::render3d::Vector &position, float size, uint16_t color,
    const espp::render3d::Texture &texture, const espp::render3d::Texture &bright,
    const espp::render3d::Texture &soft, std::span<const espp::render3d::Sprite> puffs,
    std::span<const espp::render3d::Sprite> sparks, const espp::gltf::Model &model) {
  {
#include "scene_lab_program_by_day.inc"
  } {
#include "scene_lab_program_in_fog.inc"
  } {
#include "scene_lab_program_in_the_dark.inc"
  } {
#include "scene_lab_program_of_a_model.inc"
  }(void)position;
  (void)size;
  (void)color;
}

/// The picture's pixels that are not as at its top left.
int to_be_seen(int width, int height) {
  const uint8_t *pixels = sl_rgba();
  int count = 0;
  for (int i = 0; i < width * height; i++) {
    count += !std::equal(pixels, pixels + 4, pixels + 4 * i);
    REQUIRE(pixels[4 * i + 3] == 255);
  }
  return count;
}
/// A .glb with a text and numbers.
std::string glb(std::string json, const std::string &numbers) {
  json.resize((json.size() + 3) / 4 * 4, ' ');
  const auto u32 = [](size_t value) {
    std::string text;
    for (int shift = 0; shift < 32; shift += 8)
      text += static_cast<char>(value >> shift & 0xff);
    return text;
  };
  return "glTF" + u32(2) + u32(28 + json.size() + numbers.size()) + u32(json.size()) + "JSON" +
         json + u32(numbers.size()) + std::string("BIN\0", 4) + numbers;
}
/// What the module says of a thing.
struct Thing {
  std::string kind{};
  std::array<double, 3> position{}, size{};
};
std::map<int, Thing> things() {
  const Said said(sl_things());
  std::map<int, Thing> found;
  for (size_t i = 0; i < said.count(""); i++) {
    const std::string at = std::to_string(i) + ".";
    Thing &thing = found[static_cast<int>(said.number(at + "id"))];
    thing.kind = said.text(at + "kind");
    for (size_t k = 0; k < 3; k++) {
      thing.position[k] = said.number(at + "position." + std::to_string(k));
      thing.size[k] = said.number(at + "size." + std::to_string(k));
    }
  }
  return found;
}
constexpr int kBox = 0, kBall = 1, kCapsule = 2, kModel = 3, kModelInBall = 4;
constexpr int kLeft = -2, kFloor = -4, kFront = -7;
void still() { sl_gravity(0, -9.81f, 0); }

/// How far a thing is from another one, as sl_look() tells.
double distance_to(const Said &look, int other) {
  for (size_t i = 0; i < look.count("near"); i++) {
    if (look.number("near." + std::to_string(i) + ".id") == other)
      return look.number("near." + std::to_string(i) + ".distance");
  }
  FAIL("it is not told");
  return 0;
}
} // namespace

TEST_CASE("a model, and what it takes") {
  REQUIRE(sl_display(320, 240) == 1);
  const Said said = open(rocket());
  CHECK(said.text("why").empty());
  CHECK(said.number("triangles") == 344);
  CHECK(said.number("vertices") == 333);
  CHECK(said.count("parts") == 6);
  CHECK(said.text("parts.0.name") == "body");
  CHECK(said.number("parts.0.texture") == 64);
  CHECK(said.number("half.1") == doctest::Approx(1.675));
  CHECK(said.count("pictures") == 0);
  // (from where no number of the program is near to being rounded the other way, which depends on
  // the computer)
  const Said drawn(sl_draw_model(1.05f, 0.4f, 1, 0, 0));
  CHECK(drawn.number("meshes") == 6);
  CHECK(drawn.number("triangles") > 150);
  CHECK(drawn.number("left_out") == 0);
  CHECK(drawn.number("renderer_bytes") == 24 * 384 + 8 * 256 + 30 * 8);
  CHECK(drawn.number("strip_bytes") == 320 * 40 * 6);
  const int seen = to_be_seen(320, 240);
  CHECK(seen > 3000);
  CHECK(seen < 40000); // it is all in the picture, with room round it
  // the program that it shows draws the very same picture
  CHECK(std::string(sl_program()) == program_in("scene_lab_program.inc"));
  const auto shown = as_the_program_draws(rocket());
  REQUIRE(shown.size() == 320 * 240 * 4);
  CHECK(std::equal(shown.begin(), shown.end(), sl_rgba()));

  // smaller textures take less memory
  const Said small(sl_reopen(16));
  CHECK(small.number("parts.0.texture") == 16);
  CHECK(small.number("bytes") < said.number("bytes") - 6000);
  // from nearer there is more of it, and moved aside less
  sl_draw_model(0.5f, 0.3f, 0.5f, 0, 0);
  CHECK(to_be_seen(320, 240) > 2 * seen);
  sl_draw_model(0.5f, 0.3f, 1, 5, 0);
  CHECK(to_be_seen(320, 240) == 0);
  // displays of other sizes, and those that there cannot be
  for (const auto &[width, height] : {std::pair{172, 320}, {240, 135}, {1280, 720}, {16, 16}}) {
    REQUIRE(sl_display(width, height) == 1);
    sl_draw_model(0.5f, 0.3f, 1, 0, 0);
    const int part = to_be_seen(width, height);
    CHECK(part > width * height / 40);
    CHECK(part < width * height * 3 / 4);
  }
  for (const auto &[width, height] : {std::pair{0, 10}, {10, -1}, {2049, 10}})
    CHECK(sl_display(width, height) == 0);
  CHECK(sl_display(320, 240) == 1);
  // the program has room for the most that was in view, also from elsewhere, and some more
  open(rocket());
  const auto room_for = [](const std::string &what) {
    const std::string text = sl_program(), name = "." + what + " = ";
    REQUIRE(text.find(name) != std::string::npos);
    return std::atoi(text.c_str() + text.find(name) + name.size());
  };
  double most = 0;
  for (int i = 0; i < 20; i++)
    most = std::max(most, Said(sl_draw_model(0.3f * float(i), 0, 1, 0, 0)).number("triangles"));
  sl_draw_model(0, 0, 1, 5, 0); // nothing
  CHECK(room_for("max_triangles") >= 1.1 * most);
  CHECK(room_for("max_triangles") <= 1.1 * most + 64);
  // which on a microcontroller cannot be more than 65536 vertices
  for (const int count : {50000, 59000, 62000, 65536}) {
    std::string points(static_cast<size_t>(12 * count), 0);
    for (int i = 0; i < count; i++) {
      const std::array<float, 3> at{float(i % 256), float(i / 256), float(i % 3)};
      std::memcpy(&points[static_cast<size_t>(12 * i)], at.data(), 12);
    }
    const std::string json =
        R"({"asset":{"version":"2.0"},"nodes":[{"mesh":0}],"meshes":[{"primitives":[{"attributes":{"POSITION":0},"mode":5}]}],)"
        R"("accessors":[{"bufferView":0,"componentType":5126,"type":"VEC3","count":)" +
        std::to_string(count) + R"(}],"bufferViews":[{"buffer":0,"byteLength":)" +
        std::to_string(points.size()) + R"(}],"buffers":[{"byteLength":)" +
        std::to_string(points.size()) + "}]}";
    REQUIRE(open(glb(json, points)).text("why").empty());
    CHECK(Said(sl_draw_model(0, 0, 1, 0, 0)).number("vertices") == count);
    CHECK(room_for("max_vertices") >= count);
    CHECK(room_for("max_vertices") <= 65536);
  }
}

TEST_CASE("files that cannot be drawn") {
  CHECK(open("something else").text("why").find("no glTF") != std::string::npos);
  CHECK(!open(std::vector<uint8_t>{}).text("why").empty());
  auto cut = rocket();
  cut.resize(5000);
  CHECK(open(cut).text("why").find("damaged") != std::string::npos);
  const std::string scene =
      R"({"asset":{"version":"2.0"},"nodes":[{"mesh":0}],"meshes":[{"primitives":[{"attributes":{"POSITION":0}}]}],)"
      R"("accessors":[{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3"}],)"
      R"("bufferViews":[{"buffer":0,"byteLength":36}],"buffers":[{"byteLength":36,"uri":"points.bin"}]})";
  CHECK(open(scene).text("why").find("another file") != std::string::npos);
  CHECK(open(R"({"asset":{"version":"2.0"}})").text("why").find("nothing in it") !=
        std::string::npos);
  // there is no model then, and that does no harm
  sl_reset(0);
  CHECK(sl_add(kModel, 0.3f, 0, 0) == -1);
  sl_draw_model(0, 0, 1, 0, 0);
  CHECK(to_be_seen(320, 240) == 0);
  CHECK(std::string(sl_program()).empty());
}

TEST_CASE("a picture that the page decodes") {
  // a square with a picture that is no PNG, and a name that is not easy to tell
  std::string numbers(80, 0);
  const std::array<float, 20> values{-1, 1, 0, -1, -1, 0, 1, -1, 0, 1,
                                     1,  0, 0, 0,  0,  1, 1, 1,  1, 0};
  std::memcpy(numbers.data(), values.data(), 80);
  numbers += std::string("\0\0\1\0\2\0\0\0\2\0\3\0", 12) + "JPEG or so..";
  const std::string json =
      R"({"asset":{"version":"2.0"},"nodes":[{"mesh":0,"name":"a \"b\"\\\n"}],"meshes":[{"primitives":[)"
      R"({"attributes":{"POSITION":0,"TEXCOORD_0":1},"indices":2,"material":0}]}],"materials":[)"
      R"({"pbrMetallicRoughness":{"baseColorTexture":{"index":0}},"extensions":{"KHR_materials_unlit":{}}}],)"
      R"("textures":[{"source":0}],"images":[{"bufferView":3,"mimeType":"image/jpeg"}],"accessors":[)"
      R"({"bufferView":0,"componentType":5126,"count":4,"type":"VEC3"},)"
      R"({"bufferView":1,"componentType":5126,"count":4,"type":"VEC2"},)"
      R"({"bufferView":2,"componentType":5123,"count":6,"type":"SCALAR"}],"bufferViews":[)"
      R"({"buffer":0,"byteLength":48},{"buffer":0,"byteOffset":48,"byteLength":32},)"
      R"({"buffer":0,"byteOffset":80,"byteLength":12},{"buffer":0,"byteOffset":92,"byteLength":12}],)"
      R"("buffers":[{"byteLength":104}]})";
  const std::string file = glb(json, numbers);
  const Said said = open(std::vector<uint8_t>(file.begin(), file.end()), 64, 1000);
  CHECK(said.text("why").empty());
  CHECK(said.text("parts.0.name") == "a \"b\"\\\n");
  CHECK(said.number("pictures_left_out") == 1);
  REQUIRE(said.count("pictures") == 1);
  CHECK(said.number("pictures.0") == 0);
  REQUIRE(sl_picture_size(0) == 12);
  CHECK(std::string(reinterpret_cast<const char *>(sl_picture_file(0)), 12) == "JPEG or so..");
  CHECK(sl_picture_size(1) == 0);
  std::vector<uint8_t> green;
  for (int i = 0; i < 16; i++)
    green.insert(green.end(), {0, 255, 0, 255});
  CHECK(sl_picture(1, 4, 4, green.data()) == 0);
  CHECK(sl_picture(0, 0, 4, green.data()) == 0);
  REQUIRE(sl_picture(0, 4, 4, green.data()) == 1);
  const Said again(sl_reopen(64));
  CHECK(again.number("pictures_left_out") == 0);
  CHECK(again.count("pictures") == 0);
  CHECK(again.number("pictures_decoded") == 1);
  CHECK(again.number("parts.0.texture") == 4);
  sl_draw_model(0, 0, 1, 0, 0);
  const uint8_t *middle = sl_rgba() + 4 * (120 * 320 + 160);
  CHECK((middle[0] == 0 && middle[1] == 255 && middle[2] == 0));
  // the program decodes it as well, and reads the files that belong together (see open())
  CHECK(std::string(sl_program()) == program_in("scene_lab_program_of_files.inc"));
}

TEST_CASE("the crates of the example fall and stay in the room") {
  still();
  sl_reset(1);
  auto all = things();
  CHECK(all.size() == 14);
  CHECK(std::count_if(all.begin(), all.end(),
                      [](const auto &t) { return t.second.kind == "ball"; }) == 4);
  sl_effects(0, 8);
  const int drawn = static_cast<int>(Said(sl_draw_scene(0, 0.14f, 1, 0, 0)).number("meshes"));
  CHECK(drawn == 16); // and the walls, and the floor with the ceiling
  // with a gravity that goes round, and balls that are thrown
  for (int i = 0; i < 1500; i++) {
    if (i % 100 == 0)
      sl_throw(float(i * 7 % 320), float(i * 13 % 240));
    if (i % 250 == 0)
      sl_gravity(float(i / 250 % 3 - 1) * 9, float(i / 500 % 2) * 9 - 5, float(i % 500) / 30 - 4);
    sl_step(1 / 60.0f);
  }
  still();
  for (int i = 0; i < 600; i++)
    sl_step(1 / 60.0f);
  all = things();
  CHECK(all.size() == 14); // the balls are thrown again and again
  for (const auto &[id, thing] : all) {
    CHECK(std::abs(thing.position[0]) < 1.6);
    CHECK((thing.position[1] > 0.1 && thing.position[1] < 2.3));
    CHECK(std::abs(thing.position[2]) < 1.2);
  }
  const Said look(sl_look(-1));
  CHECK(look.count("contacts") >= 14); // each lies on something
  for (size_t i = 0; i < look.count("contacts"); i++) {
    const double distance = look.number("contacts." + std::to_string(i) + ".distance");
    CHECK((distance > -0.02 && distance <= 0.0021));
  }
}

TEST_CASE("things that are put in, moved, turned, made larger and taken out") {
  still();
  open(rocket());
  sl_reset(0);
  CHECK(things().empty());
  sl_draw_scene(0, 0, 1, 0, 0);
  const int box = sl_add(kBox, 0.2f, 0.1f, 0.3f), ball = sl_add(kBall, 0.15f, 0, 0),
            capsule = sl_add(kCapsule, 0.1f, 0.2f, 0), model = sl_add(kModel, 0.4f, 0, 0),
            round = sl_add(kModelInBall, 0.4f, 0, 0);
  const std::array<int, 5> ids{box, ball, capsule, model, round};
  for (const int id : ids)
    CHECK(id > 0);
  auto all = things();
  CHECK(all.size() == 5);
  CHECK(all[box].kind == "box");
  CHECK(all[capsule].kind == "capsule");
  CHECK(all[round].kind == "model_in_ball");
  // how far from the walls: the sizes of all of them, turned and not
  const auto from = [&](int id, int other) { return distance_to(Said(sl_look(id)), other); };
  for (const int id : ids)
    REQUIRE(sl_place(id, 0, 1, 0) == 1);
  CHECK(from(box, kFloor) == doctest::Approx(0.9).epsilon(0.001));
  CHECK(from(ball, kFloor) == doctest::Approx(0.85).epsilon(0.001));
  CHECK(from(capsule, kFloor) == doctest::Approx(0.7).epsilon(0.001));
  CHECK(from(model, kFloor) == doctest::Approx(0.6).epsilon(0.001));
  // (a ball round it reaches further than half its longest side)
  CHECK(from(round, kFloor) < 0.6);
  CHECK(from(round, kFloor) > 0.5);
  CHECK(from(box, kLeft) == doctest::Approx(1.4).epsilon(0.001));
  CHECK(from(box, kFront) == doctest::Approx(0.9).epsilon(0.001));
  for (int i = 0; i < 6; i++)
    CHECK(sl_turn(capsule, 0, 0, 1, 0.2617994f) == 1);
  CHECK(from(capsule, kFloor) == doctest::Approx(0.9).epsilon(0.001));
  CHECK(from(capsule, kLeft) == doctest::Approx(1.3).epsilon(0.001));
  CHECK(sl_resize(ball, 0.3f, 0, 0) == 1);
  CHECK(from(ball, kFloor) == doctest::Approx(0.7).epsilon(0.001));
  CHECK(sl_resize(capsule, 0.05f, 0.4f, 0) == 1); // it stays as it is turned
  CHECK(from(capsule, kLeft) == doctest::Approx(1.15).epsilon(0.001));
  // another model is open now, and that which is in the room stays what it is
  open("something else");
  CHECK(sl_resize(model, 0.2f, 0, 0) == 1);
  CHECK(from(model, kFloor) == doctest::Approx(0.8).epsilon(0.001));
  // between two of them: apart, touching, and in each other
  sl_place(box, -1, 1, 0);
  sl_place(ball, 0, 1, 0);
  CHECK(from(box, ball) == doctest::Approx(0.5).epsilon(0.001));
  CHECK(from(ball, box) == doctest::Approx(0.5).epsilon(0.001));
  sl_place(box, -0.45f, 1, 0);
  CHECK(from(box, ball) == doctest::Approx(-0.05).epsilon(0.01));
  const Said look(sl_look(box));
  CHECK(look.count("outline") == 12); // edges of a box
  CHECK(look.count("outline.0") == 2);
  CHECK(Said(sl_look(ball)).count("outline") == 3); // circles
  CHECK(Said(sl_look(capsule)).count("outline") == 4);
  bool told = false;
  for (size_t i = 0; i < look.count("contacts"); i++) {
    const std::string at = "contacts." + std::to_string(i) + ".";
    told = told || (std::min(look.number(at + "a"), look.number(at + "b")) == std::min(box, ball) &&
                    std::max(look.number(at + "a"), look.number(at + "b")) == std::max(box, ball) &&
                    std::abs(look.number(at + "distance") + 0.05) < 0.001);
  }
  CHECK(told);
  // it cannot be put out of the room, nor be of any size
  CHECK(sl_place(box, 100, -5, NAN) == 1);
  CHECK(things()[box].position == std::array<double, 3>{1.6, 0, 0});
  CHECK(sl_resize(box, 100, NAN, 0) == 1);
  CHECK(things()[box].size[0] == doctest::Approx(0.6));
  // and what there is not does no harm
  CHECK(sl_remove(ball) == 1);
  CHECK(things().size() == 4);
  for (const int id : {ball, -1, 0, 123456}) {
    CHECK(sl_remove(id) == 0);
    CHECK(sl_place(id, 0, 0, 0) == 0);
    CHECK(sl_resize(id, 1, 1, 1) == 0);
    CHECK(sl_turn(id, 0, 1, 0, 1) == 0);
    CHECK(!Said(sl_look(id)).has("near.0.id"));
  }
  CHECK(sl_turn(box, 0, 0, 0, 1) == 0);
  CHECK(sl_turn(box, 0, 1, 0, NAN) == 0);
  CHECK(sl_add(7, 1, 1, 1) == -1);
  CHECK(sl_add(-1, 1, 1, 1) == -1);
  int count = 4;
  while (sl_add(kBox, 0.1f, 0.1f, 0.1f) > 0)
    count++;
  CHECK(count == 48);
  sl_throw(160, 120); // there is no room for one more, and nothing to throw
  sl_step(0.02f);
  CHECK(things().size() == 48);
}

TEST_CASE("what is grabbed goes where it is dragged") {
  still();
  REQUIRE(sl_display(320, 240) == 1);
  sl_reset(0);
  sl_draw_scene(0, 0, 1, 0, 0);
  CHECK(sl_grab(160, 120) == -1);
  CHECK(sl_drag(160, 120, 0, 1) == 0);
  const int behind = sl_add(kBall, 0.2f, 0, 0), before = sl_add(kBox, 0.1f, 0.1f, 0.1f);
  // (the view is straight ahead at 0.9 of half the room's height)
  sl_place(behind, 0, 1.08f, -0.5f);
  sl_place(before, 0, 1.08f, 0.5f);
  CHECK(sl_grab(160, 120) == before);
  CHECK(sl_grab(170, 120) == behind); // beside the box, which is nearer
  CHECK(sl_grab(10, 10) == -1);
  // it stays under the pointer, as far away as it is
  REQUIRE(sl_grab(160, 120) == before);
  for (const auto &[x, y] : {std::pair{200.0f, 90.0f}, {100.0f, 150.0f}}) {
    REQUIRE(sl_drag(x, y, 0, 1) == 1);
    const auto at = things()[before].position;
    CHECK(at[2] == doctest::Approx(0.5).epsilon(0.01));
    CHECK((at[0] > 0) == (x > 160));
    CHECK((at[1] > 1.08) == (y < 120));
    sl_release();
    CHECK(sl_grab(x, y) == before);
  }
  sl_release();
  CHECK(sl_drag(160, 120, 0, 1) == 0); // it is not held any more
  // along the level that it is on, seen from above
  sl_place(before, 0, 0.1f, 0);
  sl_draw_scene(0, 0.8f, 1, 0, 0);
  int x = 160, y = 239;
  while (y > 0 && sl_grab(float(x), float(y)) != before)
    y--;
  REQUIRE(sl_grab(float(x), float(y)) == before);
  REQUIRE(sl_drag(float(x), float(y) - 30, 1, 1) == 1);
  auto at = things()[before].position;
  CHECK(at[1] == doctest::Approx(0.1).epsilon(0.01));
  CHECK(at[2] < -0.3);
  sl_release();
  // while time goes on it is pulled there, and falls when it is let go
  sl_place(before, 0, 0.1f, 0);
  sl_draw_scene(0, 0, 1, 0, 0);
  y = 239;
  while (y > 0 && sl_grab(float(x), float(y)) != before)
    y--;
  REQUIRE(sl_grab(float(x), float(y)) == before);
  REQUIRE(sl_drag(float(x), float(y) - 80, 0, 0) == 1);
  CHECK(things()[before].position[1] == doctest::Approx(0.1).epsilon(0.01));
  for (int i = 0; i < 60; i++)
    sl_step(1 / 60.0f);
  CHECK(things()[before].position[1] > 0.6);
  sl_release();
  for (int i = 0; i < 180; i++)
    sl_step(1 / 60.0f);
  CHECK(things()[before].position[1] < 0.15);
  // to take out what is held lets it go
  y -= 5; // (that was its lowest line, and it may lie a little further back now)
  REQUIRE(sl_grab(float(x), float(y)) == before);
  sl_drag(float(x), float(y), 0, 0);
  CHECK(sl_remove(before) == 1);
  CHECK(sl_drag(100, 100, 0, 1) == 0);
  sl_step(0.02f);
}

TEST_CASE("without gravity things float, and a ball flies where it is thrown") {
  sl_reset(0);
  sl_gravity(0, 0, 0);
  const int box = sl_add(kBox, 0.1f, 0.1f, 0.1f);
  sl_place(box, 0, 1, 0);
  for (int i = 0; i < 60; i++)
    sl_step(1 / 60.0f);
  CHECK(things()[box].position[1] == doctest::Approx(1));
  sl_stir();
  for (int i = 0; i < 60; i++)
    sl_step(1 / 60.0f);
  CHECK(things()[box].position[1] > 1.1);
  sl_remove(box);
  sl_draw_scene(0.4f, 0.3f, 1, 0, 0);
  sl_throw(160, 120);
  const auto first = things();
  REQUIRE(first.size() == 1);
  CHECK(first.begin()->second.kind == "ball");
  for (int i = 0; i < 12; i++)
    sl_step(1 / 60.0f);
  // it goes away from the viewer, through the middle of the picture
  const auto now = things().begin()->second.position;
  CHECK(now[2] < first.begin()->second.position[2] - 0.5);
  CHECK(sl_grab(160, 120) == first.begin()->first);
  sl_release();
  // four of them at the most, which are thrown by turns
  for (int i = 0; i < 9; i++) {
    sl_throw(float(40 * i), 100);
    sl_step(0.02f);
  }
  CHECK(things().size() == 4);
  sl_step(0);
  sl_step(-1);
  sl_step(NAN);
  still();
}

namespace {
constexpr int kDark = 1, kShadows = 2, kBits = 4, kFog = 8;
/// How bright the picture is on the average, in a part of it: 0 to 255.
double brightness(int left, int top, int right, int bottom) {
  double sum = 0;
  for (int y = top; y < bottom; y++) {
    for (int x = left; x < right; x++) {
      const uint8_t *pixel = sl_rgba() + 4 * (y * 320 + x);
      sum += pixel[0] + pixel[1] + pixel[2];
    }
  }
  return sum / 3 / ((right - left) * (bottom - top));
}
std::vector<uint8_t> picture() { return {sl_rgba(), sl_rgba() + 320 * 240 * 4}; }
/// How many pixels of two pictures are not the same.
int others_in(const std::vector<uint8_t> &a, const std::vector<uint8_t> &b) {
  int count = 0;
  for (size_t i = 0; i < a.size(); i += 4)
    count += !std::equal(&a[i], &a[i] + 4, &b[i]);
  return count;
}
/// The place of a thing in what sl_things() says.
std::string place_of(const Said &said, int id) {
  for (size_t i = 0; i < said.count(""); i++) {
    if (said.number(std::to_string(i) + ".id") == id)
      return std::to_string(i) + ".";
  }
  FAIL("it is not told");
  return "";
}
} // namespace

TEST_CASE("shadows, the dark and fog") {
  REQUIRE(sl_display(320, 240) == 1);
  sl_reset(0);
  sl_effects(0, 8);
  const auto draw = [] {
    sl_draw_scene(0, 0.3f, 1, 0, 0);
    return picture();
  };
  const auto empty = draw();
  const int box = sl_add(kBox, 0.2f, 0.2f, 0.2f);
  sl_place(box, 0, 1, 0);
  const auto plain = draw();
  const int size = others_in(plain, empty);
  CHECK(size > 1000);
  // a shadow is beside the box, and only darkens
  sl_effects(kShadows, 8);
  const auto shaded = draw();
  CHECK(others_in(shaded, plain) > size / 5);
  for (size_t i = 0; i < shaded.size(); i++)
    REQUIRE(shaded[i] <= plain[i] + 9); // (a step of 5 bits)
  // what can be seen through has less of one, and light has none
  CHECK(sl_paint(box, 0xf800, 1, 0.5f) == 1);
  const auto glass = draw();
  sl_effects(0, 8);
  const auto glass_alone = draw();
  CHECK(others_in(glass, glass_alone) > size / 5);
  CHECK(sl_paint(box, 0xf800, 2, 0.5f) == 1);
  sl_effects(0, 8);
  const auto light_alone = draw();
  sl_effects(kShadows, 8);
  CHECK(others_in(draw(), light_alone) == 0);
  // in the dark there is a lamp only where a ball is, and no shadow
  sl_paint(box, 0xf800, 0, 1);
  sl_effects(kShadows, 8);
  draw();
  const double by_day = brightness(0, 0, 320, 240);
  sl_effects(kDark | kShadows, 8);
  const auto dark = draw();
  CHECK(brightness(0, 0, 320, 240) < 0.6 * by_day);
  sl_effects(kDark, 8);
  CHECK(others_in(draw(), dark) == 0);
  const double without = brightness(200, 150, 300, 230);
  const int ball = sl_add(kBall, 0.15f, 0, 0);
  sl_place(ball, 0.8f, 0.3f, 0.3f);
  draw();
  CHECK(brightness(200, 150, 300, 230) > 1.5 * without);
  // fog: where one sees no further than to the room there is nothing else
  sl_effects(kFog, 1);
  draw();
  CHECK(to_be_seen(320, 240) == 0);
  sl_effects(kFog | kDark, 1);
  draw();
  CHECK(to_be_seen(320, 240) == 0);
  sl_effects(kFog, 0); // (no less than that)
  draw();
  CHECK(to_be_seen(320, 240) == 0);
  sl_effects(kFog, 30);
  const auto thin = draw();
  CHECK(to_be_seen(320, 240) > 60000);
  sl_effects(kFog, NAN);
  CHECK(others_in(draw(), thin) == 0);
  // The wall behind is 3.4 m and half the room away: just out of sight, and just in it
  sl_reset(0);
  const auto color_of_the_wall = [&](float sight) {
    sl_effects(kFog, sight);
    sl_draw_scene(0, 0, 1, 0, 0);
    const uint8_t *middle = sl_rgba() + 4 * (120 * 320 + 160);
    return std::array{middle[0], middle[1], middle[2]};
  };
  const auto fog = color_of_the_wall(1);
  CHECK(color_of_the_wall(4.5f) == fog);
  CHECK(color_of_the_wall(5.2f) != fog);
  sl_effects(kShadows | kBits, 8);
}

TEST_CASE("shadows stay in the room, from wherever one looks") {
  REQUIRE(sl_display(320, 240) == 1);
  REQUIRE(open(rocket()).text("why").empty());
  sl_reset(1);
  // at the walls, and high up, so that their shadows would go far beyond the edges
  sl_place(sl_add(kBox, 0.2f, 0.2f, 0.2f), -1.2f, 0.7f, -0.8f);
  sl_place(sl_add(kBall, 0.2f, 0, 0), 0.3f, 1.6f, -0.9f);
  sl_place(sl_add(kCapsule, 0.1f, 0.3f, 0), -1.4f, 2.0f, 1.0f);
  sl_place(sl_add(kModel, 0.3f, 0, 0), -1.2f, 1.7f, -0.8f);
  // and as far to the right and to the front as they can be put, which is half in the wall
  sl_place(sl_add(kBox, 0.25f, 0.25f, 0.25f), 1.6f, 0.5f, 0);
  sl_place(sl_add(kBall, 0.25f, 0, 0), 0, 0.3f, 1.2f);
  int shaded = 0;
  for (const float turn : {0.0f, 0.6f, 1.6f, 2.5f, 3.0f, 4.2f, -1.2f}) {
    for (const float above : {-1.2f, -0.3f, 0.2f, 0.5f, 1.3f}) {
      for (const float away : {0.6f, 1.3f, 2.5f}) {
        sl_effects(0, 8);
        sl_draw_scene(turn, above, away, 0, 0);
        const auto without = picture();
        sl_effects(kShadows, 8);
        sl_draw_scene(turn, above, away, 0, 0);
        const uint8_t *with = sl_rgba();
        int outside = 0, brighter = 0;
        for (size_t i = 0; i < without.size(); i += 4) {
          const uint8_t *before = &without[i], *after = with + i;
          const bool same = std::equal(before, before + 4, after);
          shaded += !same;
          // (the background, which nothing in the room has the color of)
          outside += !same && before[0] == 32 && before[1] == 36 && before[2] == 49;
          for (size_t c = 0; c < 3; c++)
            brighter += after[c] > before[c] + 9;
        }
        CAPTURE(turn);
        CAPTURE(above);
        CAPTURE(away);
        CHECK(outside == 0);
        CHECK(brighter == 0);
      }
    }
  }
  CHECK(shaded > 100000);
}

TEST_CASE("what a shadow is made of") {
  REQUIRE(sl_display(320, 240) == 1);
  // how much darker it gets, and how many pixels do, by the shadow of one thing on the floor
  struct Shade {
    double much{0};
    int pixels{0};
  };
  const auto shade_of = [](int kind, float size, int blend, float opacity) {
    sl_reset(0);
    const int id = sl_add(kind, size, size, size);
    sl_place(id, 0.3f, 1.2f, 0.5f);
    if (blend >= 0)
      sl_paint(id, 0x07e0, blend, opacity);
    std::array<std::vector<uint8_t>, 2> pictures;
    for (const int which : {0, kShadows}) {
      sl_effects(which, 8);
      sl_draw_scene(0, 1.0f, 1, 0, 0);
      pictures[which == 0 ? 0 : 1] = picture();
    }
    Shade shade;
    for (size_t i = 0; i < pictures[0].size(); i++)
      shade.much += pictures[0][i] - pictures[1][i];
    shade.pixels = others_in(pictures[0], pictures[1]);
    return shade;
  };
  const Shade solid = shade_of(kBox, 0.2f, 0, 1), glass = shade_of(kBox, 0.2f, 1, 0.5f);
  CHECK(solid.pixels > 500);
  CHECK(glass.pixels > 0.9 * solid.pixels); // (some of it is behind the box)
  CHECK(glass.much > 0.35 * solid.much);
  CHECK(glass.much < 0.75 * solid.much); // it is half as dark
  // a model has one too, also where a part of it is cut off as it would be beyond an edge
  REQUIRE(open(rocket()).text("why").empty());
  CHECK(shade_of(kModel, 0.4f, -1, 1).pixels > 300);
  // a sheet that is seen from both sides throws one from below as well
  std::string points(48 + 12, 0);
  const std::array<float, 12> corners{-1, 0, -1, 1, 0, -1, 1, 0, 1, -1, 0, 1};
  const std::array<uint16_t, 6> triangles{0, 1, 2, 0, 2, 3}; // (it faces down)
  std::memcpy(points.data(), corners.data(), 48);
  std::memcpy(points.data() + 48, triangles.data(), 12);
  for (const bool both : {false, true}) {
    const std::string sheet =
        R"({"asset":{"version":"2.0"},"nodes":[{"mesh":0}],"meshes":[{"primitives":[{"attributes":{"POSITION":0},"indices":1,"material":0}]}],)"
        R"("materials":[{"doubleSided":)" +
        std::string(both ? "true" : "false") +
        R"(}],"accessors":[{"bufferView":0,"componentType":5126,"type":"VEC3","count":4},{"bufferView":1,"componentType":5123,"type":"SCALAR","count":6}],)"
        R"("bufferViews":[{"buffer":0,"byteLength":48},{"buffer":0,"byteOffset":48,"byteLength":12}],"buffers":[{"byteLength":60}]})";
    REQUIRE(open(glb(sheet, points)).text("why").empty());
    CHECK((shade_of(kModel, 0.4f, -1, 1).pixels > 300) == both);
  }
  // that of a ball is as large as the ball: a little smaller than that of the box round it
  const Shade ball = shade_of(kBall, 0.2f, 0, 1);
  CHECK(ball.pixels > 0.45 * solid.pixels);
  CHECK(ball.pixels < 0.9 * solid.pixels);
}

TEST_CASE("a shadow that goes over an edge is whole up to there") {
  REQUIRE(sl_display(320, 240) == 1);
  // Seen from high above, where the walls hide nothing of the floor. The further something is to
  // the left the more of its shadow is on the wall, and less on the floor: evenly, without gaps
  for (const int kind : {kBox, kBall}) {
    CAPTURE(kind);
    sl_reset(0);
    const int id = sl_add(kind, 0.25f, 0.25f, 0.25f);
    std::vector<int> on_floor;
    for (int step = 0; step <= 16; step++) {
      sl_place(id, -0.7f - 0.05f * float(step), 1.0f, 0.3f);
      std::array<std::vector<uint8_t>, 2> pictures;
      for (const int which : {0, kShadows}) {
        sl_effects(which, 8);
        sl_draw_scene(0, 1.5f, 1.2f, 0, 0);
        pictures[which == 0 ? 0 : 1] = picture();
      }
      on_floor.push_back(others_in(pictures[0], pictures[1]));
    }
    const int whole = on_floor.front();
    CHECK(whole > 250);
    CHECK(on_floor.back() < 0.35 * whole);
    // with each step of 5 cm it gets less, and never more, as it would with holes in it
    for (size_t i = 1; i < on_floor.size(); i++) {
      CAPTURE(i);
      CHECK(on_floor[i] <= on_floor[i - 1] + 0.01 * whole);
      CHECK(on_floor[i] >= on_floor[i - 1] - 0.12 * whole);
    }
  }
}

TEST_CASE("a shadow can be on all of a wall") {
  REQUIRE(sl_display(320, 240) == 1);
  // a crate beside the wall at the left or before the one behind, whose shadow is on that, and goes
  // down with it from below the ceiling to the floor
  for (const bool left : {true, false}) {
    CAPTURE(left);
    sl_reset(0);
    const int box = sl_add(kBox, 0.15f, 0.15f, 0.15f);
    for (const float high : {2.2f, 1.9f, 1.6f, 1.3f, 1.0f}) {
      CAPTURE(high);
      sl_place(box, left ? -1.4f : 0.5f, high, left ? 0.3f : -1.0f);
      std::array<std::vector<uint8_t>, 2> pictures;
      for (const int which : {0, kShadows}) {
        sl_effects(which, 8);
        sl_draw_scene(left ? 1.2f : 0.3f, 0, 1, 0, 0);
        pictures[which == 0 ? 0 : 1] = picture();
      }
      CHECK(others_in(pictures[0], pictures[1]) > 250);
    }
  }
}

TEST_CASE("the balls are lamps in the dark") {
  REQUIRE(sl_display(320, 240) == 1);
  sl_reset(0);
  const int ball = sl_add(kBall, 0.2f, 0, 0);
  sl_place(ball, 0, 1.08f, 0); // in the middle of the picture, 28 pixels round
  const auto draw = [&](int color) {
    sl_paint(ball, color, 0, 1);
    sl_effects(kDark, 8);
    sl_draw_scene(0, 0, 1, 0, 0);
  };
  const auto part = [](int x, int y, size_t c) {
    return static_cast<int>(sl_rgba()[static_cast<size_t>(4 * (y * 320 + x)) + c]);
  };
  draw(0xf800);
  const int radius = 14;
  // it is bright all over, and not only where a light would be
  for (const int at : {-radius + 4, 0, radius - 4}) {
    CHECK(part(160 + at, 120, 0) > 240);
    CHECK(part(160, 120 + at, 0) > 240);
  }
  // round it there is a glow, that gets less
  const int beside = part(160 + radius + 4, 120, 0), further = part(160 + 2 * radius + 8, 120, 0);
  CHECK(beside > further + 40);
  // the wall behind has the color of the light
  CHECK(further > part(160 + 2 * radius + 8, 120, 1) + 20);
  draw(0x07e0);
  CHECK(part(160 + 2 * radius + 8, 120, 1) > part(160 + 2 * radius + 8, 120, 0) + 20);
  // the floor is of tiles there too, and the walls are not
  const auto uneven = [&](int left, int top, int right, int bottom) {
    int low = 255, high = 0;
    for (int y = top; y < bottom; y++) {
      for (int x = left; x < right; x++) {
        low = std::min(low, part(x, y, 1));
        high = std::max(high, part(x, y, 1));
      }
    }
    return high - low;
  };
  sl_draw_scene(0, 0.4f, 1, 0, 0);
  CHECK(uneven(120, 190, 200, 225) > 1.5 * uneven(120, 60, 200, 85));
}

TEST_CASE("what is made of light adds as much of it everywhere") {
  REQUIRE(sl_display(320, 240) == 1);
  sl_reset(0);
  sl_effects(0, 8);
  sl_draw_scene(0.5f, 0.4f, 1, 0, 0);
  const auto without = picture();
  const int box = sl_add(kBox, 0.3f, 0.3f, 0.3f);
  sl_place(box, 0, 1, 0);
  sl_paint(box, 0x6000, 2, 1); // (12 of 31)
  sl_draw_scene(0.5f, 0.4f, 1, 0, 0);
  int count = 0;
  for (size_t i = 0; i < without.size(); i += 4) {
    const int more = sl_rgba()[i] - without[i];
    if (more == 0)
      continue;
    count++;
    REQUIRE(more >= 90); // whichever way a side of it faces
    REQUIRE(more <= 107);
  }
  CHECK(count > 2000);
}

TEST_CASE("what is hit gives dust, and sparks in the dark") {
  REQUIRE(sl_display(320, 240) == 1);
  still();
  for (const int which : {0, kDark}) {
    // how many pixels there are of it in the most of a second
    const auto most = [&](int more) {
      sl_reset(0);
      sl_effects(which | more, 8);
      const int box = sl_add(kBox, 0.2f, 0.2f, 0.2f);
      sl_place(box, 0, 1.5f, 0);
      std::vector<std::vector<uint8_t>> pictures;
      for (int i = 0; i < 60; i++) {
        sl_step(1 / 60.0f);
        sl_draw_scene(0, 0.3f, 1, 0, 0);
        pictures.push_back(picture());
      }
      return pictures;
    };
    const auto with = most(kBits), without = most(0), again = most(0);
    CHECK((without == again)); // (what flies about never does twice as before)
    int seen = 0, first = 60;
    for (int i = 0; i < 60; i++) {
      const auto n = static_cast<size_t>(i);
      const int others = others_in(with[n], without[n]);
      seen = std::max(seen, others);
      if (others > 0)
        first = std::min(first, i);
    }
    CHECK(seen > (which == 0 ? 100 : 20));
    CHECK(first > 20); // not before it is on the floor, after half a second
    CHECK(first < 40);
  }
  // sparks have the color of the ball that hit something
  for (const int color : {0x07e0, 0xf800}) {
    std::array<std::vector<uint8_t>, 2> pictures;
    for (const int more : {0, kBits}) {
      sl_reset(0);
      sl_effects(kDark | more, 8);
      const int ball = sl_add(kBall, 0.2f, 0, 0);
      sl_paint(ball, color, 0, 1);
      sl_place(ball, 0, 1.5f, 0);
      for (int i = 0; i < 36; i++)
        sl_step(1 / 60.0f);
      sl_draw_scene(0, 0.3f, 1, 0, 0);
      pictures[more == 0 ? 0 : 1] = picture();
    }
    std::array<int, 2> added{};
    for (size_t i = 0; i < pictures[0].size(); i++) {
      if (i % 4 < 2)
        added[i % 4] += pictures[1][i] - pictures[0][i];
    }
    CHECK(added[color == 0xf800 ? 0 : 1] > 500);
    CHECK(added[color == 0xf800 ? 0 : 1] > 3 * added[color == 0xf800 ? 1 : 0]);
  }
  // they go when they are switched off or the light is, and when the scene begins again
  for (const int then : {0, kDark | kBits, -1}) {
    CAPTURE(then);
    sl_reset(0);
    sl_effects(kBits, 8);
    const int box = sl_add(kBox, 0.2f, 0.2f, 0.2f);
    sl_place(box, 0, 1.5f, 0);
    for (int i = 0; i < 38; i++)
      sl_step(1 / 60.0f);
    const auto draw = [] {
      sl_draw_scene(0, 0.3f, 1, 0, 0);
      return picture();
    };
    const auto dust = draw();
    if (then < 0)
      sl_reset(0);
    else
      sl_effects(then, 8);
    const auto after = draw();
    sl_effects(std::max(then, 0) & kDark, 8);
    CHECK(others_in(after, draw()) == 0);
    CHECK(others_in(after, dust) > 20);
  }
  sl_effects(kBits | kShadows, 8);
  sl_reset(0);
}

TEST_CASE("how a thing looks") {
  REQUIRE(sl_display(320, 240) == 1);
  sl_reset(0);
  sl_effects(kShadows | kBits, 8);
  const int box = sl_add(kBox, 0.2f, 0.2f, 0.2f), ball = sl_add(kBall, 0.2f, 0, 0);
  CHECK(sl_paint(ball, 0x07e0, 1, 0.25f) == 1);
  const Said said(sl_things());
  CHECK(said.text(place_of(said, ball) + "color") == "#00ff00");
  CHECK(said.number(place_of(said, ball) + "blend") == 1);
  CHECK(said.number(place_of(said, ball) + "opacity") == doctest::Approx(0.25));
  CHECK(said.number(place_of(said, box) + "blend") == 0);
  // it stays so when it gets another size
  sl_resize(ball, 0.3f, 0, 0);
  const Said larger(sl_things());
  CHECK(larger.number(place_of(larger, ball) + "blend") == 1);
  CHECK(larger.text(place_of(larger, ball) + "color") == "#00ff00");
  // a crate is of wood until it has a color, and can be made so again
  const auto is_wooden = [&] {
    const Said now(sl_things());
    return now.number(place_of(now, box) + "wood") == 1;
  };
  CHECK(is_wooden());
  CHECK(sl_paint(box, 0xf800, 0, 1) == 1);
  CHECK(!is_wooden());
  CHECK(sl_paint(box, 0, 3, 1) == 1);
  CHECK(is_wooden());
  CHECK(sl_paint(ball, 0, 3, 1) == 0);
  CHECK(sl_paint(ball, 0, 4, 1) == 0);
  CHECK(sl_paint(ball, 0, -1, 1) == 0);
  CHECK(sl_paint(9999, 0, 0, 1) == 0);
  CHECK(sl_paint(ball, 0, 1, NAN) == 1);
  CHECK(sl_paint(ball, 0, 1, 7) == 1);
  const Said most(sl_things());
  CHECK(most.number(place_of(most, ball) + "opacity") == 1);
  // but a model is as it is in its file
  REQUIRE(open(rocket()).text("why").empty());
  const int model = sl_add(kModel, 0.3f, 0, 0);
  REQUIRE(model >= 0);
  CHECK(sl_paint(model, 0, 0, 1) == 0);
  const Said with_model(sl_things());
  CHECK(!with_model.has(place_of(with_model, model) + "opacity"));
}

TEST_CASE("the programs of the effects") {
  sl_reset(0);
  const int box = sl_add(kBox, 0.2f, 0.2f, 0.2f), ball = sl_add(kBall, 0.2f, 0, 0);
  REQUIRE(open(rocket()).text("why").empty());
  const int model = sl_add(kModel, 0.3f, 0, 0);
  sl_effects(kShadows | kBits, 8);
  CHECK(std::string(sl_scene_program(box)) == program_in("scene_lab_program_by_day.inc"));
  CHECK(std::string(sl_scene_program(-1)) == program_in("scene_lab_program_by_day.inc"));
  sl_paint(box, 0x55bf, 1, 0.35f);
  sl_effects(kShadows | kFog, 8);
  CHECK(std::string(sl_scene_program(box)) == program_in("scene_lab_program_in_fog.inc"));
  sl_paint(ball, 0xe226, 0, 1);
  sl_effects(kDark | kShadows | kBits | kFog, 6);
  CHECK(std::string(sl_scene_program(ball)) == program_in("scene_lab_program_in_the_dark.inc"));
  sl_effects(kShadows, 8);
  CHECK(std::string(sl_scene_program(model)) == program_in("scene_lab_program_of_a_model.inc"));
  sl_effects(kShadows | kBits, 8);
}

TEST_CASE("what is sent to the display") {
  REQUIRE(sl_display(320, 240) == 1);
  still();
  sl_reset(0);
  const auto sent = [](const Said &said) {
    double pixels = 0;
    for (size_t i = 0; i < said.count("sent"); i++) {
      const std::string at = "sent." + std::to_string(i) + ".";
      CHECK(said.number(at + "0") + said.number(at + "2") <= 320);
      CHECK(said.number(at + "1") + said.number(at + "3") <= 240);
      pixels += said.number(at + "2") * said.number(at + "3");
    }
    return pixels;
  };
  const auto draw = [&] { return sent(Said(sl_draw_scene(0, 0.3f, 1, 0, 0))); };
  CHECK(draw() == 320 * 240);
  CHECK(draw() == 0);
  const int ball = sl_add(kBall, 0.1f, 0, 0);
  sl_place(ball, 0, 0.1f, 0);
  const double some = draw();
  CHECK(some > 500);
  CHECK(some < 320 * 240 / 5);
  // and there is the same picture as if all of it were sent
  const auto now = picture();
  REQUIRE(sl_display(320, 240) == 1);
  CHECK(draw() == 320 * 240);
  CHECK(others_in(now, picture()) == 0);
}
