// Host tests of the glTF loader. The files are made here, so what has to come out is known. The
// last tests give it files that are damaged, for the sanitizers.

#include <algorithm>
#include <array>
#include <chrono>
#include <clocale>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <random>
#include <ranges>
#include <span>
#include <string>
#include <vector>

#include <doctest/doctest.h>

#include "gltf.hpp"
#include "render3d_shapes.hpp"

using espp::gltf::Model;
using espp::gltf::Result;
using V = espp::render3d::Vector;
namespace render3d = espp::render3d;
using Bytes = std::vector<uint8_t>;
using std::to_string;

namespace {
void put_u32(Bytes &to, uint32_t value) {
  for (int shift = 0; shift < 32; shift += 8)
    to.push_back(static_cast<uint8_t>(value >> shift));
}
void put_text(Bytes &to, const std::string &text) { to.insert(to.end(), text.begin(), text.end()); }

/// Makes a file: first what its numbers are, and then what there is made of them.
class File {
public:
  enum Type { kByte = 5120, kUByte, kShort, kUShort, kUInt = 5125, kFloat };

  /// Bytes that belong together.
  int view(const Bytes &bytes, size_t stride = 0) {
    while (data_.size() % 4 != 0)
      data_.push_back(0);
    add(views_, "{\"buffer\":0,\"byteOffset\":" + to_string(data_.size()) +
                    ",\"byteLength\":" + to_string(bytes.size()) +
                    (stride > 0 ? ",\"byteStride\":" + to_string(stride) : "") + "}");
    data_.insert(data_.end(), bytes.begin(), bytes.end());
    return view_count_++;
  }
  /// Numbers, some of which belong together ("VEC3").
  template <typename T>
  int numbers(const std::vector<T> &values, Type type, const std::string &kind, size_t each,
              const std::string &more = "") {
    Bytes bytes(values.size() * sizeof(T));
    std::memcpy(bytes.data(), values.data(), bytes.size());
    const int in = view(bytes);
    return accessor("\"bufferView\":" + to_string(in) + ",\"componentType\":" + to_string(type) +
                    ",\"count\":" + to_string(values.size() / each) + ",\"type\":\"" + kind + "\"" +
                    more);
  }
  int accessor(const std::string &what) {
    add(accessors_, "{" + what + "}");
    return accessor_count_++;
  }
  int points(const std::vector<V> &all) {
    std::vector<float> values;
    for (const V &p : all)
      values.insert(values.end(), {p.x(), p.y(), p.z()});
    return numbers(values, kFloat, "VEC3", 3);
  }
  int indices(const std::vector<uint16_t> &values) { return numbers(values, kUShort, "SCALAR", 1); }

  std::string json(const std::string &rest, const std::string &buffer = "") const {
    return R"({"asset":{"version":"2.0"},"buffers":[{"byteLength":)" + to_string(data_.size()) +
           buffer + "}],\"bufferViews\":[" + views_ + "],\"accessors\":[" + accessors_ + "]," +
           rest + "}";
  }
  /// All of it in one file. `rest` has the meshes and so on.
  Bytes glb(const std::string &rest) const {
    std::string text = json(rest);
    text.resize((text.size() + 3) / 4 * 4, ' ');
    Bytes data = data_;
    data.resize((data.size() + 3) / 4 * 4);
    Bytes file;
    put_text(file, "glTF");
    put_u32(file, 2);
    put_u32(file, static_cast<uint32_t>(12 + 8 + text.size() + 8 + data.size()));
    put_u32(file, static_cast<uint32_t>(text.size()));
    put_text(file, "JSON");
    put_text(file, text);
    put_u32(file, static_cast<uint32_t>(data.size()));
    put_text(file, std::string("BIN\0", 4));
    file.insert(file.end(), data.begin(), data.end());
    return file;
  }
  const Bytes &data() const { return data_; }

private:
  static void add(std::string &list, const std::string &one) {
    list += (list.empty() ? "" : ",") + one;
  }
  std::string views_{}, accessors_{};
  int view_count_{0}, accessor_count_{0};
  Bytes data_{};
};

using Pixel = std::array<uint8_t, 4>;
/// A PNG that is not packed.
Bytes png_of(int width, int height, const std::vector<Pixel> &pixels) {
  Bytes raw;
  for (int y = 0; y < height; y++) {
    raw.push_back(0);
    for (int x = 0; x < width; x++) {
      const Pixel &pixel = pixels[static_cast<size_t>(y * width + x)];
      raw.insert(raw.end(), pixel.begin(), pixel.end());
    }
  }
  Bytes packed{0x78, 0x01};
  uint32_t a = 1, b = 0;
  for (size_t at = 0; at < raw.size();) {
    const size_t size = std::min<size_t>(raw.size() - at, 65535);
    packed.insert(packed.end(), {at + size == raw.size() ? uint8_t(1) : uint8_t(0),
                                 static_cast<uint8_t>(size), static_cast<uint8_t>(size >> 8),
                                 static_cast<uint8_t>(~size), static_cast<uint8_t>(~size >> 8)});
    for (const size_t end = at + size; at < end; at++) {
      packed.push_back(raw[at]);
      a = (a + raw[at]) % 65521;
      b = (b + a) % 65521;
    }
  }
  const auto big = [](Bytes &to, uint32_t value) {
    for (int shift = 24; shift >= 0; shift -= 8)
      to.push_back(static_cast<uint8_t>(value >> shift));
  };
  big(packed, b << 16 | a);
  Bytes file{0x89, 'P', 'N', 'G', '\r', '\n', 0x1a, '\n'};
  const auto piece = [&](const std::string &name, const Bytes &data) {
    big(file, static_cast<uint32_t>(data.size()));
    const auto begin = static_cast<std::ptrdiff_t>(file.size());
    put_text(file, name);
    file.insert(file.end(), data.begin(), data.end());
    uint32_t sum = ~0U;
    std::for_each(file.begin() + begin, file.end(), [&](uint8_t byte) {
      sum ^= byte;
      for (int bit = 0; bit < 8; bit++)
        sum = sum >> 1 ^ (sum & 1 ? 0xedb88320U : 0U);
    });
    big(file, ~sum);
  };
  Bytes header;
  big(header, static_cast<uint32_t>(width));
  big(header, static_cast<uint32_t>(height));
  header.insert(header.end(), {8, 6, 0, 0, 0});
  piece("IHDR", header);
  piece("IDAT", packed);
  piece("IEND", {});
  return file;
}
std::string base64(const Bytes &bytes) {
  constexpr char kDigits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string text;
  for (size_t i = 0; i < bytes.size(); i += 3) {
    uint32_t bits = 0;
    for (size_t k = 0; k < 3; k++)
      bits = bits << 8 | (i + k < bytes.size() ? bytes[i + k] : 0U);
    for (size_t k = 0; k < 4; k++)
      text += i + k > bytes.size() ? '=' : kDigits[bits >> (18 - 6 * k) & 63];
  }
  return text;
}

/// A mesh with one piece, that one node has.
std::string one_mesh(const std::string &attributes, const std::string &more = "",
                     const std::string &node = "") {
  return R"("meshes":[{"primitives":[{"attributes":{)" + attributes + "}" + more +
         R"(}]}],"nodes":[{"mesh":0)" + node + "}]";
}
std::string attribute(const std::string &name, int accessor) {
  return "\"" + name + "\":" + to_string(accessor);
}
const std::vector<V> kTriangle{V(0, 0, 0), V(1, 0, 0), V(0, 1, 0)};

/// A square with a texture on it, which is the picture, or what `material` says of it.
Bytes textured(const Bytes &picture, const std::string &material = "",
               const std::vector<float> &places = {0, 0, 0, 1, 1, 1, 1, 0},
               const std::string &view = "") {
  File file;
  const int points = file.points({V(0, 1, 0), V(0, 0, 0), V(1, 0, 0), V(1, 1, 0)});
  const int uv = file.numbers(places, File::kFloat, "VEC2", 2);
  const int of = file.indices({0, 1, 2, 0, 2, 3});
  const int image = file.view(picture);
  return file.glb(one_mesh(attribute("POSITION", points) + "," + attribute("TEXCOORD_0", uv),
                           ",\"material\":0,\"indices\":" + to_string(of)) +
                  R"(,"materials":[{"pbrMetallicRoughness":{"baseColorTexture":{"index":0)" + view +
                  "}" + material +
                  R"(}],"textures":[{"source":0}],"images":[{"mimeType":"image/png",)" +
                  "\"bufferView\":" + to_string(image) + "}]");
}
/// The colors of a texture of the only part, after the model was read.
std::vector<uint16_t> texels_of(const Model &model) {
  REQUIRE(model.parts().size() == 1);
  const auto *texture = model.parts()[0].material.texture;
  REQUIRE(texture != nullptr);
  return {texture->texels, texture->texels + static_cast<size_t>(texture->width()) *
                                                 static_cast<size_t>(texture->height())};
}
uint16_t color_of(const Pixel &p) { return render3d::rgb565(p[0], p[1], p[2]); }

/// The same as render3d makes it, as a file.
Bytes file_of(const render3d::Shape &shape) {
  File file;
  std::vector<float> points, normals, places;
  for (const auto &vertex : shape.vertices) {
    points.insert(points.end(), {vertex.position.x(), vertex.position.y(), vertex.position.z()});
    normals.insert(normals.end(), {vertex.normal.x(), vertex.normal.y(), vertex.normal.z()});
    places.insert(places.end(), {vertex.u, vertex.v});
  }
  const int a = file.numbers(points, File::kFloat, "VEC3", 3),
            b = file.numbers(normals, File::kFloat, "VEC3", 3),
            c = file.numbers(places, File::kFloat, "VEC2", 2), d = file.indices(shape.triangles);
  return file.glb(one_mesh(attribute("POSITION", a) + "," + attribute("NORMAL", b) + "," +
                               attribute("TEXCOORD_0", c),
                           ",\"indices\":" + to_string(d)));
}
std::vector<uint16_t> picture_of(const auto &draw) {
  render3d::Renderer renderer({.width = 120, .height = 90, .strip_height = 90});
  render3d::Camera camera = render3d::Camera::looking(V(2, 2, 4), V());
  renderer.begin(camera);
  draw(renderer);
  std::vector<uint16_t> pixels(renderer.strip_pixels()), depths(renderer.strip_pixels());
  CHECK(renderer.render(0, pixels, depths));
  return pixels;
}
/// Whether a mesh's triangles go round the way that their normals say.
bool faces_out(const render3d::Mesh &mesh) {
  for (size_t i = 0; i + 2 < mesh.triangles.size(); i += 3) {
    const auto &a = mesh.vertices[mesh.triangles[i]], &b = mesh.vertices[mesh.triangles[i + 1]],
               &c = mesh.vertices[mesh.triangles[i + 2]];
    if (!((b.position - a.position).cross(c.position - a.position).dot(a.normal) > 0))
      return false;
  }
  return true;
}
} // namespace

TEST_CASE("a file with a shape looks like the shape") {
  for (const auto &shape : {render3d::make_box(V(0.8f, 0.5f, 0.6f)), render3d::make_ball(0.9f),
                            render3d::make_capsule(V(-0.5f, 0, 0), V(0.5f, 0.2f, 0), 0.4f)}) {
    Model model;
    REQUIRE(model.load(file_of(shape)) == Result::Good);
    CHECK(model.counts().vertices == shape.vertices.size());
    CHECK(model.counts().triangles == shape.triangles.size() / 3);
    CHECK(model.counts().left_out == 0);
    const auto expected =
        picture_of([&](auto &renderer) { CHECK(renderer.draw(shape.mesh(), {})); });
    const auto drawn = picture_of([&](auto &renderer) { CHECK(model.draw(renderer, {})); });
    CHECK(drawn == expected);
    // and it still does after it has moved
    const Model moved = std::move(model);
    CHECK(picture_of([&](auto &renderer) { moved.draw(renderer, {}); }) == expected);
  }
}

TEST_CASE("the shadow of a model is that of its shape") {
  const auto shape = render3d::make_capsule(V(-0.5f, 0.6f, 0), V(0.5f, 0.8f, 0), 0.4f),
             floor = render3d::make_floor(4, 4);
  Model model;
  REQUIRE(model.load(file_of(shape)) == Result::Good);
  const render3d::Shadow shadow{.on = V(0, -0.5f, 0), .opacity = 0.7f};
  const auto on_floor = [&](const auto &draw) {
    return picture_of([&](auto &renderer) {
      renderer.draw(floor.mesh(), {.origin = V(0, -0.5f, 0)}, {.lit = false});
      draw(renderer);
    });
  };
  const auto expected =
      on_floor([&](auto &renderer) { CHECK(renderer.draw_shadow(shape.mesh(), {}, shadow)); });
  CHECK(on_floor([&](auto &renderer) { CHECK(model.draw_shadow(renderer, {}, shadow)); }) ==
        expected);
  CHECK(on_floor([](auto &) {}) != expected);
  // what is below the floor has none
  picture_of([&](auto &renderer) {
    CHECK(!model.draw_shadow(renderer, {.origin = V(0, -5, 0)}, shadow));
  });
  // a sheet that faces away from the light has one if it has two sides, by the file or by the call
  File file;
  const int points = file.points({V(0, 1, 0), V(1, 1, 0), V(0, 1, 1)});
  for (const bool of_file : {false, true}) {
    for (const bool of_call : {false, true}) {
      REQUIRE(model.load(file.glb(one_mesh(attribute("POSITION", points), ",\"material\":0") +
                                  ",\"materials\":[{\"doubleSided\":" +
                                  (of_file ? "true" : "false") + "}]")) == Result::Good);
      CHECK(model.parts()[0].material.two_sided == of_file);
      picture_of([&](auto &renderer) {
        CHECK(model.draw_shadow(renderer, {}, {.two_sided = of_call}) == (of_file || of_call));
      });
    }
  }
}

TEST_CASE("nodes put it to its place, with those above them") {
  File file;
  const int points = file.points(kTriangle);
  const std::string mesh = R"("meshes":[{"name":"wing","primitives":[{"attributes":{"POSITION":)" +
                           to_string(points) + "}}]}],";
  Model model;
  // twice as large, a quarter turn about z, and on by (1, 2, 3); and all of that half as large
  REQUIRE(model.load(file.glb(mesh + R"("nodes":[{"children":[1],"scale":[0.5,0.5,0.5]},
                         {"mesh":0,"name":"left","translation":[1,2,3],"scale":[2,2,2],
                          "rotation":[0,0,0.70710678,0.70710678]},
                         {"mesh":0,"matrix":[1,0,0,0, 0,1,0,0, 0,0,1,0, 7,8,9,1]}])")) ==
          Result::Good);
  REQUIRE(model.parts().size() == 2);
  CHECK(model.parts()[0].name == "left");
  CHECK(model.parts()[1].name == "wing");
  const auto at = [&](size_t part, size_t vertex) {
    const auto &mesh_of = model.parts()[part].mesh;
    return mesh_of.vertices[mesh_of.triangles[vertex]].position;
  };
  CHECK(at(0, 0).distance(V(0.5f, 1, 1.5f)) < 1e-5f);
  CHECK(at(0, 1).distance(V(0.5f, 2, 1.5f)) < 1e-5f);
  CHECK(at(0, 2).distance(V(-0.5f, 1, 1.5f)) < 1e-5f);
  CHECK(at(1, 1).distance(V(8, 8, 9)) < 1e-5f);
  CHECK(model.center().distance(V(3.75f, 5, 5.25f)) < 1e-5f);
  CHECK(model.half().distance(V(4.25f, 4, 3.75f)) < 1e-5f);

  // as large as it is asked for, and with its middle at the origin
  const auto two = file.glb(mesh + R"("nodes":[{"mesh":0,"translation":[5,5,5]}])");
  REQUIRE(model.load(two, {.scale = 10}) == Result::Good);
  CHECK(at(0, 0).distance(V(50, 50, 50)) < 1e-4f);
  REQUIRE(model.load(two, {.scale = 10, .to_middle = true}) == Result::Good);
  CHECK(at(0, 0).distance(V(-5, -5, 0)) < 1e-4f);
  CHECK(model.center().magnitude() < 1e-4f);

  // only what is in the scene
  REQUIRE(model.load(file.glb(mesh + R"("scene":1,"scenes":[{"nodes":[0]},{"nodes":[1]}],
      "nodes":[{"mesh":0},{"children":[2]},{"mesh":0,"translation":[0,0,4]}])")) == Result::Good);
  REQUIRE(model.parts().size() == 1);
  CHECK(at(0, 0).distance(V(0, 0, 4)) < 1e-5f);
}

TEST_CASE("what is out stays out, however it is stretched or mirrored") {
  const auto ball = render3d::make_ball(1);
  for (const char *matrix :
       {"[1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]", "[-1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]",
        "[3,0,0,0, 0,0.2,0,0, 0,0,-1,0, 0,0,0,1]", "[0,0,2,0, 0,1,0,0, 1,0.5,0,0, 0,0,0,1]"}) {
    File made;
    std::vector<float> points, normals;
    for (const auto &vertex : ball.vertices) {
      points.insert(points.end(), {vertex.position.x(), vertex.position.y(), vertex.position.z()});
      normals.insert(normals.end(), {vertex.normal.x(), vertex.normal.y(), vertex.normal.z()});
    }
    const int a = made.numbers(points, File::kFloat, "VEC3", 3),
              b = made.numbers(normals, File::kFloat, "VEC3", 3), c = made.indices(ball.triangles);
    Model model;
    CAPTURE(matrix);
    REQUIRE(model.load(made.glb(one_mesh(attribute("POSITION", a) + "," + attribute("NORMAL", b),
                                         ",\"indices\":" + to_string(c),
                                         std::string(",\"matrix\":") + matrix))) == Result::Good);
    const auto &mesh = model.parts()[0].mesh;
    CHECK(faces_out(mesh));
    for (const auto &vertex : mesh.vertices) {
      CHECK(vertex.normal.magnitude() == doctest::Approx(1).epsilon(1e-4));
      CHECK(vertex.normal.dot(vertex.position) > 0);
    }
  }
}

TEST_CASE("triangles, strips and fans, with corners of every type or none") {
  const std::vector<V> square{V(0, 0, 0), V(1, 0, 0), V(0, 1, 0), V(1, 1, 0)};
  const auto triangles_of = [&](const std::string &more, File &file) {
    Model model;
    const int points = file.points(square);
    REQUIRE(model.load(file.glb(one_mesh(attribute("POSITION", points), more))) == Result::Good);
    const auto &mesh = model.parts()[0].mesh;
    CHECK(faces_out(mesh)); // (it had no normals, so they are those of the triangles)
    std::vector<V> corners;
    for (const auto i : mesh.triangles) {
      corners.push_back(mesh.vertices[i].position);
      CHECK(mesh.vertices[i].normal.distance(V(0, 0, 1)) < 1e-5f);
    }
    return corners;
  };
  const std::vector<V> as_list{square[0], square[1], square[2], square[2], square[1], square[3]};
  {
    File file;
    const int of = file.numbers(std::vector<uint8_t>{0, 1, 2, 2, 1, 3}, File::kUByte, "SCALAR", 1);
    CHECK(triangles_of(",\"indices\":" + to_string(of), file) == as_list);
  }
  {
    File file;
    const int of = file.numbers(std::vector<uint32_t>{0, 1, 2, 2, 1, 3}, File::kUInt, "SCALAR", 1);
    CHECK(triangles_of(",\"mode\":4,\"indices\":" + to_string(of), file) == as_list);
  }
  {
    File file; // a strip, with no list of corners
    CHECK(triangles_of(",\"mode\":5", file) == as_list);
  }
  {
    File file; // one with triangles that are none, which go on to somewhere else
    const int of = file.indices({0, 1, 2, 2, 1, 1, 2, 3});
    CHECK(triangles_of(",\"mode\":5,\"indices\":" + to_string(of), file) ==
          std::vector<V>{square[0], square[1], square[2], square[2], square[1], square[3]});
  }
  {
    File file;
    const int of = file.indices({0, 1, 3, 2});
    CHECK(triangles_of(",\"mode\":6,\"indices\":" + to_string(of), file) ==
          std::vector<V>{square[0], square[1], square[3], square[0], square[3], square[2]});
  }
}

TEST_CASE("numbers of every type, close together or apart") {
  // positions as whole numbers, and not at an address that is a multiple of 4
  File file;
  Bytes bytes{0, 0}; // (two that are something else)
  for (const V &p : kTriangle) {
    for (const float v : {p.x(), p.y(), p.z()}) {
      const auto whole = static_cast<int16_t>(v * 32767);
      bytes.push_back(static_cast<uint8_t>(whole));
      bytes.push_back(static_cast<uint8_t>(whole >> 8));
    }
    bytes.insert(bytes.end(), 4, 0xee); // and something between them
  }
  const int view = file.view(bytes, 10);
  const auto of = [&](const std::string &normalized) {
    return "\"bufferView\":" + to_string(view) +
           ",\"byteOffset\":2,\"componentType\":5122,\"count\":3,\"type\":\"VEC3\"" + normalized;
  };
  const int as_parts = file.accessor(of(",\"normalized\":true")), whole = file.accessor(of(""));
  for (const auto &[accessor, size] : {std::pair{as_parts, 1.0f}, std::pair{whole, 32767.0f}}) {
    Model model;
    REQUIRE(model.load(file.glb(one_mesh(attribute("POSITION", accessor)))) == Result::Good);
    CHECK(model.parts()[0].mesh.vertices[1].position.distance(V(size, 0, 0)) < 1e-3f * size);
  }
  // colors as bytes, with how opaque they are
  const int points = file.points(kTriangle);
  const int colors = file.numbers(Bytes{255, 0, 0, 255, 0, 255, 0, 255, 55, 55, 55, 255},
                                  File::kUByte, "VEC4", 4, ",\"normalized\":true");
  Model model;
  REQUIRE(model.load(file.glb(one_mesh(attribute("POSITION", points) + "," +
                                       attribute("COLOR_0", colors)))) == Result::Good);
  REQUIRE(model.parts()[0].mesh.colors.size() == 3);
  CHECK(model.parts()[0].mesh.colors[0] == 0xf800);
  CHECK(model.parts()[0].mesh.colors[1] == 0x07e0);
  // (they are amounts of light: 55 of 255 looks like half of it)
  CHECK(model.parts()[0].mesh.colors[2] == render3d::rgb565(128, 128, 128));
}

TEST_CASE("materials") {
  File file;
  const int points = file.points(kTriangle);
  const auto material_of = [&](const std::string &what) {
    Model model;
    REQUIRE(model.load(file.glb(one_mesh(attribute("POSITION", points), ",\"material\":0") +
                                ",\"materials\":[{" + what + "}]")) == Result::Good);
    return model.parts()[0].material;
  };
  CHECK(material_of("").color == 0xffff);
  CHECK(material_of("").lit);
  CHECK(!material_of("").two_sided);
  CHECK(material_of("\"doubleSided\":true").two_sided);
  CHECK(!material_of("\"extensions\":{\"KHR_materials_unlit\":{}}").lit);
  CHECK(material_of(R"("pbrMetallicRoughness":{"baseColorFactor":[1,0.2158605,0,1]})").color ==
        render3d::rgb565(255, 128, 0));

  // how much of it there is counts only where the file says so
  const auto of_opacity = [&](const std::string &mode, const std::string &opacity) {
    return mode + R"("pbrMetallicRoughness":{"baseColorFactor":[1,0,1,)" + opacity + "]}";
  };
  for (const char *opacity : {"0.6", "0.3", "0.02"}) {
    CAPTURE(opacity);
    const auto glass = material_of(of_opacity(R"("alphaMode":"BLEND",)", opacity));
    CHECK(glass.blend == render3d::Blend::Mix);
    CHECK(glass.opacity == doctest::Approx(std::atof(opacity)));
    CHECK(glass.color == 0xf81f);
  }
  for (const std::string &opaque :
       {of_opacity(R"("alphaMode":"BLEND",)", "1"), of_opacity(R"("alphaMode":"BLEND",)", "7"),
        std::string(R"("alphaMode":"BLEND")"), of_opacity("", "0.3"),
        of_opacity(R"("alphaMode":"MASK",)", "0.6")}) {
    CAPTURE(opaque);
    CHECK(material_of(opaque).blend == render3d::Blend::Cover);
    CHECK(material_of(opaque).opacity == 1);
  }
  // what is not there at all is left out, but there is nothing wrong with it
  for (const std::string &gone :
       {of_opacity(R"("alphaMode":"BLEND",)", "0"), of_opacity(R"("alphaMode":"BLEND",)", "-1"),
        of_opacity(R"("alphaMode":"MASK",)", "0.3")}) {
    CAPTURE(gone);
    Model model;
    CHECK(model.load(file.glb(one_mesh(attribute("POSITION", points), ",\"material\":0") +
                              ",\"materials\":[{" + gone + "}]")) == Result::Empty);
    CHECK(model.parts().empty());
    CHECK(model.counts().left_out == 0);
  }
}

TEST_CASE("textures of a power of two stay as they are") {
  std::vector<Pixel> pixels;
  for (int i = 0; i < 8 * 4; i++)
    pixels.push_back({static_cast<uint8_t>(i * 8), static_cast<uint8_t>(255 - i * 7),
                      static_cast<uint8_t>(i * 31), static_cast<uint8_t>(i % 5 == 0 ? 0 : 255)});
  Model model;
  REQUIRE(model.load(textured(png_of(8, 4, pixels), "}")) == Result::Good);
  const auto &part = model.parts()[0];
  CHECK(part.material.texture->width() == 8);
  CHECK(part.material.texture->height() == 4);
  CHECK(!part.material.texture->transparent.has_value()); // nobody asked for it
  const auto texels = texels_of(model);
  for (size_t i = 0; i < pixels.size(); i++)
    CHECK(texels[i] == color_of(pixels[i]));
  CHECK(part.mesh.vertices[2].u == 1);
  CHECK(part.mesh.vertices[2].v == 1);
  CHECK(model.counts().textures == 1);
  // (there is a little more than what there is to draw)
  const size_t least = 6 * sizeof(render3d::Vertex) + 6 * sizeof(uint16_t) + 32 * sizeof(uint16_t);
  CHECK(model.counts().bytes >= least);
  CHECK(model.counts().bytes < least + 1000);

  // with holes
  for (const char *mode : {"},\"alphaMode\":\"MASK\"", "},\"alphaMode\":\"BLEND\""}) {
    REQUIRE(model.load(textured(png_of(8, 4, pixels), mode)) == Result::Good);
    const auto with_holes = texels_of(model);
    const auto hole = model.parts()[0].material.texture->transparent;
    REQUIRE(hole.has_value());
    for (size_t i = 0; i < pixels.size(); i++) {
      CHECK((with_holes[i] == *hole) == (i % 5 == 0));
      if (i % 5 != 0)
        CHECK(with_holes[i] == color_of(pixels[i]));
    }
  }
  // the color that stands for a hole can be in the picture
  const std::vector<Pixel> alike{{255, 0, 255, 255}, {255, 0, 255, 0}};
  REQUIRE(model.load(textured(png_of(2, 1, alike), "},\"alphaMode\":\"MASK\"")) == Result::Good);
  CHECK(texels_of(model)[0] != *model.parts()[0].material.texture->transparent);
  CHECK(texels_of(model)[1] == *model.parts()[0].material.texture->transparent);
  // how opaque a pixel has to be
  const std::vector<Pixel> half{{9, 9, 9, 100}, {9, 9, 9, 200}};
  const auto holes = [&](const std::string &more) {
    REQUIRE(model.load(textured(png_of(2, 1, half), more)) == Result::Good);
    const auto transparent = model.parts()[0].material.texture->transparent;
    const auto found = texels_of(model);
    return transparent ? std::count(found.begin(), found.end(), *transparent) : 0;
  };
  CHECK(holes("},\"alphaMode\":\"MASK\"") == 1);
  CHECK(holes("},\"alphaMode\":\"MASK\",\"alphaCutoff\":0.2") == 0);
  CHECK(holes("},\"alphaMode\":\"MASK\",\"alphaCutoff\":0.9") == 2);
  CHECK(holes(",\"baseColorFactor\":[1,1,1,0.5]},\"alphaMode\":\"MASK\"") == 2);
  // 127 of 255 is less than half, and 128 is not; above 1 there is nothing left
  REQUIRE(model.load(textured(png_of(2, 1, {{9, 9, 9, 127}, {9, 9, 9, 128}}),
                              "},\"alphaMode\":\"MASK\"")) == Result::Good);
  CHECK(texels_of(model)[0] == *model.parts()[0].material.texture->transparent);
  CHECK(texels_of(model)[1] != *model.parts()[0].material.texture->transparent);
  CHECK(holes("},\"alphaMode\":\"MASK\",\"alphaCutoff\":1.5") == 2);
}

namespace {
/// The colors of a texture of any kind, and -1 for its holes.
std::vector<int> seen_on(const render3d::Texture &texture) {
  REQUIRE(texture.is_valid());
  std::vector<int> all(static_cast<size_t>(texture.width() * texture.height()));
  for (size_t i = 0; i < all.size(); i++) {
    if (texture.texels != nullptr) {
      const uint16_t color = texture.texels[i];
      all[i] = color == texture.transparent ? -1 : color;
      continue;
    }
    const auto &[colors, opacity] = texture.palette;
    const size_t index = texture.bits == 8 ? texture.indices[i]
                         : i % 2 == 0      ? texture.indices[i / 2] >> 4
                                           : texture.indices[i / 2] & 15;
    all[i] = index < opacity.size() && opacity[index] < 128 ? -1 : colors[index];
  }
  return all;
}
/// How far apart two colors are, as the eye sees it more or less.
int apart(int a, int b) {
  const auto squared = [](int v) { return v * v; };
  return 8 * squared((a >> 11) - (b >> 11)) + 4 * squared((a >> 5 & 63) - (b >> 5 & 63)) +
         12 * squared((a & 31) - (b & 31));
}
} // namespace

TEST_CASE("textures with a palette") {
  std::mt19937 random(3);
  const auto below = [&](size_t count) { return static_cast<size_t>(random() % count); };
  const auto byte = [&] { return static_cast<uint8_t>(random()); };
  int with_palette = 0;
  for (int run = 0; run < 300; run++) {
    CAPTURE(run);
    const int width = 1 << below(8), height = 1 << below(8);
    // a few colors, or just as many as a palette has, or more
    const size_t some =
        std::array<size_t, 10>{1, 2, 15, 16, 17, 100, 255, 256, 257, 5000}[below(10)];
    std::vector<Pixel> colors(some), pixels(static_cast<size_t>(width * height));
    std::generate(colors.begin(), colors.end(), [&] {
      return Pixel{byte(), byte(), byte(), uint8_t(255)};
    });
    std::generate(pixels.begin(), pixels.end(), [&] { return colors[below(some)]; });
    const bool holes = below(2) == 0;
    if (holes) {
      for (auto &pixel : pixels)
        pixel[3] = below(4) == 0 ? 0 : 255;
    }
    const Bytes file =
        textured(png_of(width, height, pixels), holes ? "},\"alphaMode\":\"MASK\"" : "}");
    Model plain;
    REQUIRE(plain.load(file) == Result::Good);
    const render3d::Texture &own = *plain.parts()[0].material.texture;
    REQUIRE(own.texels != nullptr);
    const auto expected = seen_on(own);
    std::vector<int> different = expected;
    std::sort(different.begin(), different.end());
    different.erase(std::unique(different.begin(), different.end()), different.end());
    const size_t count = different.size(); // (a hole is one of them)

    for (const int bits : {8, 4}) {
      CAPTURE(bits);
      Model model;
      REQUIRE(model.load(file, {.texture_bits = bits}) == Result::Good);
      const render3d::Texture &texture = *model.parts()[0].material.texture;
      CHECK(texture.width() == width);
      CHECK(texture.height() == height);
      const auto found = seen_on(texture);
      const size_t before = 2 * pixels.size();
      size_t after = before;
      if (texture.texels == nullptr) {
        with_palette++;
        CHECK(texture.bits == (bits == 4 || count <= 16 ? 4 : 8));
        after = (pixels.size() * texture.bits + 7) / 8 + (size_t{2} << texture.bits);
        CHECK(after < before);
        CHECK(texture.palette.opacity.empty() == !own.transparent.has_value());
        CHECK(!texture.transparent.has_value()); // (that is for its own pixels)
      } else {                                   // it would be no smaller with one
        CHECK(found == expected);
        CHECK(before <= (pixels.size() * (count <= 16 ? 4 : size_t(bits)) + 7) / 8 +
                            (size_t{2} << (count <= 16 ? 4 : bits)));
      }
      CHECK(plain.counts().bytes - model.counts().bytes == before - after);
      if (count <= size_t{1} << bits) { // nothing is lost
        CHECK(found == expected);
        CHECK(picture_of([&](auto &renderer) { model.draw(renderer, {}); }) ==
              picture_of([&](auto &renderer) { plain.draw(renderer, {}); }));
        continue;
      }
      // else it does better than colors that are the same for every texture: 8 reds, 8 greens and 4
      // blues, or 2, 4 and 2
      double error = 0, of_fixed = 0;
      size_t wrong_holes = 0;
      for (size_t i = 0; i < found.size(); i++) {
        wrong_holes += (found[i] < 0) != (expected[i] < 0) ? 1 : 0;
        if (found[i] < 0 || expected[i] < 0)
          continue;
        error += apart(found[i], expected[i]);
        const auto nearest = [](int value, int most, int steps) {
          return ((value * steps + most / 2) / most * most + steps / 2) / steps;
        };
        const int color = expected[i], red = color >> 11, green = color >> 5 & 63,
                  blue = color & 31;
        of_fixed += apart(color, bits == 8 ? nearest(red, 31, 7) << 11 |
                                                 nearest(green, 63, 7) << 5 | nearest(blue, 31, 3)
                                           : nearest(red, 31, 1) << 11 |
                                                 nearest(green, 63, 3) << 5 | nearest(blue, 31, 1));
      }
      CHECK(wrong_holes == 0);
      CHECK(error < of_fixed);
    }
  }
  CHECK(with_palette > 250);
  // Two colors that are nearly the same become the one that is there more often
  for (const uint16_t rare : {render3d::rgb565(88, 120, 88), render3d::rgb565(72, 120, 88),
                              render3d::rgb565(80, 116, 88), render3d::rgb565(80, 124, 88)}) {
    CAPTURE(rare);
    const auto pixel = [](int color) {
      return Pixel{static_cast<uint8_t>((color >> 11) * 255 / 31),
                   static_cast<uint8_t>((color >> 5 & 63) * 255 / 63),
                   static_cast<uint8_t>((color & 31) * 255 / 31), uint8_t(255)};
    };
    const uint16_t often = render3d::rgb565(80, 120, 88);
    std::vector<Pixel> pixels(32 * 32, pixel(often));
    for (int i = 0; i < 15; i++) // (15 others, far from that and from each other)
      pixels[static_cast<size_t>(i)] = pixel(i % 2 * 31 << 11 | i / 2 % 4 * 21 << 5 | i / 8 * 31);
    for (size_t i = 100; i < 200; i++)
      pixels[i] = pixel(rare);
    Model model;
    REQUIRE(model.load(textured(png_of(32, 32, pixels), "}"), {.texture_bits = 4}) == Result::Good);
    const auto found = seen_on(*model.parts()[0].material.texture);
    CHECK(found[500] == color_of(pixel(often)));
    CHECK(found[150] == color_of(pixel(often)));
    for (size_t i = 0; i < 15; i++)
      CHECK(found[i] == color_of(pixels[i]));
  }
  // 17 colors, of which two have to become one: those for which it matters the least
  const auto apart_after = [&](const std::array<uint16_t, 4> &pairs,
                               const std::array<int, 4> &times) {
    std::vector<Pixel> pixels;
    const auto add = [&](int color, int count) {
      pixels.insert(pixels.end(), static_cast<size_t>(count),
                    Pixel{static_cast<uint8_t>((color >> 11) * 255 / 31),
                          static_cast<uint8_t>((color >> 5 & 63) * 255 / 63),
                          static_cast<uint8_t>((color & 31) * 255 / 31), uint8_t(255)});
    };
    for (size_t i = 0; i < 4; i++)
      add(pairs[i], times[i]);
    for (int i = 0; i < 13; i++) // (far from all others)
      add((i % 2 * 31) << 11 | (i / 2 % 4 * 21) << 5 | i / 8 * 31, 100);
    const size_t used = pixels.size();
    pixels.resize(64 * 64, pixels.back());
    REQUIRE(used < pixels.size());
    Model model;
    REQUIRE(model.load(textured(png_of(64, 64, pixels), "}"), {.texture_bits = 4}) == Result::Good);
    const auto found = seen_on(*model.parts()[0].material.texture);
    const auto at = [&](int which) {
      size_t place = 0;
      for (int i = 0; i < which; i++)
        place += static_cast<size_t>(times[static_cast<size_t>(i)]);
      return found[place];
    };
    return std::pair(at(0) != at(1), at(2) != at(3));
  };
  // two steps of blue are seen more than three of green, of which there are twice as many
  const std::array<uint16_t, 4> blues_and_greens{0x7a0f, 0x7a11, 0x4d4a, 0x4daa};
  CHECK(apart_after(blues_and_greens, {50, 50, 50, 50}) == std::pair(true, false));
  // and a small difference that is there often more than a larger one that is there once
  const std::array<uint16_t, 4> often_and_rare{0x7a0f, 0x7a10, 0x4d4a, 0x4e4a};
  CHECK(apart_after(often_and_rare, {400, 400, 1, 1}) == std::pair(true, false));
  // which is counted exactly: a step of green four times is a little more than one of blue once
  const std::array<uint16_t, 4> greens_and_blues{0x7a0f, 0x7a2f, 0x4d4a, 0x4d4b};
  CHECK(apart_after(greens_and_blues, {4, 4, 1, 1}) == std::pair(true, false));
  // The least difference that there can be is one, also at both ends
  for (const auto &[a, b] : {std::pair{Pixel{255, 0, 0, 255}, Pixel{247, 0, 0, 255}},
                             std::pair{Pixel{0, 255, 0, 255}, Pixel{0, 251, 0, 255}},
                             std::pair{Pixel{0, 0, 255, 255}, Pixel{0, 0, 247, 255}},
                             std::pair{Pixel{0, 0, 0, 255}, Pixel{8, 0, 0, 255}},
                             std::pair{Pixel{0, 0, 0, 255}, Pixel{0, 4, 0, 255}},
                             std::pair{Pixel{0, 0, 0, 255}, Pixel{0, 0, 8, 255}}}) {
    std::vector<Pixel> pixels(32 * 32, a);
    pixels[77] = b;
    Model model;
    REQUIRE(model.load(textured(png_of(32, 32, pixels), "}"), {.texture_bits = 4}) == Result::Good);
    const auto found = seen_on(*model.parts()[0].material.texture);
    CHECK(found[0] == color_of(a));
    CHECK(found[77] == color_of(b));
    CHECK(color_of(a) != color_of(b));
  }
  // it counts for how much memory it may take
  const Bytes gray = textured(png_of(128, 128, std::vector<Pixel>(128 * 128)), "}");
  Model model;
  CHECK(model.load(gray, {.most_bytes = 10000}) == Result::NoMemory);
  CHECK(model.load(gray, {.texture_bits = 4, .most_bytes = 10000}) == Result::Good);
  // all of it holes
  REQUIRE(
      model.load(textured(png_of(64, 64, std::vector<Pixel>(64 * 64)), "},\"alphaMode\":\"MASK\""),
                 {.texture_bits = 8}) == Result::Good);
  const auto nothing = seen_on(*model.parts()[0].material.texture);
  CHECK(std::all_of(nothing.begin(), nothing.end(), [](int color) { return color < 0; }));
  // and any other number of bits is good for something
  for (const int bits : {-1, 0, 1, 5, 9, 15, 17, 1000})
    CHECK(model.load(gray, {.texture_bits = bits}) == Result::Good);
}

namespace {
const std::string kBlend = "},\"alphaMode\":\"BLEND\"";
/// A picture, of what each of its pixels is.
Bytes picture_from(int width, int height, const auto &pixel) {
  std::vector<Pixel> pixels;
  for (int y = 0; y < height; y++) {
    for (int x = 0; x < width; x++)
      pixels.push_back(pixel(x, y));
  }
  return png_of(width, height, pixels);
}
/// How opaque each pixel of a texture is drawn, in 32 parts.
std::vector<int> opacity_of(const render3d::Material &material) {
  const render3d::Texture &texture = *material.texture;
  std::vector<int> all(static_cast<size_t>(texture.width() * texture.height()), 32);
  if (texture.texels != nullptr) {
    for (size_t i = 0; i < all.size(); i++)
      all[i] = texture.texels[i] == texture.transparent ? 0 : 32;
    return all;
  }
  const auto &opacity = texture.palette.opacity;
  for (size_t i = 0; i < all.size(); i++) {
    const size_t index = texture.bits == 8 ? texture.indices[i]
                         : i % 2 == 0      ? texture.indices[i / 2] >> 4
                                           : texture.indices[i / 2] & 15;
    all[i] = index < opacity.size() ? (opacity[index] + 4) / 8 : 32;
  }
  return all;
}
} // namespace

TEST_CASE("what is only cut out is no glass, whatever the file says") {
  // A disc, a ring and letters, or whatever, with soft edges of up to some pixels
  const auto disc = [](int size, float edge) {
    return picture_from(size, size, [&](int x, int y) {
      const float half = static_cast<float>(size) / 2, dx = static_cast<float>(x) + 0.5f - half,
                  dy = static_cast<float>(y) + 0.5f - half;
      const float inside = 0.8f * half - std::sqrt(dx * dx + dy * dy);
      const float there = std::clamp(inside / edge + 0.5f, 0.0f, 1.0f);
      return Pixel{200, static_cast<uint8_t>(x), 0, static_cast<uint8_t>(there * 255)};
    });
  };
  for (const int size : {64, 128, 200, 512}) {
    for (const int largest : {64, 128}) {
      for (const int bits : {16, 8}) {
        CAPTURE(size);
        CAPTURE(largest);
        CAPTURE(bits);
        const Model::Config config{.largest_texture = largest, .texture_bits = bits};
        // (what is as wide as a pixel of the texture is no edge)
        const float edge = std::max(2.5f, 0.7f * static_cast<float>(size) / float(largest));
        const Bytes picture = disc(size, edge);
        Model model, cut;
        REQUIRE(model.load(textured(picture, kBlend), config) == Result::Good);
        REQUIRE(cut.load(textured(picture, "},\"alphaMode\":\"MASK\""), config) == Result::Good);
        const auto &material = model.parts()[0].material;
        CHECK(material.blend == render3d::Blend::Cover);
        CHECK(material.opacity == 1);
        CHECK(seen_on(*material.texture) == seen_on(*cut.parts()[0].material.texture));
        CHECK(model.counts().bytes == cut.counts().bytes);
        // the same as a whole is still glass, and that is no matter of its texture
        REQUIRE(model.load(textured(picture, ",\"baseColorFactor\":[1,1,1,0.25]" + kBlend),
                           config) == Result::Good);
        CHECK(model.parts()[0].material.blend == render3d::Blend::Mix);
        CHECK(model.parts()[0].material.opacity == 0.25f);
        CHECK(seen_on(*model.parts()[0].material.texture) ==
              seen_on(*cut.parts()[0].material.texture));
      }
    }
  }
  // a wide edge is a soft one
  Model soft;
  REQUIRE(soft.load(textured(disc(128, 20), kBlend)) == Result::Good);
  CHECK(soft.parts().size() == 1);
  CHECK(soft.parts()[0].material.blend == render3d::Blend::Mix);
  // as is a small patch somewhere, but not one that is hardly so
  const auto is_soft = [&](const Bytes &picture, int largest = 64) {
    Model model;
    REQUIRE(model.load(textured(picture, kBlend), {.largest_texture = largest}) == Result::Good);
    const bool any = std::ranges::any_of(model.parts(), [](const auto &part) {
      return part.material.blend == render3d::Blend::Mix;
    });
    CHECK(any == (model.parts()[0].material.texture->texels == nullptr));
    return any;
  };
  const auto patch = [](int size, int wide, int high, uint8_t there, int at = 16) {
    return picture_from(size, size, [&](int x, int y) {
      const bool in_it = x >= at && x < at + wide && y >= at && y < at + high;
      return Pixel{9, 99, 199, in_it ? there : uint8_t(y % 3 == 0 ? 0 : 255)};
    });
  };
  CHECK(is_soft(patch(64, 6, 6, 128)));
  CHECK(is_soft(patch(64, 6, 6, 128, 58))); // (up to the last one)
  CHECK(is_soft(patch(64, 6, 6, 128, 0)));
  CHECK(is_soft(patch(64, 6, 6, 16)));
  CHECK(is_soft(patch(64, 6, 6, 239)));
  CHECK(!is_soft(patch(64, 5, 64, 128)));
  CHECK(!is_soft(patch(64, 64, 5, 128)));
  CHECK(!is_soft(patch(64, 30, 30, 15)));
  CHECK(!is_soft(patch(64, 30, 30, 240)));
  // (also where it begins further down in each column, and where there is nothing else)
  REQUIRE(soft.load(textured(
              picture_from(64, 64,
                           [](int x, int y) {
                             return Pixel{9, 99, 199, uint8_t(y >= x && y < x + 13 ? 128 : 0)};
                           }),
              kBlend)) == Result::Good);
  CHECK(soft.parts().size() == 1); // (also those of its triangles on which there is nothing)
  CHECK(soft.parts()[0].material.blend == render3d::Blend::Mix);
  // in a large picture it is as many pixels of the texture
  CHECK(is_soft(patch(512, 48, 48, 128)));
  CHECK(!is_soft(patch(512, 40, 48, 128)));
  CHECK(!is_soft(patch(512, 48, 40, 128)));
  CHECK(is_soft(patch(512, 12, 12, 128), 256));
  // (but what is half there only as it is of many small things is not soft)
  CHECK(!is_soft(picture_from(512, 512, [](int x, int) {
    return Pixel{9, 99, 199, static_cast<uint8_t>(x % 4 == 0 ? 255 : x % 4 == 1 ? 128 : 0)};
  })));
  // and of a small one it is an eighth of it
  CHECK(is_soft(patch(16, 2, 2, 128, 9)));
  CHECK(!is_soft(patch(16, 1, 6, 128, 9)));
  CHECK(is_soft(patch(8, 1, 1, 128, 3)));
  // What gets more or less is soft if that is slow: up to 24 of 255 from one pixel to the next, or
  // more in a small picture, either way
  for (const bool down : {false, true}) {
    CAPTURE(down);
    const auto ramp = [&](int size, int by) {
      return picture_from(size, size, [&](int x, int y) {
        const int there = by * ((down ? y : x) - 2);
        return Pixel{9, 99, 199, static_cast<uint8_t>(std::clamp(there, 0, 255))};
      });
    };
    CHECK(is_soft(ramp(64, 5)));
    CHECK(is_soft(ramp(64, 24)));
    CHECK(!is_soft(ramp(64, 25)));
    CHECK(is_soft(ramp(16, 48)));
    CHECK(!is_soft(ramp(16, 128)));
  }
  // where there is nothing at all there is no glass either
  CHECK(!is_soft(picture_from(32, 32, [](int, int) { return Pixel{9, 99, 199, 0}; })));
  CHECK(!is_soft(picture_from(32, 32, [](int x, int) {
    return Pixel{9, 99, 199, static_cast<uint8_t>(x % 16)};
  })));
  // glass can be dirty
  std::mt19937 random(3);
  CHECK(is_soft(picture_from(64, 64, [&](int x, int) {
    return Pixel{9, 99, 199, static_cast<uint8_t>(x < 8 ? 255 : 80 + random() % 60)};
  })));
}

TEST_CASE("leaves with blurred edges are no glass") {
  // (where some of them meet there are larger parts of it that are there only in part)
  std::mt19937 random(4);
  const auto any = [&](float low, float high) {
    return std::uniform_real_distribution<float>(low, high)(random);
  };
  constexpr int kSize = 128;
  for (int run = 0; run < 12; run++) {
    CAPTURE(run);
    std::vector<float> there(kSize * kSize);
    for (int leaf = 0; leaf < 60; leaf++) {
      const float turn = any(0, 6.2832f), x = any(0, kSize), y = any(0, kSize), longer = any(6, 16),
                  c = std::cos(turn), s = std::sin(turn);
      for (int i = 0; i < kSize * kSize; i++) {
        const float dx = static_cast<float>(i % kSize) - x, dy = static_cast<float>(i / kSize) - y,
                    along = (dx * c + dy * s) / longer, across = (dy * c - dx * s) / longer * 3;
        if (along * along + across * across < 1)
          there[static_cast<size_t>(i)] = 1;
      }
    }
    // a pixel is the mean of it and those beside it
    const std::vector<float> before = there;
    for (int y = 1; y + 1 < kSize; y++) {
      for (int x = 1; x + 1 < kSize; x++) {
        float sum = 0;
        for (int k = 0; k < 9; k++)
          sum += before[static_cast<size_t>((y + k / 3 - 1) * kSize + x + k % 3 - 1)];
        there[static_cast<size_t>(y * kSize + x)] = sum / 9;
      }
    }
    Model model;
    REQUIRE(model.load(textured(
                picture_from(
                    kSize, kSize,
                    [&](int x, int y) {
                      const float is = there[static_cast<size_t>(y * kSize + x)];
                      return Pixel{uint8_t(x), 150, uint8_t(y), static_cast<uint8_t>(is * 255)};
                    }),
                kBlend)) == Result::Good);
    REQUIRE(model.parts().size() == 1);
    CHECK(model.parts()[0].material.blend == render3d::Blend::Cover);
    // (then there is no glass on it however many triangles it is of)
    CHECK(model.parts()[0].material.texture->texels != nullptr);
  }
}

TEST_CASE("only the windows of a car can be seen through") {
  // The left half of the picture is its body, and the right one has glass at the top and a hole at
  // the bottom. Each triangle is somewhere on it, and here and there two have corners in common
  const Bytes picture = picture_from(64, 64, [](int x, int y) {
    return Pixel{uint8_t(4 * x), uint8_t(4 * y), 90,
                 x < 32   ? uint8_t(255)
                 : y < 32 ? uint8_t(100 + x)
                          : uint8_t(0)};
  });
  std::mt19937 random(12);
  const auto any = [&](float low, float high) {
    return std::uniform_real_distribution<float>(low, high)(random);
  };
  const auto below = [&](size_t count) { return static_cast<size_t>(random() % count); };
  size_t solid_ones = 0, clear_ones = 0;
  for (int run = 0; run < 150; run++) {
    CAPTURE(run);
    std::vector<V> points;
    std::vector<float> places, normals;
    std::vector<uint16_t> corners;
    enum { Body, Glass, Hole };
    std::vector<int> kinds; // of each triangle
    const size_t count = 1 + below(40);
    const bool only_one = below(5) == 0;
    const int one = static_cast<int>(below(3));
    for (size_t i = 0; i < count; i++) {
      const int kind = only_one ? one : static_cast<int>(below(3));
      const bool shares = i > 0 && kinds.back() == kind && below(2) == 0;
      kinds.push_back(kind);
      // (up to some whole textures further on it is the same)
      const float left = kind == Body ? 0.02f : 0.52f, top = kind == Hole ? 0.52f : 0.02f;
      const float further = shares ? 0 : static_cast<float>(below(5)) - 2;
      for (size_t c = 0; c < 3; c++) {
        if (shares && c < 2) {
          corners.push_back(corners[corners.size() - 2]);
          continue;
        }
        corners.push_back(static_cast<uint16_t>(points.size()));
        points.push_back(V(any(-1, 1), any(-1, 1), any(-1, 1)));
        const float whole =
            shares ? std::floor(places[2 * size_t(corners[corners.size() - 2])]) : further;
        places.push_back(whole + any(left, left + 0.46f));
        places.push_back(any(top, top + (kind == Body ? 0.96f : 0.46f)));
        normals.insert(normals.end(), {0, 1, 0});
      }
    }
    const bool has_normals = below(2) == 0, has_indices = below(3) > 0;
    if (!has_indices) { // each has its own ones then
      std::vector<V> all;
      std::vector<float> at;
      for (const uint16_t corner : corners) {
        all.push_back(points[corner]);
        at.insert(at.end(), {places[2 * size_t(corner)], places[2 * size_t(corner) + 1]});
      }
      points = all;
      places = at;
      normals.assign(3 * points.size(), 0);
      for (size_t i = 1; i < normals.size(); i += 3)
        normals[i] = 1;
      std::iota(corners.begin(), corners.end(), uint16_t(0));
      corners.resize(points.size());
    }
    File file;
    const int a = file.points(points), b = file.numbers(places, File::kFloat, "VEC2", 2),
              c = file.numbers(normals, File::kFloat, "VEC3", 3), d = file.indices(corners),
              image = file.view(picture);
    const bool mirrored = below(2) == 0;
    const Bytes bytes = file.glb(
        one_mesh(attribute("POSITION", a) + "," + attribute("TEXCOORD_0", b) +
                     (has_normals ? "," + attribute("NORMAL", c) : ""),
                 (has_indices ? ",\"indices\":" + to_string(d) : "") + ",\"material\":0",
                 mirrored ? ",\"scale\":[-1,1,1]" : "") +
        R"(,"materials":[{"alphaMode":"BLEND","pbrMetallicRoughness":{"baseColorTexture":{"index":0}}}],)"
        R"("textures":[{"source":0}],"images":[{"mimeType":"image/png","bufferView":)" +
        to_string(image) + "}]");
    Model model;
    REQUIRE(model.load(bytes, {.texture_bits = below(2) == 0 ? 16 : 8}) == Result::Good);
    const bool has_glass = std::ranges::count(kinds, int(Glass)) > 0,
               has_body = std::ranges::count(kinds, int(Body)) > 0;
    REQUIRE(model.parts().size() == (has_glass && has_body ? 2 : 1));
    CHECK(model.counts().triangles == kinds.size());
    // each triangle is in one of them, with the corners that it has in the file, and in their order
    std::array<size_t, 2> at{};
    for (size_t i = 0; i < kinds.size(); i++) {
      CAPTURE(i);
      // (what has nothing on it goes with the glass, if there is any)
      const bool is_clear = has_glass && kinds[i] != Body;
      const size_t which = is_clear && has_body ? 1 : 0;
      const espp::gltf::Part &part = model.parts()[which];
      REQUIRE(3 * at[which] + 2 < part.mesh.triangles.size());
      REQUIRE((part.material.blend == render3d::Blend::Mix) == is_clear);
      for (size_t k = 0; k < 3; k++) {
        const size_t of_file = corners[3 * i + (mirrored && k > 0 ? 3 - k : k)];
        const auto &vertex = part.mesh.vertices[part.mesh.triangles[3 * at[which] + k]];
        V expected = points[of_file];
        if (mirrored)
          expected.x(-expected.x());
        REQUIRE(vertex.position == expected);
        REQUIRE(vertex.u == places[2 * of_file]);
        REQUIRE(vertex.v == places[2 * of_file + 1]);
        if (has_normals)
          REQUIRE(vertex.normal.y() == doctest::Approx(1));
      }
      at[which]++;
      (is_clear ? clear_ones : solid_ones)++;
    }
    for (size_t i = 0; i < model.parts().size(); i++) {
      const espp::gltf::Part &part = model.parts()[i];
      CHECK(part.mesh.triangles.size() == 3 * at[i]);
      CHECK(part.material.texture == model.parts()[0].material.texture);
      CHECK(part.name == model.parts()[0].name);
      // and no vertex is there for nothing
      std::vector<bool> used(part.mesh.vertices.size());
      for (size_t k = 0; k < part.mesh.triangles.size(); k++)
        used[part.mesh.triangles[k]] = true;
      CHECK((model.parts().size() == 1 || std::ranges::count(used, false) == 0));
    }
  }
  CHECK(solid_ones > 500);
  CHECK(clear_ones > 1000);
}

TEST_CASE("a mesh with a window, and others before and after it") {
  const Bytes picture = picture_from(64, 64, [](int x, int) {
    return Pixel{200, 200, 200, x < 32 ? uint8_t(255) : uint8_t(64)};
  });
  File file;
  // a square of two triangles, one on the body and one on the glass, and one that is only a
  // triangle
  const std::vector<V> corners{V(-1, 0, -1), V(-1, 0, 1), V(1, 0, 1), V(1, 0, -1)},
      others{V(5, 0, 0), V(5, 0, 1), V(6, 0, 0)};
  const int square = file.points(corners), triangle = file.points(others),
            places = file.numbers(std::vector<float>{0.1f, 0.1f, 0.1f, 0.9f, 0.4f, 0.9f, 0, 0},
                                  File::kFloat, "VEC2", 2),
            glass = file.numbers(std::vector<float>{0.6f, 0.1f, 0.6f, 0.9f, 0.9f, 0.9f, 0.9f, 0.1f},
                                 File::kFloat, "VEC2", 2),
            lower = file.indices({0, 1, 2}), upper = file.indices({0, 2, 3}),
            image = file.view(picture);
  // (its second triangle is on the glass: so the corners of both are another time there)
  const int eight = file.points({corners[0], corners[1], corners[2], corners[3], corners[0],
                                 corners[1], corners[2], corners[3]}),
            all_places =
                file.numbers(std::vector<float>{0.1f, 0.1f, 0.1f, 0.9f, 0.4f, 0.9f, 0.4f, 0.1f,
                                                0.6f, 0.1f, 0.6f, 0.9f, 0.9f, 0.9f, 0.9f, 0.1f},
                             File::kFloat, "VEC2", 2),
            mixed = file.indices({0, 1, 2, 4, 6, 7});
  const auto piece = [&](int points, int on_picture, int of, int material) {
    return "{\"attributes\":{" + attribute("POSITION", points) +
           (on_picture < 0 ? "" : "," + attribute("TEXCOORD_0", on_picture)) + "}" +
           (of < 0 ? "" : ",\"indices\":" + to_string(of)) +
           (material < 0 ? "" : ",\"material\":" + to_string(material)) + "}";
  };
  const auto mesh = [](const std::string &pieces) { return "{\"primitives\":[" + pieces + "]}"; };
  const std::string plain = piece(triangle, -1, -1, -1), car = piece(eight, all_places, mixed, 0);
  Model model;
  REQUIRE(model.load(file.glb(
              "\"meshes\":[" + mesh(plain) + "," + mesh(car + "," + plain) + "," + mesh(plain) +
              "," + mesh(piece(square, places, lower, 0) + "," + piece(square, glass, upper, 0)) +
              "],\"nodes\":[{\"mesh\":0},{\"mesh\":1,\"name\":\"car\"},{\"mesh\":2},{\"mesh\":3},"
              "{\"mesh\":1},{\"mesh\":1,\"scale\":[1e9,1,1]}],\"materials\":[{\"doubleSided\":true,"
              "\"alphaMode\":\"BLEND\","
              "\"pbrMetallicRoughness\":{\"baseColorTexture\":{\"index\":0}}}],\"textures\":[{"
              "\"source\":0}],\"images\":[{\"mimeType\":\"image/png\",\"bufferView\":" +
              to_string(image) + "}]")) == Result::Good);
  // plain; body, glass, plain; plain; body, glass; body, glass, plain
  const std::string expected = "pbgppbgbgp";
  REQUIRE(model.parts().size() == expected.size());
  CHECK(model.counts().left_out == 2); // (the two that the last one has in the file)
  for (size_t i = 0; i < expected.size(); i++) {
    CAPTURE(i);
    const auto &part = model.parts()[i];
    REQUIRE(part.mesh.triangles.size() == 3);
    CHECK((part.material.blend == render3d::Blend::Mix) == (expected[i] == 'g'));
    const std::array<V, 3> want =
        expected[i] == 'p'   ? std::array<V, 3>{others[0], others[1], others[2]}
        : expected[i] == 'b' ? std::array<V, 3>{corners[0], corners[1], corners[2]}
                             : std::array<V, 3>{corners[0], corners[2], corners[3]};
    for (size_t c = 0; c < 3; c++)
      CHECK(part.mesh.vertices[part.mesh.triangles[c]].position == want[c]);
    CHECK((part.name == "car") == (i >= 1 && i <= 3));
  }

  // its window throws a shadow of its own, a quarter as dark
  REQUIRE(model.load(file.glb("\"meshes\":[" + mesh(car) +
                              "],\"nodes\":[{\"mesh\":0}],\"materials\":[{\"doubleSided\":true,"
                              "\"alphaMode\":\"BLEND\",\"pbrMetallicRoughness\":{"
                              "\"baseColorTexture\":{\"index\":0}}}],\"textures\":[{\"source\":0}],"
                              "\"images\":[{\"mimeType\":\"image/png\",\"bufferView\":" +
                              to_string(image) + "}]")) == Result::Good);
  render3d::Renderer renderer(
      {.width = 80, .height = 80, .strip_height = 80, .background = 0xffff});
  renderer.begin(render3d::Camera::looking(V(0, 5, 0), V(), V(0, 0, -1)),
                 {.direction = V(0, 1, 0)});
  CHECK(model.draw_shadow(renderer, {}, {.on = V(0, -0.5f, 0), .opacity = 1}));
  std::vector<uint16_t> pixels(renderer.strip_pixels()), depths(renderer.strip_pixels());
  REQUIRE(renderer.render(0, pixels, depths));
  const auto of_green = [&](int green) {
    return std::ranges::count_if(pixels, [&](uint16_t p) { return (p >> 5 & 63) == green; });
  };
  CHECK(of_green(0) > 200);
  CHECK(of_green(47) > 200);
  CHECK(of_green(0) + of_green(47) + of_green(63) == 80 * 80);
}

TEST_CASE("a window goes on from one triangle to the next") {
  // A door of two triangles, of which most of the window is on one, and a corner of it on the other
  const auto with_window = [](int size) {
    return picture_from(64, 64, [&](int x, int y) {
      const bool in_it = x >= 64 - size - 4 && x < 60 && y >= 4 && y < 4 + size;
      return Pixel{90, 60, 30, in_it ? uint8_t(80) : uint8_t(255)};
    });
  };
  const auto clear_ones = [&](int size, const std::vector<float> &places) {
    Model model;
    REQUIRE(model.load(textured(with_window(size), kBlend, places)) == Result::Good);
    const auto clear = std::ranges::find_if(model.parts(), [](const auto &part) {
      return part.material.blend == render3d::Blend::Mix;
    });
    return clear == model.parts().end() ? size_t{0} : clear->mesh.triangles.size() / 3;
  };
  // (the edge between the triangles goes from the upper left corner to the lower right one, so that
  // the window is above it, or the other way, right through its middle)
  const std::vector<float> beside{0, 0, 0, 1, 1, 1, 1, 0}, through{0, 1, 1, 1, 1, 0, 0, 0};
  CHECK(clear_ones(24, beside) == 1);
  CHECK(clear_ones(36, beside) == 2); // (now a corner of it is on the other one)
  CHECK(clear_ones(54, beside) == 2);
  CHECK(clear_ones(26, through) == 2);
  CHECK(clear_ones(54, through) == 2);
  CHECK(clear_ones(6, beside) == 1);
  CHECK(clear_ones(8, through) == 2);
  // what is so small could as well be where two leaves meet, and then it is no glass on either
  CHECK(clear_ones(5, beside) == 0);
  CHECK(clear_ones(5, through) == 0);
  // and however often it is repeated
  for (const float often : {2.0f, 3.5f, 8.0f, 24.0f, 25.3f, 48.0f, 984.4f, 1000.0f, 1e7f}) {
    for (const auto &[x, y] : {std::pair{often, often}, {often, 1.0f}, {1.0f, often}}) {
      CAPTURE(x);
      CAPTURE(y);
      CHECK(clear_ones(24, {0, 0, 0, y, x, y, x, 0}) == 2);
      CHECK(clear_ones(24, {-x, 5, -x, 5 + y, 0, 5 + y, 0, 5}) == 2);
      CHECK(clear_ones(5, {0, 0, 0, y, x, y, x, 0}) == 0);
    }
  }
  // a place can be anything, also none
  constexpr float kNan = std::numeric_limits<float>::quiet_NaN(),
                  kInfinity = std::numeric_limits<float>::infinity();
  for (const float odd : {kNan, kInfinity, -kInfinity, 3e38f, -3e38f}) {
    for (size_t i = 0; i < 8; i++) {
      std::vector<float> places = beside;
      places[i] = odd;
      CHECK(clear_ones(24, places) <= 2);
      places[(i + 3) % 8] = -odd;
      CHECK(clear_ones(24, places) <= 2);
    }
  }
}

namespace {
/// A sheet of so many squares each way, with all of a picture on it that can be seen through.
Bytes sheet_of(const Bytes &picture, int squares) {
  std::vector<V> points;
  std::vector<float> places;
  std::vector<uint16_t> corners;
  const float each = 1 / static_cast<float>(squares);
  for (int y = 0; y <= squares; y++) {
    for (int x = 0; x <= squares; x++) {
      const float right = static_cast<float>(x) * each, down = static_cast<float>(y) * each;
      points.push_back(V(right, 1 - down, 0));
      places.insert(places.end(), {right, down});
      if (x == squares || y == squares)
        continue;
      const int at = y * (squares + 1) + x, below = at + squares + 1;
      for (const int corner : {at, below, below + 1, at, below + 1, at + 1})
        corners.push_back(static_cast<uint16_t>(corner));
    }
  }
  File file;
  const int a = file.points(points), b = file.numbers(places, File::kFloat, "VEC2", 2),
            c = file.indices(corners), image = file.view(picture);
  return file.glb(one_mesh(attribute("POSITION", a) + "," + attribute("TEXCOORD_0", b),
                           ",\"material\":0,\"indices\":" + to_string(c)) +
                  R"(,"materials":[{"alphaMode":"BLEND","pbrMetallicRoughness":)"
                  R"({"baseColorTexture":{"index":0}}}],"textures":[{"source":0}],"images":)"
                  R"([{"mimeType":"image/png","bufferView":)" +
                  to_string(image) + "}]");
}
} // namespace

TEST_CASE("what is soft is so all over it, and only what is solid stays solid") {
  // Hair: strands that are there more or less, with gaps between them. Only here and there some
  // pixels are as even as glass is, but no triangle is to be cut out beside others that are soft
  const Bytes hair = picture_from(128, 128, [](int x, int y) {
    const float strand = std::sin(static_cast<float>(x) * 0.9f + static_cast<float>(y) * 0.03f),
                wave = std::sin(static_cast<float>(x + 2 * y) * 0.05f);
    const float there = std::clamp(0.5f + 0.5f * strand * std::abs(wave), 0.0f, 1.0f);
    return Pixel{90, 50, 20, static_cast<uint8_t>(there * 255)};
  });
  // a cloth of which the lower half gets thinner and ends
  const Bytes cloth = picture_from(128, 128, [](int x, int y) {
    return Pixel{uint8_t(x), 0, 90, static_cast<uint8_t>(std::clamp(255 - 5 * (y - 64), 0, 255))};
  });
  for (const int squares : {1, 4, 16, 32}) {
    CAPTURE(squares);
    Model model;
    REQUIRE(model.load(sheet_of(hair, squares)) == Result::Good);
    CHECK(model.parts().size() == 1);
    CHECK(model.parts()[0].material.blend == render3d::Blend::Mix);
    REQUIRE(model.load(sheet_of(cloth, squares)) == Result::Good);
    if (squares == 1) {
      CHECK(model.parts().size() == 1);
      CHECK(model.parts()[0].material.blend == render3d::Blend::Mix);
      continue;
    }
    REQUIRE(model.parts().size() == 2);
    CHECK(model.parts()[0].material.blend == render3d::Blend::Cover);
    CHECK(model.parts()[0].mesh.triangles.size() == 3 * size_t(squares * squares)); // (a half)
    for (const auto &vertex : model.parts()[0].mesh.vertices)
      CHECK(vertex.position.y() >= 0.5f);
  }
  // Where nearly all of it is there only in part it is soft however rough it is
  std::mt19937 random(9);
  const auto frosted = [&](size_t solid) {
    return picture_from(128, 128, [&](int, int) {
      const bool all = random() % 1000 < solid;
      return Pixel{200, 220, 230, static_cast<uint8_t>(all ? 255 : 20 + random() % 215)};
    });
  };
  for (const int squares : {1, 16}) {
    Model model;
    REQUIRE(model.load(sheet_of(frosted(50), squares)) == Result::Good);
    CHECK(model.parts().size() == 1);
    CHECK(model.parts()[0].material.blend == render3d::Blend::Mix);
    REQUIRE(model.load(sheet_of(frosted(200), squares)) == Result::Good);
    CHECK(model.parts().size() == 1);
    CHECK(model.parts()[0].material.blend == render3d::Blend::Cover);
  }
}

TEST_CASE("the edges of what is solid are no glass, and what is rough beside glass is") {
  // a round island of a body, with nothing round it, and a pane of glass in a corner
  const auto picture = [](uint8_t body) {
    return picture_from(64, 64, [&](int x, int y) {
      const float dx = static_cast<float>(x) - 30, dy = static_cast<float>(y) - 30;
      const float there = std::clamp(24.5f - std::sqrt(dx * dx + dy * dy), 0.0f, 1.0f);
      return Pixel{200, 90, 30,
                   x >= 54 && y >= 54 ? uint8_t(90) : static_cast<uint8_t>(there * float(body))};
    });
  };
  for (const uint8_t body : {uint8_t(255), uint8_t(245)}) { // (nobody sees through the second one)
    CAPTURE(body);
    Model model;
    REQUIRE(model.load(sheet_of(picture(body), 16)) == Result::Good);
    REQUIRE(model.parts().size() == 2);
    // only what has some of the pane on it, or nothing at all, is not solid
    for (const auto &vertex : model.parts()[1].mesh.vertices) {
      const float dx = vertex.u * 64 - 30.5f, dy = vertex.v * 64 - 30.5f;
      CHECK((dx * dx + dy * dy > 20 * 20));
    }
    CHECK(model.parts()[0].mesh.triangles.size() > 3 * 200);
  }
  // Half of this one is a pane, and the other half is so rough that no place of it is like one
  const Bytes rough = picture_from(64, 64, [](int x, int y) {
    return Pixel{90, 90, 200, x >= 32 ? uint8_t(90) : uint8_t((x + y) % 2 == 0 ? 30 : 220)};
  });
  Model model;
  REQUIRE(model.load(textured(rough, kBlend, {0, 0, 0, 1, 0.45f, 1, 0.45f, 0})) == Result::Good);
  CHECK(model.parts().size() == 1);
  CHECK(model.parts()[0].material.blend == render3d::Blend::Mix);
}

TEST_CASE("a triangle is glass if there is any on it, wherever on a texture that is") {
  // some windows in a wall, and one triangle after the other somewhere on it
  std::mt19937 random(14);
  const auto any = [&](float low, float high) {
    return std::uniform_real_distribution<float>(low, high)(random);
  };
  int glass = 0, solid = 0;
  for (const auto &[width, height] : {std::pair{64, 64}, {128, 32}, {16, 64}, {64, 8}}) {
    CAPTURE(width);
    CAPTURE(height);
    std::vector<uint8_t> there(static_cast<size_t>(width * height), 255);
    for (int i = 0; i < 5; i++) { // (they go on at the other side where one is beyond an edge)
      const int x = static_cast<int>(any(0, float(width))),
                y = static_cast<int>(any(0, float(height))), wide = std::min(6, width / 8),
                high = std::min(6, height / 8);
      for (int k = 0; k < wide * high; k++)
        there[static_cast<size_t>((y + k / wide) % height * width + (x + k % wide) % width)] = 90;
    }
    // (then it may be less than a patch at each side, which is none)
    const Bytes picture = picture_from(width, height, [&](int x, int y) {
      return Pixel{90, 60, 30, there[static_cast<size_t>(y * width + x)]};
    });
    constexpr int kCount = 1500;
    std::vector<V> points;
    std::vector<float> places;
    for (int i = 0; i < kCount; i++) {
      const float size = std::exp(any(-4, 2)), u = any(-3, 3), v = any(-3, 3);
      for (int c = 0; c < 3; c++) {
        points.push_back(V(static_cast<float>(i), c == 1 ? 1.0f : 0.0f, c == 2 ? 1.0f : 0.0f));
        places.push_back(u + any(0, size));
        places.push_back(v + any(0, size));
      }
    }
    File file;
    const int a = file.points(points), b = file.numbers(places, File::kFloat, "VEC2", 2),
              image = file.view(picture);
    Model model;
    REQUIRE(model.load(
                file.glb(one_mesh(attribute("POSITION", a) + "," + attribute("TEXCOORD_0", b),
                                  ",\"material\":0") +
                         R"(,"materials":[{"alphaMode":"BLEND","pbrMetallicRoughness":)"
                         R"({"baseColorTexture":{"index":0}}}],"textures":[{"source":0}],"images":)"
                         R"([{"mimeType":"image/png","bufferView":)" +
                         to_string(image) + "}]")) == Result::Good);
    if (model.parts().size() == 1) // (both of them are at an edge)
      continue;
    std::vector<bool> is_glass(kCount);
    for (const auto &vertex : model.parts()[1].mesh.vertices)
      is_glass[static_cast<size_t>(std::lround(vertex.position.x()))] = true;
    // which pixels are in a patch: those of a window that is not cut in two by an edge
    std::vector<bool> in_patch(there.size());
    const int wide = std::min(6, width / 8), high = std::min(6, height / 8);
    for (int y = 0; y + high <= height; y++) {
      for (int x = 0; x + wide <= width; x++) {
        bool all = true;
        for (int k = 0; k < wide * high; k++)
          all = all && there[static_cast<size_t>((y + k / wide) * width + x + k % wide)] == 90;
        for (int k = 0; all && k < wide * high; k++)
          in_patch[static_cast<size_t>((y + k / wide) * width + x + k % wide)] = true;
      }
    }
    // and which are in part and have others all round, also beyond an edge
    std::vector<bool> is_loose(there.size());
    for (int y = 0; y < height; y++) {
      for (int x = 0; x < width; x++) {
        int beside = 0;
        for (int k = 0; k < 9; k++)
          beside += there[static_cast<size_t>((y + k / 3 - 1 + height) % height * width +
                                              (x + k % 3 - 1 + width) % width)] == 90;
        const auto at = static_cast<size_t>(y * width + x);
        is_loose[at] = there[at] == 90 && beside >= 6;
      }
    }
    for (int i = 0; i < kCount; i++) {
      CAPTURE(i);
      std::array<double, 3> x, y;
      for (size_t c = 0; c < 3; c++) {
        x[c] = double(places[static_cast<size_t>(6 * i) + 2 * c]) * width;
        y[c] = double(places[static_cast<size_t>(6 * i) + 2 * c + 1]) * height;
      }
      // count the middles of pixels that are in it, and leave out those that are on its edge
      int pixels = 0, patches = 0, loose = 0, unsure = 0;
      for (int row = static_cast<int>(std::floor(std::min({y[0], y[1], y[2]})));
           row <= static_cast<int>(std::max({y[0], y[1], y[2]})) + 1; row++) {
        for (int column = static_cast<int>(std::floor(std::min({x[0], x[1], x[2]})));
             column <= static_cast<int>(std::max({x[0], x[1], x[2]})) + 1; column++) {
          double least = 1e9, most = -1e9;
          for (size_t c = 0; c < 3; c++) {
            const size_t d = (c + 1) % 3;
            const double side =
                ((x[d] - x[c]) * (row + 0.5 - y[c]) - (y[d] - y[c]) * (column + 0.5 - x[c])) /
                std::max(std::hypot(x[d] - x[c], y[d] - y[c]), 1e-9);
            least = std::min(least, side);
            most = std::max(most, side);
          }
          const size_t at = static_cast<size_t>(((row % height) + height) % height * width +
                                                ((column % width) + width) % width);
          if (least > 0.001 || most < -0.001) {
            pixels++;
            patches += in_patch[at];
            loose += is_loose[at];
          } else if ((least > -0.001 && least <= 0.001) || (most < 0.001 && most >= -0.001)) {
            unsure++;
          }
        }
      }
      if (unsure > 0 || pixels == 0)
        continue;
      const bool expected = patches > 0 || 16 * loose > pixels;
      CHECK(is_glass[static_cast<size_t>(i)] == expected);
      (expected ? glass : solid)++;
    }
  }
  CHECK(glass > 500);
  CHECK(solid > 1000);
}

TEST_CASE("there is a limit to how long glass is looked for") {
  const Bytes picture = picture_from(16, 16, [](int x, int) {
    return Pixel{90, 60, 30, x < 8 ? uint8_t(255) : uint8_t(80)};
  });
  std::vector<V> points;
  std::vector<float> places;
  const auto load = [&](const std::string &mode) {
    File file;
    const int a = file.points(points), b = file.numbers(places, File::kFloat, "VEC2", 2),
              image = file.view(picture);
    Model model;
    REQUIRE(model.load(
                file.glb(one_mesh(attribute("POSITION", a) + "," + attribute("TEXCOORD_0", b),
                                  ",\"material\":0" + mode) +
                         R"(,"materials":[{"alphaMode":"BLEND","pbrMetallicRoughness":)"
                         R"({"baseColorTexture":{"index":0}}}],"textures":[{"source":0}],"images":)"
                         R"([{"mimeType":"image/png","bufferView":)" +
                         to_string(image) + "}]")) == Result::Good);
    return model;
  };
  // A triangle that is 60000 pictures long in one row of its pixels takes no longer than others
  const auto begin = std::chrono::steady_clock::now();
  for (int i = 0; i < 1000; i++) {
    for (int c = 0; c < 3; c++) {
      points.push_back(V(static_cast<float>(i), c == 1 ? 1.0f : 0.0f, c == 2 ? 1.0f : 0.0f));
      places.insert(places.end(), {c == 1 ? 60000.0f : 0.0f, (c == 2 ? 0.51f : 0.49f) / 16});
    }
  }
  const Model long_ones = load("");
  REQUIRE(long_ones.parts().size() == 1);
  CHECK(long_ones.parts()[0].material.blend == render3d::Blend::Mix);
  CHECK(std::chrono::steady_clock::now() - begin < std::chrono::seconds(20));
  // Of a strip each triangle is nearly 2000 rows high, and all of it is solid. Where that is more
  // than is looked at it is taken for glass, and not only now and then: a file of another length
  // has another limit
  for (const int count : {100, 1500, 1511, 1522, 1533, 1544}) {
    CAPTURE(count);
    points.clear();
    places.clear();
    for (int i = 0; i < count; i++) {
      points.push_back(V(static_cast<float>(i), static_cast<float>(i % 2), 0));
      places.insert(places.end(),
                    {0.1f + 0.1f * static_cast<float>(i % 3), i % 2 == 0 ? 0.0f : 124.0f});
    }
    const Model strip = load(",\"mode\":5");
    REQUIRE(strip.parts().size() == 1);
    CHECK((strip.parts()[0].material.blend == render3d::Blend::Mix) == (count > 100));
  }
}

TEST_CASE("each pixel of a window is glass, and none beside it") {
  // a triangle for each of them, which is only on that one
  constexpr int kSize = 64;
  const auto place = [](int pixel, float beside) {
    return (static_cast<float>(pixel) + 0.5f + beside) / kSize;
  };
  for (const auto &[left, top, wide, high] : {std::array<int, 4>{20, 30, 11, 17},
                                              {0, 0, 6, 6},
                                              {58, 58, 6, 6},
                                              {3, 0, 40, 9},
                                              {0, 50, 64, 14}}) {
    CAPTURE(left);
    CAPTURE(top);
    const auto is_in = [&, left = left, top = top, wide = wide, high = high](int x, int y) {
      return x >= left && x < left + wide && y >= top && y < top + high;
    };
    for (const float shift : {0.0f, 0.5f}) { // (also where the file moves it on the texture)
      CAPTURE(shift);
      File file;
      std::vector<V> points;
      std::vector<float> places;
      for (int y = 0; y < kSize; y++) {
        for (int x = 0; x < kSize; x++) {
          for (const auto &[dx, dy] : {std::pair{-0.3f, -0.3f}, {-0.3f, 0.3f}, {0.3f, 0.3f}}) {
            points.push_back(V(static_cast<float>(x) + dx, static_cast<float>(-y) - dy, 0));
            places.insert(places.end(), {place(x, dx) - shift, place(y, dy)});
          }
        }
      }
      const int a = file.points(points), b = file.numbers(places, File::kFloat, "VEC2", 2),
                image = file.view(picture_from(kSize, kSize, [&](int x, int y) {
                  return Pixel{90, 60, 30, is_in(x, y) ? uint8_t(80) : uint8_t(255)};
                }));
      Model model;
      REQUIRE(model.load(file.glb(
                  one_mesh(attribute("POSITION", a) + "," + attribute("TEXCOORD_0", b),
                           ",\"material\":0") +
                  R"(,"materials":[{"doubleSided":true,"alphaMode":"BLEND",)"
                  R"("pbrMetallicRoughness":{"baseColorTexture":{"index":0,"extensions":)"
                  R"({"KHR_texture_transform":{"offset":[)" +
                  to_string(shift) + R"(,0]}}}}}],"textures":[{"source":0}],"images":)" +
                  R"([{"mimeType":"image/png","bufferView":)" + to_string(image) + "}]")) ==
              Result::Good);
      REQUIRE(model.parts().size() == 2);
      CHECK(model.parts()[1].mesh.triangles.size() == 3 * size_t(wide * high));
      for (const auto &part : model.parts()) {
        CHECK(part.material.two_sided);
        const bool is_glass = part.material.blend == render3d::Blend::Mix;
        int wrong = 0;
        for (size_t i = 0; i < part.mesh.triangles.size(); i += 3) {
          const V &at = part.mesh.vertices[part.mesh.triangles[i]].position;
          wrong += is_in(static_cast<int>(std::lround(at.x() + 0.3f)),
                         static_cast<int>(std::lround(-at.y() + 0.3f))) != is_glass;
        }
        CHECK(wrong == 0);
      }
    }
  }
}

TEST_CASE("textures that can be seen through in part") {
  std::mt19937 random(8);
  const auto below = [&](size_t count) { return static_cast<size_t>(random() % count); };
  const auto byte = [&] { return static_cast<uint8_t>(random()); };
  int exact = 0, halves = 0;
  for (int run = 0; run < 300; run++) {
    CAPTURE(run);
    const int width = 1 << below(8), height = 1 << below(8);
    const size_t some = std::array<size_t, 8>{2, 5, 14, 15, 16, 100, 254, 1000}[below(8)];
    const bool even = below(4) == 0;
    const auto there = static_cast<uint8_t>(20 + below(210));
    std::vector<Pixel> colors(some);
    for (auto &color : colors) {
      color = {byte(), byte(), byte(), even ? there : byte()};
      if (!even && below(5) == 0) // some are all there, or not at all
        color[3] = below(2) == 0 ? 0 : 255;
    }
    if (below(4) == 0) { // only how opaque they are differs
      for (auto &color : colors)
        std::copy_n(colors[0].begin(), 3, color.begin());
    }
    // (each is in a patch, so some of those that are there in part are as well)
    const Bytes picture = picture_from(width, height, [&](int x, int y) {
      const auto place = static_cast<size_t>(x / 4 + y / 4 * 37);
      return colors[place * 7919 % some];
    });
    const bool is_soft = even || std::any_of(colors.begin(), colors.end(), [](const Pixel &color) {
                           return color[3] >= 16 && color[3] < 240;
                         });
    const int bits = std::array<int, 3>{16, 8, 4}[below(3)];
    CAPTURE(bits);
    Model model;
    REQUIRE(model.load(textured(picture, kBlend), {.texture_bits = bits}) == Result::Good);
    const auto &material = model.parts()[0].material;
    const render3d::Texture &texture = *material.texture;
    REQUIRE(texture.is_valid());
    std::vector<Pixel> pixels; // as they are in the file
    for (int y = 0; y < height; y++) {
      for (int x = 0; x < width; x++)
        pixels.push_back(colors[static_cast<size_t>(x / 4 + y / 4 * 37) * 7919 % some]);
    }
    std::map<std::pair<int, int>, int> kinds; // (of colors as they are kept)
    for (const Pixel &pixel : pixels)
      kinds[{pixel[3] < 4 ? 0 : color_of(pixel), (pixel[3] + 4) / 8}]++;
    const auto [least, most_there] = std::minmax_element(
        pixels.begin(), pixels.end(), [](const Pixel &a, const Pixel &b) { return a[3] < b[3]; });
    const int low = (*least)[3], high = (*most_there)[3];
    if (!is_soft || (width < 4 && height < 4)) // (it may have no pixel that is there in part)
      continue;
    const auto found = opacity_of(material);
    if (high - low < 8) {
      // then it is the same for all of it, and every color stays as it is
      if (low < 16 || high >= 240)
        continue;
      CHECK(material.blend == render3d::Blend::Mix);
      CHECK(material.opacity == doctest::Approx((low + high) / 510.0).epsilon(0.001));
      CHECK(texture.palette.opacity.empty());
      CHECK(!texture.transparent.has_value());
      if (bits == 16) {
        for (size_t i = 0; i < pixels.size(); i++)
          REQUIRE(texture.texels[i] == color_of(pixels[i]));
      }
      continue;
    }
    if (material.blend == render3d::Blend::Cover) // all of its patches are all there or not at all
      continue;
    CHECK(material.opacity == 1);
    REQUIRE(texture.texels == nullptr); // (only colors of a palette can be there in part)
    const size_t most = bits == 4 ? 16 : 256;
    halves += texture.bits == 4;
    CHECK(texture.bits == (bits == 4 || kinds.size() <= 16 ? 4 : 8));
    const size_t after = (pixels.size() * texture.bits + 7) / 8 + (size_t{2} << texture.bits) +
                         texture.palette.opacity.size();
    Model plain;
    REQUIRE(plain.load(textured(picture, "}")) == Result::Good);
    CHECK(model.counts().bytes == plain.counts().bytes - 2 * pixels.size() + after);
    CHECK(texture.palette.opacity.size() <= std::min(most, kinds.size()));
    double error = 0;
    for (size_t i = 0; i < pixels.size(); i++) {
      const size_t index = texture.bits == 8 ? texture.indices[i]
                           : i % 2 == 0      ? texture.indices[i / 2] >> 4
                                             : texture.indices[i / 2] & 15;
      const uint16_t color = texture.palette.colors[index];
      const int steps = (pixels[i][3] + 4) / 8;
      if (kinds.size() <= most) { // nothing is lost
        REQUIRE(found[i] == steps);
        if (steps > 0)
          REQUIRE(color == color_of(pixels[i]));
      }
      CHECK((found[i] == 0) == (steps == 0)); // what is gone is gone, and nothing else
      error += std::abs(found[i] - steps);
    }
    exact += kinds.size() <= most;
    CHECK(error < (bits == 4 ? 5 : 1.5) * static_cast<double>(pixels.size()));
  }
  CHECK(exact > 80);
  CHECK(halves > 30);

  // what is as opaque everywhere but for less than can be seen needs no palette, and is its mean
  for (const auto &[more, is_even] : {std::pair{7, true}, {8, false}}) {
    CAPTURE(more);
    Model model;
    REQUIRE(model.load(textured(picture_from(32, 32,
                                             [&](int x, int y) {
                                               return Pixel{uint8_t(8 * x), uint8_t(8 * y), 0,
                                                            uint8_t(x < 16 ? 100 : 100 + more)};
                                             }),
                                kBlend)) == Result::Good);
    const auto &material = model.parts()[0].material;
    CHECK(material.blend == render3d::Blend::Mix);
    CHECK((material.texture->texels != nullptr) == is_even);
    CHECK(material.opacity == (is_even ? doctest::Approx(103.5 / 255) : doctest::Approx(1)));
  }
}

TEST_CASE("a model that can be seen through looks like what the file says of it") {
  // A pane before a wall: the left half is a glow of an even color that is less there toward the
  // edges, and the right one is glass with a frame
  const Bytes picture = picture_from(64, 64, [](int x, int y) {
    if (x < 32)
      return Pixel{255, 120, 0, static_cast<uint8_t>(std::max(0, 255 - 9 * std::abs(y - 32) - x))};
    const bool frame = x < 36 || x > 59 || y < 4 || y > 59;
    return frame ? Pixel{90, 60, 30, 255} : Pixel{120, 200, 230, 70};
  });
  const std::array<uint16_t, 3> walls{0x0000, 0xffff, 0x51e8};
  for (const int bits : {16, 8, 4}) {
    for (const float all : {1.0f, 0.5f}) {
      for (const uint16_t wall : walls) {
        CAPTURE(bits);
        CAPTURE(all);
        CAPTURE(wall);
        Model model;
        REQUIRE(model.load(textured(picture, ",\"baseColorFactor\":[1,1,1," + to_string(all) + "]" +
                                                 kBlend +
                                                 R"(,"extensions":{"KHR_materials_unlit":{}})"),
                           {.texture_bits = bits}) == Result::Good);
        render3d::Renderer renderer(
            {.width = 64, .height = 64, .strip_height = 64, .background = wall});
        render3d::Camera camera = render3d::Camera::looking(V(0.5f, 0.5f, 3), V(0.5f, 0.5f, 0));
        camera.field_of_view = 2 * std::atan(0.5f / 3); // (so a pixel of it is one of the picture)
        renderer.begin(camera);
        CHECK(model.draw(renderer, {}));
        std::vector<uint16_t> pixels(renderer.strip_pixels()), depths(renderer.strip_pixels());
        REQUIRE(renderer.render(0, pixels, depths));
        double off = 0;
        for (int y = 0; y < 64; y++) {
          for (int x = 0; x < 64; x++) {
            const double there = x < 32 ? std::max(0, 255 - 9 * std::abs(y - 32) - x) / 255.0
                                        : (x < 36 || x > 59 || y < 4 || y > 59 ? 1 : 70 / 255.0);
            const std::array<double, 3> is = x < 32       ? std::array<double, 3>{255, 120, 0}
                                             : there == 1 ? std::array<double, 3>{90, 60, 30}
                                                          : std::array<double, 3>{120, 200, 230};
            const uint16_t seen = pixels[static_cast<size_t>(64 * y + x)];
            const auto channels = [](uint16_t color) {
              return std::array<double, 3>{(color >> 11) * 255 / 31.0,
                                           (color >> 5 & 63) * 255 / 63.0,
                                           (color & 31) * 255 / 31.0};
            };
            for (size_t c = 0; c < 3; c++) {
              const double before = channels(wall)[c];
              const double want = before + (is[c] - before) * there * double(all);
              const double wrong = std::abs(channels(seen)[c] - want);
              off += wrong;
              // (a step of a color is 8, and one of how opaque it is up to 8 as well)
              CHECK(wrong < (bits == 4 ? 40 : 17));
            }
          }
        }
        CHECK(off / (64 * 64 * 3) < (bits == 4 ? 7 : 4));
      }
    }
  }
}

TEST_CASE("the shadow of glass is as dark as it is") {
  // glass over the left half of something that is not
  File file;
  const int all = file.points({V(-1, 0, -1), V(-1, 0, 1), V(1, 0, 1), V(1, 0, -1)}),
            half = file.points({V(-1, 1, -1), V(-1, 1, 1), V(0, 1, 1), V(0, 1, -1)}),
            left = file.points({V(-3, 1, -1), V(-3, 1, 1), V(-2, 1, 1), V(-2, 1, -1)});
  const int of = file.indices({0, 1, 2, 0, 2, 3});
  const auto piece = [&](int points, int material) {
    return "{\"attributes\":{" + attribute("POSITION", points) + "},\"indices\":" + to_string(of) +
           ",\"material\":" + to_string(material) + "}";
  };
  Model model;
  REQUIRE(model.load(file.glb("\"meshes\":[{\"primitives\":[" + piece(half, 1) + "," +
                              piece(all, 0) + "," + piece(left, 1) +
                              "]}],\"nodes\":[{\"mesh\":0}],\"materials\":[{},"
                              R"({"alphaMode":"BLEND","pbrMetallicRoughness":)"
                              R"({"baseColorFactor":[1,1,1,0.25]}}])")) == Result::Good);
  render3d::Renderer renderer(
      {.width = 160, .height = 80, .strip_height = 80, .background = 0xffff});
  const render3d::Camera camera = render3d::Camera::looking(V(-1, 9, 0), V(-1, 0, 0), V(0, 0, -1));
  renderer.begin(camera, {.direction = V(0, 1, 0)});
  const render3d::Shadow on_floor{.on = V(0, -0.5f, 0), .opacity = 0.5f};
  CHECK(model.draw_shadow(renderer, {}, on_floor));
  std::vector<uint16_t> pixels(renderer.strip_pixels()), depths(renderer.strip_pixels());
  REQUIRE(renderer.render(0, pixels, depths));
  std::map<uint16_t, int> colors;
  for (const uint16_t color : pixels)
    colors[color]++;
  // only two kinds of it: half as bright all over the one, and 1/8 less beside it
  REQUIRE(colors.size() == 3);
  const int dark = colors[render3d::rgb565(132, 130, 132)],
            faint = colors[render3d::rgb565(222, 223, 222)];
  CHECK(dark > 200);
  CHECK(faint > 100);
  CHECK(dark == doctest::Approx(2 * faint).epsilon(0.1));

  // Panes over each other: the darkest counts, whichever comes first. And that of smoke is as dark
  // as its picture is there, at the mean
  const Bytes smoke = picture_from(16, 16, [](int x, int) {
    return Pixel{200, 200, 200, static_cast<uint8_t>(x < 8 ? 40 : 88)};
  });
  const Bytes pane = picture_from(16, 16, [](int x, int) {
    return Pixel{200, 200, 200, static_cast<uint8_t>(x % 4 < 2 ? 255 : 64)};
  });
  const auto shadows_of = [&](const std::vector<std::string> &opacity) {
    File panes;
    const int points = panes.points({V(-1, 0, -1), V(-1, 0, 1), V(1, 0, 1), V(1, 0, -1)}),
              places = panes.numbers(std::vector<float>{0, 0, 0, 1, 1, 1, 1, 0}, File::kFloat,
                                     "VEC2", 2),
              corners = panes.indices({0, 1, 2, 0, 2, 3}), image = panes.view(smoke),
              other = panes.view(pane);
    std::string pieces, materials;
    for (size_t i = 0; i < opacity.size(); i++) {
      const std::string comma = i > 0 ? "," : "";
      pieces += comma + "{\"attributes\":{" + attribute("POSITION", points) + "," +
                attribute("TEXCOORD_0", places) + "},\"indices\":" + to_string(corners) +
                ",\"material\":" + to_string(static_cast<int>(i)) + "}";
      materials +=
          comma + R"({"alphaMode":"BLEND","pbrMetallicRoughness":{)" +
          (opacity[i] == "smoke"             ? R"("baseColorTexture":{"index":0})"
           : opacity[i] == "pane"            ? R"("baseColorTexture":{"index":1})"
           : opacity[i] == "many panes"      ? R"("baseColorTexture":{"index":1,"extensions":)"
                                               R"({"KHR_texture_transform":{"scale":[8,8]}}})"
           : opacity[i] == "very many panes" ? R"("baseColorTexture":{"index":1,"extensions":)"
                                               R"({"KHR_texture_transform":{"scale":[1e6,1e6]}}})"
                                             : "\"baseColorFactor\":[1,1,1," + opacity[i] + "]") +
          "}}";
    }
    Model of_panes;
    REQUIRE(of_panes.load(panes.glb(
                "\"meshes\":[{\"primitives\":[" + pieces +
                "]}],\"nodes\":[{\"mesh\":0}],\"textures\":[{\"source\":0},{\"source\":1}],"
                "\"images\":[{"
                "\"mimeType\":\"image/png\",\"bufferView\":" +
                to_string(image) + "},{\"mimeType\":\"image/png\",\"bufferView\":" +
                to_string(other) + "}],\"materials\":[" + materials + "]")) == Result::Good);
    renderer.begin(camera, {.direction = V(0, 1, 0)});
    CHECK(of_panes.draw_shadow(renderer, {}, {.on = V(0, -0.5f, 0), .opacity = 1}));
    REQUIRE(renderer.render(0, pixels, depths));
    std::map<int, int> greens; // how bright it is, and how often
    for (const uint16_t color : pixels)
      greens[color >> 5 & 63]++;
    REQUIRE(greens.size() == 2);
    return greens.begin()->first;
  };
  CHECK(shadows_of({"0.25"}) == 47);
  for (const auto &panes : std::vector<std::vector<std::string>>{
           {"0.75"}, {"0.25", "0.75"}, {"0.75", "0.25"}, {"0.25", "0.5", "0.75", "0.1"}})
    CHECK(shadows_of(panes) == 16);
  CHECK(shadows_of({"smoke"}) == 47); // (64 of 255)
  // (a half is solid, and the other one as the smoke: 24, but only some places are looked at)
  CHECK(std::abs(shadows_of({"pane"}) - 24) <= 3);
  CHECK(std::abs(shadows_of({"many panes"}) - 24) <= 3);
  CHECK(std::abs(shadows_of({"very many panes"}) - 24) <= 3); // (as if it were all of the texture)

  // a large triangle counts for more than a small one: most of this is as faint as the smoke
  File two;
  const int points = two.points({V(-1, 0, -1), V(-1, 0, 1), V(1, 0, 1), V(0.8f, 0, -1),
                                 V(0.9f, 0, -0.9f), V(1, 0, -1)}),
            places = two.numbers(
                std::vector<float>{0, 0, 0, 1, 0.45f, 1, 0.6f, 0, 0.65f, 0.05f, 0.7f, 0},
                File::kFloat, "VEC2", 2),
            image = two.view(picture_from(64, 64, [](int x, int) {
              return Pixel{200, 200, 200, x < 32 ? uint8_t(64) : uint8_t(230)};
            }));
  REQUIRE(model.load(two.glb(
              one_mesh(attribute("POSITION", points) + "," + attribute("TEXCOORD_0", places),
                       ",\"material\":0") +
              R"(,"materials":[{"alphaMode":"BLEND","pbrMetallicRoughness":)"
              R"({"baseColorTexture":{"index":0}}}],"textures":[{"source":0}],"images":)"
              R"([{"mimeType":"image/png","bufferView":)" +
              to_string(image) + "}]")) == Result::Good);
  REQUIRE(model.parts().size() == 1);
  renderer.begin(camera, {.direction = V(0, 1, 0)});
  CHECK(model.draw_shadow(renderer, {}, {.on = V(0, -0.5f, 0), .opacity = 1}));
  REQUIRE(renderer.render(0, pixels, depths));
  const int darkest = std::ranges::min(
      pixels | std::views::transform([](uint16_t color) { return color >> 5 & 63; }));
  CHECK(darkest >= 44);
  CHECK(darkest <= 48);
  CHECK(shadows_of({"smoke", "0.75"}) == 16);
}

TEST_CASE("other textures are made to be of a power of two") {
  const auto size_of = [](int width, int height, int largest) {
    std::vector<Pixel> pixels(static_cast<size_t>(width * height), Pixel{200, 100, 50, 255});
    Model model;
    REQUIRE(model.load(textured(png_of(width, height, pixels), "}"),
                       {.largest_texture = largest}) == Result::Good);
    for (const uint16_t texel : texels_of(model))
      CHECK(texel == render3d::rgb565(200, 100, 50));
    const auto *texture = model.parts()[0].material.texture;
    return std::pair{texture->width(), texture->height()};
  };
  CHECK(size_of(100, 40, 256) == std::pair{128, 32});
  CHECK(size_of(300, 1, 256) == std::pair{256, 1});
  CHECK(size_of(300, 257, 64) == std::pair{64, 64});
  CHECK(size_of(3, 5, 256) == std::pair{2, 4});
  CHECK(size_of(7, 13, 100) == std::pair{8, 16});
  CHECK(size_of(16, 16, 0) == std::pair{1, 1});
  CHECK(size_of(700, 5, 100000) == std::pair{256, 4});

  // each is the mean of what it is made of, as amounts of light: black and white are 188 together
  std::vector<Pixel> pixels;
  for (int y = 0; y < 8; y++)
    for (int x = 0; x < 8; x++)
      pixels.push_back({x < 4 ? uint8_t(100) : uint8_t(20), y < 4 ? uint8_t(200) : uint8_t(0),
                        static_cast<uint8_t>((x + y) % 2 * 255), 255});
  Model model;
  REQUIRE(model.load(textured(png_of(8, 8, pixels), "}"), {.largest_texture = 2}) == Result::Good);
  CHECK(texels_of(model) ==
        std::vector<uint16_t>{render3d::rgb565(100, 200, 188), render3d::rgb565(20, 200, 188),
                              render3d::rgb565(100, 0, 188), render3d::rgb565(20, 0, 188)});
  // and what is not there does not count
  for (size_t i = 0; i < pixels.size(); i++)
    pixels[i] = i % 2 ? Pixel{200, 0, 0, 255} : Pixel{0, 255, 255, 0};
  REQUIRE(model.load(textured(png_of(8, 8, pixels), "},\"alphaMode\":\"MASK\",\"alphaCutoff\":0.4"),
                     {.largest_texture = 1}) == Result::Good);
  CHECK(texels_of(model) == std::vector<uint16_t>{render3d::rgb565(200, 0, 0)});
  // where the sizes do not divide, a pixel counts by how much of it is in there: here 5 are 4
  const std::array<float, 5> light{0.9f, 0.1f, 0.5f, 0.3f, 0.7f};
  const auto look = [](float share) {
    return static_cast<uint8_t>(255 * (1.055f * std::pow(share, 1 / 2.4f) - 0.055f) + 0.5f);
  };
  for (const bool upright : {false, true}) {
    pixels.resize(light.size());
    std::transform(light.begin(), light.end(), pixels.begin(), [&](float share) {
      return Pixel{look(share), look(share), look(share), 255};
    });
    REQUIRE(model.load(textured(upright ? png_of(1, 5, pixels) : png_of(5, 1, pixels), "}")) ==
            Result::Good);
    const auto four = texels_of(model);
    REQUIRE(four.size() == 4);
    for (size_t i = 0; i < 4; i++) {
      const auto f = static_cast<float>(i);
      const float mean = ((1 - 0.25f * f) * light[i] + 0.25f * (f + 1) * light[i + 1]) / 1.25f;
      CHECK(std::abs((four[i] >> 5 & 63) - (look(mean) >> 2)) <= 1);
    }
  }
  // larger ones have each pixel again, or something between two
  pixels = {{255, 0, 0, 255}, {0, 255, 0, 255}, {0, 0, 255, 255}};
  REQUIRE(model.load(textured(png_of(1, 3, pixels), "}")) == Result::Good);
  CHECK(texels_of(model).size() == 2);
  pixels.assign(7, {0, 0, 0, 255});
  for (int i = 0; i < 7; i++)
    pixels[static_cast<size_t>(i)][0] = static_cast<uint8_t>(i * 40);
  REQUIRE(model.load(textured(png_of(1, 7, pixels), "}")) == Result::Good);
  const auto more = texels_of(model);
  REQUIRE(more.size() == 8);
  CHECK(std::is_sorted(more.begin(), more.end()));
  CHECK(more.front() == 0);
  CHECK(more.back() == color_of(pixels.back()));
}

TEST_CASE("a texture times a color, moved, and used twice") {
  const std::vector<Pixel> pixels(4, Pixel{188, 188, 188, 255}); // half of the light
  Model model;
  REQUIRE(model.load(textured(png_of(2, 2, pixels), ",\"baseColorFactor\":[1,0.5,0,1]}")) ==
          Result::Good);
  CHECK(texels_of(model)[0] == render3d::rgb565(188, 137, 0));
  // a file may say anything
  REQUIRE(model.load(textured(png_of(2, 2, pixels),
                              ",\"baseColorFactor\":[1e999,-1e999,1e30,1]}")) == Result::Good);
  CHECK(texels_of(model)[0] == render3d::rgb565(255, 0, 255));

  REQUIRE(model.load(textured(png_of(2, 2, pixels), "}", {0, 0, 0, 1, 1, 1, 1, 0},
                              R"(,"extensions":{"KHR_texture_transform":{"offset":[0.5,0.25],
                                 "scale":[2,3],"rotation":1.5707963}})")) == Result::Good);
  const auto &vertices = model.parts()[0].mesh.vertices;
  // (0, 1) is (0, 3) then, and a quarter turn takes that to (3, 0)
  CHECK(vertices[1].u == doctest::Approx(3.5));
  CHECK(vertices[1].v == doctest::Approx(0.25));
  CHECK(vertices[5].u == doctest::Approx(0.5)); // and the corner (1, 0) to (0, -2)
  CHECK(vertices[5].v == doctest::Approx(-1.75));

  File file;
  const int points = file.points(kTriangle);
  const int uv = file.numbers(std::vector<float>{0, 0, 1, 0, 0, 1}, File::kFloat, "VEC2", 2);
  const int image = file.view(png_of(2, 2, pixels));
  const std::string of = "{\"attributes\":{" + attribute("POSITION", points) + "," +
                         attribute("TEXCOORD_0", uv) + "},\"material\":";
  REQUIRE(
      model.load(file.glb(
          "\"meshes\":[{\"primitives\":[" + of + "0}," + of + "1}," + of +
          R"(2}]}],"nodes":[{"mesh":0},{"mesh":0}],"textures":[{"source":0}],"images":[{"bufferView":)" +
          to_string(image) +
          R"(}],"materials":[{"pbrMetallicRoughness":{"baseColorTexture":{"index":0}}},
                 {"doubleSided":true,"pbrMetallicRoughness":{"baseColorTexture":{"index":0}}},
                 {"pbrMetallicRoughness":{"baseColorFactor":[1,0,0,1],"baseColorTexture":{"index":0}}}])")) ==
      Result::Good);
  REQUIRE(model.parts().size() == 6);
  CHECK(model.counts().textures == 2); // one as it is, and one that is red
  CHECK(model.parts()[0].material.texture == model.parts()[1].material.texture);
  CHECK(model.parts()[0].material.texture == model.parts()[3].material.texture);
  CHECK(model.parts()[0].material.texture != model.parts()[2].material.texture);
}

TEST_CASE("which part of a texture, and which look of a picture") {
  File file;
  const int points = file.points(kTriangle);
  const int first = file.numbers(std::vector<float>{0, 0, 0, 0, 0, 0}, File::kFloat, "VEC2", 2);
  const int second = file.numbers(std::vector<uint16_t>{0, 0, 65535, 0, 0, 13107}, File::kUShort,
                                  "VEC2", 2, ",\"normalized\":true");
  const int image = file.view(png_of(2, 1, {{50, 50, 50, 100}, {50, 50, 50, 255}}));
  const std::string attributes = attribute("POSITION", points) + "," +
                                 attribute("TEXCOORD_0", first) + "," +
                                 attribute("TEXCOORD_1", second);
  const auto model_of = [&](const std::string &materials, const std::string &more = "") {
    const auto count = static_cast<size_t>(std::count(materials.begin(), materials.end(), '#'));
    std::string pieces, text = materials;
    for (size_t i = 0; i < count; i++) {
      pieces += (i > 0 ? ",{\"attributes\":{" : "{\"attributes\":{") + attributes +
                "},\"material\":" + to_string(i) + "}";
      text.replace(text.find('#'), 1, "\"baseColorTexture\":{\"index\":0");
    }
    Model model;
    REQUIRE(model.load(file.glb("\"meshes\":[{\"primitives\":[" + pieces +
                                "]}],\"nodes\":[{\"mesh\":0}],\"textures\":[{\"source\":0}]," +
                                "\"images\":[{\"bufferView\":" + to_string(image) +
                                "}],\"materials\":[" + text + "]" + more)) == Result::Good);
    REQUIRE(model.parts().size() == count);
    return model;
  };
  const auto u_of = [](const Model &model) { return model.parts()[0].mesh.vertices[1].u; };
  CHECK(u_of(model_of(R"({"pbrMetallicRoughness":{#}}})")) == 0);
  const Model other = model_of(R"({"pbrMetallicRoughness":{#,"texCoord":1}}})");
  CHECK(u_of(other) == 1);
  CHECK(other.parts()[0].mesh.vertices[2].v == doctest::Approx(0.2));
  // (what the extension says is what counts)
  CHECK(
      u_of(model_of(
          R"({"pbrMetallicRoughness":{#,"extensions":{"KHR_texture_transform":{"texCoord":1}}}}})",
          ",\"extensionsRequired\":[\"KHR_texture_transform\",\"KHR_materials_ior\"]")) == 1);
  // one picture is a texture for each look of it
  const Model looks = model_of(R"({"pbrMetallicRoughness":{#}}},
      {"alphaMode":"MASK","pbrMetallicRoughness":{#}}},
      {"alphaMode":"MASK","alphaCutoff":0.2,"pbrMetallicRoughness":{#}}},
      {"alphaMode":"BLEND","pbrMetallicRoughness":{#}}},
      {"alphaMode":"OPAQUE","alphaCutoff":0.7,"pbrMetallicRoughness":{#}}})");
  const auto texture = [&](size_t i) { return looks.parts()[i].material.texture; };
  CHECK(looks.counts().textures == 4);
  CHECK(!texture(0)->transparent.has_value());
  CHECK(texture(1)->texels[0] == *texture(1)->transparent);
  CHECK(!texture(2)->transparent.has_value());
  CHECK(texture(2) != texture(0));
  CHECK(texture(3) !=
        texture(1)); // (half there is the least for one, and half of it for the other)
  CHECK(looks.parts()[3].material.blend == render3d::Blend::Mix);
  CHECK(texture(4) == texture(0));
}

TEST_CASE("colors of vertices, and the numbers that they are of") {
  File file;
  const int points = file.points(kTriangle);
  const int colors =
      file.numbers(std::vector<uint16_t>{65535, 65535, 65535, 0, 65535, 0, 0, 0, 65535},
                   File::kUShort, "VEC3", 3, ",\"normalized\":true");
  const int normals = file.numbers(std::vector<int8_t>{0, 0, 127, 0, 127, 0, 0, 0, -128, 0, 0, 0},
                                   File::kByte, "VEC4", 4, ",\"normalized\":true");
  const std::string red =
      R"(,"materials":[{"pbrMetallicRoughness":{"baseColorFactor":[1,0,1,1]}}])";
  for (const bool flat : {false, true}) { // (without normals the corners are others)
    Model model;
    REQUIRE(model.load(file.glb(one_mesh(attribute("POSITION", points) + "," +
                                             attribute("COLOR_0", colors) +
                                             (flat ? "" : "," + attribute("NORMAL", normals)),
                                         ",\"material\":0") +
                                red)) == Result::Good);
    const auto &mesh = model.parts()[0].mesh;
    REQUIRE(mesh.colors.size() == 3);
    CHECK(mesh.colors[mesh.triangles[0]] == 0xf81f);
    CHECK(mesh.colors[mesh.triangles[1]] == 0);
    CHECK(mesh.colors[mesh.triangles[2]] == 0x001f);
    if (!flat) {
      CHECK(mesh.vertices[0].normal.distance(V(0, 0, 1)) < 1e-5f);
      CHECK(mesh.vertices[1].normal.distance(V(1, 0, 0)) < 1e-5f);
      CHECK(mesh.vertices[2].normal.distance(V(-1, 0, 0)) < 1e-5f);
    }
  }
}

TEST_CASE("as large as it can be") {
  // a square of n x n vertices, without normals
  const auto numbers_of = [](int n) {
    std::vector<uint32_t> triangles;
    for (int y = 1; y < n; y++) {
      for (int x = 1; x < n; x++) {
        const int d = y * n + x, c = d - 1, b = d - n, a = b - 1;
        for (const int corner : {a, b, d, a, d, c})
          triangles.push_back(static_cast<uint32_t>(corner));
      }
    }
    return triangles;
  };
  const auto square = [&](int n) {
    std::vector<V> points;
    for (int y = 0; y < n; y++) {
      for (int x = 0; x < n; x++)
        points.push_back(V(float(x), float(y), 0));
    }
    File file;
    const int at = file.points(points), of = file.numbers(numbers_of(n), File::kUInt, "SCALAR", 1);
    return file.glb(one_mesh(attribute("POSITION", at), ",\"indices\":" + to_string(of)));
  };
  Model model;
  for (const int n : {100, 120, 256}) { // the last two have more corners than there can be vertices
    REQUIRE(model.load(square(n)) == Result::Good);
    CAPTURE(n);
    const auto &mesh = model.parts()[0].mesh;
    CHECK(mesh.triangles.size() == static_cast<size_t>(6 * (n - 1) * (n - 1)));
    CHECK(mesh.vertices.size() == (n == 100 ? mesh.triangles.size() : static_cast<size_t>(n * n)));
    CHECK(std::all_of(mesh.vertices.begin(), mesh.vertices.end(),
                      [](const auto &v) { return v.normal.distance(V(0, 0, 1)) < 1e-5f; }));
  }
  // one row more than that is too much for a microcontroller, which is told, though there is
  // nothing else, but not for a computer
  File file;
  const int at = file.points(std::vector<V>(65537, V(1, 2, 3)));
  for (const Bytes &bytes :
       {file.glb(one_mesh(attribute("POSITION", at))), square(257), square(300)}) {
    const Result result = model.load(bytes);
    if (!espp::render3d::kManyVertices) {
      CHECK(result == Result::Empty);
      CHECK(model.counts().left_out == 1);
      continue;
    }
    REQUIRE(result == Result::Good);
    CHECK(model.counts().left_out == 0);
    const auto &mesh = model.parts()[0].mesh;
    CHECK(model.counts().vertices == mesh.vertices.size());
    CHECK(model.counts().triangles == mesh.triangles.size() / 3);
  }
  if (espp::render3d::kManyVertices) { // the last of them, all of it, and from the other side
    const auto expected = numbers_of(300);
    for (const float scale : {1.0f, -1.0f}) {
      Model::Config config;
      config.scale = scale;
      REQUIRE(model.load(square(300), config) == Result::Good);
      const auto &mesh = model.parts()[0].mesh;
      CHECK(mesh.vertices.size() == 90000);
      CHECK(model.counts().bytes > 90000 * sizeof(mesh.vertices[0]) + 4 * expected.size());
      REQUIRE(mesh.triangles.size() == expected.size());
      size_t wrong = 0;
      for (size_t i = 0; i < expected.size(); i += 3) {
        wrong += mesh.triangles[i] != expected[i];
        wrong += mesh.triangles[i + (scale > 0 ? 1 : 2)] != expected[i + 1];
        wrong += mesh.triangles[i + (scale > 0 ? 2 : 1)] != expected[i + 2];
      }
      CHECK(wrong == 0);
      CHECK(std::all_of(mesh.vertices.begin(), mesh.vertices.end(),
                        [&](const auto &v) { return v.normal.distance(V(0, 0, scale)) < 1e-5f; }));
    }
  }

  // it takes no more memory than it may
  const Bytes some = square(20);
  REQUIRE(model.load(some) == Result::Good);
  CHECK(model.load(some, {.most_bytes = 1000}) == Result::NoMemory);
  CHECK(model.parts().empty());
  size_t least = 1000, enough = 1000000;
  while (least + 1 < enough) {
    const size_t middle = (least + enough) / 2;
    (model.load(some, {.most_bytes = middle}) == Result::Good ? enough : least) = middle;
  }
  REQUIRE(model.load(some, {.most_bytes = enough}) == Result::Good);
  CHECK(model.counts().bytes == enough);
  const Bytes with_texture = textured(png_of(64, 64, std::vector<Pixel>(64 * 64)), "}");
  CHECK(model.load(with_texture, {.most_bytes = 9000}) == Result::Good);
  CHECK(model.load(with_texture, {.most_bytes = 8000}) == Result::NoMemory);
  // and a picture has no more pixels
  REQUIRE(model.load(with_texture, {.largest_picture = 64}) == Result::Good);
  CHECK(model.counts().textures == 1);
  REQUIRE(model.load(with_texture, {.largest_picture = 63}) == Result::Good);
  CHECK(model.counts().textures == 0);
  CHECK(model.counts().pictures_left_out == 1);
}

TEST_CASE("a scale mirrors, or is none") {
  File file;
  const int points = file.points(kTriangle);
  const Bytes data = file.glb(
      "\"meshes\":[{\"primitives\":[{\"attributes\":{" + attribute("POSITION", points) +
      "}}]}],\"nodes\":[{\"mesh\":0,\"translation\":[1,2,3]},{\"mesh\":0,\"scale\":[1,1,-1]}]");
  Model model, mirrored;
  REQUIRE(model.load(data, {.scale = 2}) == Result::Good);
  REQUIRE(mirrored.load(data, {.scale = -2}) == Result::Good);
  REQUIRE(mirrored.parts().size() == 2);
  CHECK((mirrored.center() + model.center()).magnitude() < 1e-5f);
  CHECK((mirrored.half() - model.half()).magnitude() < 1e-5f);
  for (size_t p = 0; p < 2; p++) {
    const auto &mesh = mirrored.parts()[p].mesh;
    REQUIRE(mesh.triangles.size() == 3);
    // what is outside is so still: its corners go round as its normal says
    const auto at = [&](size_t i) { return mesh.vertices[mesh.triangles[i]].position; };
    const V out = (at(1) - at(0)).cross(at(2) - at(0)).normalized();
    CHECK((out - mesh.vertices[mesh.triangles[0]].normal).magnitude() < 1e-5f);
  }
  constexpr float kNone = std::numeric_limits<float>::quiet_NaN();
  constexpr float kInfinite = std::numeric_limits<float>::infinity();
  for (const float scale : {0.0f, kNone, kInfinite, -kInfinite, 1e30f}) {
    CAPTURE(scale);
    CHECK(model.load(data, {.scale = scale}) == Result::Empty);
    CHECK(model.counts().left_out == 2);
  }
}

TEST_CASE("numbers are read the same wherever the program's user lives") {
  File file;
  const int points = file.points(kTriangle);
  const Bytes data = file.glb(
      "\"meshes\":[{\"primitives\":[{\"attributes\":{" + attribute("POSITION", points) +
      "},\"material\":0}]}],\"materials\":[{\"pbrMetallicRoughness\":{\"baseColorFactor\":"
      "[0.25,0.5,7.5e-1,1]}}],\"nodes\":[{\"mesh\":0,\"translation\":[1.25,-0.0625,33e-1]}]");
  Model model, there;
  REQUIRE(model.load(data) == Result::Good);
  const std::string before = std::setlocale(LC_NUMERIC, nullptr);
  const char *found = nullptr;
  for (const char *const name : {"de_DE.UTF-8", "de_DE.utf8", "de_DE", "fr_FR.UTF-8", "de-DE"}) {
    if (found == nullptr)
      found = std::setlocale(LC_NUMERIC, name);
  }
  if (found == nullptr || std::string_view(std::localeconv()->decimal_point) == ".") {
    std::setlocale(LC_NUMERIC, before.c_str());
    MESSAGE("this computer knows none with a comma");
    return;
  }
  const Result result = there.load(data);
  std::setlocale(LC_NUMERIC, before.c_str());
  REQUIRE(result == Result::Good);
  CHECK(there.center() == model.center());
  CHECK(there.parts()[0].material.color == model.parts()[0].material.color);
}

TEST_CASE("names and addresses with more than plain letters") {
  File file;
  const int points = file.points(kTriangle);
  const std::string mesh =
      "\"meshes\":[{\"name\":\"a\\\"b\\\\\",\"primitives\":[{\"attributes\":{" +
      attribute("POSITION", points) + "}}]}],";
  Model model;
  REQUIRE(model.load(file.glb(mesh + R"("nodes":[{"mesh":0,"name":"W\u00fcrfel"},{"mesh":0},
                                       {"mesh":0,"name":"Würfel \u2713"},
                                       {"mesh":0,"name":"\ud83d\ude80\ud83d"}])")) == Result::Good);
  REQUIRE(model.parts().size() == 4);
  CHECK(model.parts()[3].name == "\xf0\x9f\x9a\x80\xef\xbf\xbd"); // (half of a pair is none)
  CHECK(model.parts()[0].name == "W\xc3\xbcrfel");
  CHECK(model.parts()[1].name == "a\"b\\");
  CHECK(model.parts()[2].name == "W\xc3\xbcrfel \xe2\x9c\x93");
  // (a slash can be written as \/)
  std::string address = "data:application/octet-stream;base64," + base64(file.data());
  for (size_t at = 0; (at = address.find('/', at)) != std::string::npos; at += 2)
    address.insert(at, 1, '\\');
  const std::string text =
      file.json(mesh + "\"nodes\":[{\"mesh\":0}]", ",\"uri\":\"" + address + "\"");
  CHECK(model.load(Bytes(text.begin(), text.end())) == Result::Good);
}

TEST_CASE("files beside it, and data in the text") {
  // (one of its own: this test is built twice, and both may run at the same time)
  std::random_device any;
  const auto directory = std::filesystem::temp_directory_path() /
                         ("espp gltf host test " + to_string(any()) + to_string(any()));
  std::filesystem::create_directories(directory);
  const auto write = [&](const std::string &name, const Bytes &bytes) {
    std::ofstream(directory / name, std::ios::binary)
        .write(reinterpret_cast<const char *>(bytes.data()),
               static_cast<std::streamsize>(bytes.size()));
  };
  const auto write_text = [&](const std::string &name, const std::string &text) {
    write(name, Bytes(text.begin(), text.end()));
  };
  const auto path = [&](const std::string &name) { return (directory / name).string(); };
  const std::vector<Pixel> pixels{{255, 0, 0, 255}, {0, 0, 255, 255}};
  const Bytes picture = png_of(2, 1, pixels);
  File file;
  const int points = file.points(kTriangle);
  const std::string rest =
      one_mesh(attribute("POSITION", points), ",\"material\":0") +
      R"(,"materials":[{"pbrMetallicRoughness":{"baseColorTexture":{"index":0}}}],)" +
      R"("textures":[{"source":0}],"images":[{"uri":")";
  write("numbers.bin", file.data());
  write("a picture.png", picture);
  write_text("beside.gltf", file.json(rest + "a%20picture.png\"}]", ",\"uri\":\"numbers.bin\""));
  const std::string inside = ",\"uri\":\"data:application/octet-stream;base64,";
  write_text("inside.gltf", file.json(rest + "data:image/png;base64," + base64(picture) + "\"}]",
                                      inside + base64(file.data()) + "\""));
  for (const char *name : {"beside.gltf", "inside.gltf"}) {
    CAPTURE(name);
    Model model;
    REQUIRE(model.load_file(path(name)) == Result::Good);
    CHECK(texels_of(model) == std::vector<uint16_t>{0xf800, 0x001f});
    CHECK(model.counts().pictures_left_out == 0);
  }
  // from memory only what is in it is there
  const auto text_of = [&](const std::string &name) {
    std::ifstream from(directory / name, std::ios::binary);
    return Bytes(std::istreambuf_iterator<char>(from), std::istreambuf_iterator<char>());
  };
  Model model;
  CHECK(model.load(text_of("inside.gltf")) == Result::Good);
  CHECK(model.load(text_of("beside.gltf")) == Result::NoFile);
  CHECK(model.parts().empty());
  // without the picture there is still the color
  write_text("without.gltf", file.json(rest + "nothing.png\"}]", ",\"uri\":\"numbers.bin\""));
  REQUIRE(model.load_file(path("without.gltf")) == Result::Good);
  CHECK(model.parts()[0].material.texture == nullptr);
  CHECK(model.counts().pictures_left_out == 1);
  write_text("nowhere.gltf", file.json(rest + "a.png\"}]", ",\"uri\":\"nothing.bin\""));
  CHECK(model.load_file(path("nowhere.gltf")) == Result::NoFile);
  CHECK(model.load_file(path("nothing.glb")) == Result::NoFile);
  std::filesystem::remove_all(directory);
}

TEST_CASE("pictures that are not PNG go to the one who knows them") {
  const Bytes other{'o', 't', 'h', 'e', 'r'};
  Model model;
  REQUIRE(model.load(textured(other, "}")) == Result::Good);
  CHECK(model.parts()[0].material.texture == nullptr);
  CHECK(model.counts().pictures_left_out == 1);
  int rows = 0;
  const auto decode = [&](std::span<const uint8_t> bytes, const auto &size, const auto &row) {
    CHECK(Bytes(bytes.begin(), bytes.end()) == other);
    if (!size(2, 2))
      return false;
    for (int y = 0; y < rows; y++) {
      if (!row(y, Bytes(8, uint8_t(255 * (y % 2)))))
        return false;
    }
    return true;
  };
  rows = 2;
  REQUIRE(model.load(textured(other, "}"), {.decode_picture = decode}) == Result::Good);
  CHECK(texels_of(model) == std::vector<uint16_t>{0, 0, 0xffff, 0xffff});
  // one that is a PNG, but interlaced, as well
  Bytes interlaced = png_of(1, 1, {{1, 2, 3, 255}});
  interlaced[28] = 1; // (which its checksum has to say, too)
  const std::array<uint8_t, 4> sum{0x68, 0x12, 0xf4, 0x1f};
  std::copy(sum.begin(), sum.end(), interlaced.begin() + 29);
  const auto fine = [&](std::span<const uint8_t> bytes, const auto &size, const auto &row) {
    return bytes.size() == interlaced.size() && size(1, 1) && row(0, Bytes{255, 0, 0, 255});
  };
  REQUIRE(model.load(textured(interlaced, "}"), {.decode_picture = fine}) == Result::Good);
  CHECK(texels_of(model) == std::vector<uint16_t>{0xf800});
  for (const int not_right : {0, 1, 3}) {
    rows = not_right;
    REQUIRE(model.load(textured(other, "}"), {.decode_picture = decode}) == Result::Good);
    CHECK(model.parts()[0].material.texture == nullptr);
  }
}

TEST_CASE("what cannot be drawn is left out, and told") {
  File file;
  const int points = file.points(kTriangle);
  const auto counts_of = [&](const std::string &more) {
    Model model;
    const std::string good = "{\"attributes\":{" + attribute("POSITION", points) + "}";
    REQUIRE(model.load(file.glb("\"meshes\":[{\"primitives\":[" + good + "}," + good + more +
                                "}]}],\"nodes\":[{\"mesh\":0}]")) == Result::Good);
    CHECK(model.parts().size() == 1);
    return model.counts().left_out;
  };
  CHECK(counts_of(",\"mode\":1") == 1);
  CHECK(counts_of(",\"mode\":0") == 1);
  const int beyond = file.indices({0, 1, 3});
  CHECK(counts_of(",\"indices\":" + to_string(beyond)) == 1);
  // and what is only partly there, or is no number
  const int two = file.points({V(0, 0, 1), V(0, 0, 1)});
  const std::string good = "{\"attributes\":{" + attribute("POSITION", points);
  const auto left_out = [&](const std::string &attributes) {
    Model model;
    REQUIRE(model.load(file.glb("\"meshes\":[{\"primitives\":[" + good + "}},{\"attributes\":{" +
                                attributes + "}}]}],\"nodes\":[{\"mesh\":0},{\"mesh\":0}]")) ==
            Result::Good);
    return model.counts().left_out;
  };
  CHECK(left_out(attribute("POSITION", points) + "," + attribute("NORMAL", points)) == 0);
  CHECK(left_out(attribute("POSITION", points) + "," + attribute("NORMAL", two)) == 2);
  CHECK(left_out(attribute("POSITION", points) + "," + attribute("COLOR_0", two)) == 2);
  for (const float bad :
       {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(), 1e30f}) {
    const int wrong = file.points({V(0, 0, 0), V(1, bad, 0), V(0, 1, 0)});
    CHECK(left_out(attribute("POSITION", wrong)) == 2);
  }
  for (const char *wrong : {"\"translation\":[0,1e30,0]", "\"scale\":[1,1e999,1]",
                            "\"matrix\":[1e20,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]"}) {
    Model model;
    CAPTURE(wrong);
    REQUIRE(model.load(file.glb("\"meshes\":[{\"primitives\":[" + good + "}}," + good +
                                "}}]}],\"nodes\":[{\"mesh\":0,\"name\":\"a\"},{\"mesh\":0,\"name\":"
                                "\"one with a long name\"," +
                                wrong + "},{\"mesh\":0,\"name\":\"b\"}]")) == Result::Good);
    REQUIRE(model.parts().size() == 4);
    CHECK(model.parts()[0].name == "a");
    CHECK(model.parts()[3].name == "b");
    CHECK(model.counts().left_out == 2);
    CHECK(std::isfinite(model.half().magnitude()));
  }
  const int floats = file.numbers(std::vector<float>{0, 1, 2}, File::kFloat, "SCALAR", 1);
  CHECK(counts_of(",\"indices\":" + to_string(floats)) == 1);

  Model model;
  const std::string mesh = one_mesh(attribute("POSITION", points));
  CHECK(model.load(file.glb(mesh + ",\"extensionsRequired\":[\"KHR_mesh_quantization\"]")) ==
        Result::Good);
  CHECK(model.load(file.glb(mesh + ",\"extensionsRequired\":[\"KHR_draco_mesh_compression\"]")) ==
        Result::Unsupported);
  CHECK(model.load(file.glb("\"nodes\":[{}]")) == Result::Empty);
  // plain numbers that could be read packed as well
  CHECK(model.load(file.glb(one_mesh(attribute("POSITION", points),
                                     R"(,"extensions":{"KHR_draco_mesh_compression":{
                                        "bufferView":0,"attributes":{"POSITION":0}}})"))) ==
        Result::Good);
  // versions
  const auto of_version = [&](const std::string &version) {
    Bytes bytes = file.glb(mesh);
    const std::string old = "\"version\":\"2.0\"";
    std::string text(bytes.begin() + 20, bytes.end());
    text.replace(text.find(old), old.size(), version);
    const auto more = static_cast<uint32_t>(version.size() - old.size());
    text.insert(text.find("BIN") - 8, (4 - more % 4) % 4, ' ');
    const uint32_t added = more + (4 - more % 4) % 4;
    for (const size_t at : {size_t(8), size_t(12)}) {
      uint32_t size = 0;
      std::memcpy(&size, &bytes[at], 4);
      size += added;
      std::memcpy(&bytes[at], &size, 4);
    }
    bytes.resize(20);
    put_text(bytes, text);
    return model.load(bytes);
  };
  CHECK(of_version("\"version\":\"2.0\"") == Result::Good);
  CHECK(of_version("\"version\":\"2.1\"") == Result::Good);
  CHECK(of_version("\"version\":\"2.1\",\"minVersion\":\"2.0\"") == Result::Good);
  CHECK(of_version("\"version\":\"2.1\",\"minVersion\":\"2.1\"") == Result::NotGltf);
  CHECK(of_version("\"version\":\"3.0\"") == Result::NotGltf);
  CHECK(model.load({}) == Result::Damaged);
  CHECK(model.load(Bytes(100, 7)) == Result::NotGltf);
}

namespace {
/// `count` nodes with a mesh of so many pieces, each a little further to the right.
std::string many_nodes(int count, const std::string &pieces, const std::string &more = "",
                       bool in_scene = false) {
  std::string nodes, all;
  for (int i = 0; i < count; i++) {
    const std::string comma = i > 0 ? "," : "";
    nodes += comma + "{\"mesh\":0,\"translation\":[" + to_string(i) + ",0,0]" + more + "}";
    all += comma + to_string(i);
  }
  return "\"nodes\":[" + nodes + "],\"meshes\":[{\"name\":\"many\",\"primitives\":[" + pieces +
         "]}]" + (in_scene ? ",\"scenes\":[{\"nodes\":[" + all + "]}]" : "");
}
/// How long it takes to read a file, when nothing else gets in its way.
double seconds_of(const Bytes &file, size_t parts) {
  double least = std::numeric_limits<double>::max();
  for (int i = 0; i < 5; i++) {
    Model model;
    const auto begin = std::chrono::steady_clock::now();
    REQUIRE(model.load(file) == Result::Good);
    const std::chrono::duration<double> took = std::chrono::steady_clock::now() - begin;
    REQUIRE(model.parts().size() == parts);
    least = std::min(least, took.count());
  }
  return least;
}
} // namespace

TEST_CASE("a mesh at many nodes") {
  File file;
  const int at = file.points(kTriangle);
  const std::string piece = "{" + ("\"attributes\":{" + attribute("POSITION", at)) + "}";
  Model model;
  // pieces that are not drawn are told at each node, and those beside them are drawn
  for (const bool in_scene : {false, true}) {
    const std::string pieces =
        piece + ",\"mode\":1}," + piece + "}," + piece + ",\"mode\":0}," + piece + ",\"mode\":5}";
    REQUIRE(model.load(file.glb(many_nodes(3000, pieces, "", in_scene))) == Result::Good);
    CHECK(model.counts().left_out == 6000);
    REQUIRE(model.parts().size() == 6000);
    size_t wrong = 0;
    for (size_t i = 0; i < 6000; i++) {
      const auto &part = model.parts()[i];
      const float x = part.mesh.vertices[0].position.x();
      wrong += part.name != "many" || std::abs(x - static_cast<float>(i / 2)) > 1e-3f;
    }
    CHECK(wrong == 0);
  }
  // what has nothing to draw takes no memory for its name, and none of the time of the others
  const std::string rest = many_nodes(1, piece + "}");
  REQUIRE(model.load(file.glb(rest)) == Result::Good);
  const size_t bytes = model.counts().bytes;
  const std::string unseen = ",\"name\":\"" + std::string(1000, 'n') + "\"";
  std::string with = rest;
  with.insert(with.find(']', with.find("\"translation\"")) + 2, ",{\"mesh\":1" + unseen + "}");
  with.insert(with.size() - 1, ",{\"primitives\":[" + piece + ",\"mode\":0}]}");
  REQUIRE(model.load(file.glb(with)) == Result::Good);
  CHECK(model.counts().left_out == 1);
  CHECK(model.counts().bytes == bytes);
}

TEST_CASE("each node has the pieces of its mesh") {
  File file;
  std::array<std::string, 5> pieces;
  for (size_t i = 0; i < pieces.size(); i++) {
    const float size = static_cast<float>(i + 1);
    const int at = file.points({V(0, 0, 0), V(size, 0, 0), V(0, 1, 0)});
    pieces[i] = "{\"attributes\":{" + attribute("POSITION", at) + "}";
  }
  // of the second mesh one is not seen, which is not the same as left out, and one is of lines
  const std::string text = "\"meshes\":[{\"primitives\":[" + pieces[0] + "}," + pieces[1] +
                           "}]},{\"primitives\":[" + pieces[2] + ",\"material\":0}," + pieces[2] +
                           ",\"mode\":1}," + pieces[3] + "}]},{\"primitives\":[" + pieces[4] +
                           "}]}],\"nodes\":[{\"mesh\":2},{\"mesh\":1}," +
                           "{\"mesh\":0},{\"mesh\":1}],\"materials\":[{\"alphaMode\":\"MASK\"," +
                           "\"pbrMetallicRoughness\":{\"baseColorFactor\":[1,1,1,0.1]}}]";
  Model model;
  REQUIRE(model.load(file.glb(text)) == Result::Good);
  CHECK(model.counts().left_out == 2);
  const std::array<float, 5> sizes{5, 4, 1, 2, 4};
  REQUIRE(model.parts().size() == sizes.size());
  for (size_t i = 0; i < sizes.size(); i++)
    CHECK(model.parts()[i].mesh.vertices[1].position.x() == sizes[i]);
}

TEST_CASE("how much is looked at does not depend on what a file says of itself") {
  File file;
  std::vector<uint8_t> corners(100000, 0);
  corners[1] = 1;
  corners[2] = 2;
  const std::string piece =
      "{\"attributes\":{" + attribute("POSITION", file.points(kTriangle)) +
      "},\"indices\":" + to_string(file.numbers(corners, File::kUByte, "SCALAR", 1)) + "}";
  std::string pieces = piece;
  for (int i = 0; i < 2000; i++)
    pieces += "," + piece;
  const std::string rest = many_nodes(1, pieces);
  Model model;
  REQUIRE(model.load(file.glb(rest)) == Result::Good);
  const size_t left_out = model.counts().left_out;
  CHECK(left_out > 1000);
  // another buffer that is not there, and says that it is very large
  std::string text = file.json(rest);
  text.insert(text.find("}],\"bufferViews\"") + 1, ",{\"byteLength\":4000000000}");
  Bytes data = file.data();
  text.resize((text.size() + 3) / 4 * 4, ' ');
  data.resize((data.size() + 3) / 4 * 4);
  Bytes glb;
  put_text(glb, "glTF");
  put_u32(glb, 2);
  put_u32(glb, static_cast<uint32_t>(12 + 8 + text.size() + 8 + data.size()));
  put_u32(glb, static_cast<uint32_t>(text.size()));
  put_text(glb, "JSON" + text);
  put_u32(glb, static_cast<uint32_t>(data.size()));
  put_text(glb, std::string("BIN\0", 4));
  glb.insert(glb.end(), data.begin(), data.end());
  REQUIRE(model.load(glb) == Result::Good);
  CHECK(model.counts().left_out <= left_out);
  CHECK(model.counts().left_out + 10 > left_out);
}

TEST_CASE("corners that make no triangle change nothing, wherever the mesh is") {
  std::mt19937 random(11);
  const auto number = [&](int below) { return static_cast<uint16_t>(random() % below); };
  const auto some = [&]() { return static_cast<float>(number(100)) * 0.01f; };
  for (const bool normals : {false, true}) {
    for (const int mode : {4, 5, 6}) {
      std::vector<V> points, outs;
      for (int i = 0; i < 40; i++) {
        points.push_back(V(some(), some(), some()));
        outs.push_back(V(some() + 0.1f, some(), some()));
      }
      // corners of which most are there many times, and the triangles that they make, as a list
      std::vector<uint16_t> with, list;
      while (with.size() < 1200)
        with.insert(with.end(), with.size() % 46 < 6 ? size_t(1) : size_t(40), number(40));
      for (size_t i = 0; i + 2 < with.size(); i += mode == 4 ? 3 : 1) {
        const bool turned = mode == 5 && i % 2 == 1;
        const uint16_t a = with[mode == 6 ? 0
                                : turned  ? i + 1
                                          : i],
                       b = with[turned ? i : i + 1], c = with[i + 2];
        if (a != b && b != c && c != a)
          list.insert(list.end(), {a, b, c});
      }
      REQUIRE(list.size() > 60);
      REQUIRE(list.size() < with.size() / 2);
      const auto model_of = [&](const std::vector<uint16_t> &corners, int as) {
        File file;
        std::string attributes = attribute("POSITION", file.points(points));
        if (normals)
          attributes += "," + attribute("NORMAL", file.points(outs));
        const std::string piece = "{\"attributes\":{" + attributes +
                                  "},\"indices\":" + to_string(file.indices(corners)) +
                                  ",\"mode\":" + to_string(as) + "}";
        std::string text = many_nodes(6, piece);
        // some of them are mirrored, also the first
        for (const char *const node : {"[0,", "[2,", "[5,"})
          text.insert(text.find(node) - 14, "\"scale\":[-1,2,1],");
        Model model;
        REQUIRE(model.load(file.glb(text)) == Result::Good);
        return model;
      };
      CAPTURE(normals);
      CAPTURE(mode);
      const Model is = model_of(with, mode), should_be = model_of(list, 4);
      REQUIRE(is.parts().size() == 6);
      CHECK(is.counts().bytes == should_be.counts().bytes);
      for (size_t p = 0; p < 6; p++) {
        const auto &a = is.parts()[p].mesh, &b = should_be.parts()[p].mesh;
        REQUIRE(a.triangles.size() == list.size());
        REQUIRE(a.triangles.size() == b.triangles.size());
        REQUIRE(a.vertices.size() == b.vertices.size());
        size_t wrong = 0;
        for (size_t i = 0; i < a.triangles.size(); i++) {
          const auto &one = a.vertices[a.triangles[i]], &other = b.vertices[b.triangles[i]];
          wrong += one.position != other.position || one.normal != other.normal;
        }
        CHECK(wrong == 0);
      }
    }
  }
}

TEST_CASE("what is of no use is not gone through again and again") {
  // a mesh with it at many nodes takes about as long as it takes once, and the nodes without it:
  // 50 to 500 times as long if each node went through it
  const auto is_quick = [](int count, const auto &file_with) {
    const double with = seconds_of(file_with(count, true), static_cast<size_t>(count)),
                 once = seconds_of(file_with(1, true), 1),
                 without = seconds_of(file_with(count, false), static_cast<size_t>(count));
    CAPTURE(with);
    CAPTURE(once);
    CAPTURE(without);
    CHECK(with < 30 * (once + without));
  };
  for (const int mode : {4, 5, 6}) {
    is_quick(1000, [&](int count, bool with) {
      File file;
      std::vector<uint8_t> corners(with ? 300000 : 3, 0);
      corners[1] = 1;
      corners[2] = 2;
      const std::string position = attribute("POSITION", file.points(kTriangle));
      return file.glb(many_nodes(
          count, "{\"attributes\":{" + position + "},\"mode\":" + to_string(mode) +
                     ",\"indices\":" + to_string(file.numbers(corners, File::kUByte, "SCALAR", 1)) +
                     "}"));
    });
  }
  is_quick(4000, [&](int count, bool with) {
    File file;
    std::string attributes;
    for (int i = 0; with && i < 60000; i++)
      attributes += "\"_\":0,";
    attributes += attribute("POSITION", file.points(kTriangle));
    return file.glb(many_nodes(count, "{\"attributes\":{" + attributes + "}}"));
  });
}

TEST_CASE("lists in lists are read as fast as lists beside each other") {
  File file;
  const std::string text =
      many_nodes(1, "{\"attributes\":{" + attribute("POSITION", file.points(kTriangle)) + "}}") +
      ",\"extras\":";
  const size_t count = 50000;
  std::string beside;
  for (size_t i = 0; i < count; i++)
    beside += "[],";
  const std::string opening(count, '['), closing(count, ']');
  const double inside_took = seconds_of(file.glb(text + opening + closing), 1),
               beside_took = seconds_of(file.glb(text + "[" + beside + "0]"), 1);
  CAPTURE(inside_took);
  CAPTURE(beside_took);
  // (thousands of times as long if closing a list goes through all that are closed in it)
  CHECK(inside_took < 100 * beside_took);
  // a colon with no name before it, which made it slow as well, is an error
  Model model;
  for (const char *wrong : {"[[[0]:]:]", "[0]:0", "{\"a\":[0]:0}", "{}:0", "{:0}", "[:0]"}) {
    CAPTURE(wrong);
    CHECK(model.load(file.glb(text + wrong)) == Result::NotGltf);
  }
}

namespace {
/// Reads any picture as one of two pixels each way, if it can, and counts how often.
struct Reader {
  int calls{0};
  bool can{false};
  bool operator()(std::span<const uint8_t>, const std::function<bool(int, int)> &size,
                  const espp::gltf::RowFunction &row) {
    calls++;
    const Bytes pixels(2 * 4, 100);
    return can && size(2, 2) && row(0, pixels) && row(1, pixels);
  }
};
} // namespace

TEST_CASE("a picture is not read again and again") {
  // so many materials with the same picture, each with another color
  const auto file_with = [](int count, const Bytes &picture) {
    File file;
    const std::string piece = "{\"attributes\":{" + attribute("POSITION", file.points(kTriangle));
    std::string pieces, materials;
    for (int i = 0; i < count; i++) {
      const std::string comma = i > 0 ? "," : "";
      pieces += comma + piece + "},\"material\":" + to_string(i) + "}";
      materials += comma +
                   "{\"pbrMetallicRoughness\":{\"baseColorTexture\":{\"index\":0},"
                   "\"baseColorFactor\":[" +
                   to_string(static_cast<float>(i) / static_cast<float>(count)) + ",1,1,1]}}";
    }
    return file.glb(many_nodes(1, pieces) + ",\"materials\":[" + materials +
                    "],\"textures\":[{\"source\":0}],\"images\":[{\"mimeType\":\"image/png\"," +
                    "\"bufferView\":" + to_string(file.view(picture)) + "}]");
  };
  Model model;
  Reader reader;
  // one that cannot be read is told once, and not tried again
  REQUIRE(model.load(file_with(50, Bytes(1000, 1)), {.decode_picture = std::ref(reader)}) ==
          Result::Good);
  CHECK(reader.calls == 1);
  CHECK(model.counts().pictures_left_out == 1);
  CHECK(model.counts().textures == 0);
  CHECK(model.parts().size() == 50);
  // one that can is made for each of the colors
  reader = {.can = true};
  REQUIRE(model.load(file_with(50, Bytes(1000, 1)), {.decode_picture = std::ref(reader)}) ==
          Result::Good);
  CHECK(reader.calls == 50);
  CHECK(model.counts().pictures_left_out == 0);
  CHECK(model.counts().textures == 50);
  // but not for all of them if it has very much that is no pixel
  reader = {.can = true};
  REQUIRE(model.load(file_with(1000, Bytes(300000, 1)), {.decode_picture = std::ref(reader)}) ==
          Result::Good);
  CHECK(reader.calls > 10);
  CHECK(reader.calls < 50);
  CHECK(model.counts().textures == static_cast<size_t>(reader.calls));
  CHECK(model.counts().pictures_left_out == 1);
  CHECK(model.parts().size() == 1000);
  // what are pixels does not count for that, however often
  const std::vector<Pixel> pixels(160 * 160, Pixel{200, 100, 50, 255});
  REQUIRE(model.load(file_with(300, png_of(160, 160, pixels)), {.largest_texture = 4}) ==
          Result::Good);
  CHECK(model.counts().textures == 300);
  CHECK(model.counts().pictures_left_out == 0);
}

TEST_CASE("files that contradict themselves") {
  File file;
  const int points = file.points(kTriangle);
  Model model;
  // more numbers than there are, so many that it does not fit into 32 bits, or none at all
  for (const char *what :
       {"\"bufferView\":0,\"count\":4", "\"bufferView\":0,\"count\":4294967295",
        "\"bufferView\":0,\"count\":357913943", "\"bufferView\":0,\"count\":3,\"byteOffset\":4",
        "\"bufferView\":0,\"count\":3,\"byteOffset\":4294967292", "\"bufferView\":0,\"count\":0",
        "\"bufferView\":0,\"count\":-1", "\"count\":3", "\"count\":2000000000",
        "\"bufferView\":0,\"count\":562949953421313"}) {
    CAPTURE(what);
    const int wrong =
        file.accessor(std::string(what) + ",\"componentType\":5126,\"type\":\"VEC3\"");
    CHECK(model.load(file.glb(one_mesh(attribute("POSITION", wrong)))) != Result::Good);
    CHECK(model.parts().empty());
  }
  // nodes that are in themselves
  const std::string mesh =
      "\"meshes\":[{\"primitives\":[{\"attributes\":{" + attribute("POSITION", points) + "}}]}],";
  CHECK(model.load(file.glb(mesh + R"("nodes":[{"mesh":0,"children":[1]},{"children":[0]}])")) ==
        Result::Damaged);
  CHECK(model.load(file.glb(mesh + R"("nodes":[{"mesh":0,"children":[0]}])")) == Result::Damaged);
  // and ones that are in each other a few times, or more often than anything of use
  for (const int deep : {200, 300}) {
    std::string nodes = "{\"mesh\":0}";
    for (int i = 0; i < deep; i++)
      nodes += ",{\"translation\":[1,0,0],\"children\":[" + to_string(i) + "]}";
    CHECK(model.load(file.glb(mesh + "\"nodes\":[" + nodes + "]")) ==
          (deep == 200 ? Result::Good : Result::Damaged));
  }
}

TEST_CASE("damaged files do no harm") {
  // (the sanitizers look at this)
  std::vector<Pixel> pixels(12 * 9);
  for (size_t i = 0; i < pixels.size(); i++)
    pixels[i].fill(static_cast<uint8_t>(i * 37));
  const std::vector<Bytes> files{
      file_of(render3d::make_box(V(1, 1, 1))),
      textured(png_of(12, 9, pixels), "},\"alphaMode\":\"MASK\"", {0, 0, 0, 1, 1, 1, 1, 0},
               ",\"extensions\":{\"KHR_texture_transform\":{\"scale\":[2,3]}}"),
      // (half of it is glass, so that it becomes two parts)
      textured(picture_from(16, 16,
                            [](int x, int y) {
                              return Pixel{uint8_t(9 * x), uint8_t(9 * y), 0,
                                           x + y < 15 ? uint8_t(255) : uint8_t(90)};
                            }),
               kBlend, {0, 0, 0, 1, 1, 1, 1, 0})};
  std::mt19937 random(1);
  int good = 0, bad = 0;
  for (const auto &file : files) {
    const size_t text = 20 + (file[12] | static_cast<size_t>(file[13]) << 8);
    for (int n = 0; n < 6000; n++) {
      auto damaged = file;
      switch (n % 6) {
      case 0:
        damaged.resize(random() % file.size());
        break;
      case 1: // anything, anywhere
        for (int i = 0; i < 3; i++)
          damaged[random() % file.size()] = static_cast<uint8_t>(random());
        break;
      case 2: // in the text
        damaged[20 + random() % (text - 20)] = static_cast<uint8_t>(32 + random() % 95);
        break;
      default: // another digit there, which is where it goes wrong the most
        for (int i = 0; i < 400; i++) {
          uint8_t &c = damaged[20 + random() % (text - 20)];
          if (c >= '0' && c <= '9') {
            c = static_cast<uint8_t>('0' + random() % 10);
            if (random() % 2)
              break;
          }
        }
      }
      Model model;
      const auto result = model.load(damaged, {.texture_bits = n % 3 == 0 ? 16 : 4});
      (result == Result::Good ? good : bad)++;
      CHECK((result == Result::Good) != model.parts().empty());
      for (const auto &part : model.parts()) {
        CHECK(part.mesh.triangles.size() % 3 == 0);
        for (const auto i : part.mesh.triangles)
          REQUIRE(i < part.mesh.vertices.size());
      }
      if (n % 40 == 0 && result == Result::Good)
        picture_of([&](auto &renderer) { model.draw(renderer, {}); });
    }
  }
  CHECK(good > 1000);
  CHECK(bad > 3000);
}
