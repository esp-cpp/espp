// Host tests of the glTF loader. The files are made here, so what has to come out is known. The
// last tests give it files that are damaged, for the sanitizers.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <numbers>
#include <random>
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
/// A PNG that is not packed. Its checksums of the pieces are not looked at.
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
    put_text(file, name);
    file.insert(file.end(), data.begin(), data.end());
    big(file, 0);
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
  CHECK(material_of(R"("alphaMode":"BLEND","pbrMetallicRoughness":{"baseColorFactor":[1,1,1,0.6]})")
            .color == 0xffff);
  // what is hardly there is not
  Model model;
  CHECK(
      model.load(file.glb(
          one_mesh(attribute("POSITION", points), ",\"material\":0") +
          R"(,"materials":[{"alphaMode":"BLEND","pbrMetallicRoughness":{"baseColorFactor":[1,1,1,0.3]}}])")) ==
      Result::Empty);
  CHECK(model.parts().empty());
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
  CHECK(model.counts().bytes ==
        4 * sizeof(render3d::Vertex) + 6 * 2 + 32 * 2 + 2 * sizeof(render3d::Vertex));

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
  CHECK(holes(",\"baseColorFactor\":[1,1,1,0.5]},\"alphaMode\":\"BLEND\"") == 2);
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

  // each is the mean of what it is made of
  std::vector<Pixel> pixels;
  for (int y = 0; y < 8; y++)
    for (int x = 0; x < 8; x++)
      pixels.push_back({static_cast<uint8_t>(x * 32), static_cast<uint8_t>(y * 32),
                        static_cast<uint8_t>((x + y) % 2 * 255), 255});
  Model model;
  REQUIRE(model.load(textured(png_of(8, 8, pixels), "}"), {.largest_texture = 2}) == Result::Good);
  CHECK(texels_of(model) ==
        std::vector<uint16_t>{render3d::rgb565(48, 48, 128), render3d::rgb565(176, 48, 128),
                              render3d::rgb565(48, 176, 128), render3d::rgb565(176, 176, 128)});
  // and what is not there does not count
  for (size_t i = 0; i < pixels.size(); i++)
    pixels[i] = i % 2 ? Pixel{200, 0, 0, 255} : Pixel{0, 255, 255, 0};
  REQUIRE(model.load(textured(png_of(8, 8, pixels), "},\"alphaMode\":\"MASK\",\"alphaCutoff\":0.4"),
                     {.largest_texture = 1}) == Result::Good);
  CHECK(texels_of(model) == std::vector<uint16_t>{render3d::rgb565(200, 0, 0)});
  // larger ones have each pixel again
  pixels = {{255, 0, 0, 255}, {0, 255, 0, 255}, {0, 0, 255, 255}};
  REQUIRE(model.load(textured(png_of(1, 3, pixels), "}")) == Result::Good);
  CHECK(texels_of(model).size() == 2);
  pixels.assign(7, {0, 0, 0, 255});
  for (int i = 0; i < 7; i++)
    pixels[static_cast<size_t>(i)][0] = static_cast<uint8_t>(i * 8);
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

TEST_CASE("files beside it, and data in the text") {
  const auto directory = std::filesystem::temp_directory_path() / "espp gltf host test";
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
  const int floats = file.numbers(std::vector<float>{0, 1, 2}, File::kFloat, "SCALAR", 1);
  CHECK(counts_of(",\"indices\":" + to_string(floats)) == 1);

  Model model;
  const std::string mesh = one_mesh(attribute("POSITION", points));
  CHECK(model.load(file.glb(mesh + ",\"extensionsRequired\":[\"KHR_mesh_quantization\"]")) ==
        Result::Good);
  CHECK(model.load(file.glb(mesh + ",\"extensionsRequired\":[\"KHR_draco_mesh_compression\"]")) ==
        Result::Unsupported);
  CHECK(model.load(file.glb("\"nodes\":[{}]")) == Result::Empty);
  CHECK(model.load({}) == Result::Damaged);
  CHECK(model.load(Bytes(100, 7)) == Result::NotGltf);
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
        "\"bufferView\":0,\"count\":-1", "\"count\":3", "\"count\":2000000000"}) {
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
}

TEST_CASE("damaged files do no harm") {
  // (the sanitizers look at this)
  std::vector<Pixel> pixels(12 * 9);
  for (size_t i = 0; i < pixels.size(); i++)
    pixels[i].fill(static_cast<uint8_t>(i * 37));
  const std::vector<Bytes> files{
      file_of(render3d::make_box(V(1, 1, 1))),
      textured(png_of(12, 9, pixels), "},\"alphaMode\":\"MASK\"", {0, 0, 0, 1, 1, 1, 1, 0},
               ",\"extensions\":{\"KHR_texture_transform\":{\"scale\":[2,3]}}")};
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
      const auto result = model.load(damaged);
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
