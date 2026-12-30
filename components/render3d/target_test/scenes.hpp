#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

#include "render3d.hpp"

/// What came out of drawing a scene.
struct Drawn {
  std::vector<uint16_t> pixels, depths;
  size_t triangles{0};
};

/// A scene by its number, with the renderer that is made only of C++.
Drawn draw_in_cpp(uint32_t scene);

namespace {
/// A scene by its number: a few things with any sort of texture, color, light and place, some of
/// them only partly in view, on a picture of any size. Some throw shadows, some are sprites, and
/// some scenes are in fog. (espp::render3d is not the same in each of
/// the files that include this.)
Drawn draw_scene(uint32_t scene) {
  using namespace espp::render3d;
  using espp::Vector3f;
  uint32_t seed = scene;
  const auto bits = [&] {
    seed = seed * 1664525U + 1013904223U;
    return seed >> 8;
  };
  const auto number = [&](float low, float high) {
    return low + (high - low) * static_cast<float>(bits()) / 16777216.0f;
  };
  const auto one_of = [&](uint32_t count) { return static_cast<int>(bits() % count); };
  const auto color = [&] { return static_cast<uint16_t>(bits()); };
  const auto vector = [&](float most) {
    const float x = number(-most, most), y = number(-most, most);
    return Vector3f(x, y, number(-most, most));
  };
  constexpr int kLog2 = 13; // (there is hardly room for more than that twice)
  constexpr size_t kTexels = size_t(1) << kLog2;
  static const std::vector<uint16_t> texels = [] {
    std::vector<uint16_t> any(kTexels);
    std::generate(any.begin(), any.end(), [next = 1U]() mutable {
      next = next * 1664525U + 1013904223U;
      return static_cast<uint16_t>(next >> 12);
    });
    return any;
  }();

  const Renderer::Config config{.width = 1 + one_of(96),
                                .height = 64,
                                .strip_height = 1 + one_of(64),
                                .max_vertices = 600,
                                .max_triangles = 400,
                                .max_meshes = 8,
                                .background = color(),
                                .swap_bytes = one_of(2) == 0};
  Renderer renderer(config);
  Camera camera;
  camera.nearest = std::exp(number(-4, 1));
  camera.furthest = camera.nearest * std::exp(number(3, 9));
  camera.field_of_view = number(0.3f, 2.4f);
  const Vector3f direction = vector(1);
  Light light{.direction = direction, .ambient = number(0, 1)};
  std::vector<Lamp> lamps;
  if (one_of(2) == 0) { // light of any color, and lamps
    light.color = color();
    light.ambient_color = color();
    for (int count = one_of(6); count > 0; count--)
      lamps.push_back({.position = vector(camera.nearest * 20),
                       .reach = camera.nearest * number(5, 60),
                       .color = color(),
                       .brightness = number(0.2f, 3)});
  }
  std::optional<Fog> fog;
  if (one_of(3) == 0) {
    fog =
        Fog{.color = color(), .from = camera.nearest * number(0, 5), .background = one_of(2) == 0};
    fog->to = fog->from + camera.nearest * number(1, 50);
  }
  renderer.begin(camera, light, lamps, fog);
  for (int things = 1 + one_of(4); things > 0; things--) {
    const float ahead = camera.nearest * std::exp(number(0.2f, 4));
    const float size = ahead * number(0.1f, 2.5f), repeats = std::exp(number(-3, 4));
    std::vector<Vertex> vertices(size_t(3) * (1 + one_of(12)));
    std::vector<uint16_t> colors, indices;
    for (auto &vertex : vertices) {
      vertex.position = vector(size) + Vector3f(0, 0, ahead);
      vertex.normal = vector(1).normalized();
      vertex.u = number(-repeats, repeats);
      vertex.v = number(-repeats, repeats);
      colors.push_back(color());
      indices.push_back(static_cast<uint16_t>(indices.size()));
    }
    Mesh mesh = Mesh::of(vertices, indices);
    const int kind = one_of(10);
    if (kind == 9)
      mesh.colors = colors;
    const int width = one_of(9), height = std::min(one_of(9), kLog2 - width);
    Texture texture{texels.data(), static_cast<uint8_t>(width), static_cast<uint8_t>(height)};
    if (kind == 3)
      texture.transparent = texels[one_of(256)];
    static constexpr std::array<uint8_t, 5> opacity{0, 255, 127, 128, 0};
    if (kind >= 4 && kind < 8) // indices of 8 bits or of 4, at any address, some with holes
      texture = {.log2_width = texture.log2_width,
                 .log2_height = texture.log2_height,
                 .indices = reinterpret_cast<const uint8_t *>(texels.data()) + one_of(4),
                 .bits = static_cast<uint8_t>(kind % 2 == 0 ? 8 : 4),
                 .palette = {.colors = texels}};
    if (kind == 6 || kind == 7)
      texture.palette.opacity = opacity;
    const Material material{.texture = kind < 8 ? &texture : nullptr,
                            .color = color(),
                            .lit = one_of(2) == 0,
                            .two_sided = one_of(4) > 0,
                            .blend = static_cast<Blend>(std::max(one_of(6) - 3, 0)),
                            .opacity = number(0, 1)};
    const int which = one_of(4);
    if (which > 0)
      renderer.draw(mesh, {}, material);
    if (which == 1) {
      const Vector3f on = vector(ahead);
      renderer.draw_shadow(mesh, {},
                           {.on = on,
                            .normal = direction + vector(1),
                            .opacity = number(0, 1),
                            .color = one_of(2) == 0 ? uint16_t(0) : color(),
                            .two_sided = one_of(4) > 0});
    } else if (which == 0) {
      std::vector<Sprite> sprites(size_t(1) + one_of(12));
      for (auto &sprite : sprites) {
        sprite.position = vector(ahead) + Vector3f(0, 0, ahead);
        sprite.width = ahead * number(0.01f, 1);
        sprite.height = ahead * number(0.01f, 1);
        sprite.turn = one_of(2) == 0 ? 0 : number(-3, 3);
        if (one_of(3) == 0)
          sprite.along = vector(1);
        sprite.color = color();
        sprite.opacity = number(0, 1.5f);
        sprite.part = {
            .u = number(0, 1), .v = number(0, 1), .width = number(-1, 1), .height = number(-1, 1)};
      }
      renderer.draw_sprites(sprites, material);
    }
  }

  // the pixels begin at any even address, and there is one more on both sides
  const size_t before = 1 + one_of(8);
  constexpr uint16_t kUntouched = 0x5a3c;
  Drawn drawn;
  for (size_t strip = 0; strip < renderer.strips(); strip++) {
    const size_t count = static_cast<size_t>(renderer.lines(strip) * config.width);
    std::vector<uint16_t> pixels(before + count + 1, kUntouched), depths(count + 2, kUntouched);
    renderer.render(strip, {pixels.data() + before, count}, {depths.data() + 1, count});
    drawn.pixels.insert(drawn.pixels.end(), pixels.begin(), pixels.end());
    drawn.depths.insert(drawn.depths.end(), depths.begin(), depths.end());
  }
  drawn.triangles = renderer.counts().triangles_drawn;
  return drawn;
}
} // namespace
