// The loops over the pixels are written in assembly for an ESP32 and an ESP32-S3, and in C++ for
// everything else, which is what the host tests see. Both have to make the same pictures.
//
// An ESP32-S3 also turns the bytes of the pixels round with its vector instructions, which an ESP32
// in QEMU does not have. So run this on a board with one after a change there:
//   idf.py -C test/target -B <build> -DSDKCONFIG=<build>/sdkconfig -DIDF_TARGET=esp32s3
//     -DESPP_TARGET_TESTS=render3d flash monitor
#include <doctest/doctest.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "scenes.hpp"

namespace {
size_t differences(const std::vector<uint16_t> &a, const std::vector<uint16_t> &b) {
  size_t count = 0;
  for (size_t i = 0; i < a.size(); i++)
    count += a[i] != b[i] ? 1 : 0;
  return count;
}
} // namespace

TEST_CASE("the assembly makes the same pictures as the C++") {
  size_t pixels = 0, triangles = 0;
  for (uint32_t scene = 0; scene < 1000; scene++) {
    CAPTURE(scene);
    const Drawn drawn = draw_scene(scene), expected = draw_in_cpp(scene);
    REQUIRE(drawn.pixels.size() == expected.pixels.size());
    REQUIRE(drawn.triangles == expected.triangles);
    CHECK(differences(drawn.pixels, expected.pixels) == 0);
    CHECK(differences(drawn.depths, expected.depths) == 0);
    pixels += drawn.pixels.size();
    triangles += drawn.triangles;
    if (scene % 16 == 0)
      vTaskDelay(1); // for the idle task
  }
  MESSAGE(pixels << " pixels, " << triangles << " triangles");
  CHECK(triangles > 5000);
}
