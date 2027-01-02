// Host tests for espp::RangeMapper: a deadband that is set later is as good as one
// of the configuration.
//
//   ./run_host_tests.sh math

#include <cmath>
#include <cstdint>
#include <random>

#include <doctest/doctest.h>

#include "range_mapper.hpp"

using Mapper = espp::FloatRangeMapper;

TEST_CASE("deadbands that are set later map like those of the configuration") {
  for (float center_deadband : {0.0f, 100.0f, 300.0f}) {
    for (float range_deadband : {0.0f, 50.0f, 300.0f}) {
      const Mapper configured({.center = 1650,
                               .center_deadband = center_deadband,
                               .minimum = 0,
                               .maximum = 3300,
                               .range_deadband = range_deadband});
      Mapper changed({.center = 1650,
                      .center_deadband = 200,
                      .minimum = 0,
                      .maximum = 3300,
                      .range_deadband = 100});
      changed.set_center_deadband(center_deadband);
      changed.set_range_deadband(range_deadband);
      for (float input = -100; input <= 3400; input += 12.5f)
        CHECK(changed.map(input) == doctest::Approx(configured.map(input)));
      for (float output = -1; output <= 1; output += 0.125f)
        CHECK(changed.unmap(output) == doctest::Approx(configured.unmap(output)));
    }
  }
  Mapper mapper({.center = 1650, .center_deadband = 300, .minimum = 0, .maximum = 3300});
  mapper.set_center_deadband(0);
  CHECK(mapper.map(2475) == doctest::Approx(0.5)); // half way
}

TEST_CASE("a configuration without an output range is ignored") {
  Mapper mapper({.center = 0, .minimum = -10, .maximum = 10});
  mapper.configure({.center = 5, .minimum = 0, .maximum = 10, .output_range = 0});
  CHECK(mapper.get_center() == 0);
  CHECK(mapper.map(5) == doctest::Approx(0.5));
}

TEST_CASE("the center can be at an end, also without any deadband") {
  Mapper to_center({.center = 3300, .center_deadband = 10, .minimum = 0, .maximum = 3300});
  Mapper from_center({.center = 0, .center_deadband = 10, .minimum = 0, .maximum = 3300});
  for (float deadband : {10.0f, 0.0f}) {
    to_center.set_center_deadband(deadband);
    from_center.set_center_deadband(deadband);
    CHECK(to_center.map(3300) == 0);
    CHECK(to_center.map(0) == -1);
    CHECK(from_center.map(0) == 0);
    CHECK(from_center.map(3300) == 1);
  }
}

TEST_CASE("the one for integers maps like the one for floats") {
  using espp::IntRangeMapper;
  IntRangeMapper down({.center = 0, .minimum = -1000, .maximum = 1000, .output_range = 600});
  CHECK(down.map(300) == 180);
  CHECK(down.unmap(180) == 300);
  IntRangeMapper up({.center = 0, .minimum = -100, .maximum = 100, .output_range = 1000});
  CHECK(up.map(50) == 500);
  CHECK(up.map(-7) == -70);
  CHECK(up.unmap(500) == 50);
  const int wide = 2000000000;
  IntRangeMapper large({.center = 0, .minimum = -wide, .maximum = wide, .output_range = wide});
  CHECK(large.map(wide / 2) == wide / 2);

  for (int center : {-100, 0, 60, 100}) {
    for (int output_range : {1, 7, 100, 1000}) {
      for (bool invert : {false, true}) {
        IntRangeMapper integers({.center = center,
                                 .minimum = -100,
                                 .maximum = 100,
                                 .output_center = 3,
                                 .output_range = output_range,
                                 .invert_output = invert});
        Mapper floats({.center = float(center),
                       .minimum = -100,
                       .maximum = 100,
                       .output_center = 3,
                       .output_range = float(output_range),
                       .invert_output = invert});
        for (int deadband : {0, 5, 20, 100}) {
          for (int range_deadband : {0, 10, 100}) {
            integers.set_center_deadband(deadband);
            integers.set_range_deadband(range_deadband);
            floats.set_center_deadband(float(deadband));
            floats.set_range_deadband(float(range_deadband));
            bool equal = true;
            for (int input = -110; input <= 110; input++)
              equal = equal && std::abs(integers.map(input) - floats.map(float(input))) <= 1;
            CHECK(equal);
          }
        }
      }
    }
  }
}

TEST_CASE("the product of 64-bit integers does not overflow") {
  using Mapper64 = espp::RangeMapper<int64_t>;
  const int64_t range = 4'000'000'000;
  Mapper64 same({.center = 0, .minimum = -range, .maximum = range, .output_range = range});
  for (int64_t input : {int64_t{0}, int64_t{1}, int64_t{-1}, range / 2, range - 1, -range, range}) {
    CAPTURE(input);
    CHECK(same.map(input) == input);
    CHECK(same.unmap(input) == input);
  }
  const int64_t wide = 4'000'000'000'000'000'000;
  Mapper64 narrower({.center = 0, .minimum = -wide, .maximum = wide, .output_range = wide / 4});
  CHECK(narrower.map(wide / 2) == wide / 8);
  CHECK(narrower.map(-wide) == -wide / 4);
  CHECK(narrower.map(7) == 1); // toward 0, as the division of integers
  CHECK(narrower.map(-7) == -1);
  CHECK(narrower.unmap(wide / 8) == wide / 2);
  CHECK(narrower.unmap(-3) == -12);

#if defined(__SIZEOF_INT128__)
  // the same as with integers that are wide enough
  __extension__ using Wide = __int128;
  std::mt19937_64 random(1);
  for (int i = 0; i < 20000; i++) {
    const auto number = [&](int bits) { return static_cast<int64_t>(random() >> (64 - bits)); };
    const int64_t maximum = 1 + number(1 + i % 62);
    const int64_t output_range = 1 + number(1 + i / 62 % 62);
    Mapper64 mapper(
        {.center = 0, .minimum = -maximum, .maximum = maximum, .output_range = output_range});
    const int64_t input = static_cast<int64_t>(random() % (2 * uint64_t(maximum) + 1)) - maximum;
    CAPTURE(maximum);
    CAPTURE(output_range);
    CAPTURE(input);
    CHECK(mapper.map(input) == static_cast<int64_t>(Wide(input) * output_range / maximum));
    const int64_t output =
        static_cast<int64_t>(random() % (2 * uint64_t(output_range) + 1)) - output_range;
    CAPTURE(output);
    CHECK(mapper.unmap(output) == static_cast<int64_t>(Wide(output) * maximum / output_range));
  }
#endif
}
