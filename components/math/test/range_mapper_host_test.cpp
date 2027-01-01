// Host tests for espp::RangeMapper: a deadband that is set later is as good as one
// of the configuration.
//
//   ./run_host_tests.sh math

#include <cmath>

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
