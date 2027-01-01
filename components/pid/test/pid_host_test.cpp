// Host tests for espp::Pid: the integrator while the output is at its limit.
//
//   ./run_host_tests.sh pid

#include <doctest/doctest.h>

#include "pid.hpp"

using espp::Pid;

TEST_CASE("the integrator stays within its limits while the output is at one") {
  Pid pid({.kp = 0,
           .ki = 1,
           .kd = 0,
           .integrator_min = -10,
           .integrator_max = 10,
           .output_min = -10,
           .output_max = 10});
  for (float error : {100.0f, -100.0f}) {
    pid.clear();
    for (int i = 0; i < 5; i++) {
      CHECK(pid.update(error, 1) == (error > 0 ? 10 : -10));
      CHECK(pid.get_integrator() >= -10);
      CHECK(pid.get_integrator() <= 10);
    }
    // without an error there is nothing that would push the other way
    CHECK(pid.update(0, 1) * error >= 0);
  }
}

TEST_CASE("the integrator does not grow while the output is at its limit, and does after") {
  Pid pid({.kp = 1,
           .ki = 1,
           .kd = 0,
           .integrator_min = -50,
           .integrator_max = 50,
           .output_min = -20,
           .output_max = 20});
  CHECK(pid.update(10, 0.5f) == doctest::Approx(15));
  CHECK(pid.get_integrator() == doctest::Approx(5));
  for (int i = 0; i < 100; i++)
    CHECK(pid.update(30, 0.5f) == 20);
  CHECK(pid.get_integrator() == doctest::Approx(5)); // no windup
  CHECK(pid.update(2, 0.5f) == doctest::Approx(8));
  CHECK(pid.get_integrator() == doctest::Approx(6));
}

TEST_CASE("the integrator keeps to limits that change while it runs") {
  Pid::Config config{.kp = 0,
                     .ki = 1,
                     .kd = 0,
                     .integrator_min = -50,
                     .integrator_max = 50,
                     .output_min = -5,
                     .output_max = 50};
  Pid pid(config);
  CHECK(pid.update(49, 1) == 49);
  config.integrator_min = -5;
  config.integrator_max = 5;
  config.output_max = 5;
  pid.change_gains(config, false);
  CHECK(pid.update(0, 1) == 5);
  CHECK(pid.get_integrator() == 5);
  pid.update(-3, 1);
  CHECK(pid.update(0, 1) == doctest::Approx(2));
}

TEST_CASE("the integrator can go back while something else holds the output at its limit") {
  // the proportional part goes down with the error, and the derivative one up
  for (const float sign : {1.0f, -1.0f}) {
    Pid pid({.kp = 0,
             .ki = 1,
             .kd = 100,
             .integrator_min = -50,
             .integrator_max = 50,
             .output_min = -20,
             .output_max = 20});
    CHECK(pid.update(sign * -10, 1) == sign * -20); // not integrated: it is at the limit
    CHECK(pid.update(sign * 15, 0.5f) == sign * 20);
    CHECK(pid.get_integrator() == 0);
    pid.clear();
    for (int i = 0; i < 10; i++)
      pid.update(sign * 1, 1);
    const float before = pid.get_integrator() * sign;
    CHECK(before > 5);
    pid.update(sign * -5, 1); // far down, so that the next step is up
    const float between = pid.get_integrator() * sign;
    CHECK(pid.update(sign * -1, 1) == sign * 20);
    CHECK(pid.get_integrator() * sign == doctest::Approx(between - 1));
  }
}
