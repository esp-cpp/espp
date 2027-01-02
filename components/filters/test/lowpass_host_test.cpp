// Host tests for espp::LowpassFilter, which has code of its own where there is no
// esp-dsp: it has to do the same as dsps_biquad_f32().
//
//   ./run_host_tests.sh filters

#include <cmath>
#include <numbers>

#include <doctest/doctest.h>

#include "lowpass_filter.hpp"

using espp::LowpassFilter;

namespace {
// the largest output for a sine of this frequency (in parts of the sample rate)
float gain(float cutoff, float frequency) {
  LowpassFilter filter({.normalized_cutoff_frequency = cutoff, .q_factor = 0.7071f});
  float largest = 0;
  for (int i = 0; i < 4000; i++) {
    const float output = filter(std::sin(2 * std::numbers::pi_v<float> * frequency * i));
    if (i >= 2000)
      largest = std::max(largest, std::abs(output));
  }
  return largest;
}
} // namespace

TEST_CASE("a constant goes through, and comes near to it without a jump") {
  LowpassFilter filter({.normalized_cutoff_frequency = 0.04f, .q_factor = 0.7071f});
  float last = 0;
  for (int i = 0; i < 500; i++) {
    const float output = filter(1);
    CHECK(std::abs(output - last) < 0.2f);
    last = output;
  }
  CHECK(last == doctest::Approx(1).epsilon(0.001));
  filter.reset();
  CHECK(filter(0) == 0);
}

TEST_CASE("the cutoff frequency is where 0.707 of a signal is left") {
  for (float cutoff : {0.02f, 0.04f, 0.1f}) {
    CHECK(gain(cutoff, cutoff / 10) == doctest::Approx(1).epsilon(0.01));
    CHECK(gain(cutoff, cutoff) == doctest::Approx(0.7071).epsilon(0.02));
    CHECK(gain(cutoff, cutoff * 4) < 0.07f);
  }
}
