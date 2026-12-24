// Host tests of the unit literals: every one against its unit's definition, what they
// become where a plain number is wanted, and that what makes no sense does not compile.

#include <array>
#include <chrono>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <type_traits>
#include <vector>

#include <doctest/doctest.h>

#include "units.hpp"
#include "vector2d.hpp"

using namespace espp::unit_literals;
using namespace std::chrono_literals;
namespace units = espp::units;
using units::Angle;
using units::Force;
using units::Frequency;
using units::Length;
using units::Torque;

namespace {
constexpr double kPi = std::numbers::pi;

/// In double, hold results to a few roundings.
doctest::Approx approx(double v) { return doctest::Approx(v).epsilon(1e-15); }

template <typename A, typename B>
concept Adds = requires(A a, B b) {
  a + b;
};
template <typename A, typename B>
concept Subtracts = requires(A a, B b) {
  a - b;
};
template <typename A, typename B>
concept Compares = requires(A a, B b) {
  a < b;
};
template <typename A, typename B>
concept Equals = requires(A a, B b) {
  a == b;
};
template <typename A, typename B>
concept Scales = requires(A a, B b) {
  a *= b;
}
&&requires(A a, B b) { a /= b; };
template <typename To, typename From>
concept Becomes = std::convertible_to<From, To>;

// only what measures the same thing adds up and compares
static_assert(Adds<Length, Length> && Subtracts<Length, Length> && Compares<Length, Length>);
static_assert(!Adds<Length, Angle> && !Subtracts<Length, Angle> && !Compares<Length, Angle>);
static_assert(!Equals<Length, Angle> && !Compares<Force, Torque> && !Adds<Force, units::Mass>);
// (a turning speed is not a frequency)
static_assert(!Adds<units::AngularSpeed, Frequency>);
// a float or a double is a number in SI units; an integer hardly ever is
static_assert(Adds<float, Length> && Adds<Length, double> && Compares<Length, float>);
static_assert(!Adds<int, Length> && !Adds<Length, int> && !Compares<Length, int>);
// a quantity becomes a number, not a truth, a string or another quantity
static_assert(Becomes<float, Length> && Becomes<double, Length>);
static_assert(!Becomes<bool, Length> && !Becomes<Angle, Length> && !Becomes<Length, float>);
// and what is scaled stays what it was, so not by another quantity
static_assert(Scales<Length, int> && Scales<Length, double> && Scales<Length, float>);
static_assert(Scales<Length, units::Ratio> && Scales<float, Length>);
static_assert(!Scales<Force, Length> && !Scales<Length, Length> && !Scales<Length, Frequency>);
// an integer only of what could not be in another unit without anyone noticing
static_assert(Becomes<int, Frequency> && Becomes<int, units::Ratio>);
static_assert(!Becomes<int, Length> && !Becomes<int, units::Voltage> && !Becomes<int, Angle>);
static_assert(!Becomes<bool, units::Ratio> && !Becomes<int, decltype(5_A / 1_mV)>);
// nor one kind of another, however it is written
static_assert(!std::constructible_from<Torque, Force> && !std::constructible_from<Angle, Length>);
static_assert(!std::constructible_from<Length, units::Ratio>);
static_assert(std::constructible_from<Length, double> && std::constructible_from<Length, Length>);

// what comes of calculating with them
static_assert(std::same_as<decltype(450_lbf * 6_in), Torque>);
static_assert(std::same_as<decltype(300_mm / 200ms), units::Speed>);
static_assert(std::same_as<decltype(90_deg / 1s), units::AngularSpeed>);
static_assert(std::same_as<decltype(2_mph * 10s), Length>);
static_assert(std::same_as<decltype(1_V / 1_A), units::Resistance>);
static_assert(std::same_as<decltype(80_kg * units::kGravity), Force>);
static_assert(std::same_as<decltype(1_lbf / (1_in * 1_in)), units::Pressure>);
static_assert(std::same_as<decltype(5_cm / 1_mm), units::Ratio>);
static_assert(std::same_as<decltype(2 * 310_mm), Length>);
static_assert(std::same_as<decltype(310_mm / 2u), Length>);
static_assert(std::same_as<decltype(100_rpm * 3_in / 1_rad), units::Speed>);
// a duration is a time, whichever comes first, and a float's stays a float
static_assert(std::same_as<decltype(10s * 2_mph), Length>);
static_assert(std::same_as<decltype(1.5s * 2_mph), Length>);
static_assert(std::same_as<decltype(1s / 1_rev * 1_rev), decltype(1 / 50_Hz)>);
static_assert(std::same_as<decltype(300_mm / std::chrono::duration<float>(1)), float>);
static_assert(std::same_as<decltype(std::chrono::duration<float>(1) * 300_mm), float>);
// a float is a plain number, and what comes of it too, for a microcontroller's sake
static_assert(std::same_as<decltype(2.0f * 1_deg), float>);
static_assert(std::same_as<decltype(1_deg * 2.0f), float>);
static_assert(std::same_as<decltype(1_deg / 2.0f), float>);
static_assert(std::same_as<decltype(2.0f / 1_deg), float>);
static_assert(std::same_as<decltype(2.0f + 1_mm), float>);
static_assert(std::same_as<decltype(1_mm - 2.0), double>);
// a double counts, as an integer does: 0.5 is one, and hardly ever a length
static_assert(std::same_as<decltype(2.5 * 310_mm), Length>);
static_assert(std::same_as<decltype(310_mm * 0.5), Length>);
static_assert(std::same_as<decltype(3000_rpm / 9.5), units::AngularSpeed>);
static_assert(std::same_as<decltype(1.0 / 1_mm), double>);
static_assert(!Becomes<int, decltype(3.3 * 1_V)> && !Adds<decltype(0.5 * 300_mm), Angle>);

/// As a component's.
struct Config {
  float length{0};
  double angle{0};
  uint32_t clock_speed_hz{0};
  int frequency_mhz{0};
  std::size_t bins{0};
  uint32_t default_hz{20_MHz};
  float reach{1_ft};
};
} // namespace

TEST_CASE("each literal is its unit's definition") {
  CHECK(double(1_um) == approx(1e-6));
  CHECK(double(1_mm) == approx(1e-3));
  CHECK(double(1_cm) == approx(1e-2));
  CHECK(double(1_m) == 1);
  CHECK(double(1_km) == 1000);
  CHECK(double(1_mil) == approx(25.4e-6));
  CHECK(double(1_in) == approx(0.0254));
  CHECK(double(1_ft) == approx(0.3048));
  CHECK(double(1_yd) == approx(0.9144));
  CHECK(double(1_mi) == approx(1609.344));

  CHECK(double(1_rad) == 1);
  CHECK(double(1_mrad) == approx(1e-3));
  CHECK(double(180_deg) == approx(kPi));
  CHECK(double(1_rev) == approx(2 * kPi));
  CHECK(double(60_rpm) == approx(2 * kPi));
  CHECK(double(180_dps) == approx(kPi));
  CHECK(double(36_kph) == approx(10));
  CHECK(double(1_mph) == approx(0.44704));

  CHECK(double(1_g) == approx(1e-3));
  CHECK(double(1_kg) == 1);
  CHECK(double(16_oz) == approx(0.45359237));
  CHECK(double(1_lb) == approx(0.45359237));
  CHECK(double(1_N) == 1);
  CHECK(double(1_kN) == 1000);
  CHECK(double(1_kgf) == approx(9.80665));
  CHECK(double(1_ozf) == approx(0.27801385095378125));
  CHECK(double(1_lbf) == approx(4.4482216152605));
  CHECK(double(1_Nm) == 1);
  CHECK(double(1_mNm) == approx(1e-3));
  CHECK(double(1_ozf_in) == approx(0.0070615518142260437));
  CHECK(double(1_lbf_in) == approx(0.1129848290276167));
  CHECK(double(1_lbf_ft) == approx(1.3558179483314004));
  CHECK(double(1_Pa) == 1);
  CHECK(double(1_kPa) == 1000);
  CHECK(double(1_bar) == 1e5);
  CHECK(double(1_psi) == approx(6894.757293168361));

  CHECK(double(1_Hz) == 1);
  CHECK(double(1_kHz) == 1e3);
  CHECK(double(1_MHz) == 1e6);
  CHECK(double(1_GHz) == 1e9);
  CHECK(double(1_mA) == approx(1e-3));
  CHECK(double(1_A) == 1);
  CHECK(double(1_mV) == approx(1e-3));
  CHECK(double(1_V) == 1);
  CHECK(double(1_mohm) == approx(1e-3));
  CHECK(double(1_ohm) == 1);
  CHECK(double(1_kohm) == 1000);
}

TEST_CASE("with a decimal point or without, and with a sign") {
  CHECK(double(2_in) == double(2.0_in));
  CHECK(double(12.2_in) == approx(0.30988));
  CHECK(double(-15_deg) == approx(-kPi / 12));
  CHECK(double(5'800_MHz) == double(5.8_GHz));
}

TEST_CASE("a quantity goes where a plain number in SI units does") {
  constexpr Config config{.length = 12.2_in,
                          .angle = 90_deg,
                          .clock_speed_hz = 20_MHz,
                          .frequency_mhz = 5.8_GHz / 1_MHz,
                          .bins = 1_m / 5_cm};
  CHECK(config.length == 0.30988f);
  CHECK(config.angle == approx(kPi / 2));
  CHECK(config.clock_speed_hz == 20'000'000);
  CHECK(config.frequency_mhz == 5800);
  CHECK(config.bins == 20);
  CHECK(config.default_hz == 20'000'000);
  CHECK(config.reach == 0.3048f);
  const int voltage_mv = 3300_mV / 1_mV, back = -(4_m) / 1_mm;
  CHECK(voltage_mv == 3300);
  // a constant with a decimal point does not get cut off
  const int a = 4.1 * 1_GHz / 1_MHz, b = 2.01 * 1_V / 1_mV, c = 0.29 * 1_m / 1_cm;
  CHECK(a == 4100);
  CHECK(b == 2010);
  CHECK(c == 29);
  const uint32_t half_hz = 0.5 * 80_MHz;
  CHECK(half_hz == 40'000'000);
  CHECK(back == -4000);
  const uint64_t fast = 4503_GHz;
  CHECK(fast == 4'503'000'000'000);
  const espp::Vector2f at(310_mm, -1_in);
  CHECK(at.x() == 0.31f);
  CHECK(at.y() == -0.0254f);
  const std::vector<espp::Vector2f64> outline{espp::Vector2f64(0_mm, 0_mm),
                                              espp::Vector2f64(300_mm, 1_ft)};
  CHECK(outline[1].x() == approx(0.3));
  CHECK(outline[1].y() == approx(0.3048));
  const auto half = [](float x) { return x / 2; };
  CHECK(half(10_cm) == 0.05f);
}

TEST_CASE("calculating with quantities") {
  CHECK(double(1_ft + 2_in) == approx(14 * 0.0254));
  CHECK(double(1_ft - 2_in) == approx(10 * 0.0254));
  CHECK(double(-(1_ft)) == approx(-0.3048));
  CHECK(double(3 * 90_deg) == approx(1.5 * kPi));
  CHECK(double(1_ft / 4) == approx(0.0762));
  CHECK(double(450_lbf * 6_in) == approx(double(225_lbf_ft)));
  CHECK(double(80_kg * units::kGravity) == approx(double(80_kgf)));
  CHECK(double(1_lbf / (1_in * 1_in)) == approx(double(1_psi)));
  CHECK(double(300_mm / 1.5s) == approx(0.2));
  CHECK(double(1_rev / 1min) == approx(double(1_rpm)));
  CHECK(double(36_kph * 500ms) == approx(5));
  CHECK(double(12_V / 3_ohm) == approx(4));
  CHECK(double(1 / 50_Hz) == approx(0.02));
  CHECK(double(10s / 5_rev) == approx(1 / kPi));
  CHECK(double(10s * 36_kph) == approx(100));
  CHECK(double(100_rpm * 3_in / 1_rad) == approx(0.0762 * 10 * kPi / 3));
  CHECK(units::format_as(5.8_GHz / 1_MHz) == approx(5800));
  Length sum = 1_ft;
  sum += 2_in;
  sum -= 1_in;
  CHECK(double(sum) == approx(13 * 0.0254));
  CHECK(double(+sum) == double(sum));
  sum *= 2;
  sum /= 0.5;
  CHECK(double(sum) == approx(4 * 13 * 0.0254));
  CHECK(1_yd > 3_in);
  CHECK(2_in >= 1_in);
  CHECK(1_in != 1_cm);
}

TEST_CASE("beside plain numbers in SI units") {
  const float x = 0.3f; // m
  CHECK(x / 1_mm == doctest::Approx(300));
  CHECK(x / 1_in == doctest::Approx(11.811024));
  CHECK(x + 5_mm == doctest::Approx(0.305));
  CHECK(x - 5_mm == doctest::Approx(0.295));
  CHECK(1_ft - x == doctest::Approx(0.0048));
  CHECK(1_ft + x == doctest::Approx(0.6048));
  const float degrees = 30; // from a sensor
  CHECK(degrees * 1_deg == doctest::Approx(kPi / 6));
  CHECK(1_deg * degrees == doctest::Approx(kPi / 6));
  CHECK(double(3000_rpm / 9.0f) == doctest::Approx(34.906585));
  CHECK(std::chrono::duration<float>(0.5f) * 300_mm == doctest::Approx(0.15));
  CHECK(300_mm / std::chrono::duration<float, std::milli>(500) == doctest::Approx(0.6));
  float reading = 90;
  reading *= 1_deg;
  CHECK(reading == doctest::Approx(kPi / 2));
  reading += 90_deg;
  CHECK(reading == doctest::Approx(kPi));
  reading -= 1_rev;
  CHECK(reading == doctest::Approx(-kPi));
  reading /= 1_deg;
  CHECK(reading == doctest::Approx(-180));
  double wide = 25.4;
  wide *= 1_mm;
  CHECK(wide / 1_in == approx(1));
  // every comparison, both ways round, on either side and at the edge
  const std::array<float, 3> around{0.299f, 0.3f, 0.301f};
  for (size_t i = 0; i < around.size(); i++) {
    const float v = around[i];
    CHECK((v < 300_mm) == (i < 1));
    CHECK((v <= 300_mm) == (i <= 1));
    CHECK((v > 300_mm) == (i > 1));
    CHECK((v >= 300_mm) == (i >= 1));
    CHECK((v == 300_mm) == (i == 1));
    CHECK((v != 300_mm) == (i != 1));
    CHECK((300_mm > v) == (i < 1));
    CHECK((300_mm >= v) == (i <= 1));
    CHECK((300_mm < v) == (i > 1));
    CHECK((300_mm <= v) == (i >= 1));
    CHECK((300_mm == v) == (i == 1));
  }
}
