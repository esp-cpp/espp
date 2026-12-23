#pragma once

#include <chrono>
#include <compare>
#include <concepts>
#include <numbers>
#include <type_traits>

namespace espp {
/**
 * @brief Quantities, and literals to write them in the unit they are known in.
 *
 * espp's motion components take plain numbers in SI units (m, rad, s, kg, N, N m).
 * A machine's drawing, a motor's datasheet or a scale may not. Write what they say:
 *
 * \code{.cpp}
 * using namespace espp::unit_literals;
 * FiveBar<float>::Config config{.proximal_a = 310_mm, .distal_a = 12.2_in};
 * const auto torques = five.joint_torques(q, Vector2f(0, 450_lbf));
 * float fastest = 3000_rpm / 9;      // through a 9:1 gearbox, rad/s
 * float torque = 450_lbf * 6_in;     // N m
 * float speed = 300_mm / 1.5s;       // m/s, with std::chrono's literals
 * \endcode
 *
 * <b>A quantity becomes the plain number in SI units</b> wherever a float or a double
 * is wanted, so it fits every function and Config that takes one. The compiler works
 * it out, and a float beside a literal stays a float: `degrees * 1_deg` is one product
 * on the microcontroller. An integer read while it runs would make that a double, so
 * give it as a float: `float(millivolts) * 1_mV`.
 *
 * <b>Quantities that do not measure the same thing do not mix:</b>
 * `300_mm + 5_deg` and `450_lbf < 2_Nm` do not compile. A plain number has no
 * dimension to check, so nothing stops `config.mass = 5_in`.
 *
 * <b>For a number that is not in SI units, divide by the unit:</b> a field called
 * `frequency_mhz` is `5.8_GHz / 1_MHz`, and `pose.tool.x() / 1_mm` is the tool's
 * position in millimetres, to print. Never give such a field the quantity itself.
 *
 * | Measures | Literals |
 * |---|---|
 * | length | `_um` `_mm` `_cm` `_m` `_km`, `_mil` (1/1000 in) `_in` `_ft` `_yd` `_mi` |
 * | angle | `_rad` `_mrad` `_deg` `_rev` |
 * | turning speed | `_rpm` `_dps` (degrees per second) |
 * | speed | `_kph` `_mph` |
 * | mass | `_g` `_kg`, `_oz` `_lb` |
 * | force | `_N` `_kN`, `_kgf` `_ozf` `_lbf` |
 * | torque | `_Nm` `_mNm`, `_ozf_in` `_lbf_in` `_lbf_ft` |
 * | pressure | `_Pa` `_kPa` `_bar`, `_psi` |
 * | frequency | `_Hz` `_kHz` `_MHz` `_GHz` |
 * | current, voltage, resistance | `_mA` `_A`, `_mV` `_V`, `_mohm` `_ohm` `_kohm` |
 *
 * Time is std::chrono's: a quantity can be divided and multiplied by a duration.
 * Pounds are two units: `_lb` is a mass, `_lbf` the force it weighs, about 4.45 N.
 * Temperatures have no literals, since 0 degrees C or F is not 0.
 *
 * \section units_ex1 Example
 * \snippet math_example.cpp units example
 */
namespace units {
/// What a quantity measures: the exponents of SI's base units, and of the angle, so
/// that rad/s is not Hz.
struct Dimension {
  int length{0};  ///< m
  int mass{0};    ///< kg
  int time{0};    ///< s
  int current{0}; ///< A
  int angle{0};   ///< rad

  constexpr bool operator==(const Dimension &) const = default;
  /// Of a product.
  constexpr Dimension operator+(const Dimension &o) const {
    return {length + o.length, mass + o.mass, time + o.time, current + o.current, angle + o.angle};
  }
  /// Of a quotient.
  constexpr Dimension operator-(const Dimension &o) const {
    return {length - o.length, mass - o.mass, time - o.time, current - o.current, angle - o.angle};
  }
};

namespace detail {
// Never defined: that the compiler may not call it is the error it gives. (There are no
// exceptions to throw instead in most firmware.)
void error_not_a_whole_number_of_its_SI_unit();
} // namespace detail

/// An integer to count with, which bool is not.
template <typename T>
concept Integer = std::integral<T> && !std::same_as<T, bool>;

/// A plain number that is no float: constants, usually.
template <typename T>
concept Constant = Integer<T> || std::same_as<T, double>;

/**
 * @brief An amount of something, kept in SI units.
 * @tparam D What it measures.
 *
 * Made by the literals in espp::unit_literals, and by calculating with them.
 */
template <Dimension D> class Quantity {
public:
  /// None of it.
  constexpr Quantity() = default;
  /// @param si How much, in SI units.
  constexpr explicit Quantity(double si)
      : si_(si) {}

  /// @brief The plain number in SI units, to give a float or a double.
  template <std::floating_point T> constexpr operator T() const { return static_cast<T>(si_); }

  /// @brief The plain number in SI units, to give an integer (a clock's frequency in
  ///        Hz). Only a constant one that is a whole number: `2.5_Hz` or `300_mm` does
  ///        not compile.
  template <Integer T> consteval operator T() const {
    const double nearest = si_ < 0 ? static_cast<double>(static_cast<long long>(si_ - 0.5))
                                   : static_cast<double>(static_cast<long long>(si_ + 0.5));
    const double off = si_ < nearest ? nearest - si_ : si_ - nearest;
    if (off > 1e-9 * (nearest < 0 ? -nearest : nearest))
      detail::error_not_a_whole_number_of_its_SI_unit();
    return static_cast<T>(nearest); // one that does not fit does not compile either
  }

  /// The same amount the other way.
  constexpr Quantity operator-() const { return Quantity(-si_); }
  /// Two of the same.
  constexpr Quantity operator+(const Quantity &o) const { return Quantity(si_ + o.si_); }
  /// Two of the same.
  constexpr Quantity operator-(const Quantity &o) const { return Quantity(si_ - o.si_); }
  /// Two of the same.
  constexpr auto operator<=>(const Quantity &) const = default;

protected:
  double si_{0};
};

/// A number: what is left of a quantity divided by one of its kind.
using Ratio = Quantity<Dimension{}>;

/// @brief A quantity times another: `450_lbf * 6_in` is a torque.
template <Dimension A, Dimension B>
constexpr Quantity<A + B> operator*(Quantity<A> a, Quantity<B> b) {
  return Quantity<A + B>(static_cast<double>(a) * static_cast<double>(b));
}
/// @brief A quantity over another: a Ratio, a number, when they are of one kind.
template <Dimension A, Dimension B>
constexpr Quantity<A - B> operator/(Quantity<A> a, Quantity<B> b) {
  return Quantity<A - B>(static_cast<double>(a) / static_cast<double>(b));
}

/// @brief So many of a quantity.
template <Constant N, Dimension D> constexpr Quantity<D> operator*(N n, Quantity<D> q) {
  return Quantity<D>(static_cast<double>(n) * static_cast<double>(q));
}
/// @brief So many of a quantity.
template <Constant N, Dimension D> constexpr Quantity<D> operator*(Quantity<D> q, N n) {
  return n * q;
}
/// @brief A quantity shared out.
template <Constant N, Dimension D> constexpr Quantity<D> operator/(Quantity<D> q, N n) {
  return Quantity<D>(static_cast<double>(q) / static_cast<double>(n));
}

// A plain number is taken to be in SI units, and stays a plain number. A float stays
// one: most microcontrollers have to work a double out in software.

/// @brief A number of a unit, read or measured, in SI units: `degrees * 1_deg`.
template <Dimension D> constexpr float operator*(float n, Quantity<D> q) {
  return n * static_cast<float>(q);
}
/// @brief As n * q.
template <Dimension D> constexpr float operator*(Quantity<D> q, float n) { return n * q; }
/// @brief A quantity over a number, in SI units.
template <Dimension D> constexpr float operator/(Quantity<D> q, float n) {
  return static_cast<float>(q) / n;
}
/// @brief A number in SI units in another unit: `x / 1_mm`. (A product, since a division
///        costs a microcontroller many times as much; the compiler works out 1 / q.)
template <std::floating_point T, Dimension D> constexpr T operator/(T n, Quantity<D> q) {
  return n * static_cast<T>(1 / static_cast<double>(q));
}
/// @brief A number in SI units and a quantity.
template <std::floating_point T, Dimension D> constexpr T operator+(T n, Quantity<D> q) {
  return n + static_cast<T>(q);
}
/// @brief A number in SI units and a quantity.
template <std::floating_point T, Dimension D> constexpr T operator+(Quantity<D> q, T n) {
  return static_cast<T>(q) + n;
}
/// @brief A number in SI units less a quantity.
template <std::floating_point T, Dimension D> constexpr T operator-(T n, Quantity<D> q) {
  return n - static_cast<T>(q);
}
/// @brief A quantity less a number in SI units.
template <std::floating_point T, Dimension D> constexpr T operator-(Quantity<D> q, T n) {
  return static_cast<T>(q) - n;
}
// (each comparison by itself, not by <=>, which is not inlined in a debug build)
/// @brief A quantity against a number in SI units.
template <std::floating_point T, Dimension D> constexpr bool operator==(Quantity<D> q, T n) {
  return static_cast<T>(q) == n;
}
/// @brief A quantity against a number in SI units.
template <std::floating_point T, Dimension D> constexpr bool operator<(Quantity<D> q, T n) {
  return static_cast<T>(q) < n;
}
/// @brief A quantity against a number in SI units.
template <std::floating_point T, Dimension D> constexpr bool operator>(Quantity<D> q, T n) {
  return static_cast<T>(q) > n;
}
/// @brief A quantity against a number in SI units.
template <std::floating_point T, Dimension D> constexpr bool operator<=(Quantity<D> q, T n) {
  return static_cast<T>(q) <= n;
}
/// @brief A quantity against a number in SI units.
template <std::floating_point T, Dimension D> constexpr bool operator>=(Quantity<D> q, T n) {
  return static_cast<T>(q) >= n;
}
/// @brief A number in SI units against a quantity.
template <std::floating_point T, Dimension D> constexpr bool operator<(T n, Quantity<D> q) {
  return n < static_cast<T>(q);
}
/// @brief A number in SI units against a quantity.
template <std::floating_point T, Dimension D> constexpr bool operator>(T n, Quantity<D> q) {
  return n > static_cast<T>(q);
}
/// @brief A number in SI units against a quantity.
template <std::floating_point T, Dimension D> constexpr bool operator<=(T n, Quantity<D> q) {
  return n <= static_cast<T>(q);
}
/// @brief A number in SI units against a quantity.
template <std::floating_point T, Dimension D> constexpr bool operator>=(T n, Quantity<D> q) {
  return n >= static_cast<T>(q);
}

/// @brief A quantity per time: `300_mm / 200ms` is a speed.
template <Dimension D, typename Rep, typename Period>
constexpr auto operator/(Quantity<D> q, const std::chrono::duration<Rep, Period> &time) {
  constexpr Dimension second{.time = 1};
  return q / Quantity<second>(std::chrono::duration<double>(time).count());
}
/// @brief A quantity for some time: `2_mph * 10s` is a distance.
template <Dimension D, typename Rep, typename Period>
constexpr auto operator*(Quantity<D> q, const std::chrono::duration<Rep, Period> &time) {
  constexpr Dimension second{.time = 1};
  return q * Quantity<second>(std::chrono::duration<double>(time).count());
}

using Length = Quantity<Dimension{.length = 1}>;                                        ///< m
using Angle = Quantity<Dimension{.angle = 1}>;                                          ///< rad
using AngularSpeed = Quantity<Dimension{.time = -1, .angle = 1}>;                       ///< rad/s
using Speed = Quantity<Dimension{.length = 1, .time = -1}>;                             ///< m/s
using Acceleration = Quantity<Dimension{.length = 1, .time = -2}>;                      ///< m/s^2
using Mass = Quantity<Dimension{.mass = 1}>;                                            ///< kg
using Force = Quantity<Dimension{.length = 1, .mass = 1, .time = -2}>;                  ///< N
using Torque = Quantity<Dimension{.length = 2, .mass = 1, .time = -2}>;                 ///< N m
using Pressure = Quantity<Dimension{.length = -1, .mass = 1, .time = -2}>;              ///< Pa
using Frequency = Quantity<Dimension{.time = -1}>;                                      ///< Hz
using Current = Quantity<Dimension{.current = 1}>;                                      ///< A
using Voltage = Quantity<Dimension{.length = 2, .mass = 1, .time = -3, .current = -1}>; ///< V
using Resistance = Quantity<Dimension{.length = 2, .mass = 1, .time = -3, .current = -2}>; ///< ohm

/// What a mass weighs is that times this: `80_kg * units::kGravity` is a force.
inline constexpr Acceleration kGravity{9.80665};
} // namespace units

/// @brief The literals of espp::units: `using namespace espp::unit_literals;`
namespace unit_literals {
// (a literal is 12_mm or 12.5_mm: two operators each)
#define ESPP_UNIT_LITERAL(suffix, Kind, si)                                                        \
  consteval units::Kind operator""##suffix(long double n) {                                        \
    return units::Kind(static_cast<double>(n * (si)));                                             \
  }                                                                                                \
  consteval units::Kind operator""##suffix(unsigned long long n) {                                 \
    return units::Kind(static_cast<double>(static_cast<long double>(n) * (si)));                   \
  }

// The English ones are exact: an inch is 25.4 mm and a pound 0.45359237 kg, by
// definition, and a pound's force is what that weighs under standard gravity.
ESPP_UNIT_LITERAL(_um, Length, 1e-6L)
ESPP_UNIT_LITERAL(_mm, Length, 1e-3L)
ESPP_UNIT_LITERAL(_cm, Length, 1e-2L)
ESPP_UNIT_LITERAL(_m, Length, 1.0L)
ESPP_UNIT_LITERAL(_km, Length, 1e3L)
ESPP_UNIT_LITERAL(_mil, Length, 0.0000254L)
ESPP_UNIT_LITERAL(_in, Length, 0.0254L)
ESPP_UNIT_LITERAL(_ft, Length, 0.3048L)
ESPP_UNIT_LITERAL(_yd, Length, 0.9144L)
ESPP_UNIT_LITERAL(_mi, Length, 1609.344L)

ESPP_UNIT_LITERAL(_rad, Angle, 1.0L)
ESPP_UNIT_LITERAL(_mrad, Angle, 1e-3L)
ESPP_UNIT_LITERAL(_deg, Angle, std::numbers::pi_v<long double> / 180)
ESPP_UNIT_LITERAL(_rev, Angle, std::numbers::pi_v<long double> * 2)
ESPP_UNIT_LITERAL(_rpm, AngularSpeed, std::numbers::pi_v<long double> / 30)
ESPP_UNIT_LITERAL(_dps, AngularSpeed, std::numbers::pi_v<long double> / 180)
ESPP_UNIT_LITERAL(_kph, Speed, 1 / 3.6L)
ESPP_UNIT_LITERAL(_mph, Speed, 0.44704L)

ESPP_UNIT_LITERAL(_g, Mass, 1e-3L)
ESPP_UNIT_LITERAL(_kg, Mass, 1.0L)
ESPP_UNIT_LITERAL(_oz, Mass, 0.45359237L / 16)
ESPP_UNIT_LITERAL(_lb, Mass, 0.45359237L)
ESPP_UNIT_LITERAL(_N, Force, 1.0L)
ESPP_UNIT_LITERAL(_kN, Force, 1e3L)
ESPP_UNIT_LITERAL(_kgf, Force, 9.80665L)
ESPP_UNIT_LITERAL(_ozf, Force, 0.45359237L * 9.80665L / 16)
ESPP_UNIT_LITERAL(_lbf, Force, 0.45359237L * 9.80665L)
ESPP_UNIT_LITERAL(_Nm, Torque, 1.0L)
ESPP_UNIT_LITERAL(_mNm, Torque, 1e-3L)
ESPP_UNIT_LITERAL(_ozf_in, Torque, 0.45359237L * 9.80665L / 16 * 0.0254L)
ESPP_UNIT_LITERAL(_lbf_in, Torque, 0.45359237L * 9.80665L * 0.0254L)
ESPP_UNIT_LITERAL(_lbf_ft, Torque, 0.45359237L * 9.80665L * 0.3048L)
ESPP_UNIT_LITERAL(_Pa, Pressure, 1.0L)
ESPP_UNIT_LITERAL(_kPa, Pressure, 1e3L)
ESPP_UNIT_LITERAL(_bar, Pressure, 1e5L)
ESPP_UNIT_LITERAL(_psi, Pressure, 0.45359237L * 9.80665L / (0.0254L * 0.0254L))

ESPP_UNIT_LITERAL(_Hz, Frequency, 1.0L)
ESPP_UNIT_LITERAL(_kHz, Frequency, 1e3L)
ESPP_UNIT_LITERAL(_MHz, Frequency, 1e6L)
ESPP_UNIT_LITERAL(_GHz, Frequency, 1e9L)
ESPP_UNIT_LITERAL(_mA, Current, 1e-3L)
ESPP_UNIT_LITERAL(_A, Current, 1.0L)
ESPP_UNIT_LITERAL(_mV, Voltage, 1e-3L)
ESPP_UNIT_LITERAL(_V, Voltage, 1.0L)
ESPP_UNIT_LITERAL(_mohm, Resistance, 1e-3L)
ESPP_UNIT_LITERAL(_ohm, Resistance, 1.0L)
ESPP_UNIT_LITERAL(_kohm, Resistance, 1e3L)
#undef ESPP_UNIT_LITERAL
} // namespace unit_literals
} // namespace espp
