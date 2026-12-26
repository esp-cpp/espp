#pragma once

#include <concepts>
#include <cstdint>
#include <limits>

#include "collision_shapes.hpp"

// Those let the compiler take it that nothing is ever infinite or not a number, and leave out
// what looks for it: then shapes that overlap are told to be apart.
#if (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__) || defined(_M_FP_FAST)
#error "collision needs NaN and infinity: put -fno-finite-math-only after -ffast-math or -Ofast"
#endif

namespace espp {
namespace collision {
/// @brief What a distance is worth.
enum class Known : uint8_t {
  Nothing = 0, ///< a shape has no points, something is not finite, or a frame is not only a turn.
               ///< The distance is minus infinity, so that no limit passes
  Exactly = 1, ///< they are that far apart, but for rounding and Options::tolerance. Less than 0:
               ///< they overlap by that much (from distance() only what their radii add does)
  AtLeast = 2, ///< they are that far apart or further: it was enough, or rounding or the steps
               ///< did not let it find out more. It can be less than 0 then
  Overlap = 3, ///< their cores overlap, how deep was not asked for: signed_distance() tells. The
               ///< distance is minus infinity
};

/// @brief How far apart two shapes are.
template <Vector V> struct Distance {
  using Scalar = ScalarOf<V>; ///< the floating point type

  Known known{Known::Nothing}; ///< what the distance is worth
  /// Between their surfaces. Never more than it is, but for rounding, whatever Distance::known
  /// says: `distance >= keep` is only true when they are that far apart, and `distance < keep`
  /// true when they are not or that is not known. Compare this, and not Distance::known alone:
  /// round shapes that are into each other by less than their radii are Known::Exactly that far.
  Scalar distance{-std::numeric_limits<Scalar>::infinity()};
  /// From the first shape to the second, a unit vector: along it they are that far apart. With
  /// Known::Exactly it is the direction between the nearest points.
  V normal{};
  /// The nearest point of the first shape's surface, with Known::Exactly: when they overlap, the
  /// one that is furthest in the second shape along the normal. It is less exact than the distance,
  /// by up to 1/100 of their size to the side where they are nearly parallel, and there it is one
  /// of many. (From signed_distance() with Known::AtLeast it is a point that is furthest along the
  /// normal, or near to one.)
  V on_a{};
  V on_b{};         ///< and of the second's
  uint8_t steps{0}; ///< how many steps that took: what it costs
};

/// @brief What distance() and signed_distance() have to find out.
template <std::floating_point T> struct Options {
  /// Further apart than this they need not be measured. A limit asks for what it wants to keep,
  /// and that is told a lot faster: mostly in one step.
  T enough{std::numeric_limits<T>::infinity()};
  /// How far off the distance may be, >= 0: too small by that much, never too large. For shapes
  /// of your own that are round, which take ever smaller steps; with corners there are only so
  /// many, and this need not be set.
  T tolerance{0};
};

/**
 * @brief The direction in which two shapes were apart the last time.
 *
 * Keep one for each pair of shapes, and give it to distance() or are_apart() again: when the
 * two have not gone far since, they are mostly apart along it still, and one step tells. An old
 * one, that of another pair, or of the same two the other way round, does no harm but takes more
 * steps.
 */
template <Vector V> struct Hint {
  V direction{}; ///< in the world; zero for none
};
} // namespace collision
} // namespace espp
