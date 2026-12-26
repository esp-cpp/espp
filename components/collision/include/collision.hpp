#pragma once

#include <algorithm>
#include <cmath>

#include "collision_shapes.hpp"
#include "collision_types.hpp"
#include "detail/gjk.hpp"

namespace espp {
namespace collision {
namespace detail {
/// How far apart two shapes are, with their radii.
template <bool kDeep, Vector V, Shape<V> A, Shape<V> B>
Distance<V> between_surfaces(const A &a, const Frame<V> &frame_a, const B &b,
                             const Frame<V> &frame_b, const Options<ScalarOf<V>> &options,
                             Hint<V> &hint) {
  using T = ScalarOf<V>;
  const T radius_a = a.radius, radius_b = b.radius, radii = radius_a + radius_b;
  if (!(radius_a >= 0 && radius_b >= 0 && std::isfinite(radii)))
    return {};
  Distance<V> found = between<kDeep>(a, frame_a, b, frame_b, hint.direction, options.enough + radii,
                                     options.tolerance, false);
  if (found.known == Known::Nothing)
    return found;
  found.distance -= radii;
  found.normal = frame_a.turn_to_world(found.normal);
  hint.direction = found.normal;
  if (kDeep || found.known == Known::Exactly) {
    found.on_a = frame_a.to_world(found.on_a) + found.normal * radius_a;
    found.on_b = frame_a.to_world(found.on_b) - found.normal * radius_b;
  }
  return found;
}
} // namespace detail

/**
 * @brief How far apart two convex shapes are.
 *
 * It finds the distance between their cores (the algorithm of Gilbert, Johnson and Keerthi) and
 * takes their radii off. Where the cores overlap it says only that: signed_distance() says how
 * deep. What it returns is how far apart they are along one direction, so it
 * is never more than the distance, but for rounding: a check that they keep their distance does
 * not pass because something was not measured well enough.
 *
 * It does not allocate, and the shapes and frames stay as they are, so any number of tasks may
 * use them. Only the hint is written: give each task its own.
 *
 * Everything is in one unit of length, whichever (with shapes from 1e-9 to 1e9 of it). In float
 * the distance rounds by about a millionth of the shapes' size, of how far they reach from their
 * bodies' origins and of how far they are apart. How far they are from the world's origin does not
 * matter more than it does to the frames themselves.
 *
 * Give the larger shape first where one is a lot larger, such as a floor, with its large sides
 * along the axes of its body and that body not tilted. Its size does not make a distance too large
 * then. As the second one, tilted, or as a Hull that slopes it does: what is up to 2 mm into a
 * floor of 2 km may be told to be apart from it, and an endless one lets anything through. So make
 * none endless. As the first one it refuses more and more that is apart.
 *
 * In float, cores that are nearly touching, to about 1/10000 of their size, are now and then told
 * to be nearer than they are, which refuses a limit that they keep. The radii are not a part of
 * the core, so to give shapes one of about that much and make them smaller by it avoids that.
 *
 * \section collision_ex1 In the plane
 * \snippet collision_example.cpp collision plane example
 * \section collision_ex2 In space
 * \snippet collision_example.cpp collision space example
 * \section collision_ex3 A shape of your own
 * \snippet collision_example.cpp collision own shape example
 *
 * @param a One shape.
 * @param frame_a Where its body is.
 * @param b The other shape. It need not be of the same type.
 * @param frame_b Where that one's body is.
 * @param options When to stop.
 * @param hint The direction to try first; it is set to the one found.
 * @return How far apart they are, and what that is worth.
 */
template <Vector V, Shape<V> A, Shape<V> B>
[[nodiscard]] Distance<V> distance(const A &a, const Frame<V> &frame_a, const B &b,
                                   const Frame<V> &frame_b, const Options<ScalarOf<V>> &options,
                                   Hint<V> &hint) {
  return detail::between_surfaces<false>(a, frame_a, b, frame_b, options, hint);
}

/// @brief distance() with no hint: for two shapes that are asked about once.
/// @param a One shape.
/// @param frame_a Where its body is.
/// @param b The other shape.
/// @param frame_b Where that one's body is.
/// @param options When to stop.
/// @return How far apart they are, and what that is worth.
template <Vector V, Shape<V> A, Shape<V> B>
[[nodiscard]] Distance<V> distance(const A &a, const Frame<V> &frame_a, const B &b,
                                   const Frame<V> &frame_b,
                                   const Options<ScalarOf<V>> &options = {}) {
  Hint<V> none;
  return distance(a, frame_a, b, frame_b, options, none);
}

/**
 * @brief distance(), and where two shapes overlap how deep: less than 0 by the length of the
 *        shortest move that takes them apart.
 *
 * To move the second shape by `-distance` along `normal`, or the first one against it, is such a
 * move: they touch then, but for rounding. So it is for a game or a simulation, which pushes
 * things apart that got into each other, at the point between `on_a` and `on_b`. It is one point:
 * a box that lies flat on a floor has more, which contacts() tells (in collision_contacts.hpp).
 *
 * It goes on from where distance() finds that they overlap, with the expanding polytope algorithm
 * (EPA). As before, what it returns is how far apart they are along one direction, and any
 * move along a direction that takes them apart is at least as long as the shortest: if it is not
 * found out exactly (Known::AtLeast) they are told to be deeper in each other than they are, never
 * less deep, and the move still takes them apart. It is so for shapes of your own whose
 * cores are round, which have no last step (Options::tolerance ends them sooner), and now and then
 * for hulls of many corners, as it keeps no more than 32 of what it looks at. Others nearly always
 * come out Known::Exactly. The roundness of a Ball and a Capsule is their radius, which costs
 * nothing.
 *
 * It never returns Known::Overlap. While shapes are apart it takes as long as distance(), and
 * when they overlap mostly 2 to 6 times that, and more for two round cores. It needs more stack,
 * up to 4.6 KB in space and 2.4 KB in the plane, in float: the 4 KB that a Task has when it is not
 * told are not enough. Code that does not call it does not have it in its flash either.
 *
 * \section collision_ex4 Shapes that overlap
 * \snippet collision_example.cpp collision depth example
 *
 * @param a One shape.
 * @param frame_a Where its body is.
 * @param b The other shape. It need not be of the same type.
 * @param frame_b Where that one's body is.
 * @param options When to stop. With Options::enough below 0 how deep they are is not measured
 *        any more once it is shown to be less than that.
 * @param hint The direction to try first; it is set to the one found.
 * @return How far apart they are, and what that is worth.
 */
template <Vector V, Shape<V> A, Shape<V> B>
[[nodiscard]] Distance<V> signed_distance(const A &a, const Frame<V> &frame_a, const B &b,
                                          const Frame<V> &frame_b,
                                          const Options<ScalarOf<V>> &options, Hint<V> &hint) {
  return detail::between_surfaces<true>(a, frame_a, b, frame_b, options, hint);
}

/// @brief signed_distance() with no hint: for two shapes that are asked about once.
/// @param a One shape.
/// @param frame_a Where its body is.
/// @param b The other shape.
/// @param frame_b Where that one's body is.
/// @param options When to stop.
/// @return How far apart they are, and what that is worth.
template <Vector V, Shape<V> A, Shape<V> B>
[[nodiscard]] Distance<V> signed_distance(const A &a, const Frame<V> &frame_a, const B &b,
                                          const Frame<V> &frame_b,
                                          const Options<ScalarOf<V>> &options = {}) {
  Hint<V> none;
  return signed_distance(a, frame_a, b, frame_b, options, none);
}

/**
 * @brief Whether two convex shapes keep their distance: the fastest way to check a limit. It
 *        stops as soon as it is certain either way. For shapes that were apart the last time,
 *        and are along the hint still, that is in one step and without a root or a division.
 * @param a One shape.
 * @param frame_a Where its body is.
 * @param b The other shape.
 * @param frame_b Where that one's body is.
 * @param keep How far apart they have to be. With 0 they may touch, and with less what their
 *        radii add may overlap by that much, but never their cores.
 * @param hint The direction to try first; it is set to the one found.
 * @return Whether they are that far apart or further. False as well when nothing is known
 *         (Known::Nothing): true is only said of what was shown.
 */
template <Vector V, Shape<V> A, Shape<V> B>
[[nodiscard]] bool are_apart(const A &a, const Frame<V> &frame_a, const B &b,
                             const Frame<V> &frame_b, ScalarOf<V> keep, Hint<V> &hint) {
  using T = ScalarOf<V>;
  const T radius_a = a.radius, radius_b = b.radius, cores = keep + radius_a + radius_b;
  if (!(radius_a >= 0 && radius_b >= 0 && std::isfinite(cores)))
    return false;
  const T enough = std::max(cores, T(0));
  const Distance<V> found =
      detail::between(a, frame_a, b, frame_b, hint.direction, enough, T(0), true);
  if (found.known == Known::Nothing)
    return false;
  hint.direction = frame_a.turn_to_world(found.normal);
  return found.distance >= enough;
}

/// @brief are_apart() with no hint: for two shapes that are asked about once.
/// @param a One shape.
/// @param frame_a Where its body is.
/// @param b The other shape.
/// @param frame_b Where that one's body is.
/// @param keep How far apart they have to be, as above.
/// @return Whether they are that far apart or further.
template <Vector V, Shape<V> A, Shape<V> B>
[[nodiscard]] bool are_apart(const A &a, const Frame<V> &frame_a, const B &b,
                             const Frame<V> &frame_b, ScalarOf<V> keep = 0) {
  Hint<V> none;
  return are_apart(a, frame_a, b, frame_b, keep, none);
}
} // namespace collision
} // namespace espp
