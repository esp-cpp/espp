#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

#include "collision.hpp"
#include "collision_contacts.hpp"
#include "logger.hpp"

//! [collision own shape example]
// A wheel: a disc of some thickness about its body's y axis, with a rounded edge. All a shape
// has to say is which of its points is the furthest one in a direction (without the rounding,
// which is its `radius`).
struct Wheel {
  float disc{0};   // the disc's radius
  float half{0};   // half of its thickness
  float radius{0}; // of its edge
  espp::Vector3f support(const espp::Vector3f &d) const {
    const float across = std::sqrt(d.x() * d.x() + d.z() * d.z());
    const float out = disc / std::max(across, 1e-30f); // (a disc that is not a number shows)
    return espp::Vector3f(d.x() * out, d.y() < 0 ? -half : half, d.z() * out);
  }
};
//! [collision own shape example]

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Collision Example", .level = espp::Logger::Verbosity::INFO});
  constexpr float deg = std::numbers::pi_v<float> / 180.0f;
  namespace collision = espp::collision;

  {
    logger.info("=== In the plane ===");
    //! [collision plane example]
    using V = espp::Vector2f;
    // the outline of a bracket, which can stay in flash, and an arm beside it. Lengths in m
    static constexpr std::array<V, 5> outline{V(0.0f, 0.0f), V(0.2f, 0.0f), V(0.2f, 0.05f),
                                              V(0.05f, 0.2f), V(0.0f, 0.2f)};
    const collision::HullView2<float> bracket{.points = outline, .radius = 0.002f};
    const collision::Capsule2<float> arm{.to = V(0.3f, 0.0f), .radius = 0.02f};
    const collision::Frame2<float> fixed{};
    // turn the arm over toward the bracket until they are less than 10 mm apart. The hint is
    // what makes the next check cheap: keep one for each pair of shapes
    collision::Hint<V> hint;
    for (int angle = 90; angle < 270; angle++) {
      const auto at = collision::Frame2<float>::from({0.4f, 0.2f, angle * deg});
      if (collision::are_apart(bracket, fixed, arm, at, 0.010f, hint))
        continue;
      const auto found = collision::distance(bracket, fixed, arm, at);
      logger.info("at {} deg they are {:.1f} mm apart", angle, found.distance * 1000);
      logger.info("the nearest points: ({:.3f}, {:.3f}) and ({:.3f}, {:.3f})", found.on_a.x(),
                  found.on_a.y(), found.on_b.x(), found.on_b.y());
      break;
    }
    //! [collision plane example]
  }

  {
    logger.info("=== In space ===");
    //! [collision space example]
    using V = espp::Vector3f;
    using Frame = collision::Frame3<float>;
    // a seat that swivels on a base that tilts, and a post beside it
    const collision::Box3<float> seat{.half = V(0.20f, 0.20f, 0.02f), .radius = 0.01f};
    const collision::Capsule3<float> post{
        .from = V(0.28f, 0.0f, -0.5f), .to = V(0.28f, 0.0f, 0.5f), .radius = 0.015f};
    const auto turned = [&](const V &axis, float angle) {
      return Frame::from(V(), espp::Quaternion<float>::from_axis_angle(axis, angle * deg));
    };
    for (float swivel : {0.0f, 15.0f, 30.0f, 45.0f}) {
      const Frame at = turned(V::unit_y(), 20.0f).compose(turned(V::unit_z(), swivel));
      const auto found = collision::distance(seat, at, post, Frame{});
      if (found.known == collision::Known::Exactly)
        logger.info("swivelled {} deg: {:.1f} mm apart", swivel, found.distance * 1000);
      else
        logger.info("swivelled {} deg: the seat is in the post", swivel);
    }
    //! [collision space example]
    // a wheel of one's own over a floor: that goes first, as the much larger one of the two
    const Wheel wheel{.disc = 0.15f, .half = 0.02f, .radius = 0.005f};
    const collision::Box3<float> floor{.half = V(5, 5, 0.1f), .center = V(0, 0, -0.1f)};
    const auto over = collision::distance(floor, Frame{}, wheel, Frame{.origin = V(0, 0, 0.165f)},
                                          {.tolerance = 0.0001f});
    logger.info("the wheel is {:.1f} mm over the floor", over.distance * 1000);
  }

  {
    logger.info("=== In each other ===");
    //! [collision depth example]
    using V = espp::Vector2f;
    // the ground of a game, and a crate that fell into it in the last step
    const collision::Box2<float> ground{.half = V(4.0f, 0.5f), .center = V(0.0f, -0.5f)};
    const collision::Box2<float> crate{.half = V(0.25f, 0.25f)};
    const collision::Frame2<float> fixed{};
    auto at = collision::Frame2<float>::from({0.5f, 0.3f, 30.0f * deg});
    const auto found = collision::signed_distance(ground, fixed, crate, at);
    logger.info("the crate is {:.1f} mm in the ground, at ({:.3f}, {:.3f})", found.distance * -1000,
                found.on_a.x(), found.on_a.y());
    // take it out again the shortest way (a game would stop its fall there as well)
    if (found.distance < 0)
      at.origin -= found.normal * found.distance;
    logger.info("moved to a height of {:.3f} m: {:.1f} mm apart", at.origin.y(),
                collision::distance(ground, fixed, crate, at).distance * 1000);
    //! [collision depth example]
  }

  {
    logger.info("=== On each other ===");
    //! [collision contacts example]
    using V = espp::Vector3f;
    // two crates, one of which lies on the other, turned and not all of it over it
    const collision::Box3<float> crate{.half = V(0.24f, 0.24f, 0.24f), .radius = 0.01f};
    const collision::Frame3<float> below{};
    const auto above = collision::Frame3<float>::from(
        V(0.2f, 0.499f, 0.1f), espp::Quaternion<float>::from_axis_angle(V(0, 1, 0), 20.0f * deg));
    // where they are less than 2 mm apart. A game keeps a Hint for each pair, and gives it as well
    for (const auto &contact : collision::contacts(crate, below, crate, above, 0.002f))
      logger.info("{:.1f} mm in each other at ({:.3f}, {:.3f}, {:.3f})", contact.distance * -1000,
                  contact.position.x(), contact.position.y(), contact.position.z());
    //! [collision contacts example]
  }

  logger.info("Collision example complete!");
}
