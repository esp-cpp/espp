#include <cmath>
#include <numbers>

#include "five_bar.hpp"
#include "four_bar.hpp"
#include "joint_map.hpp"
#include "logger.hpp"

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Linkage Example", .level = espp::Logger::Verbosity::INFO});
  constexpr float deg = std::numbers::pi_v<float> / 180.0f;

  {
    logger.info("=== Five-bar ===");
    //! [five bar example]
    // A seat lift: two cranks 170 mm apart, the seat (the tool) on arm A's
    // distal bar, 100 mm past the joint where the two arms meet. Lengths in m.
    using FiveBar = espp::FiveBar<float>;
    using V = espp::Vector2d<float>;
    FiveBar seat({.pivot_a = V(0.0f, 0.0f),
                  .pivot_b = V(0.170f, 0.0f),
                  .proximal_a = 0.310f,
                  .distal_a = 0.170f,
                  .proximal_b = 0.270f,
                  .distal_b = 0.270f,
                  .tool = V(0.100f, 0.0f),
                  // the assembly it is built in: knee A bends counter-clockwise, knee B
                  // clockwise, and the joint closes right of the line knee A -> knee B
                  .bend_a = espp::linkage::Bend::Ccw,
                  .bend_b = espp::linkage::Bend::Cw,
                  .closure = espp::linkage::Side::Right});

    // where must the cranks be for the seat to be at (66, 208.5) mm?
    if (auto pose = seat.inverse(V(0.066f, 0.2085f))) {
      logger.info("inverse: q_a {:.2f} deg, q_b {:.2f} deg", pose->q.x() / deg, pose->q.y() / deg);
      // and back: where is the seat for those crank angles?
      auto check = seat.forward(pose->q);
      logger.info("forward: tool ({:.4f}, {:.4f}) m", check->tool.x(), check->tool.y());
      // what must the motors hold to lift 2000 N there? (ask about the pose just
      // solved: given joint angles, each query solves forward() again)
      auto tau = seat.joint_torques(*pose, V(0.0f, 2000.0f));
      logger.info("holding 2000 N: tau_a {:.1f} N m, tau_b {:.1f} N m", tau->x(), tau->y());
      // how fast must the cranks turn for the seat to rise at 20 mm/s?
      auto rates = *seat.inverse_jacobian(*pose) * V(0.0f, 0.020f);
      logger.info("rising 20 mm/s: q_a {:.3f} rad/s, q_b {:.3f} rad/s", rates.x(), rates.y());
      logger.info("condition number {:.2f}", seat.singularity(*pose).condition);
    }
    // out of reach, or only reachable in another assembly: nothing
    logger.info("(0, 1) m reachable: {}", seat.inverse(V(0.0f, 1.0f)).has_value());
    // every assembly that reaches a point, labelled
    for (const auto &s : seat.inverse_all(V(0.066f, 0.2085f))) {
      logger.info("assembly: knee A {}, knee B {}, joint {}{}",
                  s.bend_a == espp::linkage::Bend::Ccw ? "ccw" : "cw",
                  s.bend_b == espp::linkage::Bend::Ccw ? "ccw" : "cw",
                  s.closure == espp::linkage::Side::Left ? "left" : "right",
                  s.configured ? " (configured)" : "");
    }
    //! [five bar example]
  }

  {
    logger.info("=== Four-bar ===");
    //! [four bar example]
    // A wheel on a swing arm (the rocker), lifted by a crank through a coupler;
    // a lever parallel to the arm keeps the wheel's fork upright. Give the
    // joints as drawn in one pose, m: the lengths and the assembly follow.
    using FourBar = espp::FourBar<float>;
    using V = espp::Vector2d<float>;
    auto config = FourBar::Config::from_points({.pivot_a = V(-0.3250f, 0.1607f),
                                                .pivot_b = V(-0.2350f, 0.1107f),
                                                .crank_pin = V(-0.3547f, 0.2457f),
                                                .joint = V(-0.2604f, 0.2788f),
                                                .tool_pin = V(-0.3935f, 0.1565f), // the fork's pin
                                                .tool = V(-0.4834f, 0.1061f)});   // the wheel
    config.travel = {.min = 65.0f * deg, .max = 261.0f * deg}; // between the machine's stops
    FourBar leg(config);

    // how far must the crank turn to put the wheel 150 mm up?
    if (auto pose = leg.inverse(V(0.0f, 1.0f), 0.150f)) {
      logger.info("inverse: q {:.2f} deg, wheel ({:.4f}, {:.4f}) m", pose->q / deg, pose->tool.x(),
                  pose->tool.y());
      // the crank torque that holds 500 N on the wheel, and how far a small turn
      // moves it (it rises as the crank turns clockwise)
      logger.info("holding 500 N: {:.1f} N m", *leg.joint_torque(*pose, V(0.0f, 500.0f)));
      logger.info("wheel height: {:.2f} mm per degree of the crank",
                  1000.0f * deg * leg.jacobian(*pose)->y());
      logger.info("transmission {:.2f}", leg.singularity(*pose).transmission);
    }
    // the leg does not reach 300 mm
    logger.info("300 mm up reachable: {}", leg.inverse(V(0.0f, 1.0f), 0.300f).has_value());
    //! [four bar example]
  }

  {
    logger.info("=== Joint map ===");
    //! [joint map example]
    // a crank on a 36:1 gearbox, mounted so the motor turns it clockwise,
    // reading 0 with the crank at 180 deg; its travel crosses 180 deg
    espp::JointMap<float> crank{.offset = 180.0f * deg,
                                .gear = 36.0f,
                                .invert = true,
                                .wrap_center = 180.0f * deg,
                                .min = 100.0f * deg,
                                .max = 260.0f * deg};
    // -170 deg is 190 deg: 10 deg past the zero (one motor turn back through
    // the 36:1 gearbox), not 350 deg the other way
    logger.info("link -170 deg -> motor {:.1f} deg", crank.to_motor(-170.0f * deg) / deg);
    logger.info("motor 360 deg -> link {:.1f} deg", crank.to_link(360.0f * deg) / deg);
    logger.info("link 0 deg inside the travel: {}", crank.contains(0.0f));
    // 180 N m on the crank takes -5 N m from the motor (geared 36:1, inverted)
    logger.info("180 N m on the link -> motor {:.1f} N m", crank.to_motor_torque(180.0f));
    //! [joint map example]
  }

  logger.info("Linkage example complete!");
}
