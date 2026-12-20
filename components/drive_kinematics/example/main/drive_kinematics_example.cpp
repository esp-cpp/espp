#include <chrono>
#include <cmath>
#include <numbers>
#include <thread>

#include "diff_drive_kinematics.hpp"
#include "logger.hpp"
#include "omni_drive_kinematics.hpp"
#include "planar_odometry.hpp"

using namespace std::chrono_literals;

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "Drive Kinematics Example", .level = espp::Logger::Verbosity::INFO});

  {
    logger.info("=== Differential drive ===");
    //! [diff drive example]
    // a power chair: 17 cm wheels, 56 cm apart, 18:1 gearing, the right motor mirrored
    espp::DiffDriveKinematics chair({.wheel_radius = 0.17f,
                                     .track_width = 0.56f,
                                     .gear_ratio = 18.0f,
                                     .invert_left = false,
                                     .invert_right = true,
                                     .max_motor_speed = 50.0f}); // rad/s at the motor
    auto forward = chair.motor_speeds({.vx = 0.4f, .vy = 0.0f, .wz = 0.0f});
    logger.info("forward 0.4 m/s   -> left {:.2f} rad/s, right {:.2f} rad/s", forward.left,
                forward.right);
    auto spin = chair.motor_speeds({.vx = 0.0f, .vy = 0.0f, .wz = 1.0f});
    logger.info("turn in place     -> left {:.2f} rad/s, right {:.2f} rad/s", spin.left,
                spin.right);
    // too fast for the motors: both are scaled down, so the chair keeps its path
    auto arc = chair.motor_speeds({.vx = 2.0f, .vy = 0.0f, .wz = 0.5f});
    auto kept = chair.twist(arc);
    logger.info("arc (limited)     -> left {:.2f} rad/s, right {:.2f} rad/s: vx {:.3f} m/s, wz "
                "{:.3f} rad/s",
                arc.left, arc.right, kept.vx, kept.wz);
    //! [diff drive example]
  }

  {
    logger.info("=== Omni-wheel drive ===");
    //! [omni drive example]
    // three omni wheels 120 degrees apart, 20 cm from the centre, each pushing tangentially
    espp::OmniDriveKinematics<3>::Config config;
    for (int i = 0; i < 3; i++) {
      const float a = static_cast<float>(i * 2.0 * std::numbers::pi / 3.0);
      config.wheels[i] = {.x = 0.2f * std::cos(a),
                          .y = 0.2f * std::sin(a),
                          .roll_direction = a + static_cast<float>(std::numbers::pi / 2),
                          .radius = 0.05f};
    }
    espp::OmniDriveKinematics<3> kiwi(config);
    logger.info("full rank: {}", kiwi.is_full_rank());
    for (auto twist : {espp::Twist2d{0.3f, 0.0f, 0.0f}, espp::Twist2d{0.0f, 0.3f, 0.0f},
                       espp::Twist2d{0.0f, 0.0f, 1.0f}}) {
      auto motors = kiwi.motor_speeds(twist);
      auto estimate = kiwi.estimate(motors);
      // (to 3 places, rounding noise shown as 0: the estimate's last digits are float rounding)
      auto r = [](float v) { return std::abs(v) < 5e-4f ? 0.0f : v; };
      logger.info("({:.1f}, {:.1f}, {:.1f}) -> {:.2f}, {:.2f}, {:.2f} rad/s -> ({:.3f}, {:.3f}, "
                  "{:.3f}), residual {:.3f}",
                  twist.vx, twist.vy, twist.wz, motors[0], motors[1], motors[2],
                  r(estimate.twist.vx), r(estimate.twist.vy), r(estimate.twist.wz),
                  r(estimate.residual));
    }
    //! [omni drive example]
  }

  {
    logger.info("=== Odometry ===");
    //! [odometry example]
    espp::DiffDriveKinematics::Config geometry{
        .wheel_radius = 0.17f, .track_width = 0.56f, .gear_ratio = 18.0f, .invert_right = true};
    espp::DiffDriveKinematics chair(geometry);
    // a jump of more than 10 rad between updates (a wrapped count, say) is a
    // resync, not motion: well above the 2.1 rad a motor turns in a step here
    espp::DiffDriveOdometry odometry({.kinematics = geometry, .max_step_angle = 10.0});
    // drive a 2 m radius arc (1 m/s, 0.5 rad/s) for pi seconds: a quarter circle
    auto motors = chair.motor_speeds({.vx = 1.0f, .vy = 0.0f, .wz = 0.5f});
    double left = 0.0,
           right = 0.0; // the motors' multiturn angles, as their controllers report them
    const double dt = 0.02;
    odometry.update(left, right);
    for (double t = 0.0; t < std::numbers::pi - 1e-9; t += dt) {
      const double step = std::min(dt, std::numbers::pi - t);
      left += motors.left * step;
      right += motors.right * step;
      odometry.update(left, right);
    }
    const auto &pose = odometry.pose();
    logger.info("after a quarter circle: x {:.4f} m, y {:.4f} m, yaw {:.4f} rad", pose.x, pose.y,
                pose.yaw);
    //! [odometry example]
  }

  logger.info("Drive kinematics example complete!");

  while (true) {
    std::this_thread::sleep_for(1s);
  }
}
