#include <chrono>
#include <thread>
#include <vector>

#include "angle.hpp"
#include "bezier.hpp"
#include "fast_math.hpp"
#include "gaussian.hpp"
#include "logger.hpp"
#include "matrix.hpp"
#include "pose2d.hpp"
#include "quaternion.hpp"
#include "range_mapper.hpp"
#include "units.hpp"
#include "vector2d.hpp"
#include "vector3d.hpp"

using namespace std::chrono_literals;

extern "C" void app_main(void) {
  espp::Logger logger({.tag = "math_example", .level = espp::Logger::Verbosity::INFO});
  logger.info("=== bezier ===");
  {
    //! [bezier example]
    using Bezier = espp::Bezier<espp::Vector2f>;
    std::array<espp::Vector2f, 4> control_points = {espp::Vector2f(6, 220), espp::Vector2f(62, 115),
                                                    espp::Vector2f(176, 151),
                                                    espp::Vector2f(217, 50)};
    Bezier bezier(Bezier::Config{.control_points = control_points});
    std::array<float, 4> weights = {0.5f, 2.0f, 0.5f, 2.0f};
    Bezier rational_bezier(
        Bezier::WeightedConfig{.control_points = control_points, .weights = weights});
    // NOTE: this is the built-in log format for pyqtgraph
    fmt::print("\"bezier_x\",\"bezier_y\",\"rational bezier_x\",\"rational bezier_y\"\n");
    float t = 0;
    while (t < 1.0f) {
      auto p0 = bezier(t);
      auto p1 = rational_bezier(t);
      fmt::print("{},{},{},{}\n", p0.x(), p0.y(), p1.x(), p1.y());
      t += 0.05f;
    }
    //! [bezier example]
  }

  logger.info("=== fast math ===");
  {
    //! [fast_ln example]
    float x = 3.0f;
    auto slow = logf(x);
    auto fast = espp::fast_ln(x);
    auto diff = std::abs(slow - fast);
    fmt::print("ln({}) = {} (slow), {} (fast), diff = {}\n", x, slow, fast, diff);
    //! [fast_ln example]
  }
  {
    //! [fast_inv_sqrt example]
    float x = 3.0f;
    auto slow = sqrtf(x);
    auto fast = 1.0f / espp::fast_inv_sqrt(x);
    auto diff = std::abs(slow - fast);
    fmt::print("sqrt({}) = {} (slow), {} (fast), diff = {}\n", x, slow, fast, diff);
    //! [fast_sqrt example]
  }
  {
    //! [fast_sin example]
    float x = 3.0f;
    auto slow = sinf(x);
    auto fast = espp::fast_sin(x);
    auto diff = std::abs(slow - fast);
    fmt::print("sin({}) = {} (slow), {} (fast), diff = {}\n", x, slow, fast, diff);
    //! [fast_sin example]
  }
  {
    //! [fast_cos example]
    float x = 3.0f;
    auto slow = cosf(x);
    auto fast = espp::fast_cos(x);
    auto diff = std::abs(slow - fast);
    fmt::print("cos({}) = {} (slow), {} (fast), diff = {}\n", x, slow, fast, diff);
    //! [fast_cos example]
  }

  logger.info("=== gaussian ===");
  {
    {
      //! [gaussian example]
      std::array<float, 4> gammas = {
          0.10f,
          0.15f,
          0.20f,
          0.25f,
      };
      espp::Gaussian gaussian({
          .gamma = gammas[0],
          .alpha = 1.0f, // default
          .beta = 0.5f,  // default
      });
      float t = 0;
      fmt::print("% t");
      for (auto g : gammas) {
        fmt::print(", gaussian({})", g);
      }
      fmt::print("\n");
      float increment = 0.05f;
      int num_increments = 1.0f / increment;
      for (int i = 0; i <= num_increments; i++) {
        fmt::print("{}", t);
        for (auto g : gammas) {
          // update the gamma
          gaussian.set_gamma(g);
          // evaluate it
          float v = gaussian(t);
          // print it
          fmt::print(", {}", v);
        }
        fmt::print("\n");
        t += increment;
      }
      //! [gaussian example]
    }

    {
      //! [gaussian fade in fade out example]
      std::array<float, 8> gammas = {
          0.10f, 0.15f, 0.20f, 0.25f, 0.30f, 0.35f, 0.40f, 0.45f,
      };
      espp::Gaussian fade_in({
          .gamma = gammas[0],
          .alpha = 1.0f, // default
          .beta = 1.0f,  // default
      });
      espp::Gaussian fade_out({
          .gamma = gammas[0],
          .alpha = 1.0f, // default
          .beta = 0.0f,  // default
      });
      float t = 0;
      fmt::print("% t");
      for (auto g : gammas) {
        fmt::print(", fade_in({}), fade_out({})", g, g);
      }
      fmt::print("\n");
      float increment = 0.05f;
      int num_increments = 1.0f / increment;
      for (int i = 0; i <= num_increments; i++) {
        fmt::print("{}", t);
        for (auto g : gammas) {
          // update the gamma
          fade_in.set_gamma(g);
          fade_out.set_gamma(g);
          // evaluate it
          float in = fade_in(t);
          float out = fade_out(t);
          // print it
          fmt::print(", {}, {}", in, out);
        }
        fmt::print("\n");
        t += increment;
      }
      //! [gaussian fade in fade out example]
    }
  }

  logger.info("=== range mapper ===");
  {
    //! [range_mapper example]
    static constexpr float deadband = 12.0f;
    static constexpr float min = 0.0f;
    static constexpr float center = 127.0f;
    static constexpr float max = 255.0f;
    // Default will have output range [-1, 1]
    espp::RangeMapper<float> rm(
        {.center = center, .center_deadband = deadband, .minimum = min, .maximum = max});
    // You can explicitly set output center/range. In this case the output will
    // be in the range [0, 1024]
    espp::RangeMapper<float> rm2({.center = center,
                                  .center_deadband = deadband,
                                  .minimum = min,
                                  .maximum = max,
                                  .output_center = 512,
                                  .output_range = 512});
    // You can also use a non-centered input distribution.
    espp::FloatRangeMapper rm3({.center = center / 2,
                                .center_deadband = deadband,
                                .minimum = min,
                                .maximum = max,
                                .output_center = 512,
                                .output_range = 512});
    // You can even invert the ouput distribution, and add a deadband around the
    // min/max values
    espp::FloatRangeMapper rm4({
        .center = max,                      // test uni-directional mapping
        .center_deadband = deadband / 2.0f, // test different deadband around center / range
        .minimum = min,
        .maximum = max,
        .range_deadband = deadband,
        .invert_output = true,
    });
    // make a vector of float values min - 10 to max + 10 in increments of 5
    std::vector<float> vals;
    static constexpr float increment = deadband / 3.0f;
    static constexpr float oob_range = deadband * 3.0f;
    for (float v = min - oob_range; v <= max + oob_range; v += increment) {
      vals.push_back(v);
    }
    // ensure that very small values around center, max, and min are mapped to
    // 0, 1, and -1 respectively
    vals.push_back(center - 0.0001f);
    vals.push_back(center - 0.00001f);
    vals.push_back(center - 0.000001f);
    vals.push_back(center - std::numeric_limits<float>::epsilon());
    vals.push_back(center + 0.0001f);
    vals.push_back(center + 0.00001f);
    vals.push_back(center + 0.000001f);
    vals.push_back(center + std::numeric_limits<float>::epsilon());
    vals.push_back(max - 0.0001f);
    vals.push_back(max - 0.00001f);
    vals.push_back(max - 0.000001f);
    vals.push_back(max - std::numeric_limits<float>::epsilon());
    vals.push_back(max + 0.0001f);
    vals.push_back(max + 0.00001f);
    vals.push_back(max + 0.000001f);
    vals.push_back(max + std::numeric_limits<float>::epsilon());
    vals.push_back(min - 0.0001f);
    vals.push_back(min - 0.00001f);
    vals.push_back(min - 0.000001f);
    vals.push_back(min - std::numeric_limits<float>::epsilon());
    vals.push_back(min + 0.0001f);
    vals.push_back(min + 0.00001f);
    vals.push_back(min + 0.000001f);
    vals.push_back(min + std::numeric_limits<float>::epsilon());

    std::sort(vals.begin(), vals.end());

    // test the mapping and unmapping
    fmt::print(
        "% value, mapped [0;255] to [-1;1], unmapped [-1;1] to [0;255], mapped [0;255] to "
        "[0;1024], unmapped [0;1024] to [0;255], mapped [0;255] to [1024;0], unmapped [1024;0] to "
        "[0;255], mapped [0;255] to inverted [1;-1], unmapped inverted [1;-1] to [0;255]\n");
    for (const auto &v : vals) {
      fmt::print("{}, {}, {}, {}, {}, {}, {}, {}, {}\n", v, rm.map(v), rm.unmap(rm.map(v)),
                 rm2.map(v), rm2.unmap(rm2.map(v)), rm3.map(v), rm3.unmap(rm3.map(v)), rm4.map(v),
                 rm4.unmap(rm4.map(v)));
    }
    //! [range_mapper example]
  }

  logger.info("=== vector2d ===");
  {
    //! [vector2d example]
    fmt::print("--- uint8_t vector ---\n");
    espp::Vector2u8 v8(2, 3);
    fmt::print("original:       {}\n", v8);
    auto v8_2 = v8;
    v8 = uint8_t(2) * v8; // NOTE: need explicit cast to avoid ambiguity with auto type
    v8 /= 2;
    v8 += espp::Vector2u8(0, 1);
    v8 -= espp::Vector2u8(0, 1);
    fmt::print("should be same: {}, {}\n", v8, v8_2);
    // for good measure, print all the comparisons
    fmt::print("       v == v2: {}\n", v8 == v8_2);
    fmt::print("       v != v2: {}\n", v8 != v8_2);
    fmt::print("       v <  v2: {}\n", v8 < v8_2);
    fmt::print("       v <= v2: {}\n", v8 <= v8_2);
    fmt::print("       v >  v2: {}\n", v8 > v8_2);
    fmt::print("       v >= v2: {}\n", v8 >= v8_2);
    fmt::print("magnitude:      {}\n", v8.magnitude());
    fmt::print("normalized:     {}\n", v8.normalized());

    fmt::print("--- float vector ---\n");
    espp::Vector2f v(1, 1);
    fmt::print("original:       {}\n", v);
    auto v2 = v;
    v = 2.0f * v;
    v /= 2.0f;
    v += espp::Vector2f(0, 1);
    v -= espp::Vector2f(0, 1);
    fmt::print("should be same: {}, {}\n", v, v2);
    // for good measure, print all the comparisons
    fmt::print("       v == v2: {}\n", v == v2);
    fmt::print("       v != v2: {}\n", v != v2);
    fmt::print("       v <  v2: {}\n", v < v2);
    fmt::print("       v <= v2: {}\n", v <= v2);
    fmt::print("       v >  v2: {}\n", v > v2);
    fmt::print("       v >= v2: {}\n", v >= v2);
    fmt::print("magnitude:      {}\n", v.magnitude());
    fmt::print("normalized:     {}\n", v.normalized());
    fmt::print("norm mag:       {}\n", v.normalized().magnitude());
    fmt::print("rotated -pi/2:  {}\n", v.rotated(-M_PI_2));
    // now compute the angle and signed angle between two vectors
    auto rotated = v.rotated(-M_PI_2);
    fmt::print("angle:          {}\n", v.angle(rotated));
    fmt::print("signed angle:   {}\n", v.signed_angle(rotated));
    fmt::print("actual angle:   {}\n", -M_PI_2);
    // now test inv_magnitude on it
    fmt::print("inv_magnitude:  {}\n", rotated.inv_magnitude());
    // and show that it produces the correct normalized vector
    fmt::print("normalized (fast):     {}\n", rotated * rotated.inv_magnitude());
    // and that that's (close enough to) the same as the normalized vector
    fmt::print("normalized (slow):     {}\n", rotated.normalized());
    //! [vector2d example]
  }

  logger.info("=== vector3d ===");
  {
    //! [vector3d example]
    espp::Vector3f a(1, 2, 3);
    espp::Vector3f b(-2, 0.5f, 4);
    fmt::print("a:              {}\n", a);
    fmt::print("b:              {}\n", b);
    fmt::print("a + b:          {}\n", a + b);
    fmt::print("2 * a:          {}\n", 2.0f * a);
    fmt::print("a . b:          {}\n", a.dot(b));
    fmt::print("a x b:          {}\n", a.cross(b));
    fmt::print("|a|:            {}\n", a.magnitude());
    fmt::print("a normalized:   {}\n", a.normalized());
    fmt::print("angle(a, b):    {} rad\n", a.angle(b));
    fmt::print("a onto z:       {}\n", a.projected_onto(espp::Vector3f::unit_z()));
    //! [vector3d example]
  }

  logger.info("=== quaternion ===");
  {
    //! [quaternion example]
    using Q = espp::Quaternionf;
    using V = espp::Vector3f;
    // roll, pitch and yaw (radians), applied as intrinsic Z-Y-X like ROS's tf2
    Q q = Q::from_euler(0.1f, -0.2f, 1.5f);
    auto e = q.to_euler();
    fmt::print("q:              {}\n", q);
    fmt::print("rpy:            {}, {}, {}\n", e.roll, e.pitch, e.yaw);
    fmt::print("q * x:          {}\n", q.rotate(V::unit_x()));
    // a quarter turn about z takes x to y
    Q quarter = Q::from_axis_angle(V::unit_z(), static_cast<float>(M_PI_2));
    fmt::print("quarter * x:    {}\n", quarter * V::unit_x());
    // a body's tilt from the gravity its accelerometer measures (at rest)
    V accel(0.5f, -0.3f, 9.7f); // m/s^2, the reaction to gravity: "up" in the body
    Q tilt = Q::from_two_vectors(accel, V::unit_z());
    fmt::print("tilt:           {} rad\n", tilt.to_axis_angle().angle);
    // tilt (swing) and the turn about the vertical (twist), separated
    auto st = q.swing_twist(V::unit_z());
    fmt::print("twist about up: {} rad\n", st.twist.to_euler().yaw);
    fmt::print("lean:           {} rad\n", st.swing.to_axis_angle().angle);
    // integrate a gyroscope's body rate: 0.5 rad/s about z for 1 s
    Q heading = Q::identity();
    for (int i = 0; i < 100; i++) {
      heading = heading.integrated(V(0, 0, 0.5f), 0.01f);
    }
    fmt::print("integrated:     {} rad\n", heading.to_euler().yaw);
    fmt::print("slerp halfway:  {}\n", Q::slerp(Q::identity(), quarter, 0.5f));
    //! [quaternion example]
  }

  logger.info("=== angle ===");
  {
    //! [angle example]
    // wrap to [-pi, pi] or [0, 2 pi), and the shortest way between two headings
    fmt::print("wrap(4 rad):          {} rad\n", espp::wrap_angle(4.0f));
    fmt::print("wrap_positive(-1):    {} rad\n", espp::wrap_angle_positive(-1.0f));
    fmt::print("170 deg -> -170 deg:  {} deg\n",
               espp::rad_to_deg(
                   espp::angle_difference(espp::deg_to_rad(170.0f), espp::deg_to_rad(-170.0f))));
    // read a joint whose travel crosses +-pi continuously, about its middle
    float middle = espp::deg_to_rad(180.0f);
    fmt::print("unwrap(-175 deg):     {} deg\n",
               espp::rad_to_deg(espp::unwrap_angle(espp::deg_to_rad(-175.0f), middle)));
    //! [angle example]
  }

  logger.info("=== units ===");
  {
    //! [units example]
    using namespace espp::unit_literals;
    using namespace std::chrono_literals;
    // what a drawing, a datasheet and a scale say, as the plain SI numbers espp takes
    struct Arm {
      float length; // m
      float limit;  // rad
      float load;   // N
    };
    const Arm arm{.length = 12.2_in, .limit = 95_deg, .load = 450_lbf};
    fmt::print("arm:                  {} m, {} rad, {} N\n", arm.length, arm.limit, arm.load);
    // quantities multiply and divide into others
    const float torque = 450_lbf * 6_in, turning = 3000_rpm / 9, speed = 300_mm / 1.5s;
    fmt::print("torque, speeds:       {} N m, {} rad/s, {} m/s\n", torque, turning, speed);
    // and back again: divide by the unit to have a number of it
    fmt::print("arm:                  {} mm, {} deg, {} lbf\n", arm.length / 1_mm,
               arm.limit / 1_deg, arm.load / 1_lbf);
    const int frequency_mhz = 5.8_GHz / 1_MHz;
    // a reading, from a sensor that gives degrees
    float angle = 95.0f;
    angle *= 1_deg;
    fmt::print("reading:              {} rad\n", angle);
    fmt::print("5.8 GHz:              {} MHz\n", frequency_mhz);
    //! [units example]
  }

  logger.info("=== pose2d ===");
  {
    //! [pose2d example]
    // a robot at (1, 2) facing +y, and a sensor mounted 0.2 m ahead of its center
    espp::Pose2d robot{.x = 1.0, .y = 2.0, .yaw = M_PI_2};
    espp::Pose2d sensor_on_robot{.x = 0.2, .y = 0.0, .yaw = 0.0};
    espp::Pose2d sensor = robot * sensor_on_robot;
    fmt::print("sensor in the world:  {}\n", sensor);
    // a point the sensor sees 1 m ahead of it, in the world
    fmt::print("seen point:           {}\n", sensor.transform(espp::Vector2f64(1.0, 0.0)));
    // where a goal is relative to the robot
    espp::Pose2d goal{.x = 3.0, .y = 2.0, .yaw = 0.0};
    fmt::print("goal from the robot:  {}\n", robot.between(goal));
    // drive a quarter circle of radius 1 m (a body displacement, exactly)
    espp::Twist2d arc{
        .vx = static_cast<float>(M_PI_2), .vy = 0.0f, .wz = static_cast<float>(M_PI_2)};
    fmt::print("after the arc:        {}\n", robot.moved_by(arc));
    //! [pose2d example]
  }

  logger.info("=== matrix ===");
  {
    //! [matrix example]
    // solve a 3x3 system, and invert it
    espp::Matrix3f64 a(std::array<double, 9>{4, -2, 1, -2, 4, -2, 1, -2, 4});
    espp::ColumnVector<double, 3> b(std::array<double, 3>{11, -16, 17});
    if (auto x = a.solve(b)) {
      fmt::print("a x = b:              x = {}\n", *x);
    }
    fmt::print("det(a):               {}\n", a.determinant());
    // a 2-link arm's Jacobian, and the joint step toward a target with damped
    // least squares (stays bounded near a singularity)
    espp::Matrix2f64 jacobian(std::array<double, 4>{-0.5, -0.2, 0.9, 0.3});
    espp::ColumnVector<double, 2> error(std::array<double, 2>{0.01, -0.02});
    if (auto step = espp::damped_least_squares(jacobian, error, 0.05)) {
      fmt::print("joint step:           {}\n", *step);
    }
    //! [matrix example]
  }

  logger.info("=== Linear Interpolation ===");
  {
    //! [lerp example]
    // simple lerp
    float a = 0.0f;
    float b = 1.0f;
    float t = 0.5f;
    float v = espp::lerp(a, b, t);
    float inv_lerp = espp::inv_lerp(a, b, v);
    fmt::print("lerp({}, {}, {}) = {}\n", a, b, t, v);
    fmt::print("inv_lerp({}, {}, {}) = {}\n", a, b, v, inv_lerp);

    // more complex lerp
    a = 3540.0f;
    b = 4350.0f;
    t = 0.5f;
    v = espp::lerp(a, b, t);
    inv_lerp = espp::inv_lerp(a, b, v);
    fmt::print("lerp({}, {}, {}) = {}\n", a, b, t, v);
    fmt::print("inv_lerp({}, {}, {}) = {}\n", a, b, v, inv_lerp);
    //! [lerp example]
  }

  logger.info("=== Piecewise Linear Interpolation ===");
  {
    //! [piecewise linear example]
    std::vector<std::pair<float, float>> points = {
        // clang-format off
      // battery voltage (mV), battery percent (%)
      {3500, 0},
      {3700, 30},
      {4000, 50},
      {4350, 75},
      {4500, 100},
        // clang-format on
    };
    fmt::print("points: {}\n", points);
    for (int i = 3000; i < 5000; i += 100) {
      float percent = espp::piecewise_linear(points, (float)i);
      fmt::print("battery voltage: {} mV -> {:.2f} %\n", i, percent);
    }

    // approximations from
    // https://support.xbox.com/en-US/help/hardware-network/accessories/adjusting-the-xbox-stick-settings-in-the-accessories-app
    std::vector<std::pair<float, float>> instant = {
        // clang-format off
      // input (x), output (y)
      {0, 0},
      {0.2, 0.2},
      {0.2, 0.4},
      {1, 1},
        // clang-format on
    };
    std::array<std::pair<float, float>, 4> aggressive = {{
        // clang-format off
      // input (x), output (y)
      {0, 0},
      {0.2, 0.2},
      {0.6, 0.8},
      {1, 1},
        // clang-format on
    }};
    std::vector<std::pair<float, float>> delayed = {
        // clang-format off
      // input (x), output (y)
      {0, 0},
      {0.2, 0.2},
      {0.8, 0.6},
      {1, 1},
        // clang-format on
    };
    fmt::print("points: {}\n", points);
    fmt::print("% x, instant, aggressive, delayed\n");
    for (float x = 0; x <= 1.0f; x += 0.01f) {
      float y1 = espp::piecewise_linear(instant, x);
      float y2 = espp::piecewise_linear(aggressive, x);
      float y3 = espp::piecewise_linear(delayed, x);
      fmt::print("{}, {}, {}, {}\n", x, y1, y2, y3);
    }

    //! [piecewise linear example]
  }

  logger.info("Math example complete!");

  while (true) {
    std::this_thread::sleep_for(1s);
  }
}
