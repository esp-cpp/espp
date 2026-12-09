// espp::TrajectoryPlanner end to end, through the installed library.
//
// Most checks step the planner by hand: a ManualPlanner runs the planner in
// manual mode (Config::auto_start false, no timer) and calls update(dt) at
// exactly the planning period, so the
// velocity and acceleration bounds are measured with the real time step and
// the results do not depend on how busy the machine is. (The previous
// version timed the output callback with the wall clock, so a late or
// coalesced callback read as an acceleration spike and the test failed on
// loaded CI runners.) The per-axis maths has its own host test,
// components/trajectory_planner/test.
//
// The last check runs the planner's real timer and callback task, as an
// application does, and only asserts what does not depend on timing: the
// callback fires, every output is within the velocity limit, and stop()
// brings the planner to rest. It runs under TSan in host_sanitizers.yml.

#define NOMINMAX // prevent Windows.h from defining min/max macros
#include "trajectory_planner.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <thread>

using namespace std::chrono_literals;

namespace {

constexpr float kDt = 0.020f; // the planning period, s

// The planner in manual mode, stepped by hand instead of by its timer.
class ManualPlanner : public espp::TrajectoryPlanner {
public:
  explicit ManualPlanner(const Config &config)
      : espp::TrajectoryPlanner(manual(config)) {}
  void step(float dt = kDt) { update(dt); }

private:
  static Config manual(Config config) {
    config.auto_start = false; // no timer: this test drives update() itself
    return config;
  }
};

// Peak speeds and accelerations of a run, the accelerations split by phase.
struct Stats {
  float max_v{0}, max_w{0};
  float max_a_v_drv{0}, max_a_w_drv{0};
  float max_a_v_stp{0}, max_a_w_stp{0};
  float prev_v{0}, prev_w{0};
  bool stopping{false};

  void record(const espp::TrajectoryPlanner::MotionCommand &cmd) {
    const float a_v = std::abs(cmd.linear_velocity - prev_v) / kDt;
    const float a_w = std::abs(cmd.angular_velocity - prev_w) / kDt;
    if (stopping) {
      max_a_v_stp = std::max(max_a_v_stp, a_v);
      max_a_w_stp = std::max(max_a_w_stp, a_w);
    } else {
      max_a_v_drv = std::max(max_a_v_drv, a_v);
      max_a_w_drv = std::max(max_a_w_drv, a_w);
    }
    max_v = std::max(max_v, std::abs(cmd.linear_velocity));
    max_w = std::max(max_w, std::abs(cmd.angular_velocity));
    prev_v = cmd.linear_velocity;
    prev_w = cmd.angular_velocity;
  }
  // step `n` planning periods, recording each output
  void run(ManualPlanner &planner, int n) {
    for (int i = 0; i < n; i++) {
      planner.step();
      record(planner.output());
    }
  }
};

int failures = 0;
void check(espp::Logger &log, bool ok, const char *what) {
  log.info("  {:<64} {}", what, ok ? "PASS" : "FAIL");
  if (!ok)
    failures++;
}
// a bound with a small allowance for float rounding (the time step is exact)
constexpr float kTol = 1.001f;

void test_trapezoidal(espp::Logger &log) {
  log.info("=== Trapezoidal (acceleration-limited) ===");
  ManualPlanner planner({
      .max_linear_velocity = 1.0f,
      .max_angular_velocity = 3.14159f,
      .driving_profile = {.max_linear_acceleration = 2.0f, .max_angular_acceleration = 6.28f},
      .stopping_profile = {.max_linear_acceleration = 4.0f, .max_angular_acceleration = 8.0f},
      .planning_period = std::chrono::milliseconds(20),
      .log_level = espp::Logger::Verbosity::WARN,
  });
  check(log, !planner.is_running(), "manual mode (auto_start false) runs no task");
  Stats stats;
  planner.set_target(1.0f, 0.0f);
  stats.run(planner, 50); // 1 s
  check(log, std::abs(planner.output().linear_velocity - 1.0f) < 1e-4f,
        "reaches the target velocity");
  stats.stopping = true;
  planner.stop();
  stats.run(planner, 25); // 0.5 s
  check(log, stats.max_v <= 1.0f * kTol, "never exceeds max_linear_velocity");
  check(log, stats.max_a_v_drv <= 2.0f * kTol, "driving acceleration within the driving profile");
  check(log, stats.max_a_v_drv >= 2.0f * 0.99f, "driving acceleration reaches the limit");
  check(log, stats.max_a_v_stp <= 4.0f * kTol, "stopping deceleration within the stopping profile");
  check(log, planner.output().linear_velocity == 0.0f, "comes to rest");
}

void test_scurve(espp::Logger &log) {
  log.info("=== S-curve (jerk-limited) ===");
  ManualPlanner planner({
      .max_linear_velocity = 1.0f,
      .max_angular_velocity = 3.14159f,
      .driving_profile = {.max_linear_acceleration = 2.0f,
                          .max_angular_acceleration = 6.28f,
                          .max_linear_jerk = 10.0f,
                          .max_angular_jerk = 25.0f},
      .stopping_profile = {.max_linear_acceleration = 5.0f, .max_angular_acceleration = 10.0f},
      .planning_period = std::chrono::milliseconds(20),
      .log_level = espp::Logger::Verbosity::WARN,
  });
  Stats stats;
  float max_jerk = 0.0f, prev_a = 0.0f;
  auto step_jerk = [&](int n) {
    for (int i = 0; i < n; i++) {
      const float v0 = planner.output().linear_velocity;
      planner.step();
      stats.record(planner.output());
      const float a = (planner.output().linear_velocity - v0) / kDt;
      max_jerk = std::max(max_jerk, std::abs(a - prev_a) / kDt);
      prev_a = a;
    }
  };
  planner.set_target(1.0f, 0.0f);
  step_jerk(50);
  planner.set_target(0.5f, -0.4f);
  step_jerk(50);
  check(log, max_jerk <= 10.0f * kTol, "linear jerk within the driving profile");
  stats.stopping = true;
  planner.stop();
  stats.run(planner, 25);
  check(log, stats.max_v <= 1.0f * kTol, "never exceeds max_linear_velocity");
  check(log, stats.max_a_v_drv <= 2.0f * kTol, "driving acceleration within the driving profile");
  check(log, stats.max_a_v_stp <= 5.0f * kTol, "stopping deceleration within the stopping profile");
  check(log, stats.max_w <= 3.14159f * kTol, "never exceeds max_angular_velocity");
}

void test_direction_reversal(espp::Logger &log) {
  log.info("=== Direction reversal ===");
  ManualPlanner planner({
      .max_linear_velocity = 1.0f,
      .max_angular_velocity = 3.14159f,
      .driving_profile = {.max_linear_acceleration = 2.0f,
                          .max_angular_acceleration = 6.28f,
                          .max_linear_jerk = 10.0f,
                          .max_angular_jerk = 25.0f},
      .stopping_profile = {.max_linear_acceleration = 5.0f, .max_angular_acceleration = 10.0f},
      .planning_period = std::chrono::milliseconds(20),
      .log_level = espp::Logger::Verbosity::WARN,
  });
  Stats stats;
  planner.set_target(1.0f, 0.0f);
  stats.run(planner, 30);
  planner.set_target(-1.0f, 0.0f);
  stats.run(planner, 60);
  check(log, stats.max_v <= 1.0f * kTol, "peak |v| within max_linear_velocity");
  check(log, planner.output().linear_velocity < -0.9f, "settles towards the reverse target");
  check(log, stats.max_a_v_drv <= 2.0f * kTol, "reversal acceleration within the driving profile");
}

void test_reset(espp::Logger &log) {
  log.info("=== Emergency reset ===");
  ManualPlanner planner({
      .max_linear_velocity = 1.0f,
      .max_angular_velocity = 3.14159f,
      .driving_profile = {.max_linear_acceleration = 2.0f, .max_angular_acceleration = 6.28f},
      .stopping_profile = {.max_linear_acceleration = 5.0f, .max_angular_acceleration = 10.0f},
      .planning_period = std::chrono::milliseconds(20),
      .log_level = espp::Logger::Verbosity::WARN,
  });
  planner.set_target(1.0f, 0.5f);
  for (int i = 0; i < 30; i++)
    planner.step();
  // (the centripetal limit scales this target's speed down, to about 0.25 m/s)
  check(log, planner.output().linear_velocity > 0.1f && planner.output().angular_velocity > 0.1f,
        "moving before the reset");
  planner.reset();
  const auto cmd = planner.output();
  check(log, cmd.linear_velocity == 0.0f && cmd.angular_velocity == 0.0f,
        "output is (0, 0) after reset()");
  planner.step();
  check(log, planner.output().linear_velocity == 0.0f, "stays at rest (the target was cleared)");
}

// The real timer and callback task, without timing assertions.
void test_task(espp::Logger &log) {
  log.info("=== Planning timer and callback task ===");
  std::mutex m;
  int callbacks = 0;
  float max_v = 0.0f;
  bool finite = true;
  espp::TrajectoryPlanner planner({
      .max_linear_velocity = 1.0f,
      .max_angular_velocity = 3.14159f,
      .driving_profile = {.max_linear_acceleration = 2.0f, .max_angular_acceleration = 6.28f},
      .stopping_profile = {.max_linear_acceleration = 4.0f, .max_angular_acceleration = 8.0f},
      .output_callback =
          [&](const espp::TrajectoryPlanner::MotionCommand &cmd) {
            std::lock_guard<std::mutex> lk(m);
            callbacks++;
            max_v = std::max(max_v, std::abs(cmd.linear_velocity));
            finite =
                finite && std::isfinite(cmd.linear_velocity) && std::isfinite(cmd.angular_velocity);
          },
      .planning_period = std::chrono::milliseconds(20),
      .planning_task_config = {.name = "tp_task"},
      .log_level = espp::Logger::Verbosity::WARN,
  });
  check(log, planner.is_running(), "the planner starts its task");
  planner.set_target(1.0f, 0.0f);
  // wait (generously) for it to be moving, then for the stop to complete
  auto wait_for = [&](auto done, std::chrono::seconds limit) {
    const auto deadline = std::chrono::steady_clock::now() + limit;
    while (!done() && std::chrono::steady_clock::now() < deadline)
      std::this_thread::sleep_for(10ms);
    return done();
  };
  const bool got_output = wait_for(
      [&] {
        std::lock_guard<std::mutex> lk(m);
        return callbacks >= 10;
      },
      10s);
  check(log, got_output, "the output callback fires");
  // the task delivers the commanded motion (not just zeros), so the stop
  // below is a transition from motion to rest
  const bool moving = wait_for(
      [&] {
        std::lock_guard<std::mutex> lk(m);
        return max_v >= 0.1f;
      },
      10s);
  check(log, moving, "the callbacks report the commanded motion");
  planner.stop();
  const bool at_rest = wait_for([&] { return planner.output().linear_velocity == 0.0f; }, 10s);
  check(log, at_rest, "stop() brings it to rest");
  {
    std::lock_guard<std::mutex> lk(m);
    check(log, finite && max_v <= 1.0f * kTol,
          "every output is finite and within max_linear_velocity");
  }
  check(log, planner.stop_task(), "stop_task() stops it");
  check(log, !planner.is_running(), "and it is no longer running");
}

} // namespace

int main() {
  espp::Logger log({.tag = "TrajectoryPlanner Test", .level = espp::Logger::Verbosity::INFO});
  test_trapezoidal(log);
  test_scurve(log);
  test_direction_reversal(log);
  test_reset(log);
  test_task(log);
  if (failures) {
    log.error("{} check(s) failed", failures);
    return 1;
  }
  log.info("All trajectory planner checks passed");
  return 0;
}
