// Host tests of espp::DifferentialDrive, espp::DriveService and the Drive Lab
// wire protocol (drive_protocol.hpp), whose golden vectors (drive_vectors.txt)
// the web app's codec is checked against
// (components/control_loop/web/test/drive_lab_codec_test.js). From the
// repository root:
//
//   ./run_host_tests.sh drive

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <string>
#include <vector>

#include <doctest/doctest.h>

#include "differential_drive.hpp"
#include "drive_protocol.hpp"
#include "drive_service.hpp"
#include "golden_vectors.hpp"
#include "virtual_drive.hpp"

using espp::ControlLoop;
using espp::DifferentialDrive;
using espp::DriveService;
using espp::Plant;
namespace dp = espp::drive_protocol;
namespace cp = espp::control_loop_protocol;

namespace {

DifferentialDrive::Config quiet() { return {.log_level = espp::Logger::Verbosity::NONE}; }

DifferentialDrive::Sample run(DifferentialDrive &d, float seconds) {
  DifferentialDrive::Sample s;
  const int steps = static_cast<int>(std::lround(seconds / d.period()));
  for (int i = 0; i < steps; i++)
    s = d.step();
  return s;
}

constexpr float kPi = 3.14159265358979323846f;

} // namespace

TEST_CASE("full forward: the planner ramps, the wheel loops follow, the base drives straight") {
  DifferentialDrive d(quiet());
  REQUIRE(d.simulated());
  d.set_target(1.0f, 0.0f);
  // the driving profile: 1 m/s^2, so the planned speed ramps for 1 s
  auto s = run(d, 0.5f);
  CHECK(s.planned_linear == doctest::Approx(0.5f).epsilon(0.05));
  CHECK(s.target_linear == 1.0f);
  s = run(d, 2.5f);
  CHECK(s.planned_linear == doctest::Approx(1.0f));
  CHECK(s.linear == doctest::Approx(1.0f).epsilon(0.01));
  CHECK(std::abs(s.angular) < 1e-3f);
  CHECK(std::abs(s.y) < 1e-3f);
  CHECK(std::abs(s.heading) < 1e-3f);
  // 1 s of ramp (0.5 m) plus 2 s at 1 m/s, less the wheel loops' lag
  CHECK(s.x == doctest::Approx(2.5f).epsilon(0.03));
  // each wheel at v / r = 20 rad/s
  CHECK(s.left.measurement == doctest::Approx(20.0f).epsilon(0.01));
  CHECK(s.right.measurement == doctest::Approx(20.0f).epsilon(0.01));
}

TEST_CASE("the planner's limits bound the planned motion") {
  DifferentialDrive d(quiet());
  d.set_target(1.0f, 0.0f);
  float previous = 0.0f, max_accel = 0.0f;
  for (int i = 0; i < 3000; i++) {
    const auto s = d.step();
    if (i % 20 == 19) { // one planning period
      max_accel = std::max(max_accel, (s.planned_linear - previous) / 0.02f);
      previous = s.planned_linear;
    }
  }
  CHECK(max_accel <= 1.0f * 1.001f);
  // stopping uses the stopping profile (2 m/s^2): about 0.5 s to rest
  d.set_target(0.0f, 0.0f);
  auto s = run(d, 0.4f);
  CHECK(s.planned_linear > 0.0f);
  s = run(d, 0.2f);
  CHECK(s.planned_linear == 0.0f);
}

TEST_CASE("turning in place and driving an arc") {
  {
    DifferentialDrive d(quiet());
    d.set_target(0.0f, 1.0f);
    const auto s = run(d, 3.0f);
    CHECK(s.angular == doctest::Approx(3.0f).epsilon(0.01)); // max_angular_velocity
    CHECK(std::hypot(s.x, s.y) < 1e-3f);
    CHECK(s.left.measurement == doctest::Approx(-9.0f).epsilon(0.01)); // -w track / 2 / r
  }
  {
    // an arc at steady state keeps a constant centre: v / w = 0.5 / 1.5 m
    DifferentialDrive d(quiet());
    d.set_target(0.5f, 0.5f);
    run(d, 3.0f);
    auto centre = [](const DifferentialDrive::Sample &s) {
      const float radius = s.linear / s.angular;
      return std::pair{s.x - radius * std::sin(s.heading), s.y + radius * std::cos(s.heading)};
    };
    const auto a = d.last_sample();
    const auto c0 = centre(a);
    CHECK(a.linear / a.angular == doctest::Approx(1.0f / 3.0f).epsilon(0.01));
    for (int k = 0; k < 4; k++) {
      const auto s = run(d, 0.5f);
      const auto c = centre(s);
      CHECK(std::hypot(c.first - c0.first, c.second - c0.second) < 2e-3f);
      CHECK(std::abs(s.heading) <= kPi);
    }
  }
}

TEST_CASE("the pose is PlanarOdometry over DiffDriveKinematics of the measured wheel speeds") {
  DifferentialDrive d(quiet());
  REQUIRE(d.set_geometry({.wheel_radius = 0.08f, .track_width = 0.35f}));
  const auto k = d.kinematics();
  CHECK(k.config().wheel_radius == 0.08f);
  CHECK(k.config().track_width == 0.35f);
  CHECK(k.config().gear_ratio == 1.0f);
  espp::PlanarOdometry reference;
  d.set_target(0.6f, -0.4f);
  for (int i = 0; i < 4000; i++) {
    const auto s = d.step();
    const auto body = k.twist({.left = s.left.measurement, .right = s.right.measurement});
    reference.integrate(body, d.period());
    CHECK(s.linear == body.vx);
    CHECK(s.angular == body.wz);
  }
  const auto pose = d.pose();
  CHECK(pose.is_near(reference.pose(), 1e-12, 1e-12));
  const auto s = d.last_sample();
  CHECK(s.x == static_cast<float>(pose.x));
  CHECK(s.y == static_cast<float>(pose.y));
  CHECK(s.heading == static_cast<float>(pose.yaw));
  CHECK(s.angular < 0.0f); // turning clockwise
  CHECK(std::abs(pose.yaw) <= kPi);
  d.reset();
  CHECK(d.pose() == espp::Pose2d{});
}

TEST_CASE("a real wheel that reports a speed that is not a number leaves the pose where it was") {
  float left_speed = 5.0f, right_speed = 5.0f;
  auto config = quiet();
  config.left_measure = [&] { return left_speed; };
  config.left_actuate = [](float) {};
  config.right_measure = [&] { return right_speed; };
  config.right_actuate = [](float) {};
  DifferentialDrive d(config);
  REQUIRE_FALSE(d.simulated());
  const auto moving = run(d, 0.5f);
  CHECK(moving.linear == doctest::Approx(0.25f)); // 5 rad/s * 0.05 m
  CHECK(moving.x == doctest::Approx(0.125f).epsilon(0.01));
  left_speed = std::nanf("");
  const auto before = d.pose();
  const auto s = run(d, 0.1f);
  CHECK(d.pose() == before);
  CHECK(s.linear == 0.0f);
  CHECK(s.angular == 0.0f);
  left_speed = 5.0f;
  CHECK(run(d, 0.1f).x > static_cast<float>(before.x));
}

TEST_CASE("a drag on one wheel: its loop rejects it and the base drives straight again") {
  DifferentialDrive d(quiet());
  d.set_target(0.5f, 0.0f);
  run(d, 2.0f);
  REQUIRE(d.set_disturbance(-0.5f, 0.0f));
  const auto during = run(d, 0.1f);
  CHECK(during.angular > 0.01f); // the left wheel slows: the base turns left
  const auto after = run(d, 3.0f);
  CHECK(std::abs(after.angular) < 1e-3f);
  CHECK(after.left.disturbance == -0.5f);
  CHECK(after.left.output > after.right.output); // the left loop pushes harder
}

TEST_CASE("geometry, stop, reset and invalid settings") {
  DifferentialDrive d(quiet());
  CHECK_FALSE(d.set_geometry({.wheel_radius = 0}));
  CHECK_FALSE(d.set_target(std::nanf(""), 0));
  auto planner = d.planner();
  planner.planning_period = std::chrono::microseconds(100); // shorter than a wheel period
  CHECK_FALSE(d.set_planner(planner));
  REQUIRE(d.set_geometry({.wheel_radius = 0.1f, .track_width = 0.4f}));
  d.set_target(1.0f, 0.0f);
  const auto s = run(d, 3.0f);
  CHECK(s.left.measurement == doctest::Approx(10.0f).epsilon(0.01)); // 1 m/s / 0.1 m
  d.set_running(false);
  CHECK(d.step().time == s.time);
  d.reset();
  d.set_running(true);
  const auto r = d.step();
  CHECK(r.x == 0.0f);
  CHECK(r.planned_linear == 0.0f);
  CHECK(r.time == doctest::Approx(0.001));
}

TEST_CASE("the service: STATE, settings, a silent SET_TARGET, errors and streaming") {
  DifferentialDrive d(quiet());
  std::vector<espp::stream_frame::Frame> frames;
  espp::stream_frame::StreamParser parser;
  DriveService service(d, {.send =
                               [&](std::span<const uint8_t> b) {
                                 auto fs = parser.feed(b);
                                 frames.insert(frames.end(), std::make_move_iterator(fs.begin()),
                                               std::make_move_iterator(fs.end()));
                               },
                           .log_level = espp::Logger::Verbosity::NONE});
  auto request = [&](dp::Request type, std::vector<uint8_t> payload = {}) {
    frames.clear();
    service.handle({.flags = espp::stream_frame::make_flags(false),
                    .module = dp::kModuleId,
                    .type = static_cast<uint8_t>(type),
                    .payload = std::move(payload)});
  };
  auto state = [&] {
    REQUIRE(frames.size() == 1);
    REQUIRE(frames[0].type == static_cast<uint8_t>(dp::Reply::State));
    const auto s = dp::decode_state(frames[0].payload);
    REQUIRE(s.has_value());
    return *s;
  };
  request(dp::Request::GetState);
  auto s = state();
  CHECK(s.simulated);
  CHECK(s.wheel_radius == 0.05f);
  CHECK(s.wheel_output.unit == "rad/s");
  CHECK(s.wheel_plant.b.size() == 2);

  request(dp::Request::SetTarget, dp::encode_set_target(0.5f, -0.25f));
  CHECK(frames.empty()); // no reply
  CHECK(d.target() == std::pair{0.5f, -0.25f});

  auto planner = s.planner;
  planner.max_linear_velocity = 2.0f;
  planner.driving.max_linear_jerk = 5.0f;
  request(dp::Request::SetPlanner, dp::encode_set_planner(planner));
  s = state();
  CHECK(s.planner == planner);
  // the planner keeps its target speed (0.5 m/s): against the new 2 m/s limit
  // that is a quarter stick (a joystick resends the stick anyway)
  CHECK(s.target_linear == 0.25f);

  auto controller = s.wheel_controller;
  controller.pid.kp = 4.0f;
  request(dp::Request::SetWheelController, cp::encode_set_controller(controller));
  CHECK(state().wheel_controller == controller);

  const auto motor = espp::ControlLoopService::to_wire(
      {.model = Plant::Model::dc_motor(0.004f, 0.001f, 0.05f, 1, 0.001f)});
  request(dp::Request::SetWheelPlant, cp::encode_set_plant(motor, {}, {"speed", "rpm"}));
  s = state();
  CHECK(s.wheel_plant == motor);
  CHECK(s.wheel_output == cp::Signal{"speed", "rpm"});
  CHECK(s.wheel_input == cp::Signal{"voltage", "V"});

  request(dp::Request::SetGeometry, dp::encode_set_geometry(0.08f, 0.5f));
  s = state();
  CHECK(s.wheel_radius == 0.08f);
  CHECK(s.track_width == 0.5f);
  request(dp::Request::SetDisturbance, dp::encode_set_disturbance(0.1f, -0.2f));
  s = state();
  CHECK(s.disturbance_left == 0.1f);
  CHECK(s.disturbance_right == -0.2f);

  auto error = [&](dp::Request type, std::vector<uint8_t> payload) {
    request(type, std::move(payload));
    REQUIRE(frames.size() == 1);
    REQUIRE(frames[0].type == static_cast<uint8_t>(dp::Reply::Error));
    return espp::stream_frame::get_u32(std::span<const uint8_t>(frames[0].payload).subspan(1, 4));
  };
  using E = cp::ErrorCode;
  CHECK(error(dp::Request::SetTarget, {1, 2}) == static_cast<uint32_t>(E::BadPayload));
  CHECK(error(dp::Request::SetTarget, dp::encode_set_target(std::nanf(""), 0)) ==
        static_cast<uint32_t>(E::InvalidValue));
  auto bad = planner;
  bad.max_linear_velocity = -1;
  CHECK(error(dp::Request::SetPlanner, dp::encode_set_planner(bad)) ==
        static_cast<uint32_t>(E::InvalidValue));
  bad = planner;
  bad.planning_period = 0.0001f;
  CHECK(error(dp::Request::SetPlanner, dp::encode_set_planner(bad)) ==
        static_cast<uint32_t>(E::InvalidValue));
  auto envelope = dp::encode_set_planner(planner);
  envelope[3 * 4 + 8 * 4] = 2; // the envelope flag is 0 or 1
  CHECK(error(dp::Request::SetPlanner, envelope) == static_cast<uint32_t>(E::BadPayload));
  CHECK(error(dp::Request::SetGeometry, dp::encode_set_geometry(0, 1)) ==
        static_cast<uint32_t>(E::InvalidValue));
  CHECK(error(static_cast<dp::Request>(0x1F), {}) == static_cast<uint32_t>(E::UnknownRequest));

  // streaming: nothing until the host asks, then every 20 ms with 15 channels
  frames.clear();
  for (int i = 0; i < 100; i++)
    service.on_sample(d.step());
  CHECK(frames.empty());
  service.telemetry().handle({.flags = espp::stream_frame::make_flags(false),
                              .module = espp::Telemetry::kModule,
                              .type = 0x02,
                              .payload = {1, 20, 0}});
  frames.clear();
  for (int i = 0; i < 200; i++)
    service.on_sample(d.step());
  // (the send callback fills `frames`: cppcheck cannot see through it)
  // cppcheck-suppress knownConditionTrueFalse
  REQUIRE(frames.size() == 10);
  // cppcheck-suppress containerOutOfBounds
  CHECK(frames[0].type == 0x82);
  // cppcheck-suppress containerOutOfBounds
  CHECK(frames[0].payload.size() == 4 + 4 * dp::telemetry_channels().size());

  request(dp::Request::Reset);
  CHECK(state().x == 0.0f);
}

TEST_CASE("the virtual device: discovery, STATE and streaming in simulated time") {
  espp::VirtualDrive device({});
  espp::stream_frame::StreamParser parser;
  auto request = [&](uint8_t module, uint8_t type, std::vector<uint8_t> payload = {}) {
    device.feed(espp::stream_frame::build_frame(false, module, type, payload));
    return parser.feed(device.take_output());
  };
  auto frames = request(espp::Dispatcher::kDiscoveryModule, 0x00);
  REQUIRE(frames.size() == 1);
  const std::string listing(frames[0].payload.begin(), frames[0].payload.end());
  CHECK(listing.find(dp::kProtocol) != std::string::npos);
  frames = request(dp::kModuleId, static_cast<uint8_t>(dp::Request::GetState));
  REQUIRE(frames.size() == 1);
  CHECK(dp::decode_state(frames[0].payload).has_value());
  request(espp::Telemetry::kModule, 0x02, {1, 20, 0});
  request(dp::kModuleId, static_cast<uint8_t>(dp::Request::SetTarget),
          dp::encode_set_target(1.0f, 0.0f));
  device.tick(std::chrono::milliseconds(1000));
  frames = parser.feed(device.take_output());
  const auto samples = std::count_if(frames.begin(), frames.end(), [](const auto &f) {
    return f.module == espp::Telemetry::kModule && f.type == 0x82;
  });
  CHECK(samples == 50);
  CHECK(device.drive().last_sample().x > 0.3f);
}

// ---------------------------------------------------------------------------
// Golden vectors (drive_vectors.txt). Regenerate from this directory with
//
//   drive_host_test --no-skip -tc="generate the drive vectors file"

namespace {

using espp::test::GoldenVector;
using espp::test::json_num;
using espp::test::json_str;

std::string jf(float v) {
  if (std::isinf(v))
    return "null";
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.9g", v);
  return buf;
}
std::string jarr(const std::vector<float> &v) {
  std::string out = "[";
  for (size_t i = 0; i < v.size(); i++)
    out += (i ? "," : "") + jf(v[i]);
  return out + "]";
}
std::string json_profile(const dp::Profile &p) {
  return "{\"max_linear_acceleration\":" + jf(p.max_linear_acceleration) +
         ",\"max_angular_acceleration\":" + jf(p.max_angular_acceleration) +
         ",\"max_linear_jerk\":" + jf(p.max_linear_jerk) +
         ",\"max_angular_jerk\":" + jf(p.max_angular_jerk) + "}";
}
std::string json_planner(const dp::Planner &p) {
  return "{\"max_linear_velocity\":" + jf(p.max_linear_velocity) +
         ",\"max_reverse_linear_velocity\":" + jf(p.max_reverse_linear_velocity) +
         ",\"max_angular_velocity\":" + jf(p.max_angular_velocity) +
         ",\"driving\":" + json_profile(p.driving) + ",\"stopping\":" + json_profile(p.stopping) +
         ",\"enforce_motion_envelope\":" + (p.enforce_motion_envelope ? "true" : "false") +
         ",\"max_centripetal_acceleration\":" + jf(p.max_centripetal_acceleration) +
         ",\"planning_period\":" + jf(p.planning_period) + "}";
}
std::string json_pid(const cp::PidParams &p) {
  return "{\"kp\":" + jf(p.kp) + ",\"ki\":" + jf(p.ki) + ",\"kd\":" + jf(p.kd) +
         ",\"integrator_min\":" + jf(p.integrator_min) +
         ",\"integrator_max\":" + jf(p.integrator_max) + ",\"output_min\":" + jf(p.output_min) +
         ",\"output_max\":" + jf(p.output_max) + "}";
}
std::string json_adrc(const cp::AdrcParams &p) {
  return "{\"b0\":" + jf(p.b0) + ",\"controller_bandwidth\":" + jf(p.controller_bandwidth) +
         ",\"observer_bandwidth\":" + jf(p.observer_bandwidth) +
         ",\"output_min\":" + jf(p.output_min) + ",\"output_max\":" + jf(p.output_max) + "}";
}
std::string json_controller(const cp::ControllerConfig &c) {
  return "{\"type\":" + json_num(static_cast<int>(c.type)) + ",\"pid\":" + json_pid(c.pid) +
         ",\"adrc_first_order\":" + json_adrc(c.adrc_first_order) +
         ",\"adrc_second_order\":" + json_adrc(c.adrc_second_order) + "}";
}
std::string json_plant(const cp::PlantModel &p) {
  return "{\"a\":" + jarr(p.a) + ",\"b\":" + jarr(p.b) + ",\"c\":" + jarr(p.c) +
         ",\"d\":" + jf(p.d) + ",\"input_min\":" + jf(p.input_min) +
         ",\"input_max\":" + jf(p.input_max) + ",\"input_rate_limit\":" + jf(p.input_rate_limit) +
         ",\"deadband\":" + jf(p.deadband) + ",\"delay\":" + jf(p.delay) +
         ",\"noise\":" + jf(p.noise) + ",\"quantization\":" + jf(p.quantization) +
         ",\"seed\":" + json_num(p.seed) + "}";
}
std::string json_signal(const cp::Signal &s) {
  return "{\"name\":" + json_str(s.name) + ",\"unit\":" + json_str(s.unit) + "}";
}
std::string json_state(const dp::State &s) {
  return std::string("{\"simulated\":") + (s.simulated ? "true" : "false") +
         ",\"running\":" + (s.running ? "true" : "false") + ",\"period\":" + jf(s.period) +
         ",\"time\":" + jf(s.time) + ",\"telemetry_module\":" + json_num(s.telemetry_module) +
         ",\"target_linear\":" + jf(s.target_linear) +
         ",\"target_angular\":" + jf(s.target_angular) + ",\"planner\":" + json_planner(s.planner) +
         ",\"wheel_controller\":" + json_controller(s.wheel_controller) +
         ",\"wheel_radius\":" + jf(s.wheel_radius) + ",\"track_width\":" + jf(s.track_width) +
         ",\"disturbance_left\":" + jf(s.disturbance_left) +
         ",\"disturbance_right\":" + jf(s.disturbance_right) +
         ",\"wheel_input\":" + json_signal(s.wheel_input) +
         ",\"wheel_output\":" + json_signal(s.wheel_output) +
         ",\"wheel_plant\":" + json_plant(s.wheel_plant) + ",\"x\":" + jf(s.x) +
         ",\"y\":" + jf(s.y) + ",\"heading\":" + jf(s.heading) + "}";
}

GoldenVector h2d(std::string name, dp::Request type, std::vector<uint8_t> payload,
                 std::string json) {
  return {std::move(name), false, static_cast<uint8_t>(type), std::move(payload), std::move(json)};
}

std::vector<GoldenVector> vectors() {
  std::vector<GoldenVector> v;
  v.push_back(h2d("get state", dp::Request::GetState, {}, "{}"));
  v.push_back(h2d("reset", dp::Request::Reset, {}, "{}"));
  v.push_back(h2d("set target", dp::Request::SetTarget, dp::encode_set_target(0.75f, -0.5f),
                  "{\"linear\":0.75,\"angular\":-0.5}"));
  dp::Planner planner{.max_linear_velocity = 1.5f,
                      .max_reverse_linear_velocity = 0.5f,
                      .max_angular_velocity = 2.5f,
                      .driving = {1.0f, 4.0f, 5.0f, 20.0f},
                      .stopping = {2.0f, 8.0f, 0.0f, 0.0f},
                      .enforce_motion_envelope = true,
                      .max_centripetal_acceleration = 0.5f,
                      .planning_period = 0.02f};
  v.push_back(h2d("set planner", dp::Request::SetPlanner, dp::encode_set_planner(planner),
                  json_planner(planner)));
  const cp::ControllerConfig wheel{.type = cp::ControllerType::Pid,
                                   .pid = {.kp = 2,
                                           .ki = 20,
                                           .kd = 0,
                                           .integrator_min = -12,
                                           .integrator_max = 12,
                                           .output_min = -12,
                                           .output_max = 12}};
  v.push_back(h2d("set wheel controller", dp::Request::SetWheelController,
                  cp::encode_set_controller(wheel), json_controller(wheel)));
  const auto motor = espp::ControlLoopService::to_wire(
      {.model = Plant::Model::dc_motor(0.002f, 0.001f, 0.05f, 1, 0.001f),
       .effects = {.input_min = -12, .input_max = 12, .noise = 0.05f}});
  {
    std::string j = json_plant(motor);
    j.pop_back();
    j += ",\"input\":" + json_signal({"voltage", "V"}) +
         ",\"output\":" + json_signal({"wheel speed", "rad/s"}) + "}";
    v.push_back(h2d("set wheel plant", dp::Request::SetWheelPlant,
                    cp::encode_set_plant(motor, {"voltage", "V"}, {"wheel speed", "rad/s"}), j));
  }
  v.push_back(h2d("set geometry", dp::Request::SetGeometry, dp::encode_set_geometry(0.05f, 0.3f),
                  "{\"wheel_radius\":0.0500000007,\"track_width\":0.300000012}"));
  v.push_back(h2d("set disturbance", dp::Request::SetDisturbance,
                  dp::encode_set_disturbance(-0.25f, 0.5f), "{\"left\":-0.25,\"right\":0.5}"));
  v.push_back(h2d("set running off", dp::Request::SetRunning, cp::encode_set_running(false),
                  "{\"running\":false}"));
  dp::State state{.simulated = true,
                  .running = false,
                  .period = 0.001f,
                  .time = 7.25f,
                  .telemetry_module = 3,
                  .target_linear = 0.5f,
                  .target_angular = -1.0f,
                  .planner = planner,
                  .wheel_controller = wheel,
                  .wheel_radius = 0.05f,
                  .track_width = 0.3f,
                  .disturbance_left = -0.25f,
                  .disturbance_right = 0,
                  .wheel_input = {"voltage", "V"},
                  .wheel_output = {"wheel speed", "rad/s"},
                  .wheel_plant = motor,
                  .x = 1.5f,
                  .y = -0.75f,
                  .heading = 2.5f};
  v.push_back({"state", true, static_cast<uint8_t>(dp::Reply::State), dp::encode_state(state),
               json_state(state)});
  v.push_back({"error", true, static_cast<uint8_t>(dp::Reply::Error),
               cp::encode_error(0x12, cp::ErrorCode::InvalidValue, "invalid planner"),
               "{\"request\":18,\"code\":2,\"message\":\"invalid planner\"}"});
  return v;
}

constexpr const char *kVectorsFile = "drive_vectors.txt";

} // namespace

TEST_CASE("the drive vectors decode back") {
  for (const auto &v : vectors()) {
    CAPTURE(v.name);
    if (v.type == static_cast<uint8_t>(dp::Reply::State)) {
      const auto s = dp::decode_state(v.payload);
      REQUIRE(s.has_value());
      CHECK(dp::encode_state(*s) == v.payload);
    } else if (v.type == static_cast<uint8_t>(dp::Request::SetPlanner)) {
      CHECK(dp::decode_set_planner(v.payload).has_value());
    }
  }
}

TEST_CASE("the drive vectors file is up to date") {
  espp::test::check_vectors_file(kVectorsFile, vectors());
}

TEST_CASE("generate the drive vectors file" * doctest::skip()) {
  espp::test::write_vectors_file(
      kVectorsFile,
      "Drive Lab protocol (espp.drive v1) golden vectors.\n"
      "Generated by drive_host_test (\"generate the drive vectors file\"); edit the\n"
      "catalogue there, not this file. The web app's codec is checked against it by\n"
      "components/control_loop/web/test/drive_lab_codec_test.js. Floats are printed\n"
      "to float precision; null is an unlimited (infinite) plant input limit.",
      vectors());
}
