#pragma once

// Wire protocol of the Drive Lab: lets a host (the hosted drive_lab.html web
// app) drive an espp::DifferentialDrive running ON the device -- set its
// joystick target, tune its trajectory planner, its wheel speed loops, its
// simulated wheel motors and geometry, push a disturbance on either wheel --
// and run, stop and reset it. The base's signals (targets, planned and
// measured velocities, wheel loops, pose) stream on a separate espp::Telemetry
// module whose id is in STATE.
//
// Framed with the espp stream_frame v2 codec and routed by an espp::Dispatcher
// on MODULE ID 13 (kModuleId). Requests 0x1X, replies 0x9X. Little-endian.
// It reuses the Control Lab's field groups (control_loop_protocol.hpp):
// ControllerConfig, PlantModel and SET_PLANT's plant + signals.
//
//   GET_STATE            0x10  (no payload)                          -> STATE
//   SET_TARGET           0x11  [linear f32][angular f32] in [-1, 1]  -> (no reply; ERROR if not
//   finite) SET_PLANNER          0x12  Planner                               -> STATE
//   SET_WHEEL_CONTROLLER 0x13  ControllerConfig                      -> STATE
//   SET_WHEEL_PLANT      0x14  PlantModel + signals (as SET_PLANT)   -> STATE
//   SET_GEOMETRY         0x15  [wheel_radius f32][track_width f32]   -> STATE
//   SET_DISTURBANCE      0x16  [left f32][right f32]                 -> STATE
//   SET_RUNNING          0x17  [running u8]                          -> STATE
//   RESET                0x18  (no payload): origin, at rest         -> STATE
//
//   STATE 0x90: [flags u8: bit0 simulated, bit1 running][period f32][time f32]
//               [telemetry_module u8][target linear f32][target angular f32]
//               Planner ControllerConfig [wheel_radius f32][track_width f32]
//               [disturbance left f32][disturbance right f32]
//               [wheel input name][unit][wheel output name][unit] PlantModel
//               [x f32][y f32][heading f32]
//   ERROR 0x91: [request_type u8][code u32][utf8 message]
//
//   Planner: [max_linear_velocity][max_reverse_linear_velocity][max_angular_velocity]
//            [driving: max_linear_acceleration max_angular_acceleration max_linear_jerk
//             max_angular_jerk][stopping: the same][enforce_motion_envelope u8]
//            [max_centripetal_acceleration][planning_period s]           (f32 unless noted)
//
// SET_TARGET has no reply: a joystick sends it many times a second, and the
// target shows in the telemetry stream.

#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "control_loop_protocol.hpp"

namespace espp::drive_protocol {

using control_loop_protocol::ControllerConfig;
using control_loop_protocol::ErrorCode;
using control_loop_protocol::PlantModel;
using control_loop_protocol::Reader;
using control_loop_protocol::SetPlant;
using control_loop_protocol::Signal;

/// Default dispatcher module id of the Drive Lab protocol.
static constexpr uint8_t kModuleId = 13;
/// Protocol identifier advertised through discovery.
static constexpr const char *kProtocol = "espp.drive";
/// Protocol version advertised through discovery.
static constexpr uint16_t kProtocolVersion = 1;

/// Host -> device requests.
enum class Request : uint8_t {
  GetState = 0x10,
  SetTarget = 0x11,
  SetPlanner = 0x12,
  SetWheelController = 0x13,
  SetWheelPlant = 0x14,
  SetGeometry = 0x15,
  SetDisturbance = 0x16,
  SetRunning = 0x17,
  Reset = 0x18,
};

/// Device -> host replies.
enum class Reply : uint8_t {
  State = 0x90,
  Error = 0x91,
};

/// One motion profile (TrajectoryPlanner::MotionProfile).
struct Profile {
  float max_linear_acceleration{1.0f};
  float max_angular_acceleration{4.0f};
  float max_linear_jerk{0.0f};
  float max_angular_jerk{0.0f};
  bool operator==(const Profile &) const = default;
};

/// The planner's limits (the TrajectoryPlanner::Config fields that tune it).
struct Planner {
  float max_linear_velocity{1.0f};
  float max_reverse_linear_velocity{0.0f};
  float max_angular_velocity{3.0f};
  Profile driving{};
  Profile stopping{2.0f, 8.0f, 0.0f, 0.0f};
  bool enforce_motion_envelope{false};
  float max_centripetal_acceleration{0.0f};
  float planning_period{0.02f};
  bool operator==(const Planner &) const = default;
};

/// STATE.
struct State {
  bool simulated{true};
  bool running{true};
  float period{0.001f};
  float time{0.0f};
  uint8_t telemetry_module{control_loop_protocol::kNoTelemetry};
  float target_linear{0.0f};
  float target_angular{0.0f};
  Planner planner{};
  ControllerConfig wheel_controller{};
  float wheel_radius{0.05f};
  float track_width{0.3f};
  float disturbance_left{0.0f};
  float disturbance_right{0.0f};
  Signal wheel_input{};
  Signal wheel_output{};
  PlantModel wheel_plant{};
  float x{0.0f};
  float y{0.0f};
  float heading{0.0f};
  bool operator==(const State &) const = default;
};

using control_loop_protocol::put_f32;
using control_loop_protocol::put_str;
using control_loop_protocol::put_u8;

inline void put_profile(std::vector<uint8_t> &out, const Profile &p) {
  for (float v : {p.max_linear_acceleration, p.max_angular_acceleration, p.max_linear_jerk,
                  p.max_angular_jerk})
    put_f32(out, v);
}
inline Profile read_profile(Reader &r) {
  Profile p;
  p.max_linear_acceleration = r.f32();
  p.max_angular_acceleration = r.f32();
  p.max_linear_jerk = r.f32();
  p.max_angular_jerk = r.f32();
  return p;
}
inline void put_planner(std::vector<uint8_t> &out, const Planner &p) {
  for (float v : {p.max_linear_velocity, p.max_reverse_linear_velocity, p.max_angular_velocity})
    put_f32(out, v);
  put_profile(out, p.driving);
  put_profile(out, p.stopping);
  put_u8(out, p.enforce_motion_envelope ? 1 : 0);
  put_f32(out, p.max_centripetal_acceleration);
  put_f32(out, p.planning_period);
}
inline Planner read_planner(Reader &r) {
  Planner p;
  p.max_linear_velocity = r.f32();
  p.max_reverse_linear_velocity = r.f32();
  p.max_angular_velocity = r.f32();
  p.driving = read_profile(r);
  p.stopping = read_profile(r);
  const uint8_t envelope = r.u8();
  if (envelope > 1)
    r.fail();
  p.enforce_motion_envelope = envelope != 0;
  p.max_centripetal_acceleration = r.f32();
  p.planning_period = r.f32();
  return p;
}

/// SET_TARGET payload.
inline std::vector<uint8_t> encode_set_target(float linear, float angular) {
  std::vector<uint8_t> out;
  put_f32(out, linear);
  put_f32(out, angular);
  return out;
}
/// Decode SET_TARGET: {linear, angular}.
inline std::optional<std::pair<float, float>> decode_set_target(std::span<const uint8_t> payload) {
  Reader r(payload);
  const float linear = r.f32(), angular = r.f32();
  if (!r.done())
    return std::nullopt;
  return std::pair{linear, angular};
}

/// SET_PLANNER payload.
inline std::vector<uint8_t> encode_set_planner(const Planner &p) {
  std::vector<uint8_t> out;
  put_planner(out, p);
  return out;
}
/// Decode SET_PLANNER.
inline std::optional<Planner> decode_set_planner(std::span<const uint8_t> payload) {
  Reader r(payload);
  auto p = read_planner(r);
  if (!r.done())
    return std::nullopt;
  return p;
}

/// SET_GEOMETRY payload.
inline std::vector<uint8_t> encode_set_geometry(float wheel_radius, float track_width) {
  return encode_set_target(wheel_radius, track_width); // two f32
}
/// SET_DISTURBANCE payload.
inline std::vector<uint8_t> encode_set_disturbance(float left, float right) {
  return encode_set_target(left, right); // two f32
}
/// Decode a two-f32 payload (SET_GEOMETRY, SET_DISTURBANCE).
inline std::optional<std::pair<float, float>> decode_pair(std::span<const uint8_t> payload) {
  return decode_set_target(payload);
}

/// STATE payload.
inline std::vector<uint8_t> encode_state(const State &s) {
  std::vector<uint8_t> out;
  put_u8(out, static_cast<uint8_t>((s.simulated ? 1 : 0) | (s.running ? 2 : 0)));
  put_f32(out, s.period);
  put_f32(out, s.time);
  put_u8(out, s.telemetry_module);
  put_f32(out, s.target_linear);
  put_f32(out, s.target_angular);
  put_planner(out, s.planner);
  control_loop_protocol::put_controller(out, s.wheel_controller);
  for (float v : {s.wheel_radius, s.track_width, s.disturbance_left, s.disturbance_right})
    put_f32(out, v);
  put_str(out, s.wheel_input.name);
  put_str(out, s.wheel_input.unit);
  put_str(out, s.wheel_output.name);
  put_str(out, s.wheel_output.unit);
  control_loop_protocol::put_plant(out, s.wheel_plant);
  for (float v : {s.x, s.y, s.heading})
    put_f32(out, v);
  return out;
}
/// Decode STATE (nullopt when malformed).
inline std::optional<State> decode_state(std::span<const uint8_t> payload) {
  Reader r(payload);
  State s;
  const uint8_t flags = r.u8();
  s.simulated = flags & 1;
  s.running = flags & 2;
  s.period = r.f32();
  s.time = r.f32();
  s.telemetry_module = r.u8();
  s.target_linear = r.f32();
  s.target_angular = r.f32();
  s.planner = read_planner(r);
  s.wheel_controller = control_loop_protocol::read_controller(r);
  s.wheel_radius = r.f32();
  s.track_width = r.f32();
  s.disturbance_left = r.f32();
  s.disturbance_right = r.f32();
  s.wheel_input.name = r.str();
  s.wheel_input.unit = r.str();
  s.wheel_output.name = r.str();
  s.wheel_output.unit = r.str();
  s.wheel_plant = control_loop_protocol::read_plant(r);
  s.x = r.f32();
  s.y = r.f32();
  s.heading = r.f32();
  if (!r.done())
    return std::nullopt;
  return s;
}

/// The base's signals as they stream on the telemetry module, in sample order.
inline std::vector<std::string> telemetry_channels() {
  return {"target linear",
          "target angular",
          "planned linear",
          "planned angular",
          "linear",
          "angular",
          "left setpoint",
          "left speed",
          "left output",
          "right setpoint",
          "right speed",
          "right output",
          "x",
          "y",
          "heading"};
}

} // namespace espp::drive_protocol
