#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <span>
#include <string_view>
#include <vector>

#include "base_component.hpp"
#include "control_loop_service.hpp"
#include "differential_drive.hpp"
#include "dispatcher.hpp"
#include "drive_protocol.hpp"
#include "stream_frame.hpp"
#include "telemetry.hpp"

namespace espp {
/**
 * @brief Dispatcher service exposing an espp::DifferentialDrive over the Drive
 *        Lab protocol (drive_protocol.hpp, module 13 by default), with the
 *        base's signals streaming on its own espp::Telemetry module (3 by
 *        default), for the hosted drive_lab.html web app.
 *
 *   espp::DifferentialDrive drive({...});
 *   espp::DriveService service(drive, {.send = send});
 *   dispatcher.register_module(service);
 *   dispatcher.register_module(service.telemetry());
 *   // the application's loop task, every period:
 *   service.on_sample(drive.step());
 *
 * Like espp::ControlLoopService it does not run the base: the application
 * steps it and hands every sample to every service instance, which streams
 * every Nth one while its host has the telemetry stream enabled.
 *
 * \section drive_service_ex1 DriveService Example
 * \snippet drive_example.cpp drive service example
 */
class DriveService : public BaseComponent {
public:
  using Request = drive_protocol::Request;
  using Reply = drive_protocol::Reply;
  using ErrorCode = control_loop_protocol::ErrorCode;
  using State = drive_protocol::State;
  using Planner = drive_protocol::Planner;

  /// Transmits one encoded frame to the host.
  using send_fn = std::function<void(std::span<const uint8_t> frame)>;

  /// Configuration of a DriveService.
  struct Config {
    /// Transmits an encoded frame (required); called from the request task and
    /// the loop task (on_sample()), so it must be thread-safe.
    send_fn send{nullptr};
    uint8_t module{drive_protocol::kModuleId};    ///< the Drive Lab module id
    uint8_t telemetry_module{Telemetry::kModule}; ///< the signals' telemetry module id
    uint16_t sample_period_ms{20}; ///< streamed sample period until the host asks for another
    espp::Logger::Verbosity log_level{espp::Logger::Verbosity::WARN}; ///< log verbosity
  };

  /**
   * @brief Create the service.
   * @param drive The base to expose (must outlive the service).
   * @param config Configuration parameters.
   */
  explicit DriveService(DifferentialDrive &drive, const Config &config)
      : BaseComponent("DriveService", config.log_level)
      , drive_(drive)
      , config_(config)
      , telemetry_({.channels = drive_protocol::telemetry_channels(),
                    .send = config.send,
                    .module = config.telemetry_module,
                    .stream_on_start = false,
                    .period_ms = config.sample_period_ms ? config.sample_period_ms : uint16_t{20},
                    .log_level = config.log_level}) {}

  DriveService(const DriveService &) = delete;
  DriveService &operator=(const DriveService &) = delete;

  /// The Drive Lab module id.
  uint8_t module_id() const { return config_.module; }

  /// Discovery metadata for registering this service on a Dispatcher.
  Dispatcher::ModuleInfo module_info() const {
    return {.name = "Differential drive",
            .app = "drive_lab.html",
            .description = "Drive a differential base: trajectory planner + wheel speed loops",
            .protocol = drive_protocol::kProtocol,
            .protocol_version = drive_protocol::kProtocolVersion};
  }

  /// The telemetry module streaming the base's signals: register it too.
  Telemetry &telemetry() { return telemetry_; }

  /// Dispatcher entry point: handle one routed frame.
  void handle(const espp::stream_frame::Frame &frame) {
    if (frame.module != module_id() || frame.is_reply())
      return;
    handle_request(frame.type, frame.payload);
  }

  /// Hand the service a sample the base just produced (every step, from the
  /// loop task, without holding a lock the send function takes).
  void on_sample(const DifferentialDrive::Sample &s) {
    if (!telemetry_.streaming() || s.time == last_time_)
      return;
    last_time_ = s.time;
    const float period_s = std::max(drive_.period(), 1e-6f);
    const uint32_t divider = std::max<uint32_t>(
        1, static_cast<uint32_t>(std::lround(telemetry_.period_ms() * 1e-3f / period_s)));
    if (++count_ < divider)
      return;
    count_ = 0;
    const float values[] = {s.target_linear,
                            s.target_angular,
                            s.planned_linear,
                            s.planned_angular,
                            s.linear,
                            s.angular,
                            s.left.reference,
                            s.left.measurement,
                            s.left.output,
                            s.right.reference,
                            s.right.measurement,
                            s.right.output,
                            s.x,
                            s.y,
                            s.heading};
    telemetry_.emit(values, static_cast<uint32_t>(std::llround(s.time * 1e6)));
  }

  /// The base's state as STATE carries it.
  State state() const {
    State s;
    s.simulated = drive_.simulated();
    s.running = drive_.running();
    s.period = drive_.period();
    s.time = static_cast<float>(drive_.time());
    s.telemetry_module = telemetry_.module_id();
    const auto [tl, ta] = drive_.target();
    s.target_linear = tl;
    s.target_angular = ta;
    s.planner = to_wire(drive_.planner());
    s.wheel_controller = drive_.wheel_controller();
    const auto g = drive_.geometry();
    s.wheel_radius = g.wheel_radius;
    s.track_width = g.track_width;
    const auto [dl, dr] = drive_.disturbance();
    s.disturbance_left = dl;
    s.disturbance_right = dr;
    const auto in = drive_.wheel_input_signal(), out = drive_.wheel_output_signal();
    s.wheel_input = {in.name, in.unit};
    s.wheel_output = {out.name, out.unit};
    if (const auto plant = drive_.wheel_plant())
      s.wheel_plant = ControlLoopService::to_wire(*plant);
    const auto last = drive_.last_sample();
    s.x = last.x;
    s.y = last.y;
    s.heading = last.heading;
    return s;
  }

  /// A planner configuration as the protocol carries it.
  static Planner to_wire(const TrajectoryPlanner::Config &c) {
    auto profile = [](const TrajectoryPlanner::MotionProfile &p) {
      return drive_protocol::Profile{p.max_linear_acceleration, p.max_angular_acceleration,
                                     p.max_linear_jerk, p.max_angular_jerk};
    };
    return {.max_linear_velocity = c.max_linear_velocity,
            .max_reverse_linear_velocity = c.max_reverse_linear_velocity,
            .max_angular_velocity = c.max_angular_velocity,
            .driving = profile(c.driving_profile),
            .stopping = profile(c.stopping_profile),
            .enforce_motion_envelope = c.enforce_motion_envelope,
            .max_centripetal_acceleration = c.max_centripetal_acceleration,
            .planning_period = c.planning_period.count()};
  }

  /// A planner from the wire applied to a configuration (other fields kept).
  static TrajectoryPlanner::Config from_wire(const Planner &p, TrajectoryPlanner::Config c) {
    auto profile = [](const drive_protocol::Profile &w) {
      return TrajectoryPlanner::MotionProfile{.max_linear_acceleration = w.max_linear_acceleration,
                                              .max_angular_acceleration =
                                                  w.max_angular_acceleration,
                                              .max_linear_jerk = w.max_linear_jerk,
                                              .max_angular_jerk = w.max_angular_jerk};
    };
    c.max_linear_velocity = p.max_linear_velocity;
    c.max_reverse_linear_velocity = p.max_reverse_linear_velocity;
    c.max_angular_velocity = p.max_angular_velocity;
    c.driving_profile = profile(p.driving);
    c.stopping_profile = profile(p.stopping);
    c.enforce_motion_envelope = p.enforce_motion_envelope;
    c.max_centripetal_acceleration = p.max_centripetal_acceleration;
    c.planning_period = std::chrono::duration<float>(p.planning_period);
    return c;
  }

protected:
  static bool planner_valid(const Planner &p) {
    const float values[] = {p.max_linear_velocity,
                            p.max_reverse_linear_velocity,
                            p.max_angular_velocity,
                            p.driving.max_linear_acceleration,
                            p.driving.max_angular_acceleration,
                            p.driving.max_linear_jerk,
                            p.driving.max_angular_jerk,
                            p.stopping.max_linear_acceleration,
                            p.stopping.max_angular_acceleration,
                            p.stopping.max_linear_jerk,
                            p.stopping.max_angular_jerk,
                            p.max_centripetal_acceleration,
                            p.planning_period};
    return std::all_of(std::begin(values), std::end(values),
                       [](float v) { return std::isfinite(v) && v >= 0.0f; });
  }

  void handle_request(uint8_t type, std::span<const uint8_t> payload) {
    namespace dp = drive_protocol;
    namespace cp = control_loop_protocol;
    switch (static_cast<Request>(type)) {
    case Request::GetState:
      if (!payload.empty())
        return send_error(type, ErrorCode::BadPayload, "GET_STATE takes no payload");
      break;
    case Request::SetTarget: {
      const auto t = dp::decode_set_target(payload);
      if (!t)
        return send_error(type, ErrorCode::BadPayload, "malformed SET_TARGET");
      if (!drive_.set_target(t->first, t->second))
        return send_error(type, ErrorCode::InvalidValue, "the target must be finite");
      return; // no reply: the target streams
    }
    case Request::SetPlanner: {
      const auto p = dp::decode_set_planner(payload);
      if (!p)
        return send_error(type, ErrorCode::BadPayload, "malformed SET_PLANNER");
      if (!planner_valid(*p) || !drive_.set_planner(from_wire(*p, drive_.planner())))
        return send_error(type, ErrorCode::InvalidValue,
                          "invalid planner (a negative or non-finite limit, a velocity or "
                          "acceleration of 0, or a planning period shorter than the loop's)");
      break;
    }
    case Request::SetWheelController: {
      const auto c = cp::decode_set_controller(payload);
      if (!c)
        return send_error(type, ErrorCode::BadPayload, "malformed SET_WHEEL_CONTROLLER");
      if (!drive_.set_wheel_controller(*c))
        return send_error(type, ErrorCode::InvalidValue, "invalid controller parameters");
      break;
    }
    case Request::SetWheelPlant: {
      const auto plant = cp::decode_set_plant(payload);
      if (!plant)
        return send_error(type, ErrorCode::BadPayload, "malformed SET_WHEEL_PLANT");
      if (!drive_.simulated())
        return send_error(type, ErrorCode::NotSimulated, "this base drives real wheels");
      if (!drive_.set_wheel_plant(ControlLoopService::from_wire(plant->plant)))
        return send_error(type, ErrorCode::InvalidValue,
                          "invalid plant (a non-finite coefficient or a negative effect)");
      auto keep_or = [](const cp::Signal &s, const ControlLoop::Signal &current) {
        return s.name.empty() && s.unit.empty() ? current : ControlLoop::Signal{s.name, s.unit};
      };
      drive_.set_wheel_signals(keep_or(plant->input, drive_.wheel_input_signal()),
                               keep_or(plant->output, drive_.wheel_output_signal()));
      break;
    }
    case Request::SetGeometry: {
      const auto g = dp::decode_pair(payload);
      if (!g)
        return send_error(type, ErrorCode::BadPayload, "malformed SET_GEOMETRY");
      if (!drive_.set_geometry({.wheel_radius = g->first, .track_width = g->second}))
        return send_error(type, ErrorCode::InvalidValue,
                          "the wheel radius and track width must be > 0");
      break;
    }
    case Request::SetDisturbance: {
      const auto d = dp::decode_pair(payload);
      if (!d)
        return send_error(type, ErrorCode::BadPayload, "malformed SET_DISTURBANCE");
      if (!drive_.simulated())
        return send_error(type, ErrorCode::NotSimulated, "this base drives real wheels");
      if (!drive_.set_disturbance(d->first, d->second))
        return send_error(type, ErrorCode::InvalidValue, "the disturbances must be finite");
      break;
    }
    case Request::SetRunning: {
      const auto running = cp::decode_set_running(payload);
      if (!running)
        return send_error(type, ErrorCode::BadPayload, "malformed SET_RUNNING");
      drive_.set_running(*running);
      break;
    }
    case Request::Reset:
      if (!payload.empty())
        return send_error(type, ErrorCode::BadPayload, "RESET takes no payload");
      drive_.reset();
      last_time_ = -1.0;
      break;
    default:
      return send_error(type, ErrorCode::UnknownRequest, "unknown Drive Lab request");
    }
    send(Reply::State, dp::encode_state(state()));
  }

  void send(Reply reply, const std::vector<uint8_t> &payload) {
    if (!config_.send)
      return;
    config_.send(espp::stream_frame::build_frame(/*reply=*/true, config_.module,
                                                 static_cast<uint8_t>(reply), payload));
  }

  void send_error(uint8_t request_type, ErrorCode code, std::string_view message) {
    logger_.warn("request 0x{:02x}: {}", request_type, message);
    send(Reply::Error, control_loop_protocol::encode_error(request_type, code, message));
  }

  DifferentialDrive &drive_;
  Config config_;
  Telemetry telemetry_;
  uint32_t count_{0};
  double last_time_{-1.0};
};
} // namespace espp
