#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <functional>
#include <span>
#include <string_view>
#include <vector>

#include "base_component.hpp"
#include "control_loop.hpp"
#include "control_loop_protocol.hpp"
#include "dispatcher.hpp"
#include "stream_frame.hpp"
#include "telemetry.hpp"

namespace espp {
/**
 * @brief Dispatcher service exposing an espp::ControlLoop over the Control
 *        Lab protocol (control_loop_protocol.hpp, module 12 by default), with
 *        the loop's signals streaming on its own espp::Telemetry module (3 by
 *        default), so a host (the hosted control_lab.html web app) can see
 *        and tune the loop and plot it -- and the Serial Plotter can plot it.
 *
 *   espp::ControlLoop loop({...});
 *   espp::ControlLoopService service(loop, {.send = send});
 *   dispatcher.register_module(service);
 *   dispatcher.register_module(service.telemetry());
 *   // the application's loop task, every period:
 *   service.on_sample(loop.step());
 *
 * The service does not run the loop: the application owns the one loop task
 * (there is only one loop, however many transports serve it) and hands every
 * sample to every service instance through on_sample(), which streams every
 * Nth one while that transport's host has the telemetry stream enabled (N
 * follows the sample period the host asks for in SET_STREAM, 20 ms by
 * default). One instance per byte stream, like the other espp services.
 *
 * \section control_loop_service_ex1 ControlLoopService Example
 * \snippet control_loop_example.cpp control loop service example
 */
class ControlLoopService : public BaseComponent {
public:
  using Request = control_loop_protocol::Request;
  using Reply = control_loop_protocol::Reply;
  using ErrorCode = control_loop_protocol::ErrorCode;
  using State = control_loop_protocol::State;
  using PlantModel = control_loop_protocol::PlantModel;

  /// Transmits one encoded frame to the host.
  using send_fn = std::function<void(std::span<const uint8_t> frame)>;

  /// Configuration of a ControlLoopService.
  struct Config {
    /// Transmits an encoded frame (required). Called from the task that feeds
    /// handle() (replies) AND from the loop task (on_sample(): the telemetry
    /// stream), so it must be thread-safe.
    send_fn send{nullptr};
    uint8_t module{control_loop_protocol::kModuleId}; ///< the Control Lab module id
    uint8_t telemetry_module{Telemetry::kModule};     ///< the loop signals' telemetry module id
    uint16_t sample_period_ms{20}; ///< streamed sample period until the host asks for another
    espp::Logger::Verbosity log_level{espp::Logger::Verbosity::WARN}; ///< log verbosity
  };

  /**
   * @brief Create the service.
   * @param loop The loop to expose (must outlive the service).
   * @param config Configuration parameters.
   */
  explicit ControlLoopService(ControlLoop &loop, const Config &config)
      : BaseComponent("ControlLoopService", config.log_level)
      , loop_(loop)
      , config_(config)
      , telemetry_({.channels = control_loop_protocol::telemetry_channels(loop.controller().type),
                    .send = config.send,
                    .module = config.telemetry_module,
                    .stream_on_start = false,
                    .period_ms = config.sample_period_ms ? config.sample_period_ms : uint16_t{20},
                    .log_level = config.log_level})
      , channels_type_(loop.controller().type) {}

  ControlLoopService(const ControlLoopService &) = delete;
  ControlLoopService &operator=(const ControlLoopService &) = delete;

  /// The Control Lab module id.
  uint8_t module_id() const { return config_.module; }

  /// Discovery metadata for registering this service on a Dispatcher.
  Dispatcher::ModuleInfo module_info() const {
    return {.name = "Control loop",
            .app = "control_lab.html",
            .description = "Tune a PID / ADRC control loop against a simulated or real plant",
            .protocol = control_loop_protocol::kProtocol,
            .protocol_version = control_loop_protocol::kProtocolVersion};
  }

  /// The telemetry module streaming the loop's signals: register it on the
  /// same dispatcher.
  Telemetry &telemetry() { return telemetry_; }

  /// Dispatcher entry point: handle one routed frame (frames for other
  /// modules and reply-flagged frames are ignored).
  void handle(const espp::stream_frame::Frame &frame) {
    if (frame.module != module_id() || frame.is_reply())
      return;
    handle_request(frame.type, frame.payload);
  }

  /**
   * @brief Hand the service a sample the loop just produced.
   * @param sample What ControlLoop::step() returned.
   * @note Call it from the loop task for EVERY step, without holding any lock
   *       the send function takes: it streams every Nth sample while the
   *       host has the telemetry stream enabled.
   */
  void on_sample(const ControlLoop::Sample &sample) {
    const auto type = loop_.controller().type;
    if (type != channels_type_) {
      channels_type_ = type;
      telemetry_.set_channels(control_loop_protocol::telemetry_channels(type)); // resends SCHEMA
    }
    if (!telemetry_.streaming() || sample.time == last_time_)
      return; // stopped loops repeat their last sample: nothing new to stream
    last_time_ = sample.time;
    const float period_s = std::max(loop_.period(), 1e-6f);
    const uint32_t divider = std::max<uint32_t>(
        1, static_cast<uint32_t>(std::lround(telemetry_.period_ms() * 1e-3f / period_s)));
    if (++count_ < divider)
      return;
    count_ = 0;
    std::vector<float> values = {sample.reference, sample.measurement, sample.output, sample.error};
    const size_t terms = channel_terms(type);
    values.insert(values.end(), sample.terms.begin(), sample.terms.begin() + terms);
    values.push_back(sample.plant_output);
    values.push_back(sample.disturbance);
    telemetry_.emit(values, static_cast<uint32_t>(std::llround(sample.time * 1e6)));
  }

  /// The loop's state as STATE carries it.
  State state() const {
    State s;
    s.simulated = loop_.simulated();
    s.running = loop_.running();
    s.period = loop_.period();
    s.time = static_cast<float>(loop_.time());
    s.telemetry_module = telemetry_.module_id();
    s.disturbance = loop_.disturbance();
    s.controller = loop_.controller();
    s.reference = loop_.reference();
    s.input = {loop_.input_signal().name, loop_.input_signal().unit};
    s.output = {loop_.output_signal().name, loop_.output_signal().unit};
    if (const auto plant = loop_.plant())
      s.plant = to_wire(*plant);
    return s;
  }

  /// A simulated plant's configuration as the protocol carries it.
  static PlantModel to_wire(const Plant::Config &config) {
    const auto &m = config.model;
    const auto &e = config.effects;
    return {.a = m.a,
            .b = m.b,
            .c = m.c,
            .d = m.d,
            .input_min = e.input_min,
            .input_max = e.input_max,
            .input_rate_limit = e.input_rate_limit,
            .deadband = e.deadband,
            .delay = e.delay,
            .noise = e.noise,
            .quantization = e.quantization,
            .seed = e.seed};
  }

  /// A plant from the wire as a Plant::Config.
  static Plant::Config from_wire(const PlantModel &p) {
    return {.model = {.a = p.a, .b = p.b, .c = p.c, .d = p.d},
            .effects = {.input_min = p.input_min,
                        .input_max = p.input_max,
                        .input_rate_limit = p.input_rate_limit,
                        .deadband = p.deadband,
                        .delay = p.delay,
                        .noise = p.noise,
                        .quantization = p.quantization,
                        .seed = p.seed}};
  }

protected:
  static size_t channel_terms(control_loop::ControllerType type) {
    switch (type) {
    case control_loop::ControllerType::Pid:
      return 3;
    case control_loop::ControllerType::AdrcFirstOrder:
      return 2;
    case control_loop::ControllerType::AdrcSecondOrder:
      return 3;
    default:
      return 0;
    }
  }

  void handle_request(uint8_t type, std::span<const uint8_t> payload) {
    namespace p = control_loop_protocol;
    switch (static_cast<Request>(type)) {
    case Request::GetState:
      if (!payload.empty())
        return send_error(type, ErrorCode::BadPayload, "GET_STATE takes no payload");
      break;
    case Request::SetController: {
      const auto c = p::decode_set_controller(payload);
      if (!c)
        return send_error(type, ErrorCode::BadPayload, "malformed SET_CONTROLLER");
      if (!loop_.set_controller(*c))
        return send_error(type, ErrorCode::InvalidValue,
                          "invalid controller parameters (non-finite, min >= max, "
                          "b0 = 0 or a bandwidth <= 0)");
      break;
    }
    case Request::SetReference: {
      const auto ref = p::decode_set_reference(payload);
      if (!ref)
        return send_error(type, ErrorCode::BadPayload, "malformed SET_REFERENCE");
      if (!loop_.set_reference(*ref))
        return send_error(type, ErrorCode::InvalidValue,
                          "invalid reference (non-finite, period <= 0 or delay < 0)");
      break;
    }
    case Request::SetPlant: {
      const auto plant = p::decode_set_plant(payload);
      if (!plant)
        return send_error(type, ErrorCode::BadPayload, "malformed SET_PLANT");
      if (!loop_.simulated())
        return send_error(type, ErrorCode::NotSimulated, "this loop controls real hardware");
      if (!loop_.set_plant(from_wire(plant->plant)))
        return send_error(type, ErrorCode::InvalidValue,
                          "invalid plant (a non-finite coefficient or a negative effect)");
      // a plant spec's signals rename the loop's (an unnamed one keeps its name)
      auto keep_or = [](const control_loop_protocol::Signal &s,
                        const ControlLoop::Signal &current) {
        return s.name.empty() && s.unit.empty() ? current : ControlLoop::Signal{s.name, s.unit};
      };
      loop_.set_signals(keep_or(plant->input, loop_.input_signal()),
                        keep_or(plant->output, loop_.output_signal()));
      break;
    }
    case Request::SetDisturbance: {
      const auto value = p::decode_set_disturbance(payload);
      if (!value)
        return send_error(type, ErrorCode::BadPayload, "malformed SET_DISTURBANCE");
      if (!loop_.simulated())
        return send_error(type, ErrorCode::NotSimulated, "this loop controls real hardware");
      if (!loop_.set_disturbance(*value))
        return send_error(type, ErrorCode::InvalidValue, "the disturbance must be finite");
      break;
    }
    case Request::SetRunning: {
      const auto running = p::decode_set_running(payload);
      if (!running)
        return send_error(type, ErrorCode::BadPayload, "malformed SET_RUNNING");
      loop_.set_running(*running);
      break;
    }
    case Request::Reset:
      if (!payload.empty())
        return send_error(type, ErrorCode::BadPayload, "RESET takes no payload");
      loop_.reset();
      last_time_ = -1.0;
      break;
    default:
      return send_error(type, ErrorCode::UnknownRequest, "unknown Control Lab request");
    }
    send(Reply::State, p::encode_state(state()));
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

  ControlLoop &loop_;
  Config config_;
  Telemetry telemetry_;
  control_loop::ControllerType channels_type_;
  uint32_t count_{0};
  double last_time_{-1.0};
};
} // namespace espp
