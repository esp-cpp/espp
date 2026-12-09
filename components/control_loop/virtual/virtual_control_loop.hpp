#pragma once

// The virtual Control Lab device: what the control_loop example serves (an
// espp::ControlLoop around a simulated plant, behind espp::ControlLoopService
// and its espp::Telemetry, on a stream_frame dispatcher with capability
// discovery), on one thread and with no tasks, so it builds for a host test and
// for WebAssembly (virtual_control_loop_wasm.cpp), where the Control Lab web
// app uses it as a "virtual device":
//
//   espp::VirtualControlLoop device({});
//   device.feed(request_bytes);                  // replies are queued at once
//   device.tick(std::chrono::milliseconds(10));  // the loop runs 10 periods, samples stream
//   auto bytes = device.take_output();
//
// It starts as the example does: a PI speed loop around a simulated brushed DC
// motor behind a 12 V driver, following a square wave. Everything else -- the
// controller, the reference, the plant (from a plant spec), a disturbance --
// the web app changes over the protocol, as it would on a device.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "control_loop.hpp"
#include "control_loop_service.hpp"
#include "dispatcher.hpp"

namespace espp {

class VirtualControlLoop {
public:
  struct Config {
    std::string device_name{"Virtual control loop"}; ///< discovery device name
    std::string firmware{"virtual"};                 ///< discovery firmware string
  };

  /// The loop the device starts with (also the control_loop example's).
  static ControlLoop::Config default_loop() {
    return {.period = 0.001f,
            .controller = {.type = ControlLoop::ControllerType::Pid,
                           .pid = {.kp = 50.0f,
                                   .ki = 150.0f,
                                   .kd = 0.0f,
                                   .integrator_min = -12.0f,
                                   .integrator_max = 12.0f,
                                   .output_min = -12.0f,
                                   .output_max = 12.0f},
                           .adrc_first_order = {.b0 = 0.2f,
                                                .controller_bandwidth = 6.0f,
                                                .observer_bandwidth = 20.0f,
                                                .output_min = -12.0f,
                                                .output_max = 12.0f},
                           .adrc_second_order = {.b0 = 1.0f,
                                                 .controller_bandwidth = 10.0f,
                                                 .observer_bandwidth = 40.0f,
                                                 .output_min = -12.0f,
                                                 .output_max = 12.0f}},
            .reference = {.waveform = ControlLoop::Waveform::Square,
                          .offset = 0.0f,
                          .amplitude = 0.5f,
                          .period = 4.0f,
                          .delay = 0.5f},
            .plant = {.model = Plant::Model::dc_motor(0.01f, 0.1f, 0.01f, 1.0f, 0.5f),
                      .effects = {.input_min = -12.0f,
                                  .input_max = 12.0f,
                                  .noise = 0.002f,
                                  .quantization = 0.001f}},
            .input = {"voltage", "V"},
            .output = {"speed", "rad/s"},
            .log_level = Logger::Verbosity::ERROR};
  }

  explicit VirtualControlLoop(const Config &config)
      : loop_(default_loop())
      , service_(loop_, {.send = [this](std::span<const uint8_t> f) { append(f); },
                         .log_level = Logger::Verbosity::ERROR}) {
    dispatcher_.register_module(service_);
    dispatcher_.register_module(service_.telemetry());
    dispatcher_.set_device_info(config.device_name, config.firmware);
    dispatcher_.serve_discovery([this](std::span<const uint8_t> f) { append(f); });
  }

  /// Bytes from the host; the replies are queued for take_output() at once.
  void feed(std::span<const uint8_t> bytes) { dispatcher_.feed(bytes); }

  /// Advance simulated time by dt: run every control period that falls in it
  /// (and stream the samples that are due).
  void tick(std::chrono::milliseconds dt) {
    // whole microseconds: a float period (0.001f is a hair over 1 ms) must not
    // lose a step per second to rounding
    pending_us_ += std::chrono::duration_cast<std::chrono::microseconds>(dt).count();
    const int64_t period_us = std::max<int64_t>(1, std::llround(loop_.period() * 1e6));
    while (pending_us_ >= period_us) {
      pending_us_ -= period_us;
      service_.on_sample(loop_.step());
    }
  }

  /// Everything the device sent since the last call, as one byte stream.
  std::vector<uint8_t> take_output() { return std::exchange(output_, {}); }

  ControlLoop &loop() { return loop_; }

private:
  void append(std::span<const uint8_t> frame) {
    output_.insert(output_.end(), frame.begin(), frame.end());
  }

  std::vector<uint8_t> output_; // written by the service: declared (constructed) before it
  int64_t pending_us_{0};
  ControlLoop loop_;
  ControlLoopService service_;
  Dispatcher dispatcher_;
};

} // namespace espp
