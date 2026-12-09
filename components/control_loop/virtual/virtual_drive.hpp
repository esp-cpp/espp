#pragma once

// The virtual Drive Lab device: what the drive example serves (an
// espp::DifferentialDrive -- a trajectory planner and two wheel speed loops
// around simulated DC motors -- behind espp::DriveService and its
// espp::Telemetry, on a dispatcher with capability discovery), on one thread
// and with no tasks, so it builds for a host test and for WebAssembly
// (virtual_drive_wasm.cpp), where the Drive Lab web app uses it as a "virtual
// device":
//
//   espp::VirtualDrive device({});
//   device.feed(request_bytes);                  // replies are queued at once
//   device.tick(std::chrono::milliseconds(10));  // the base runs 10 periods, samples stream
//   auto bytes = device.take_output();

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "differential_drive.hpp"
#include "dispatcher.hpp"
#include "drive_service.hpp"

namespace espp {

class VirtualDrive {
public:
  struct Config {
    std::string device_name{"Virtual differential drive"}; ///< discovery device name
    std::string firmware{"virtual"};                       ///< discovery firmware string
  };

  explicit VirtualDrive(const Config &config)
      : drive_({.log_level = Logger::Verbosity::ERROR})
      , service_(drive_, {.send = [this](std::span<const uint8_t> f) { append(f); },
                          .log_level = Logger::Verbosity::ERROR}) {
    dispatcher_.register_module(service_);
    dispatcher_.register_module(service_.telemetry());
    dispatcher_.set_device_info(config.device_name, config.firmware);
    dispatcher_.serve_discovery([this](std::span<const uint8_t> f) { append(f); });
  }

  /// Bytes from the host; the replies are queued for take_output() at once.
  void feed(std::span<const uint8_t> bytes) { dispatcher_.feed(bytes); }

  /// Advance simulated time by dt (whole wheel-loop periods; the rest carries over).
  void tick(std::chrono::milliseconds dt) {
    pending_us_ += std::chrono::duration_cast<std::chrono::microseconds>(dt).count();
    const int64_t period_us = std::max<int64_t>(1, std::llround(drive_.period() * 1e6));
    while (pending_us_ >= period_us) {
      pending_us_ -= period_us;
      service_.on_sample(drive_.step());
    }
  }

  /// Everything the device sent since the last call, as one byte stream.
  std::vector<uint8_t> take_output() { return std::exchange(output_, {}); }

  DifferentialDrive &drive() { return drive_; }

private:
  void append(std::span<const uint8_t> frame) {
    output_.insert(output_.end(), frame.begin(), frame.end());
  }

  std::vector<uint8_t> output_; // written by the service: declared (constructed) before it
  int64_t pending_us_{0};
  DifferentialDrive drive_;
  DriveService service_;
  Dispatcher dispatcher_;
};

} // namespace espp
