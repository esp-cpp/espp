#pragma once

// The virtual CAN bridge: the bridge firmware's protocol side
// (CanBridgeService, the same code the can_bridge example runs) on a manual
// SimulatedCanBus with the simulated DS402 node, behind the stream_frame
// dispatcher with capability discovery. It is a byte stream like the USB
// vendor / CDC endpoints: feed() it what a host would send, collect what the
// device answers with take_output(), and advance time with tick(). It is
// single-threaded (no tasks, no timers), so it builds for a host test and for
// WebAssembly (virtual_can_bridge_wasm.cpp), where the web apps use it as a
// "virtual device" transport.
//
//   can_bridge::VirtualCanBridge device({.node_id = 1});
//   device.feed(request_bytes);          // replies are queued at once
//   device.tick(std::chrono::milliseconds(10)); // heartbeats, motion, ...
//   auto bytes = device.take_output();   // feed these to the host's parser

#include <chrono>
#include <cstdint>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "can_bridge_protocol.hpp"
#include "can_bridge_service.hpp"
#include "dispatcher.hpp"
#include "simulated_can_bus.hpp"

namespace can_bridge {

class VirtualCanBridge {
public:
  struct Config {
    uint8_t node_id{1}; ///< The simulated DS402 node's CANopen node id (1..127).
    std::string device_name{"Virtual CAN bridge"}; ///< Discovery device name.
    std::string firmware{"virtual"};               ///< Discovery firmware string.
  };

  explicit VirtualCanBridge(const Config &config)
      : config_(config)
      , bridge_({.configure_bus =
                     [node_id = config.node_id](SimulatedCanBus::Config &cfg) {
                       cfg.node_id = node_id;
                       cfg.tick_period = std::chrono::milliseconds(0); // manual: tick() steps it
                     },
                 // a bus created by START starts with the node plugged in or
                 // out as set_node_connected() last left it
                 .on_bus_started =
                     [this](SimulatedCanBus &bus) { bus.set_node_connected(node_connected_); }}) {
    auto send = [this](std::span<const uint8_t> frame) {
      output_.insert(output_.end(), frame.begin(), frame.end());
    };
    dispatcher_.register_module(
        kModuleId, [this, send](const espp::stream_frame::Frame &f) { bridge_.handle(f, send); },
        {.name = "CAN Bridge",
         .app = "can_bridge_console.html",
         .description = "Virtual CAN 2.0 bridge with a simulated DS402 node",
         .protocol = kProtocol,
         .protocol_version = kProtocolVersion});
    dispatcher_.set_device_info(config_.device_name, config_.firmware);
    dispatcher_.serve_discovery(send);
  }

  /// Bytes from the host (any split: the dispatcher reassembles frames). The
  /// replies, and what the node answered on the bus, are queued for
  /// take_output() before this returns.
  void feed(std::span<const uint8_t> bytes) {
    dispatcher_.feed(bytes);
    step(std::chrono::milliseconds(0));
  }

  /// Advance the simulation by dt (the node's heartbeat, TPDO timer, motion).
  void tick(std::chrono::milliseconds dt) { step(dt); }

  /// Everything the device sent since the last call, as one byte stream.
  std::vector<uint8_t> take_output() { return std::exchange(output_, {}); }

  /// Plug the simulated node in or out (out: SDO requests time out, no
  /// heartbeat; back in: it boots). Kept across bus restarts.
  void set_node_connected(bool connected) {
    node_connected_ = connected;
    bridge_.with_bus([connected](SimulatedCanBus &bus) { bus.set_node_connected(connected); });
  }
  bool node_connected() const { return node_connected_; }

  const Config &config() const { return config_; }

private:
  void step(std::chrono::milliseconds dt) {
    bridge_.with_bus([dt](SimulatedCanBus &bus) { bus.poll(dt); });
  }

  Config config_;
  std::vector<uint8_t> output_;
  bool node_connected_{true};
  CanBridgeService<SimulatedCanBus> bridge_;
  espp::Dispatcher dispatcher_;
};

} // namespace can_bridge
