#pragma once

// A stand-in for espp::Twai that runs a SimulatedDs402Node instead of the TWAI
// peripheral (CONFIG_CAN_BRIDGE_SIMULATED_NODE, and the virtual CAN bridge in
// ../virtual). It exposes the subset of the espp::Twai interface the bridge
// uses -- Config (with the same field names), Message, initialize() / start() /
// stop() / transmit() -- so the bridge (can_bridge_service.hpp) takes it in
// place of espp::Twai unchanged:
//
//   - transmit() hands the frame to the node as if it had been received on the
//     bus; the node's responses come back through Config::on_receive, promptly
//     but never from inside transmit() itself. As with real hardware, a
//     response and the OK the bridge sends for the CAN_TX that caused it are
//     not ordered with respect to each other (the response may reach the host
//     first); the web apps match responses by COB-ID, not by their position
//     after the OK.
//   - time: on ESP-IDF a bus task ticks the node (heartbeat, TPDO event timer,
//     motion) every Config::tick_period and delivers its frames. With
//     tick_period 0 (the default off ESP-IDF, where there is no task) the bus
//     is MANUAL: the owner calls poll(dt), which advances the node by dt and
//     delivers what it sent -- a single-threaded host or WebAssembly build
//     steps it from its own loop.
//   - in LISTEN_ONLY mode transmit() fails as a real listen-only node cannot
//     send; the node's own traffic (heartbeat, boot-up) is still observed.
//   - set_node_connected(false) unplugs the node: frames on the bus get no
//     answer and it sends nothing; plugging it back in boots it (boot-up
//     message, then heartbeats).
//
// Frames the host sends are not echoed back (a controller does not receive its
// own transmissions).

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <system_error>
#include <vector>

#if defined(ESP_PLATFORM)
#include "task.hpp"
#include "twai.hpp"
#define CAN_BRIDGE_SIMULATED_BUS_HAS_TASK 1
#else
#define CAN_BRIDGE_SIMULATED_BUS_HAS_TASK 0
#endif

#include "simulated_ds402_node.hpp"

namespace can_bridge {

class SimulatedCanBus {
public:
#if CAN_BRIDGE_SIMULATED_BUS_HAS_TASK
  using Message = espp::Twai::Message;
  using Mode = espp::Twai::Mode;
  using receive_callback_fn = espp::Twai::receive_callback_fn;
  using error_callback_fn = espp::Twai::error_callback_fn;
#else
  /// The fields of espp::Twai::Message the bridge uses.
  struct Message {
    uint32_t id{0};
    bool extended{false};
    bool rtr{false};
    uint8_t dlc{0};
    std::array<uint8_t, 8> data{};
  };
  enum class Mode { NORMAL, LISTEN_ONLY };
  using receive_callback_fn = std::function<void(const Message &)>;
  using error_callback_fn = std::function<void(uint32_t)>;
#endif

  struct Config {
    int tx_gpio{-1};                         ///< Ignored (kept for espp::Twai::Config parity).
    int rx_gpio{-1};                         ///< Ignored.
    uint32_t baudrate{500000};               ///< Reported only; the simulation has no bit timing.
    Mode mode{Mode::NORMAL};                 ///< LISTEN_ONLY refuses transmit().
    receive_callback_fn on_receive{nullptr}; ///< Called for each frame the node sends.
    error_callback_fn on_error{nullptr};     ///< Never called (the simulated bus has no errors).
    bool auto_start{true};                   ///< If true, the node runs at the end of initialize().
    uint8_t node_id{1};                      ///< The simulated node's CANopen node id (1..127).
    /// Simulation step of the bus task (heartbeat / TPDO / motion); 0 = manual,
    /// the owner calls poll(). Only ESP-IDF builds have the task.
    std::chrono::milliseconds tick_period{CAN_BRIDGE_SIMULATED_BUS_HAS_TASK ? 5 : 0};
  };

  explicit SimulatedCanBus(const Config &config)
      : config_(config)
      , node_(SimulatedDs402Node::Config{.node_id = config.node_id}) {}

  ~SimulatedCanBus() {
    std::error_code ec;
    stop(ec);
  }

  bool initialize(std::error_code &ec) {
    ec.clear();
    if (config_.node_id < 1 || config_.node_id > 127) {
      ec = std::make_error_code(std::errc::invalid_argument);
      return false;
    }
    if (config_.tick_period < std::chrono::milliseconds(0)) {
      ec = std::make_error_code(std::errc::invalid_argument);
      return false;
    }
    if (config_.tick_period > std::chrono::milliseconds(0) && !CAN_BRIDGE_SIMULATED_BUS_HAS_TASK) {
      ec = std::make_error_code(std::errc::not_supported); // no bus task here: use poll()
      return false;
    }
    initialized_ = true;
    return config_.auto_start ? start(ec) : true;
  }

  bool start(std::error_code &ec) {
    ec.clear();
    if (!initialized_) {
      ec = std::make_error_code(std::errc::operation_not_permitted);
      return false;
    }
    if (running())
      return true;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      node_.reset_communication(); // boot-up message on the first tick
      pending_.clear();
    }
    if (manual()) {
      manual_running_ = true;
      return true;
    }
#if CAN_BRIDGE_SIMULATED_BUS_HAS_TASK
    last_tick_ = std::chrono::steady_clock::now();
    task_ = std::make_unique<espp::Task>(
        espp::Task::Config{.callback = [this]() { return run(); },
                           .task_config = {.name = "sim_can_bus", .stack_size_bytes = 6 * 1024}});
    if (!task_->start()) {
      task_.reset(); // no bus task: transmit() must not accept frames nobody delivers
      ec = std::make_error_code(std::errc::resource_unavailable_try_again);
      return false;
    }
#endif
    return true;
  }

  bool stop(std::error_code &ec) {
    ec.clear();
    manual_running_ = false;
#if CAN_BRIDGE_SIMULATED_BUS_HAS_TASK
    if (task_) {
      task_->stop(); // run() returns within one tick_period, so this is prompt
      task_.reset();
    }
#endif
    return true;
  }

  /// Hand a host frame to the simulated node. Its responses are delivered via
  /// Config::on_receive from the bus task (possibly before this returns), or
  /// from the next poll() on a manual bus.
  bool transmit(const Message &message, std::error_code &ec) {
    ec.clear();
    if (!running()) {
      ec = std::make_error_code(std::errc::not_connected);
      return false;
    }
    if (config_.mode == Mode::LISTEN_ONLY) {
      ec = std::make_error_code(
          std::errc::operation_not_permitted); // a listen-only node never transmits
      return false;
    }
    if (message.dlc > 8) {
      ec = std::make_error_code(std::errc::invalid_argument);
      return false;
    }
    espp::detail::CanFrame in;
    in.id = message.id;
    in.extended = message.extended;
    in.rtr = message.rtr;
    in.dlc = message.dlc;
    in.data = message.data;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (node_connected_)
        node_.process(in, pending_);
    }
#if CAN_BRIDGE_SIMULATED_BUS_HAS_TASK
    // wake the bus task so the reply goes out right away (it also runs every tick_period)
    {
      std::lock_guard<std::mutex> lock(wake_mutex_);
      wake_ = true;
    }
    wake_cv_.notify_one();
#endif
    return true;
  }

  /// Manual bus (tick_period 0): advance the node by `dt` (0 just delivers what
  /// it answered since the last poll) and deliver its frames via on_receive.
  void poll(std::chrono::milliseconds dt) {
    if (!manual() || !running())
      return;
    step(dt);
  }

  /// Plug the simulated node in or out (see the header comment). Plugging it
  /// back in boots it.
  void set_node_connected(bool connected) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (connected && !node_connected_)
      node_.reset_communication();
    if (!connected)
      pending_.clear();
    node_connected_ = connected;
  }
  bool node_connected() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return node_connected_;
  }

  /// The simulated node (for a host test or a virtual device to inspect).
  /// Not thread-safe against a running bus task.
  SimulatedDs402Node &node() { return node_; }

private:
  bool manual() const { return config_.tick_period == std::chrono::milliseconds(0); }
  bool running() const {
#if CAN_BRIDGE_SIMULATED_BUS_HAS_TASK
    if (task_)
      return true;
#endif
    return manual_running_;
  }

  // Advance the node by dt and deliver its frames (bus task, or poll()).
  void step(std::chrono::milliseconds dt) {
    // frames_ is reused across steps (cleared, then swapped with pending_) so
    // the periodic task does not allocate
    auto &frames = frames_;
    frames.clear();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (node_connected_ && dt > std::chrono::milliseconds(0))
        node_.tick(dt, pending_);
      frames.swap(pending_);
    }
    // deliver outside the node lock: on_receive takes the bridge's stream / tx
    // mutexes and must never run with mutex_ held (transmit() holds it while
    // it feeds the node from a dispatcher worker)
    if (config_.on_receive) {
      for (const auto &f : frames) {
        Message m;
        m.id = f.id;
        m.extended = f.extended;
        m.rtr = f.rtr;
        m.dlc = f.dlc;
        m.data = f.data;
        config_.on_receive(m);
      }
    }
  }

#if CAN_BRIDGE_SIMULATED_BUS_HAS_TASK
  bool run() {
    {
      std::unique_lock<std::mutex> lock(wake_mutex_);
      wake_cv_.wait_for(lock, config_.tick_period, [this] { return wake_; });
      wake_ = false;
    }
    const auto now = std::chrono::steady_clock::now();
    auto dt = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_tick_);
    if (dt >= config_.tick_period)
      last_tick_ = now;
    else
      dt = std::chrono::milliseconds(0); // a wake-up for a reply: deliver, do not advance
    step(dt);
    return false; // keep running
  }
#endif

  Config config_;
  SimulatedDs402Node node_;
  mutable std::mutex mutex_; // guards node_ + pending_ + node_connected_
  std::vector<espp::detail::CanFrame> pending_;
  std::vector<espp::detail::CanFrame> frames_; // delivery buffer (reused)
  bool node_connected_{true};
  bool initialized_{false};
  bool manual_running_{false};
#if CAN_BRIDGE_SIMULATED_BUS_HAS_TASK
  std::mutex wake_mutex_; // guards wake_ (transmit() -> bus task wake-up)
  std::condition_variable wake_cv_;
  bool wake_{false};
  std::unique_ptr<espp::Task> task_;
  std::chrono::steady_clock::time_point last_tick_{};
#endif
};

} // namespace can_bridge
