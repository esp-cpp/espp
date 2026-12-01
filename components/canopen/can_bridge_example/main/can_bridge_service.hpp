#pragma once

// The CAN bridge's device side: the protocol of can_bridge_protocol.hpp served
// over one CAN bus. Bus is espp::Twai on the bridge hardware, or
// SimulatedCanBus (a simulated DS402 node instead of the transceiver) in the
// simulated firmware and in the virtual CAN bridge (../virtual), so all three
// run this same code.
//
//   CanBridgeService<espp::Twai> bridge({.configure_bus = [](auto &cfg) {
//     cfg.tx_gpio = 17;
//     cfg.rx_gpio = 16;
//   }});
//   dispatcher.register_module(can_bridge::kModuleId,
//                              [&](const auto &frame) { bridge.handle(frame, send); });
//
// handle() answers each request with `send`, the transport the request came
// in on, and streams the frames received on the bus (CAN_RX) to the transport
// the host last sent a request on (only one is connected at a time). It is
// thread-safe: on the firmware, requests arrive on the dispatcher workers and
// CAN_RX on the bus receive task.
//
// Bus requirements (espp::Twai's): Config with tx_gpio, rx_gpio, baudrate,
// mode, auto_start, on_receive and on_error; Message with id, extended, rtr,
// dlc and data; Mode::NORMAL / Mode::LISTEN_ONLY; initialize(ec), start(ec),
// stop(ec) and transmit(message, ec).

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <system_error>
#include <vector>

#include "can_bridge_protocol.hpp"
#include "stream_frame.hpp"

namespace can_bridge {

template <class Bus> class CanBridgeService {
public:
  /// Sends one encoded frame on a transport.
  using send_fn = std::function<void(std::span<const uint8_t>)>;

  struct Config {
    /// Fills in what the protocol does not set (pins; the simulated node id)
    /// each time the bus is created, on START.
    std::function<void(typename Bus::Config &)> configure_bus{nullptr};
    /// Called with the bus once START has it running (with the bus held).
    std::function<void(Bus &)> on_bus_started{nullptr};
  };

  explicit CanBridgeService(const Config &config)
      : config_(config) {}

  ~CanBridgeService() { stop_bus(); }

  /// Serve one request frame (module can_bridge::kModuleId) arriving on the
  /// transport `send` writes to.
  void handle(const espp::stream_frame::Frame &frame, const send_fn &send) {
    // host->device requests only: ignore reply-flagged frames (0xD_ replies are
    // what we SEND; an echoed reply must not re-enter the request handler)
    if (frame.is_reply())
      return;
    // The host is talking on this transport: stream CAN_RX frames there too.
    {
      std::lock_guard<std::mutex> lock(stream_mutex_);
      stream_send_ = send;
    }
    std::span<const uint8_t> payload = frame.payload;
    std::error_code ec;
    switch (frame.type) {
    case kCanTx: {
      CanFrame f;
      if (!decode_frame(payload, f)) {
        reply_error(send, std::make_error_code(std::errc::invalid_argument), "malformed CAN_TX");
        break;
      }
      std::lock_guard<std::mutex> lock(bus_mutex_);
      if (!bus_) {
        reply_error(send, std::make_error_code(std::errc::not_connected), "bus not started");
        break;
      }
      typename Bus::Message m;
      m.id = f.id;
      m.extended = f.extended;
      m.rtr = f.rtr;
      m.dlc = f.dlc;
      m.data = f.data;
      if (bus_->transmit(m, ec)) {
        tx_count_.fetch_add(1);
        send_frame(send, kOk);
      } else {
        reply_error(send, ec, "transmit failed");
      }
      break;
    }
    case kSetConfig: {
      const auto config = decode_config(payload);
      if (!config) {
        reply_error(send, std::make_error_code(std::errc::invalid_argument),
                    "SET_CONFIG needs u32 baudrate + u8 mode + u8 reserved");
        break;
      }
      if (config->mode > kModeListenOnly) {
        reply_error(send, std::make_error_code(std::errc::invalid_argument),
                    "SET_CONFIG mode must be 0 (normal) or 1 (listen-only)");
        break;
      }
      {
        std::lock_guard<std::mutex> lock(bus_mutex_);
        if (bus_) {
          reply_error(send, std::make_error_code(std::errc::device_or_resource_busy),
                      "stop the bus before reconfiguring");
          break;
        }
        baudrate_ = config->baudrate;
        mode_ = config->mode;
      }
      send_frame(send, kOk);
      send_status(send);
      break;
    }
    case kStart:
      if (start_bus(ec)) {
        send_frame(send, kOk);
        send_status(send);
      } else {
        reply_error(send, ec, "start failed");
      }
      break;
    case kStop:
      stop_bus();
      send_frame(send, kOk);
      send_status(send);
      break;
    case kGetStatus:
      send_status(send);
      break;
    default:
      reply_error(send, std::make_error_code(std::errc::not_supported),
                  "unknown CAN bridge message");
      break;
    }
  }

  /// Take the bus down (STOP; also before a reboot).
  void stop_bus() {
    std::lock_guard<std::mutex> lock(bus_mutex_);
    if (bus_) {
      std::error_code ec;
      bus_->stop(ec);
      bus_.reset();
    }
  }

  /// Run `f(bus)` with the bus held, if it is running (e.g. to poll a manual
  /// SimulatedCanBus). Returns whether it ran.
  template <class F> bool with_bus(F &&f) {
    std::lock_guard<std::mutex> lock(bus_mutex_);
    if (!bus_)
      return false;
    f(*bus_);
    return true;
  }

private:
  static std::vector<uint8_t> build_frame(uint8_t type, std::span<const uint8_t> payload = {}) {
    // Reply/event types (kCanRx/kOk/kError/kStatus) carry the high bit; map it
    // to the frame reply flag. All CAN-bridge frames are module kModuleId.
    const bool reply = (type & 0x80) != 0;
    return espp::stream_frame::build_frame(reply, kModuleId, type, payload);
  }
  static void send_frame(const send_fn &send, uint8_t type, std::span<const uint8_t> payload = {}) {
    send(build_frame(type, payload));
  }
  static void reply_error(const send_fn &send, const std::error_code &ec,
                          const std::string &context) {
    const std::string msg = context + ": " + ec.message();
    send_frame(send, kError, encode_error(static_cast<uint32_t>(ec.value()), msg));
  }

  void send_status(const send_fn &send) {
    Status status;
    {
      std::lock_guard<std::mutex> lock(bus_mutex_);
      status.baudrate = baudrate_;
      status.mode = mode_;
      status.running = static_cast<bool>(bus_);
    }
    status.rx_count = rx_count_.load();
    status.tx_count = tx_count_.load();
    status.err_count = err_count_.load();
    send_frame(send, kStatus, encode_status(status));
  }

  // Bus receive context: stream each frame to the host as CAN_RX.
  void on_receive(const typename Bus::Message &m) {
    CanFrame f;
    f.id = m.id;
    f.extended = m.extended;
    f.rtr = m.rtr;
    f.dlc = m.dlc;
    f.data = m.data;
    rx_count_.fetch_add(1);
    // Hold stream_mutex_ across the send so a request cannot swap stream_send_
    // out from under us.
    std::lock_guard<std::mutex> lock(stream_mutex_);
    if (stream_send_)
      send_frame(stream_send_, kCanRx, encode_frame(f));
  }

  bool start_bus(std::error_code &ec) {
    std::lock_guard<std::mutex> lock(bus_mutex_);
    if (bus_)
      return true; // already running
    typename Bus::Config cfg;
    cfg.baudrate = baudrate_;
    cfg.mode = (mode_ == kModeListenOnly) ? Bus::Mode::LISTEN_ONLY : Bus::Mode::NORMAL;
    cfg.auto_start = false; // start() explicitly so we get an error code
    cfg.on_receive = [this](const typename Bus::Message &m) { on_receive(m); };
    cfg.on_error = [this](auto) { err_count_.fetch_add(1); };
    if (config_.configure_bus)
      config_.configure_bus(cfg);
    auto node = std::make_unique<Bus>(cfg);
    // initialize() creates the node + receive task; start() enables it on the
    // bus (start() on a node that was never initialized fails with
    // operation_not_permitted, which the host saw as "start failed: Not owner").
    if (!node->initialize(ec) || !node->start(ec))
      return false; // node destructs, deleting the driver
    bus_ = std::move(node);
    if (config_.on_bus_started)
      config_.on_bus_started(*bus_);
    return true;
  }

  Config config_;
  std::mutex bus_mutex_; // guards bus_ + baudrate_ + mode_
  std::unique_ptr<Bus> bus_;
  uint32_t baudrate_{1000000};
  uint8_t mode_{kModeNormal};
  std::atomic<uint32_t> rx_count_{0}, tx_count_{0}, err_count_{0};
  std::mutex stream_mutex_; // guards stream_send_ (requests write, the bus receive context reads)
  send_fn stream_send_;
};

} // namespace can_bridge
