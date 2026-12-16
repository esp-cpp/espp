#pragma once

#include <sdkconfig.h>

#include <atomic>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <system_error>
#include <vector>

#include "base_component.hpp"
#include "gamepad_state.hpp"
#include "gip.hpp"
#include "rumble_state.hpp"
#include "task.hpp"
#include "xbox_gamepad_state.hpp"
#include "xinput.hpp"

#include "usb/usb_host.h"

namespace espp {
/**
 * @brief Wired Xbox controllers on a USB host port: Xbox 360 (X-Input, and most
 *        third-party controllers in their X-input mode) and Xbox One / Series
 *        (GIP).
 *
 * @details Neither family is a USB HID device: both present a vendor-specific
 *          interface (X-Input: class 0xFF / subclass 0x5D / protocol 0x01; GIP:
 *          0xFF / 0x47 / 0xD0) with an interrupt IN and an interrupt OUT
 *          endpoint, so a HID host driver never sees them. XboxHost is a client
 *          of the ESP-IDF USB Host Library that claims those interfaces: it
 *          starts each controller (GIP controllers stay silent until the host
 *          powers them on), decodes its input into gamepad_map's GamepadState,
 *          and sends it rumble (gamepad_map's RumbleState) and, for X-Input, the
 *          player LED.
 *
 *          XboxHost does not install the USB Host Library: something else on
 *          the port does (espp::UsbHost, which also runs the library's event
 *          task, or your own usb_host_install()), and XboxHost registers its
 *          client alongside, so HID devices (via UsbHost) and Xbox controllers
 *          work on the same port. Controllers already attached when XboxHost
 *          initializes are picked up too.
 *
 *          The callbacks run on XboxHost's own task, the one that handles the
 *          USB events, so keep them short (copy the state somewhere and return);
 *          Controller::set_rumble() / set_player() may be called from any task.
 *
 * \section xbox_host_ex1 Example
 * \snippet xbox_host_example.cpp xbox_host example
 */
class XboxHost : public BaseComponent {
public:
  /// The protocol a controller speaks.
  enum class Protocol : uint8_t {
    XInput, ///< Xbox 360 (and X-input mode third-party controllers)
    Gip,    ///< Xbox One / Xbox Series
  };

  /// @brief The name of a protocol ("X-Input", "GIP").
  static constexpr const char *name(Protocol p) { return p == Protocol::Gip ? "GIP" : "X-Input"; }

  /// One connected controller.
  class Controller {
  public:
    /// What the controller is.
    struct Info {
      uint16_t vid{0};
      uint16_t pid{0};
      Protocol protocol{Protocol::XInput};
      std::string manufacturer; ///< from the string descriptor (ASCII), may be empty
      std::string product;      ///< from the string descriptor (ASCII), may be empty
      uint8_t address{0};       ///< USB device address
      uint8_t interface_number{0};
    };

    /// @brief What the controller is.
    const Info &info() const { return info_; }
    /// @brief Whether it is still attached.
    bool connected() const { return !gone_.load(); }
    /// @brief Its player number (1..4; XboxHost hands them out in order).
    int player() const { return player_.load(); }
    /// @brief Its latest state.
    GamepadState state() const;
    /// @brief Drive its rumble motors (X-Input: the two grips; GIP: the grips
    ///        and the two impulse triggers) until the next call. Any task.
    /// @return false if it is gone or the report could not be queued.
    bool set_rumble(const RumbleState &rumble);
    /// @brief Change its player number (X-Input: the LED ring shows it). Any task.
    bool set_player(int player);

  private:
    friend class XboxHost;
    explicit Controller(XboxHost &host)
        : host_(host) {}
    bool queue_output(std::vector<uint8_t> data, bool is_rumble);
    void submit_next_output_locked(); // with mutex_ held

    XboxHost &host_;
    Info info_;
    std::atomic<bool> gone_{false};
    std::atomic<int> player_{0};
    mutable std::mutex mutex_; // state_, the output queue, the transfer flags
    GamepadState state_{};
    bool guide_{false};     // GIP: the Xbox button, reported on its own
    bool has_share_{false}; // GIP: an Xbox Series controller (a Share button)
    gip::Sequence sequence_;
    usb_device_handle_t device_{nullptr};
    uint8_t ep_in_{0};
    uint8_t ep_out_{0};
    uint16_t ep_in_mps_{0};
    usb_transfer_t *in_transfer_{nullptr};
    usb_transfer_t *out_transfer_{nullptr};
    bool in_busy_{false};
    bool out_busy_{false};
    std::deque<std::vector<uint8_t>> out_queue_;
    std::optional<std::vector<uint8_t>> pending_rumble_; // the latest one only
    bool closing_{false};
    // XboxHost task only: release / close progress (try_finish_close())
    bool interface_claimed_{false};
    bool endpoints_cleared_{false};
    bool close_error_logged_{false};
  };

  using controller_fn = std::function<void(const std::shared_ptr<Controller> &controller)>;
  using state_fn =
      std::function<void(const std::shared_ptr<Controller> &controller, const GamepadState &state)>;

  /// Configuration.
  struct Config {
    controller_fn on_connected{nullptr};    ///< a controller attached and started
    controller_fn on_disconnected{nullptr}; ///< a controller detached
    /// @brief A controller's state changed (every input report, if
    ///        only_on_change is false).
    state_fn on_state{nullptr};
    bool only_on_change{true}; ///< call on_state only when the state changes
    size_t task_stack_size{4096};
    size_t task_priority{5};
    int task_core_id{-1}; ///< -1 = no affinity
    /// @brief ESP only: heap capabilities for the task's stack (see
    ///        espp::Task::BaseConfig::stack_alloc_caps); 0 = internal RAM.
    ///        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT puts it in PSRAM, as
    ///        espp::UsbHost::Config::task_stack_alloc_caps does for its tasks.
    uint32_t task_stack_alloc_caps{0};
    Logger::Verbosity log_level{Logger::Verbosity::WARN};
  };

  /// @brief Construct an XboxHost. Call initialize() to register it.
  explicit XboxHost(const Config &config);
  /// @brief Releases every controller and the client (deinitialize()). If they
  ///        still cannot be released after a few attempts, it aborts rather than
  ///        free an object the USB Host Library still calls into.
  ~XboxHost();

  XboxHost(const XboxHost &) = delete;
  XboxHost &operator=(const XboxHost &) = delete;

  /// @brief Register the USB Host Library client and start the event task. The
  ///        library must be installed already (espp::UsbHost::initialize() or
  ///        usb_host_install()).
  /// @param ec Set on failure (the library not installed: invalid state;
  ///        operation_in_progress after a deinitialize() that timed out, which
  ///        must be retried until it succeeds first).
  /// @return true on success (or if already initialized).
  bool initialize(std::error_code &ec);

  /// @brief Release every controller, deregister the client and stop the task.
  ///        Call it before the USB Host Library is uninstalled, and not from
  ///        an XboxHost callback (those run on its task).
  /// @param ec Set on failure: timed_out if a controller's transfers did not
  ///        come back, or a controller or the client could not be released,
  ///        within 2 s. The object then stays initialized, with its
  ///        task still releasing the controllers (no new ones are opened), and
  ///        the only valid next steps are retrying deinitialize() or
  ///        destroying it.
  /// @return true on success (or if not initialized).
  bool deinitialize(std::error_code &ec);

  /// @brief Whether initialize() succeeded (and deinitialize() has not run).
  bool is_initialized() const { return initialized_.load(); }

  /// @brief The connected controllers.
  std::vector<std::shared_ptr<Controller>> controllers() const;

private:
  static void client_event_cb(const usb_host_client_event_msg_t *msg, void *arg);
  static void in_transfer_cb(usb_transfer_t *transfer);
  static void out_transfer_cb(usb_transfer_t *transfer);
  bool task_fn();
  void scan_existing();
  void open_device(uint8_t address);
  void on_device_gone(usb_device_handle_t device);
  void begin_close(const std::shared_ptr<Controller> &c);
  bool try_finish_close(const std::shared_ptr<Controller> &c); // true once released
  void log_close_failure(Controller &c, const char *what, esp_err_t err);
  void on_in_done(Controller *c, usb_transfer_t *transfer);
  void on_out_done(Controller *c, usb_transfer_t *transfer);
  void handle_packet(Controller *c, std::span<const uint8_t> data);
  void publish(Controller *c, const GamepadState &state);
  std::shared_ptr<Controller> find(const Controller *c) const;
  int next_free_player() const;

  Config config_;
  std::atomic<bool> initialized_{false};
  std::atomic<bool> stopping_{false};
  std::atomic<bool> scan_pending_{false};
  std::atomic<bool> stopped_{false};
  uint32_t deregister_failures_{0}; // task only: rate-limits the retry log
  std::mutex client_mutex_;         // client_ deregister (task) vs. unblock (deinitialize)
  usb_host_client_handle_t client_{nullptr};
  std::unique_ptr<Task> task_;
  mutable std::mutex mutex_; // controllers_
  std::vector<std::shared_ptr<Controller>> controllers_;
};
} // namespace espp
