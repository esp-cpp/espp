#pragma once

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "base_component.hpp"
#include "gamepad_state.hpp"
#include "gamepad_state_evdev.hpp"

namespace espp {

/**
 * @brief A gamepad or joystick plugged into the computer, read as a GamepadState.
 *
 * @details Part of espp's host (PC) library only. It finds a controller,
 *          reads it without blocking, and follows it being unplugged and
 *          plugged back in. (Looking for a controller can block: opening a
 *          USB HID device nobody has open waits some tens of milliseconds, so
 *          while none is open, a poll() every reconnect_period takes that long
 *          for each such device.)
 *          - **Linux:** evdev (`/dev/input/event*`), through
 *            EvdevGamepadDecoder. Reading needs permission on the device:
 *            membership of the `input` group, or a udev rule. When no
 *            controller is found and some input devices could not be opened
 *            for lack of permission (any of them: keyboards count too), the
 *            first attempt warns once. Until a controller sends its first
 *            report after opening, its state reads released and centred: the
 *            kernel's values for it are stale (or zero) until then, as usbhid
 *            only reads a device while it is open.
 *          - **Windows:** XInput (Xbox-compatible controllers, slots 0..3),
 *            then the multimedia joystick API (WinMM) for other HID gamepads
 *            and joysticks (an XInput controller is not listed again there).
 *          - **macOS:** not supported yet: list() is empty and nothing opens.
 *
 *          The state is GamepadState's: sticks -32767..32767 with Y down,
 *          triggers 0..32767, buttons by position. Feed a stick to
 *          espp::Joystick (dividing by GamepadState::AXIS_MAX) for its dead
 *          zones and calibration.
 *
 *          Example (pc/tests/host_gamepad.cpp has a complete one):
 *          @code{.cpp}
 *          espp::HostGamepad pad({.device = "xbox"}); // or "" for the first one
 *          while (running) {
 *            if (pad.poll()) {
 *              auto s = pad.state();
 *              float x = s.axis(espp::GamepadState::Axis::LeftX) /
 *                        float(espp::GamepadState::AXIS_MAX);
 *            }
 *          }
 *          @endcode
 */
class HostGamepad : public BaseComponent {
public:
  /// @brief A controller the computer can read.
  struct DeviceInfo {
    /// How to open it: "evdev:/dev/input/by-id/usb-...-event-joystick" (the
    /// event node, "evdev:/dev/input/event5", for a device with no by-id link,
    /// such as a Bluetooth one, whose number can change when it reconnects),
    /// "xinput:0", "winmm:1".
    std::string id;
    std::string name;   ///< what the system calls it
    bool gamepad{true}; ///< false for a joystick (no gamepad buttons: a stick and numbered buttons)
  };

  /// @brief Configuration.
  struct Config {
    /// The controller: an id from list(), or part of its name (any case).
    /// Empty: the first one found (XInput before WinMM on Windows). When the
    /// open controller goes away, poll() reopens the same one if it comes back
    /// and, by a name or empty, takes another that matches if it does not.
    std::string device{};
    /// While no controller is open, how often poll() looks for one.
    std::chrono::milliseconds reconnect_period{1000};
    /// Linux: how the controller's axes map (EvdevGamepadDecoder::Layout), for
    /// one EvdevGamepadDecoder::detect_layout() misreads; unset to detect it.
    /// Ignored on Windows.
    std::optional<EvdevGamepadDecoder::Layout> layout{};
    espp::Logger::Verbosity log_level{espp::Logger::Verbosity::WARN}; ///< log verbosity
  };

  /**
   * @brief The controllers the computer can read now.
   * @return One entry per controller; empty when there is none (or on macOS).
   */
  static std::vector<DeviceInfo> list();

  /**
   * @brief Open a controller (now, or at a later poll() when it is not there yet).
   * @param config Which controller.
   */
  explicit HostGamepad(const Config &config);

  ~HostGamepad();

  HostGamepad(const HostGamepad &) = delete;
  HostGamepad &operator=(const HostGamepad &) = delete;

  /**
   * @brief Read whatever input is waiting, without blocking.
   * @return True if the state changed.
   * @note While the controller is gone, the state is all zeros (released, centred)
   *       and poll() looks for it again every reconnect_period (which can block,
   *       see the class notes).
   */
  bool poll();

  /// @brief Whether a controller is open.
  bool connected() const;

  /// @brief The open controller, if any.
  std::optional<DeviceInfo> device() const;

  /// @brief The controller's state at the last poll(); all zeros while none is open.
  GamepadState state() const;

  /// @brief Backend interface (one per platform); for the implementation.
  class Backend;

protected:
  bool try_open();
  void close();

  Config config_;
  std::string last_id_{}; ///< the controller last open, preferred when reconnecting
  bool warned_denied_{false};
  mutable std::recursive_mutex mutex_;
  std::unique_ptr<Backend> backend_;
  std::optional<DeviceInfo> device_;
  GamepadState state_{};
  std::chrono::steady_clock::time_point next_try_{};
};

} // namespace espp
