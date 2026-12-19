#pragma once

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "base_component.hpp"
#include "gamepad_state.hpp"

namespace espp {

/**
 * @brief A gamepad or joystick plugged into the computer, read as a GamepadState.
 *
 * @details Part of espp's host (PC) library only. It finds a controller,
 *          reads it without blocking, and follows it being unplugged and
 *          plugged back in:
 *          - **Linux:** evdev (`/dev/input/event*`), through
 *            EvdevGamepadDecoder. Reading needs permission on the device:
 *            membership of the `input` group, or a udev rule.
 *          - **Windows:** XInput (Xbox-compatible controllers, slots 0..3),
 *            then the multimedia joystick API (WinMM) for other HID gamepads
 *            and joysticks.
 *          - **macOS:** not supported yet: list() is empty and nothing opens.
 *
 *          The state is GamepadState's: sticks -32767..32767 with Y down,
 *          triggers 0..32767, buttons by position. Feed a stick to
 *          espp::Joystick (dividing by GamepadState::AXIS_MAX) for its dead
 *          zones and calibration.
 *
 * \section host_gamepad_ex1 Example
 * \snippet host_gamepad.cpp host gamepad example
 */
class HostGamepad : public BaseComponent {
public:
  /// @brief A controller the computer can read.
  struct DeviceInfo {
    std::string id;     ///< how to open it: "evdev:/dev/input/event5", "xinput:0", "winmm:1"
    std::string name;   ///< what the system calls it
    bool gamepad{true}; ///< false for a joystick (no gamepad buttons: a stick and numbered buttons)
  };

  /// @brief Configuration.
  struct Config {
    /// The controller: an id from list(), or part of its name (any case).
    /// Empty: the first one found (XInput before WinMM on Windows).
    std::string device{};
    /// While no controller is open, how often poll() looks for one.
    std::chrono::milliseconds reconnect_period{1000};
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
   *       and poll() looks for it again every reconnect_period.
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
  mutable std::recursive_mutex mutex_;
  std::unique_ptr<Backend> backend_;
  std::optional<DeviceInfo> device_;
  GamepadState state_{};
  std::chrono::steady_clock::time_point next_try_{};
};

} // namespace espp
