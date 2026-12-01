#pragma once

// The virtual gamepad map device: what the gamepad_map web app example serves
// (espp::GamepadMapService over an espp::GamepadProfiles store, behind the
// stream_frame dispatcher with capability discovery), with its demo
// controller, on one thread and with no tasks, so it builds for a host test
// and for WebAssembly (virtual_gamepad_map_wasm.cpp), where the Gamepad Map
// console uses it as a "virtual device":
//
//   espp::VirtualGamepadMap device({.profiles_file = "/gamepad_profiles.bin"});
//   device.feed(request_bytes);             // replies are queued at once
//   device.tick(std::chrono::milliseconds(10)); // the controller moves, INPUT events
//   auto bytes = device.take_output();
//
// The demo controller is the example's (the left stick circles every 4 s, the
// right stick sweeps X, the triggers ramp, all within 40% of full deflection),
// driven by simulated time; set_button() / set_axis() press buttons and hold
// axes on top of it (a page's on-screen buttons, or the browser's Gamepad API,
// can drive it). Its input goes through the active map exactly as on a device:
// the map the store holds for it, swapped when the console changes it.

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "dispatcher.hpp"
#include "gamepad_map.hpp"
#include "gamepad_map_service.hpp"
#include "gamepad_profiles.hpp"
#include "gamepad_state.hpp"
#include "rumble_options.hpp"

namespace espp {

class VirtualGamepadMap {
public:
  static constexpr uint16_t kVid = 0x1209; ///< the demo controller's identity (as the example's)
  static constexpr uint16_t kPid = 0x0001;
  static constexpr const char *kName = "Virtual controller";

  struct Config {
    std::filesystem::path profiles_file{"gamepad_profiles.bin"}; ///< where the store saves
    std::string device_name{"Virtual gamepad map device"};       ///< discovery device name
    std::string firmware{"virtual"};                             ///< discovery firmware string
  };

  explicit VirtualGamepadMap(const Config &config)
      : profiles_({.file_path = config.profiles_file, .log_level = Logger::Verbosity::ERROR})
      , service_({.send = [this](std::span<const uint8_t> f) { append(f); },
                  .profiles = &profiles_,
                  .on_active_map_changed = [this](const GamepadMap &map) { active_map_ = map; },
                  .on_active_rumble_changed =
                      [this](const RumbleOptions &rumble) { active_rumble_ = rumble; },
                  .on_test_rumble =
                      [this](const RumbleOptions &rumble, std::string &) {
                        ++rumble_tests_;
                        last_test_rumble_ = rumble;
                        return true; // the virtual controller has no motors: nothing to play
                      },
                  .manual_stream = true,
                  .log_level = Logger::Verbosity::ERROR}) {
    dispatcher_.register_module(service_);
    dispatcher_.set_device_info(config.device_name, config.firmware);
    dispatcher_.serve_discovery([this](std::span<const uint8_t> f) { append(f); });
    service_.set_controller(kVid, kPid, kName);
    active_map_ = service_.active_map();
    active_rumble_ = service_.active_rumble();
  }

  /// Bytes from the host; the replies are queued for take_output() at once.
  void feed(std::span<const uint8_t> bytes) { dispatcher_.feed(bytes); }

  /// Advance the demo controller by dt, map its input, and send the stream's
  /// events that are due.
  void tick(std::chrono::milliseconds dt) {
    elapsed_ += dt;
    const float t = std::chrono::duration<float>(elapsed_).count();
    constexpr float amplitude = 0.4f * GamepadState::AXIS_MAX;
    using A = GamepadState::Axis;
    GamepadState raw;
    raw.set(A::LeftX, static_cast<int32_t>(std::cos(t * 1.5708f) * amplitude));
    raw.set(A::LeftY, static_cast<int32_t>(std::sin(t * 1.5708f) * amplitude));
    raw.set(A::RightX, static_cast<int32_t>(std::sin(t * 0.5f) * amplitude));
    raw.set(A::LeftTrigger, static_cast<int32_t>((std::sin(t) * 0.5f + 0.5f) * amplitude));
    raw.set(A::RightTrigger, static_cast<int32_t>((std::cos(t) * 0.5f + 0.5f) * amplitude));
    for (size_t i = 0; i < GamepadState::AXIS_COUNT; i++)
      if (held_axes_[i])
        raw.set(static_cast<A>(i), *held_axes_[i]);
    raw.buttons = buttons_;
    GamepadState mapped;
    active_map_.apply(raw, mapped);
    last_raw_ = raw;
    last_mapped_ = mapped;
    service_.publish_input(raw, mapped);
    service_.poll_stream();
  }

  /// Everything the device sent since the last call, as one byte stream.
  std::vector<uint8_t> take_output() { return std::exchange(output_, {}); }

  /// Press / release a button of the virtual controller.
  void set_button(GamepadState::Button button, bool pressed) {
    GamepadState s;
    s.buttons = buttons_;
    s.set(button, pressed);
    buttons_ = s.buttons;
  }
  /// Hold an axis at `value` (stick -32767..32767, trigger 0..32767), or give
  /// it back to the demo motion (nullopt).
  void set_axis(GamepadState::Axis axis, std::optional<int32_t> value) {
    held_axes_[static_cast<size_t>(axis)] = value;
  }

  const GamepadState &last_raw() const { return last_raw_; }
  const GamepadState &last_mapped() const { return last_mapped_; }
  const GamepadMap &active_map() const { return active_map_; }
  const RumbleOptions &active_rumble() const { return active_rumble_; }
  int rumble_tests() const { return rumble_tests_; }
  const RumbleOptions &last_test_rumble() const { return last_test_rumble_; }

private:
  void append(std::span<const uint8_t> frame) {
    output_.insert(output_.end(), frame.begin(), frame.end());
  }

  // everything the service's callbacks write is declared (so constructed)
  // before the service
  std::vector<uint8_t> output_;
  GamepadMap active_map_;
  RumbleOptions active_rumble_;
  int rumble_tests_{0};
  RumbleOptions last_test_rumble_;
  decltype(GamepadState::buttons) buttons_{};
  std::array<std::optional<int32_t>, GamepadState::AXIS_COUNT> held_axes_{};
  std::chrono::milliseconds elapsed_{0};
  GamepadState last_raw_, last_mapped_;
  GamepadProfiles profiles_;
  GamepadMapService service_;
  Dispatcher dispatcher_;
};

} // namespace espp
