#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "base_component.hpp"
#include "gamepad_state.hpp"
#include "rumble_state.hpp"

namespace espp {
/**
 * @brief The host side of a Nintendo Switch Pro controller (NS1) on USB: the
 *        handshake that starts it, its input decoded into gamepad_map's
 *        GamepadState, rumble and the player lights.
 *
 * @details The counterpart of espp::SwitchPro (which emulates a Pro controller
 *          to a Switch). Over USB the Pro controller is a HID device, but a
 *          generic HID gamepad decoder cannot read it: until a host sends the
 *          handshake it reports nothing useful, and its full input report
 *          (0x30) is vendor-defined. SwitchProHost runs that handshake:
 *          - init commands (OUTPUT report 0x80): device info, handshake, baud
 *            rate, handshake, USB only (no Bluetooth timeout);
 *          - subcommands (OUTPUT report 0x01): the full input report mode
 *            (0x30), the stick calibration from the controller's SPI flash
 *            (factory, then the user calibration when present), vibration on,
 *            and the player lights;
 *          and then decodes every 0x30 report with that calibration.
 *
 *          Like SwitchPro it is transport-light: it does no USB I/O itself.
 *          Hand it a function that sends an OUTPUT report (e.g. via
 *          espp::UsbHost::HidDevice::send_output_report(), whose arguments it
 *          matches), feed it every INPUT report (on_input_report()), and call
 *          update() every 10..50 ms or so (it resends a step whose reply has not
 *          come). A step that never gets its reply is skipped after a few tries
 *          (the calibration falls back to typical values), so a controller that
 *          only partly follows the protocol still ends up streaming input.
 *
 *          Thread safety: on_input_report(), update(), set_rumble() and
 *          set_player() may be called from different tasks; the callbacks run
 *          on the task that called on_input_report() or update().
 *
 * \section switch_pro_host_ex1 Example
 * \snippet switch_pro_host_example.cpp switch_pro_host example
 */
class SwitchProHost : public BaseComponent {
public:
  /// Nintendo's USB VID / PID of the Pro controller (pick it out with these).
  static constexpr uint16_t vid = 0x057E;
  static constexpr uint16_t pid = 0x2009;

  /// Payload bytes of the controller's OUTPUT reports (after the report ID).
  static constexpr size_t output_report_size = 63;

  /// Sends one OUTPUT report: @p report_id and the bytes after it.
  using send_fn = std::function<bool(uint8_t report_id, std::span<const uint8_t> payload)>;
  using state_fn = std::function<void(const GamepadState &state)>;

  /// Where the handshake is.
  enum class Stage : uint8_t {
    Idle,               ///< start() not called yet
    DeviceInfo,         ///< 0x80 0x01
    Handshake,          ///< 0x80 0x02
    BaudRate,           ///< 0x80 0x03
    Handshake2,         ///< 0x80 0x02 again
    UsbOnly,            ///< 0x80 0x04 (moves on after reply_timeout if not answered)
    InputMode,          ///< subcommand 0x03 0x30
    FactoryCalibration, ///< subcommand 0x10: SPI 0x603D, 18 bytes
    UserCalibration,    ///< subcommand 0x10: SPI 0x8010, 22 bytes
    Vibration,          ///< subcommand 0x48 0x01
    PlayerLights,       ///< subcommand 0x30
    Running,            ///< streaming input
  };

  /// One stick's calibration, per axis, in the controller's 12-bit units.
  struct StickCalibration {
    struct Axis {
      uint16_t center{2048};
      uint16_t above{1500}; ///< travel from the center to the top / right
      uint16_t below{1500}; ///< travel from the center to the bottom / left
    };
    Axis x{};
    Axis y{};
  };

  /// Configuration.
  struct Config {
    send_fn send_report{nullptr};            ///< sends an OUTPUT report (required)
    state_fn on_state{nullptr};              ///< the controller's state changed
    std::function<void()> on_ready{nullptr}; ///< the handshake finished (Stage::Running)
    int player{1};                           ///< 1..4: which player lights to show (0 = none)
    bool only_on_change{true};               ///< call on_state only when the state changes
    std::chrono::milliseconds reply_timeout{std::chrono::milliseconds(150)};
    int max_tries{4}; ///< sends of a step before it is skipped
    Logger::Verbosity log_level{Logger::Verbosity::WARN};
  };

  /// @brief Construct it. Call start() once the controller is open.
  explicit SwitchProHost(const Config &config);

  /// @brief Begin (or restart) the handshake.
  void start();
  /// @brief Feed every INPUT report the controller sends (byte 0: the report ID).
  void on_input_report(std::span<const uint8_t> report);
  /// @brief Resend a step whose reply is late; call it every 10..50 ms.
  void update();

  /// @brief Where the handshake is.
  Stage stage() const;
  /// @brief Whether the handshake is done (input is streaming).
  bool running() const { return stage() == Stage::Running; }
  /// @brief The latest state.
  GamepadState state() const;
  /// @brief The stick calibration in use (factory, or the user's if it has one).
  std::pair<StickCalibration, StickCalibration> calibration() const;

  /// @brief Drive the rumble motors (strong: the left grip, weak: the right).
  /// @return false if the report could not be sent.
  bool set_rumble(const RumbleState &rumble);
  /// @brief Show a player number on the lights (1..4, 0 = off).
  /// @return false if the report could not be sent.
  bool set_player(int player);

  // ---- the wire format (static, for tests and other transports) -----------

  /// @brief A stick calibration from the controller's SPI flash: the left
  ///        stick's 9 bytes (max above center, center, min below center) or
  ///        the right stick's (center, min below center, max above center).
  ///        nullopt for an unprogrammed (all 0xFF) block.
  static std::optional<StickCalibration> parse_calibration(std::span<const uint8_t, 9> data,
                                                           bool left);
  /// @brief One stick axis reading (12 bits) with its calibration, in
  ///        -GamepadState::AXIS_MAX..AXIS_MAX (right / up positive, as on the
  ///        wire); a reading past the calibrated travel is full deflection.
  static int32_t normalize_axis(uint16_t raw, const StickCalibration::Axis &axis);
  /// @brief The state in a full input report (0x30, byte 0 the report ID), or
  ///        nullopt for any other report.
  static std::optional<GamepadState> decode_input(std::span<const uint8_t> report,
                                                  const StickCalibration &left,
                                                  const StickCalibration &right);

protected:
  using clock = std::chrono::steady_clock;
  void begin_stage(Stage stage); // sends its packet (with mutex_ held)
  void next_stage(Stage after);  // (with mutex_ held)
  void send_stage_packet();      // (with mutex_ held)
  bool send_init(uint8_t command);
  bool send_subcommand(uint8_t id, std::span<const uint8_t> args);
  bool send_spi_read(uint32_t address, uint8_t length);
  void handle_reply(std::span<const uint8_t> report); // 0x81 / 0x21
  void finish();                                      // -> Running (with mutex_ held)
  static uint8_t player_bits(int player);

  Config config_;
  mutable std::mutex mutex_;
  Stage stage_{Stage::Idle};
  clock::time_point sent_at_{};
  int tries_{0};
  uint8_t counter_{0}; // the packet number in reports 0x01 / 0x10 (0..15)
  std::array<uint8_t, 8> rumble_{0x00, 0x01, 0x40, 0x40, 0x00, 0x01, 0x40, 0x40};
  StickCalibration left_cal_{};
  StickCalibration right_cal_{};
  const char *left_cal_source_{"typical"}; // "typical", "factory" or "user"
  const char *right_cal_source_{"typical"};
  GamepadState state_{};
  bool have_state_{false};
  bool ready_pending_{false};
};
} // namespace espp
