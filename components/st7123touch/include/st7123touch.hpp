#pragma once

#include <algorithm>
#include <system_error>

#include "base_peripheral.hpp"
#include "touch.hpp" // ITouchDevice, TouchState

namespace espp {

/// @brief Driver for the ST7123 integrated touch controller
///
/// The ST7123 is a TDDI (Touch and Display Driver Integration) chip that
/// includes both a MIPI-DSI display driver and a capacitive multi-touch
/// controller. The touch data is accessed via I2C at the chip's address
/// (default 0x55).
///
/// @note The ST7123's touch engine is gated by the LCD reset (LCD_RST) line,
///       NOT the TP_RST line used by standalone touch controllers such as the
///       GT911. When used in a system that has a separate TP_RST signal
///       (e.g. M5Stack Tab5), do NOT toggle TP_RST for this chip - doing so
///       may knock the touch I2C endpoint offline.
///
/// Touch data reading sequence (based on ST7123 TDDI Interface Protocol A,
/// v01.11, 6.6 Reporting table):
/// \verbatim
///  1. Once: read 1 byte from register 0x0009 (the maximum number of touches,
///     a fixed read-only value: the number of touch reports).
///  2. On each interrupt, one read from register 0x0010: the advanced info
///     (bit 3 = with_coord), two bytes of gesture / key info, then
///     (max_touches × 7) bytes of touch reports (from 0x0014).
///     a. If with_coord is clear, there are no new coordinates.
///     b. Otherwise each 7-byte report (one per touch ID, so the valid ones
///        need not be contiguous): bit 7 of byte[0] = valid flag,
///        x = ((byte[0] & 0x3F) << 8) | byte[1],
///        y = (byte[2] << 8) | byte[3].
/// \endverbatim
/// The chip holds INT low until the host has read through the last report
/// (the last supported coordinate) and only then reports the next frame, so
/// every report is read, valid or not: the chip gives no count of the valid
/// ones, and reports are indexed by touch ID.
///
/// \section st7123touch_ex1 Example
/// \snippet st7123touch_example.cpp st7123touch example
class St7123Touch : public BasePeripheral<std::uint16_t>, public ITouchDevice {
public:
  /// Default I2C address for the ST7123 touch interface
  static constexpr uint8_t DEFAULT_ADDRESS = 0x55;

  /// @brief Configuration for the St7123Touch driver
  /// @note Provide EITHER a combined <tt>write_then_read</tt> (a repeated-START
  ///       write-then-read, no STOP between the register-pointer write and the
  ///       data read) OR a separate <tt>write</tt> + <tt>read</tt> pair. If
  ///       <tt>write_then_read</tt> is set it takes precedence; otherwise the driver writes the
  ///       register pointer and reads the data as two separate transactions. Some boards are
  ///       happier with the separate form (e.g. when reads run from an interrupt handler and the
  ///       longer combined transaction is more prone to I/O errors).
  struct Config {
    BasePeripheral::write_fn write{
        nullptr}; ///< Write function (paired with <tt>read</tt> for separate reads)
    BasePeripheral::read_fn read{
        nullptr}; ///< Read function (paired with <tt>write</tt> for separate reads)
    BasePeripheral::write_then_read_fn write_then_read{
        nullptr}; ///< Combined (repeated-START) write-then-read; takes precedence if set
    uint8_t address = DEFAULT_ADDRESS; ///< I2C address of the chip
    espp::Logger::Verbosity log_level{
        espp::Logger::Verbosity::WARN}; ///< Log verbosity for the driver
  };

  /// @brief Constructor for the St7123Touch driver
  /// @param config The configuration for the driver
  explicit St7123Touch(const Config &config)
      : BasePeripheral({.address = config.address,
                        .write = config.write,
                        .read = config.read,
                        .write_then_read = config.write_then_read},
                       "St7123Touch", config.log_level) {}

  /// @brief Update the touch state by reading from the ST7123 over I2C
  /// @param ec Error code to set if an I2C error occurs
  /// @return True when the read succeeded (regardless of whether a finger is
  ///         actually touching), false on I2C error
  bool update(std::error_code &ec) override {
    std::lock_guard<std::recursive_mutex> lock(base_mutex_);

    // The firmware's maximum number of touches is fixed (a read-only
    // register): read it once rather than on every report
    if (max_touches_ == 0) {
      uint8_t max_touches = 0;
      read_many_from_register(static_cast<uint16_t>(Registers::MAX_TOUCHES), &max_touches, 1, ec);
      if (ec)
        return false;
      if (max_touches == 0) {
        touch_state_ = {};
        return true;
      }
      // Clamp to our local buffer size
      max_touches_ = std::min<uint8_t>(max_touches, MAX_TOUCH_POINTS);
      logger_.info("{} touch reports ({} bytes a read)", max_touches,
                   REPORT_HEADER_SIZE + max_touches_ * TOUCH_REPORT_SIZE);
    }
    const uint8_t max_touches = max_touches_;

    // The advanced info (bit 3: with_coord), the gesture / key bytes and every
    // touch report, in one read: reading through the last report is also what
    // tells the chip the coordinates were read and releases INT
    uint8_t buf[REPORT_HEADER_SIZE + MAX_TOUCH_POINTS * TOUCH_REPORT_SIZE] = {};
    read_many_from_register(static_cast<uint16_t>(Registers::ADV_INFO), buf,
                            REPORT_HEADER_SIZE + TOUCH_REPORT_SIZE * max_touches, ec);
    if (ec)
      return false;

    if (!(buf[0] & ADV_INFO_WITH_COORD)) {
      // No coordinate data in this interrupt - clear touch state so LVGL sees
      // the finger as lifted.
      touch_state_ = {};
      return true;
    }
    const uint8_t *data = buf + REPORT_HEADER_SIZE;

    // Parse the reports, keeping every valid point (up to what TouchState
    // holds) in report order, so the first one is the primary point
    TouchState state{};
    for (int i = 0; i < max_touches; i++) {
      const uint8_t *p = &data[i * TOUCH_REPORT_SIZE];
      const bool valid = (p[0] & 0x80) != 0;
      if (!valid)
        continue;
      const uint16_t px = static_cast<uint16_t>((p[0] & 0x3F) << 8) | p[1];
      const uint16_t py = static_cast<uint16_t>(p[2] << 8) | p[3];
      if (state.num_touch_points < TouchState::MAX_TOUCH_POINTS) {
        state.points[state.num_touch_points] = {px, py};
      }
      state.num_touch_points++;
    }
    state.num_touch_points =
        std::min<uint8_t>(state.num_touch_points, TouchState::MAX_TOUCH_POINTS);
    // the ST7123 has no home button (get_home_button_state() is a constant
    // false); taken from there anyway so the cached state always carries
    // whatever that accessor says
    state.btn_state = get_home_button_state();
    touch_state_ = state;
    if (state.num_touch_points == 0) {
      logger_.debug("Touch: no points");
    } else {
      logger_.debug("Touch: {} point(s), first at ({}, {})", state.num_touch_points,
                    state.points[0].x, state.points[0].y);
    }
    return true;
  }

  /// @brief Get the cached touch state: every active point, in report order.
  /// @return The cached touch state as of the last update() call.
  TouchState touch_state() const override {
    std::lock_guard<std::recursive_mutex> lock(base_mutex_);
    return touch_state_;
  }

  /// @brief Get the number of active touch points
  /// @return Touch point count as of the last update() call
  uint8_t get_num_touch_points() const {
    std::lock_guard<std::recursive_mutex> lock(base_mutex_);
    return touch_state_.num_touch_points; // just the count, no copy of the points
  }

  /// @brief Get the primary touch point coordinates
  /// @param num_touch_points Output: number of active touch points
  /// @param x Output: X coordinate of the first active touch point
  /// @param y Output: Y coordinate of the first active touch point
  /// @note The values are cached from the last update() call.
  void get_touch_point(uint8_t *num_touch_points, uint16_t *x, uint16_t *y) const {
    std::lock_guard<std::recursive_mutex> lock(base_mutex_);
    *num_touch_points = touch_state_.num_touch_points;
    if (*num_touch_points != 0) {
      *x = touch_state_.points[0].x;
      *y = touch_state_.points[0].y;
    }
  }

  /// @brief Get the home-button state
  /// @return Always false - the ST7123 does not expose a home button via I2C
  bool get_home_button_state() const { return false; }

protected:
  /// Maximum number of simultaneous touches the driver will parse
  static constexpr int MAX_TOUCH_POINTS = 10;
  /// Bytes per touch report in the coordinate register block
  static constexpr int TOUCH_REPORT_SIZE = 7;
  /// Bit mask for the with_coord flag in the advanced-info register
  static constexpr uint8_t ADV_INFO_WITH_COORD = (1 << 3);
  /// Bytes from ADV_INFO (0x0010) to the first touch report (0x0014)
  static constexpr int REPORT_HEADER_SIZE = 4;

  enum class Registers : uint16_t {
    ADV_INFO = 0x0010,       ///< Advanced info byte; bit 3 = with_coord
    MAX_TOUCHES = 0x0009,    ///< Firmware-configured maximum touch count
    REPORT_COORD_0 = 0x0014, ///< First touch coordinate report (7 bytes each)
  };

  TouchState touch_state_{}; ///< every cached point; guarded by base_mutex_
  uint8_t max_touches_{0};   ///< the chip's report count (0: not read yet); guarded by base_mutex_
};                           // class St7123Touch
} // namespace espp
