#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "base_component.hpp"
#include "color.hpp"
#include <esp_heap_caps.h>

namespace espp {
/// \brief Class to control LED strips
/// \details This class is used to control LED strips. It is
/// designed to be used with a write function that can be used to
/// write data to the strip. This allows it to be used with
/// different hardware interfaces (e.g. SPI, I2C, RMT, etc.).
/// \note This class does not handle the clock signal (if any) for the strip.
/// It is assumed that the clock signal is handled by the hardware
/// interface.
/// \note This class does not handle the chip select signal (if any) for the
/// strip. It is assumed that the chip select signal is handled by
/// the hardware interface.
/// \note This class does not handle the power signal (if any) for the strip.
///
/// This class is designed to be used to control various LED strips, which may
/// be using different protocols. The following protocols are supported:
/// - APA102 (via SPI)
/// - WS2812 (via the RMT peripheral)
///
/// \section led_strip_ex1 Example 1: APA102 via SPI
/// \snippet led_strip_example.cpp led strip ex1
class LedStrip : public BaseComponent {
public:
  /// \brief Function to write data to the strip
  /// \details This function is used to write data to the strip. It
  /// is assumed that the function will block until the data has
  /// been written.
  /// \param data Pointer to the data to write
  /// \param length Length of the data to write
  /// \note The data is not guaranteed to be valid after the
  /// function returns.
  /// \note The length of the data is guaranteed to be at least 4
  /// bytes.
  /// \note The data is guaranteed to be 4-byte aligned.
  /// \note The data is guaranteed to be in the order of the bytes
  /// in the strip (i.e. the first byte in the data is the first
  /// byte in the strip).
  typedef std::function<void(const uint8_t *data, size_t length)> write_fn;

  /// \brief Byte order for the LEDs
  enum class ByteOrder {
    RGB, ///< RGB byte order
    GRB, ///< GRB byte order
    BGR, ///< BGR byte order
  };

  /// \brief Maximum brightness of the integer (uint8_t) set_pixel / set_all
  ///        overloads: brightness is 5 bits, [0-31], as in the APA102 global
  ///        brightness byte. (The Rgb / Hsv overloads take a float [0.0-1.0].)
  static constexpr uint8_t MAX_BRIGHTNESS = 31;

  /// \brief Start frame for the APA102 protocol
  static const std::vector<uint8_t> APA102_START_FRAME;
  /// \brief End frame for the APA102 protocol
  static const std::vector<uint8_t> APA102_END_FRAME;

  /// \brief Configuration for the LedStrip class
  struct Config {
    size_t num_leds;                      ///< Number of LEDs in the strip
    write_fn write;                       ///< Function to write data to the strip
    bool send_brightness{true};           ///< Whether each LED has a brightness byte (APA102:
                                          ///< 0b111 + 5-bit brightness) before its color bytes.
                                          ///< Without one (e.g. WS2812) the brightness scales
                                          ///< the color bytes instead.
    ByteOrder byte_order{ByteOrder::RGB}; ///< Byte order for the LEDs
    std::span<const uint8_t>
        start_frame{}; ///< Start frame for the strip. Optional - will be sent
                       ///< before the first LED if not empty. Can be initialized
                       ///< with std::array<uint8_t, N>{0x00, 0x00, ...} for compatibility.
    std::span<const uint8_t>
        end_frame{};     ///< End frame for the strip. Optional - will be sent after
                         ///< the last LED if not empty. Can be initialized
                         ///< with std::array<uint8_t, N>{0x00, 0x00, ...} for compatibility.
    bool use_dma{false}; ///< Whether to use DMA-capable memory allocation
    uint32_t dma_allocation_flags{
        MALLOC_CAP_DMA}; ///< DMA allocation flags (if use_dma is true). Defaults to MALLOC_CAP_DMA.
    Logger::Verbosity log_level; ///< Log level for this class
  };

  /// \brief Constructor
  /// \param config Configuration for the LedStrip class
  explicit LedStrip(const Config &config)
      : BaseComponent("LedStrip", config.log_level)
      , num_leds_(config.num_leds)
      , send_brightness_(config.send_brightness)
      , byte_order_(config.byte_order)
      , write_(config.write)
      , use_dma_(config.use_dma) {
    if (num_leds_ == 0) {
      logger_.warn("Initialized LedStrip with 0 LEDs");
      return;
    }

    // set the color data size
    pixel_size_ = send_brightness_ ? 4 : 3;
    size_t data_size =
        num_leds_ * pixel_size_ + config.start_frame.size() + config.end_frame.size();

    // Allocate memory based on DMA preference
    uint8_t *raw_data = nullptr;
    if (use_dma_) {
      uint32_t dma_flags = config.dma_allocation_flags;
      if (dma_flags == 0) {
        dma_flags = MALLOC_CAP_DMA;
      }
      raw_data = static_cast<uint8_t *>(heap_caps_malloc(data_size, dma_flags));
      if (!raw_data) {
        logger_.warn("Failed to allocate DMA memory, falling back to regular malloc");
        raw_data = static_cast<uint8_t *>(malloc(data_size));
      }
    } else {
      raw_data = static_cast<uint8_t *>(malloc(data_size));
    }

    if (!raw_data) {
      logger_.error("Failed to allocate memory for LED strip data");
      return;
    }

    // create span from raw pointer
    data_ = std::span<uint8_t>(raw_data, data_size);

    // zero out the data
    memset(data_.data(), 0, data_.size());

    // copy the start frame
    if (!config.start_frame.empty()) {
      memcpy(data_.data(), config.start_frame.data(), config.start_frame.size());
    }

    // copy the end frame
    if (!config.end_frame.empty()) {
      memcpy(data_.data() + data_.size() - config.end_frame.size(), config.end_frame.data(),
             config.end_frame.size());
    }

    start_offset_ = config.start_frame.size();
    end_offset_ = config.end_frame.size();
  }

  /// \brief Destructor
  /// \details This function frees the memory allocated for the LED strip data.
  ~LedStrip() {
    if (!data_.empty()) {
      free(data_.data());
      data_ = std::span<uint8_t>();
    }
  }

  /// \brief Copy constructor (deleted to prevent double-free)
  LedStrip(const LedStrip &) = delete;

  /// \brief Assignment operator (deleted to prevent double-free)
  LedStrip &operator=(const LedStrip &) = delete;

  /// \brief Move constructor
  /// \param other The other LedStrip to move from
  LedStrip(LedStrip &&other) noexcept
      // cppcheck-suppress-begin accessMoved
      : BaseComponent(std::move(other))
      , num_leds_(other.num_leds_)
      , send_brightness_(other.send_brightness_)
      , byte_order_(other.byte_order_)
      , pixel_size_(other.pixel_size_)
      , start_offset_(other.start_offset_)
      , end_offset_(other.end_offset_)
      , data_(other.data_)
      , write_(std::move(other.write_))
      , use_dma_(other.use_dma_) {
    other.data_ = std::span<uint8_t>();
    // cppcheck-suppress-end accessMoved
  }

  /// \brief Move assignment operator
  /// \param other The other LedStrip to move from
  /// \return Reference to this LedStrip
  LedStrip &operator=(LedStrip &&other) noexcept {
    if (this != &other) {
      // Free existing data
      if (!data_.empty()) {
        free(data_.data());
      }

      // move-assign base class
      BaseComponent::operator=(std::move(other));

      // cppcheck-suppress-begin accessMoved

      // Move members from other
      num_leds_ = other.num_leds_;
      send_brightness_ = other.send_brightness_;
      byte_order_ = other.byte_order_;
      pixel_size_ = other.pixel_size_;
      start_offset_ = other.start_offset_;
      end_offset_ = other.end_offset_;
      data_ = other.data_;
      write_ = std::move(other.write_);
      use_dma_ = other.use_dma_;

      // Nullify other's span
      other.data_ = std::span<uint8_t>();

      // cppcheck-suppress-end accessMoved
    }
    return *this;
  }

  /// \brief Get the number of LEDs in the strip
  /// \return Number of LEDs in the strip
  size_t num_leds() const { return num_leds_; }

  /// \brief Get the byte order for the LEDs
  /// \return Byte order for the LEDs
  ByteOrder byte_order() const { return byte_order_; }

  /// \brief Shift the LEDs to the left
  /// \param shift_by Number of LEDs to shift by, in (-num_leds(), num_leds())
  /// \return true if successful, false if data is invalid or shift_by is out of range
  /// \note A negative value for shift_by will shift the LEDs to the right
  bool shift_left(int shift_by = 1) {
    if (data_.empty()) {
      logger_.error("No data allocated for LED strip");
      return false;
    }
    std::optional<size_t> left = left_rotation(shift_by);
    if (!left) {
      return false;
    }
    if (*left == 0) {
      return true;
    }
    std::rotate(data_.data() + start_offset_, data_.data() + start_offset_ + pixel_size_ * *left,
                data_.data() + data_.size() - end_offset_);
    return true;
  }

  /// \brief Shift the LEDs to the right
  /// \param shift_by Number of LEDs to shift by, in (-num_leds(), num_leds())
  /// \return true if successful, false if data is invalid or shift_by is out of range
  /// \note A negative value for shift_by will shift the LEDs to the left
  bool shift_right(int shift_by = 1) {
    if (shift_by == std::numeric_limits<int>::min()) {
      // (cannot be negated; it is out of range for any strip anyway)
      logger_.error("Shift by {} is out of range for {} LEDs", shift_by, num_leds_);
      return false;
    }
    // shifting right by n is shifting left by -n
    return shift_left(-shift_by);
  }

  /// \brief Set the color of a single LED
  /// \param index Index of the LED to set
  /// \param hsv Color to set the LED to
  /// \param brightness Brightness of the LED [0.0-1.0]
  /// \return true if successful, false if data is invalid or index is out of range
  /// \note The index is zero-based.
  /// \sa Hsv for more information on the HSV color space
  /// \sa set_pixel(int, const Rgb &, float) for how the brightness is applied
  /// \sa show
  bool set_pixel(int index, const Hsv &hsv, float brightness = 1.0f) {
    return set_pixel(index, hsv.rgb(), brightness);
  }

  /// \brief Set the color of a single LED
  /// \param index Index of the LED to set
  /// \param rgb Color to set the LED to (each channel in [0.0-1.0])
  /// \param brightness Brightness of the LED [0.0-1.0] (clamped to that range)
  /// \return true if successful, false if data is invalid or index is out of range
  /// \note The index is zero-based.
  /// \note On a strip with a brightness byte (send_brightness, e.g. APA102)
  ///       the brightness is sent as the 5-bit global brightness
  ///       (round(brightness * 31)) and the color at full scale; on a strip
  ///       without one (e.g. WS2812) the color is scaled by the brightness
  ///       before it is converted to 8 bits.
  /// \sa Rgb for more information on the RGB color space
  /// \sa show
  bool set_pixel(int index, const Rgb &rgb, float brightness = 1.0f) {
    const auto px = to_pixel(rgb, brightness);
    return set_pixel(index, px.r, px.g, px.b, px.brightness);
  }

  /// \brief Set the color of a single LED
  /// \param index Index of the LED to set
  /// \param r Red component of the color to set the LED to [0-255]
  /// \param g Green component of the color to set the LED to [0-255]
  /// \param b Blue component of the color to set the LED to [0-255]
  /// \param brightness Brightness of the LED [0-31] (MAX_BRIGHTNESS); larger
  ///        values are clamped to 31. On a strip without a brightness byte
  ///        (e.g. WS2812) each color component is scaled by brightness / 31.
  /// \return true if successful, false if data is invalid or index is out of range
  /// \note The index is zero-based.
  /// \sa show
  bool set_pixel(int index, uint8_t r, uint8_t g, uint8_t b, uint8_t brightness = MAX_BRIGHTNESS) {
    if (data_.empty()) {
      logger_.error("No data allocated for LED strip");
      return false;
    }
    if (index < 0 || static_cast<size_t>(index) >= num_leds_) {
      logger_.error("set_pixel: index out of range: {}", index);
      return false;
    }
    write_pixel(static_cast<size_t>(index), r, g, b, brightness);
    return true;
  }

  /// \brief Set the color of all the LEDs
  /// \param hsv Color to set the LEDs to
  /// \param brightness Brightness of the LEDs [0.0-1.0]
  /// \return true if successful, false if data is invalid
  /// \sa set_pixel(int, const Rgb &, float) for how the brightness is applied
  /// \sa show
  bool set_all(const Hsv &hsv, float brightness = 1.0f) { return set_all(hsv.rgb(), brightness); }

  /// \brief Set the color of all the LEDs
  /// \param rgb Color to set the LEDs to (each channel in [0.0-1.0])
  /// \param brightness Brightness of the LEDs [0.0-1.0] (clamped to that range)
  /// \return true if successful, false if data is invalid
  /// \sa set_pixel(int, const Rgb &, float) for how the brightness is applied
  /// \sa show
  bool set_all(const Rgb &rgb, float brightness = 1.0f) {
    const auto px = to_pixel(rgb, brightness);
    return set_all(px.r, px.g, px.b, px.brightness);
  }

  /// \brief Set the color of all the LEDs
  /// \param r Red component of the color to set the LEDs to [0-255]
  /// \param g Green component of the color to set the LEDs to [0-255]
  /// \param b Blue component of the color to set the LEDs to [0-255]
  /// \param brightness Brightness of the LEDs [0-31] (MAX_BRIGHTNESS); larger
  ///        values are clamped to 31
  /// \return true if successful, false if data is invalid
  /// \sa set_pixel(int, uint8_t, uint8_t, uint8_t, uint8_t)
  /// \sa show
  bool set_all(uint8_t r, uint8_t g, uint8_t b, uint8_t brightness = MAX_BRIGHTNESS) {
    if (data_.empty()) {
      logger_.error("No data allocated for LED strip");
      return false;
    }
    // fill out all the color data
    for (size_t i = 0; i < num_leds_; i++) {
      write_pixel(i, r, g, b, brightness);
    }
    return true;
  }

  /// \brief Show the colors on the strip
  /// \details This function writes the colors to the strip. It
  /// should be called after setting the colors of the LEDs.
  /// \return true if successful, false if data is invalid
  /// \note This function blocks until the colors have been written
  /// to the strip.
  /// \sa set_pixel
  /// \sa set_all
  bool show() {
    if (data_.empty()) {
      logger_.error("No data allocated for LED strip");
      return false;
    }
    logger_.debug("writing data {::02x}", data_);
    write_(data_.data(), data_.size());
    return true;
  }

protected:
  /// 8-bit color components and 5-bit brightness of one pixel
  struct Pixel {
    uint8_t r;
    uint8_t g;
    uint8_t b;
    uint8_t brightness;
  };

  /// Round a value in [0, 1] (clamped; NaN is 0) to [0, max]
  static uint8_t to_byte(float value, uint8_t max) {
    if (!(value > 0.0f)) {
      return 0;
    }
    return static_cast<uint8_t>(std::min(value, 1.0f) * max + 0.5f);
  }

  /// The bytes of a pixel of color rgb at brightness [0, 1]: with a brightness
  /// byte the brightness goes there (5 bits), without one it scales the color
  Pixel to_pixel(const Rgb &rgb, float brightness) const {
    if (!(brightness > 0.0f)) {
      brightness = 0.0f;
    }
    brightness = std::min(brightness, 1.0f);
    if (send_brightness_) {
      return {to_byte(rgb.r, 255), to_byte(rgb.g, 255), to_byte(rgb.b, 255),
              to_byte(brightness, MAX_BRIGHTNESS)};
    }
    return {to_byte(rgb.r * brightness, 255), to_byte(rgb.g * brightness, 255),
            to_byte(rgb.b * brightness, 255), MAX_BRIGHTNESS};
  }

  /// The left rotation (in LEDs, in [0, num_leds_)) that shifting left by
  /// shift_by is, or nullopt (logged) if |shift_by| >= num_leds_
  std::optional<size_t> left_rotation(int shift_by) const {
    // (as a 64-bit magnitude: an int never overflows it, and comparing it
    // with num_leds_ needs no signed / unsigned conversion)
    const uint64_t magnitude = shift_by < 0 ? static_cast<uint64_t>(-static_cast<int64_t>(shift_by))
                                            : static_cast<uint64_t>(shift_by);
    if (magnitude >= num_leds_) {
      logger_.error("Shift by {} is out of range for {} LEDs", shift_by, num_leds_);
      return std::nullopt;
    }
    if (shift_by < 0) {
      return num_leds_ - static_cast<size_t>(magnitude);
    }
    return static_cast<size_t>(magnitude);
  }

  /// Write one pixel (index in range) into the frame
  void write_pixel(size_t index, uint8_t r, uint8_t g, uint8_t b, uint8_t brightness) {
    brightness = std::min(brightness, MAX_BRIGHTNESS);
    size_t offset = start_offset_ + index * pixel_size_;
    // set the color in the array
    if (send_brightness_) {
      // set the brightness byte (encoded as 0b111nnnnn where nnnnn is the
      // brightness value), this means the brightness value is 0-31
      data_[offset++] = 0b11100000 | brightness;
    } else {
      // no brightness byte: scale the color by brightness / 31 (rounded), in
      // int so the product does not overflow, so full brightness is the color
      // itself
      r = static_cast<uint8_t>((r * brightness + MAX_BRIGHTNESS / 2) / MAX_BRIGHTNESS);
      g = static_cast<uint8_t>((g * brightness + MAX_BRIGHTNESS / 2) / MAX_BRIGHTNESS);
      b = static_cast<uint8_t>((b * brightness + MAX_BRIGHTNESS / 2) / MAX_BRIGHTNESS);
    }
    // ensure the byte order is correct
    switch (byte_order_) {
    case ByteOrder::RGB:
      break;
    case ByteOrder::GRB:
      std::swap(r, g);
      break;
    case ByteOrder::BGR:
      std::swap(r, b);
      break;
    }
    // set the color bytes
    data_[offset++] = r;
    data_[offset++] = g;
    data_[offset++] = b;
  }

  size_t num_leds_;
  bool send_brightness_{true};
  ByteOrder byte_order_{ByteOrder::RGB};
  size_t pixel_size_{3};
  size_t start_offset_{0};
  size_t end_offset_{0};
  std::span<uint8_t> data_;
  write_fn write_;
  bool use_dma_{false};
};
} // namespace espp
