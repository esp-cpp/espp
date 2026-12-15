#pragma once

#include <memory>
#include <mutex>

#include <driver/rmt_tx.h>

#include "base_component.hpp"
#include "rmt_encoder.hpp"

namespace espp {
/// \brief Class wrapping the RMT peripheral on the ESP32
/// \details The RMT (Remote Control Transceiver) peripheral is used to
///  generate precise timing pulses on a GPIO pin. It can be used to drive a
///  WS2812B or similar LED strip which uses a 1-wire protocol such as the
///  WS2812B. The RMT peripheral is also used by the ESP32 to drive the IR
///  transmitter.
///
///  \sa
///  https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/rmt.html
///
///  \note transmit() and set_encoder() are thread-safe: they are serialized by
///        a mutex (the ESP-IDF channel calls are not thread-safe themselves),
///        and each transmit() returns once its transmission has finished.
///
///  \section rmt_ex1 Example 1: Transmitting data
///  \snippet rmt_example.cpp rmt example
class Rmt : public BaseComponent {
public:
  /// \brief Configuration for the RMT class
  struct Config {
    int gpio_num;                                       ///< GPIO pin to use for the RMT peripheral
    rmt_clock_source_t clock_src = RMT_CLK_SRC_DEFAULT; ///< Clock source for the RMT peripheral
    bool dma_enabled = false; ///< Whether to use DMA for the RMT peripheral
    int block_size =
        64; ///< Memory block size (e.g. 64 * 4 = 256 bytes) for the RMT peripheral. Note: this has
            ///< different meaning depending on whether DMA is configured or not. Suggested size
            ///< without DMA is >= 64, with DMA is >= 1024.
    size_t resolution_hz = 10000000; ///< Resolution of the RMT peripheral
    int transaction_queue_depth =
        1; ///< Depth of the RMT transaction queue (number of transactions that can be queued).
           ///< transmit() waits for each transaction to finish (and transmissions are
           ///< serialized), so at most one is ever queued and 1 is enough.
    Logger::Verbosity log_level = Logger::Verbosity::WARN; ///< Log level for this class
  };

  /// \brief Constructor
  /// \param config Configuration for this class
  explicit Rmt(const Config &config)
      : BaseComponent("RMT", config.log_level) {
    init(config);
  }

  /// \brief Destructor
  /// \details Waits for any pending transmission to finish, then disables
  ///          the RMT peripheral, frees the RMT channel and deletes the
  ///          encoder.
  ~Rmt() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (channel_ != nullptr) {
      wait_all_done();
      if (enabled_) {
        esp_err_t err = rmt_disable(channel_);
        if (err != ESP_OK) {
          logger_.error("Failed to disable RMT peripheral: '{}' ({})", esp_err_to_name(err), err);
        }
      }
      esp_err_t err = rmt_del_channel(channel_);
      if (err != ESP_OK) {
        logger_.error("Failed to delete RMT: '{}' ({})", esp_err_to_name(err), err);
      }
      channel_ = nullptr;
    }
    // the channel no longer uses the encoder: now it can go
    encoder_.reset();
  }

  // The channel and encoder handles are owned by this object and freed by the
  // destructor: a copy or move would free them twice.
  Rmt(const Rmt &) = delete;
  Rmt &operator=(const Rmt &) = delete;
  Rmt(Rmt &&) = delete;
  Rmt &operator=(Rmt &&) = delete;

  /// \brief Set the encoder used to transmit
  /// \param encoder The encoder to use (this object takes ownership)
  /// \note Waits for any pending transmission to finish before replacing
  ///       (and deleting) the previous encoder, which it may still be using.
  void set_encoder(std::unique_ptr<RmtEncoder> encoder) {
    std::lock_guard<std::mutex> lock(mutex_);
    wait_all_done();
    encoder_ = std::move(encoder);
  }

  /// \brief Transmit a buffer of data using the RMT peripheral
  /// \param data Pointer to the data to transmit
  /// \param length Length of the data to transmit
  /// \return True if the data was successfully transmitted, false otherwise
  /// \note This function blocks until the data has been transmitted, so the
  ///       buffer can be reused or freed as soon as it returns.
  /// \note Thread-safe: concurrent calls (and set_encoder()) are serialized,
  ///       each waiting for the previous transmission to finish.
  bool transmit(const uint8_t *data, size_t length) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (channel_ == nullptr || !enabled_) {
      logger_.error("RMT peripheral is not initialized");
      return false;
    }
    if (!encoder_ || encoder_->handle() == nullptr) {
      logger_.error("No encoder set");
      return false;
    }
    rmt_transmit_config_t tx_config;
    memset(&tx_config, 0, sizeof(tx_config));
    tx_config.loop_count = 0; // no transfer loop
    esp_err_t err = rmt_transmit(channel_, encoder_->handle(), data, length, &tx_config);
    if (err != ESP_OK) {
      logger_.error("Failed to transmit: '{}' ({})", esp_err_to_name(err), err);
      return false;
    }
    // The RMT driver encodes `data` from its interrupt while it transmits, so
    // the buffer must stay valid until the transmission is done: wait for it,
    // as documented.
    return wait_all_done();
  }

protected:
  /// \brief Initialize the RMT peripheral
  /// \param config Configuration for this class
  /// \return True if the RMT peripheral was successfully initialized, false otherwise
  /// \note This function is protected because it is called by the
  /// constructor. It should not be called again.
  bool init(const Config &config) {
    esp_err_t err;
    rmt_tx_channel_config_t tx_channel_config;
    memset(&tx_channel_config, 0, sizeof(tx_channel_config));
    tx_channel_config.clk_src = config.clock_src;
    tx_channel_config.gpio_num = static_cast<gpio_num_t>(config.gpio_num);
    tx_channel_config.flags.invert_out = false;
    tx_channel_config.flags.with_dma = config.dma_enabled;
    tx_channel_config.mem_block_symbols = config.block_size;
    tx_channel_config.resolution_hz = config.resolution_hz;
    tx_channel_config.trans_queue_depth = config.transaction_queue_depth;
    err = rmt_new_tx_channel(&tx_channel_config, &channel_);
    if (err != ESP_OK) {
      logger_.error("Failed to initialize RMT peripheral: '{}' ({})", esp_err_to_name(err), err);
      channel_ = nullptr;
      return false;
    }

    err = rmt_enable(channel_);
    if (err != ESP_OK) {
      logger_.error("Failed to enable RMT peripheral: '{}' ({})", esp_err_to_name(err), err);
      return false;
    }
    enabled_ = true;

    return true;
  }

  /// \brief Wait for every pending transmission to finish
  /// \return True if the channel is idle (or was never created)
  /// \note The caller must hold mutex_.
  bool wait_all_done() {
    if (channel_ == nullptr || !enabled_)
      return true;
    esp_err_t err = rmt_tx_wait_all_done(channel_, -1); // -1: wait forever
    if (err != ESP_OK) {
      logger_.error("Failed to wait for the transmission: '{}' ({})", esp_err_to_name(err), err);
      return false;
    }
    return true;
  }

  rmt_channel_handle_t channel_{nullptr}; ///< RMT channel handle
  bool enabled_{false};                   ///< Whether the channel was enabled

  std::unique_ptr<RmtEncoder> encoder_;

  /// Serializes transmit(), set_encoder() and the destructor: the ESP-IDF
  /// channel and encoder calls are not thread-safe, and a transmission
  /// started while another thread waits for its own could leave that thread
  /// waiting forever.
  std::mutex mutex_;
};
} // namespace espp
