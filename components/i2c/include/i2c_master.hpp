#pragma once

#include <sdkconfig.h>

// Only include this header if the new API is selected
#if defined(CONFIG_ESPP_I2C_USE_NEW_API) || defined(_DOXYGEN_)

#include <atomic>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <system_error>
#include <vector>

#include "base_component.hpp"

extern "C" {
#include <driver/i2c_master.h>
}

#include "i2c_format_helpers.hpp"

namespace espp {

class I2cMasterBus;

namespace detail {
/// @brief State an I2cMasterBus shares with the devices it creates, so they
///        never use the bus handle after the bus is deleted.
struct I2cMasterBusState {
  /// A device created by the bus, and how to detach it (type-erased, since
  /// I2cMasterDevice is a template).
  struct DeviceEntry {
    std::weak_ptr<void> device;                        ///< The device.
    bool (*deinit)(void *device, std::error_code &ec); ///< Calls its deinit().
  };
  std::mutex mutex;                        ///< Guards the members below.
  i2c_master_bus_handle_t handle{nullptr}; ///< nullptr while the bus is not initialized.
  std::vector<DeviceEntry> devices;        ///< Devices created with add_device().
  /// Devices created with add_device() that are attached to the bus. A device
  /// attaches and removes itself under the mutex, so the bus is never deleted
  /// while one of them is being removed (e.g. by a destructor running on
  /// another task, after the bus could no longer reach it).
  size_t attached{0};
  std::condition_variable detached; ///< Notified when attached decreases.
};
} // namespace detail

/// @brief I2C Master Device (C++ wrapper for ESP-IDF new I2C master API)
/// @details
/// This class is a wrapper around the ESP-IDF I2C master device API.
/// It provides thread-safe, modern C++ access to I2C master device operations.
///
/// \section i2c_master_device_ex1 Create a device
/// \snippet i2c_example.cpp i2c master device creation example
/// \section i2c_master_device_ex2 Read from a device
/// \snippet i2c_example.cpp i2c master device read example
///
/// Usage:
///   - Construct with a bus handle and config
///   - Use read, write, write_read, and register-based access methods
///   - Use probe() to check for device presence
///   - All methods are thread-safe
///
/// A device created with I2cMasterBus::add_device() (or I2c::add_device())
/// is tied to its bus: deinitializing or destroying the bus first detaches
/// (deinit()s) the device, after which its operations fail with
/// std::errc::not_connected, and init() attaches it again only while the bus
/// is initialized. A device constructed directly from a native bus handle
/// is not tracked: it must be deinitialized or destroyed before that bus is
/// deleted. (On ESP-IDF >= 5.5 deleting a bus with devices attached fails,
/// so the bus is not freed; on 5.4.x it frees the bus anyway, leaving those
/// devices with a dangling bus.)
///
/// \note This class is intended for use with the new ESP-IDF I2C master API (>=5.4.0)
template <typename RegisterType = uint8_t> class I2cMasterDevice : public BaseComponent {
public:
  /// @brief Configuration for I2C Master Device
  struct Config {
    uint16_t device_address = 0;                          ///< I2C device address (7-bit or 10-bit)
    int timeout_ms = 10;                                  ///< Timeout for I2C operations (ms)
    i2c_addr_bit_len_t addr_bit_len = I2C_ADDR_BIT_LEN_7; ///< Address bit length
    uint32_t scl_speed_hz = 400000;                       ///< I2C clock speed in hertz
    bool auto_init = true; ///< Automatically initialize on construction
    Logger::Verbosity log_level = Logger::Verbosity::WARN; ///< Logger verbosity
  };

  /// @brief Construct I2C Master Device
  /// @param bus_handle I2C master bus handle. The device does not track the
  ///        bus: prefer I2cMasterBus::add_device(), which does.
  /// @param config Configuration for the device
  explicit I2cMasterDevice(i2c_master_bus_handle_t bus_handle, const Config &config);

  /// @brief Destructor
  ~I2cMasterDevice();

  /// @brief Initialize the device (attach it to the bus)
  /// @param ec Error code output (std::errc::not_connected if the bus of a
  ///        device created with I2cMasterBus::add_device() is not
  ///        initialized)
  /// @return True if successful
  bool init(std::error_code &ec);

  /// @brief Deinitialize the device
  /// @param ec Error code output
  /// @return True if successful
  bool deinit(std::error_code &ec);

  /// @brief Get the configured timeout (ms)
  int get_timeout_ms() const { return config_.timeout_ms; }
  /// @brief Set the timeout (ms)
  void set_timeout_ms(int timeout_ms) { config_.timeout_ms = timeout_ms; }

  /// @brief Get the device address
  /// @return Device address (7-bit or 10-bit)
  uint16_t get_device_address() const { return config_.device_address; }
  /// @brief Set the device address
  /// @param device_address Device address (7-bit or 10-bit)
  /// @param addr_bit_len Address bit length (default is 7-bit)
  void set_device_address(uint16_t device_address,
                          i2c_addr_bit_len_t addr_bit_len = I2C_ADDR_BIT_LEN_7);

  /// @brief Probe for the device on the bus
  /// @param ec Error code output
  /// @return True if device responds
  bool probe(std::error_code &ec);
  /// @brief Probe for the device with a custom timeout
  /// @param timeout_ms Timeout in ms
  /// @param ec Error code output
  /// @return True if device responds
  bool probe(int32_t timeout_ms, std::error_code &ec);

  /// @brief Write data to the device
  /// @param data Pointer to data
  /// @param len Length of data
  /// @param ec Error code output
  /// @return True if successful
  bool write(const uint8_t *data, size_t len, std::error_code &ec);
  /// @brief Read data from the device
  /// @param data Pointer to buffer
  /// @param len Length to read
  /// @param ec Error code output
  /// @return True if successful
  bool read(uint8_t *data, size_t len, std::error_code &ec);
  /// @brief Write then read from the device
  /// @param wdata Write data pointer
  /// @param wlen Write data length
  /// @param rdata Read buffer pointer
  /// @param rlen Read buffer length
  /// @param ec Error code output
  /// @return True if successful
  bool write_read(const uint8_t *wdata, size_t wlen, uint8_t *rdata, size_t rlen,
                  std::error_code &ec);

  /// @brief Write data to the device (vector overload)
  /// @param data Data vector
  /// @param ec Error code output
  /// @return True if successful
  bool write(const std::vector<uint8_t> &data, std::error_code &ec);
  /// @brief Read data from the device (vector overload)
  /// @param data Data vector (output)
  /// @param ec Error code output
  /// @return True if successful
  bool read(std::vector<uint8_t> &data, std::error_code &ec);
  /// @brief Write then read from the device (vector overload)
  /// @param wdata Write data vector
  /// @param rdata Read data vector (output)
  /// @param ec Error code output
  /// @return True if successful
  bool write_read(const std::vector<uint8_t> &wdata, std::vector<uint8_t> &rdata,
                  std::error_code &ec);

  /// @brief Write to a register
  /// @param reg Register address
  /// @param data Data pointer
  /// @param len Data length
  /// @param ec Error code output
  /// @return True if successful
  bool write_register(RegisterType reg, const uint8_t *data, size_t len, std::error_code &ec);
  /// @brief Write to a register (vector overload)
  /// @param reg Register address
  /// @param data Data vector
  /// @param ec Error code output
  /// @return True if successful
  bool write_register(RegisterType reg, const std::vector<uint8_t> &data, std::error_code &ec);
  /// @brief Read from a register
  /// @param reg Register address
  /// @param data Data pointer (output)
  /// @param len Data length
  /// @param ec Error code output
  /// @return True if successful
  bool read_register(RegisterType reg, uint8_t *data, size_t len, std::error_code &ec);
  /// @brief Read from a register (vector overload)
  /// @param reg Register address
  /// @param data Data vector (output)
  /// @param ec Error code output
  /// @return True if successful
  bool read_register(RegisterType reg, std::vector<uint8_t> &data, std::error_code &ec);

  /// @brief Expose config for CLI menu
  /// @return Reference to config
  const Config &config() const { return config_; }
  /// @brief Check whether the device is initialized
  /// @return True if initialized
  bool initialized() const { return initialized_; }

protected:
  friend class I2cMasterBus;

  /// @brief Detach a type-erased device (see detail::I2cMasterBusState).
  static bool deinit_device(void *device, std::error_code &ec) {
    return static_cast<I2cMasterDevice *>(device)->deinit(ec);
  }

  Config config_;
  i2c_master_dev_handle_t dev_handle_ = nullptr;
  i2c_master_bus_handle_t bus_handle_ = nullptr; ///< valid while initialized_
  /// Set for a device created by I2cMasterBus::add_device(): the bus handle
  /// is taken from it (under its mutex) by init().
  std::shared_ptr<detail::I2cMasterBusState> bus_state_;
  std::atomic<bool> initialized_{false}; ///< (its bus may detach it from another task)
  std::recursive_mutex mutex_;
};

/// @brief I2C Master Bus (C++ wrapper for ESP-IDF new I2C master API)
/// @details
/// This class is a wrapper around the ESP-IDF I2C master bus API.
/// It provides thread-safe, modern C++ access to I2C master bus operations and device creation.
///
/// \section i2c_master_bus_ex1 Construct
/// \snippet i2c_example.cpp i2c master bus creation example
/// \section i2c_master_bus_ex2 Create a device
/// \snippet i2c_example.cpp i2c master device creation example
/// \section i2c_master_bus_ex3 Probe for device(s)
/// \snippet i2c_example.cpp i2c master bus probe example
///
/// Usage:
///   - Construct with a config
///   - Use init() and deinit() to manage the bus
///   - Use add_device() to create I2cMasterDevice objects
///   - Use probe() to check for device presence
///   - All methods are thread-safe
///
/// The bus tracks the devices created with add_device(): deinit() (and the
/// destructor) detaches them before deleting the bus, so the bus is really
/// freed (and its port released) even while those devices are still
/// referenced, and they never use the deleted bus handle. If one of them
/// cannot be detached, deinit() fails and keeps the bus. Devices attached to
/// native_handle() some other way (e.g. by a camera SCCB driver) are not
/// tracked and must be removed first: on ESP-IDF >= 5.5 deinit() then fails
/// and the bus stays initialized, but on 5.4.x ESP-IDF deletes the bus anyway
/// and those devices are left with a dangling bus handle.
///
/// \note This class is intended for use with the new ESP-IDF I2C master API (>=5.4.0)
class I2cMasterBus : public BaseComponent {
public:
  /// @brief Configuration for I2C Master Bus
  struct Config {
    int port = 0;                                          ///< I2C port number
    int sda_io_num = -1;                                   ///< SDA pin
    int scl_io_num = -1;                                   ///< SCL pin
    uint32_t clk_speed = 400000;                           ///< I2C clock speed in hertz
    bool enable_internal_pullup = true;                    ///< Enable internal pullups
    int intr_priority = 0;                                 ///< Interrupt priority
    Logger::Verbosity log_level = Logger::Verbosity::WARN; ///< Logger verbosity
  };

  /// @brief Construct I2C Master Bus
  /// @param config Configuration for the bus
  explicit I2cMasterBus(const Config &config);

  /// @brief Destructor
  ~I2cMasterBus();

  /// @brief Initialize the bus
  /// @param ec Error code output
  /// @return True if successful
  bool init(std::error_code &ec);

  /// @brief Deinitialize the bus
  /// @details Detaches (deinit()s) every device created with add_device()
  ///          that still exists, then deletes the bus. A detached device can
  ///          be attached again with its init() once the bus is initialized
  ///          again.
  /// @param ec Error code output
  /// @return True if successful (or not initialized). False if the bus was
  ///         not deleted: the bus then stays initialized, the devices from
  ///         add_device() that were detached stay detached (init() attaches
  ///         them again), and the ones that could not be detached stay
  ///         attached. That happens if a device from add_device() could not
  ///         be detached (or one being destroyed on another task did not
  ///         finish detaching within a second), or, on ESP-IDF >= 5.5, if
  ///         devices not created with add_device() are still attached to
  ///         native_handle(). On ESP-IDF 5.4.x the bus is deleted even with
  ///         such devices attached, which leaves them with a dangling handle:
  ///         remove them first.
  bool deinit(std::error_code &ec);

  /// @brief Add a device to the bus
  /// @tparam RegisterType Register address type
  /// @param dev_config Device configuration
  /// @param ec Error code output
  /// @return Shared pointer to the created device
  template <typename RegisterType>
  std::shared_ptr<I2cMasterDevice<RegisterType>>
  add_device(const typename I2cMasterDevice<RegisterType>::Config &dev_config,
             std::error_code &ec) {
    logger_.info("Adding I2C device at address 0x{:02x} on bus {}", dev_config.device_address,
                 config_.port);
    std::lock_guard<std::recursive_mutex> lock(mutex_);
    if (!initialized_) {
      logger_.error("Bus not initialized");
      ec = std::make_error_code(std::errc::not_connected);
      return nullptr;
    }
    // Construct it detached, link it to the bus, then attach it: init()
    // takes the bus handle from the shared state.
    auto unattached_config = dev_config;
    unattached_config.auto_init = false;
    auto device = std::make_shared<I2cMasterDevice<RegisterType>>(nullptr, unattached_config);
    device->config_.auto_init = dev_config.auto_init;
    device->bus_state_ = state_;
    {
      std::lock_guard<std::mutex> state_lock(state_->mutex);
      std::erase_if(state_->devices, [](const auto &entry) { return entry.device.expired(); });
      state_->devices.push_back({device, &I2cMasterDevice<RegisterType>::deinit_device});
    }
    if (dev_config.auto_init && !device->init(ec)) {
      logger_.error("I2C device auto-init failed at address 0x{:02x}", dev_config.device_address);
      return nullptr; // (ec set by init())
    }
    logger_.info("I2C device added at address 0x{:02x} on bus {}", dev_config.device_address,
                 config_.port);
    ec.clear();
    return device;
  }

  /// @brief Probe for a device on the bus
  /// @param device_address I2C device address
  /// @param ec Error code output
  /// @return True if device responds
  bool probe(uint16_t device_address, std::error_code &ec);
  /// @brief Probe for a device with a custom timeout
  /// @param device_address I2C device address
  /// @param timeout_ms Timeout in ms
  /// @param ec Error code output
  /// @return True if device responds
  bool probe(uint16_t device_address, int32_t timeout_ms, std::error_code &ec);

  /// @brief Get the native ESP-IDF I2C master bus handle
  /// @return The underlying i2c_master_bus_handle_t (nullptr if not initialized)
  /// @note This is provided so the bus can be shared with ESP-IDF drivers that
  ///       require the native handle (e.g. camera SCCB via esp_video). The bus
  ///       remains owned by this object, and devices such drivers add to it
  ///       must be removed before deinit() (or the destructor): see deinit().
  i2c_master_bus_handle_t native_handle() const {
    std::lock_guard<std::mutex> state_lock(state_->mutex);
    return state_->handle;
  }

protected:
  Config config_;
  /// The bus handle and the devices created with add_device(), shared with
  /// those devices (which may outlive this object).
  std::shared_ptr<detail::I2cMasterBusState> state_{std::make_shared<detail::I2cMasterBusState>()};
  bool initialized_ = false;
  std::recursive_mutex mutex_;
};

// Explicit instantiation for uint8_t and uint16_t register types
extern template class I2cMasterDevice<uint8_t>;
extern template class I2cMasterDevice<uint16_t>;

} // namespace espp

#else
#error                                                                                             \
    "i2c_master.hpp included but CONFIG_ESPP_I2C_USE_NEW_API is not set. Please select the correct I2C API in KConfig."
#endif
