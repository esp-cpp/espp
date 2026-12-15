#pragma once

#include <string>

#include "esp_netif.h"
#include "esp_wifi.h"

#include "base_component.hpp"
#include "wifi_format_helpers.hpp"

namespace espp {

/**
 * @brief Base class for WiFi interfaces (AP and STA)
 * @details Provides common functionality shared between WiFi Access Point
 *          and WiFi Station implementations.
 */
class WifiBase : public BaseComponent {
public:
  /**
   * @brief Virtual destructor
   */
  virtual ~WifiBase() = default;

  /**
   * @brief Get the hostname of the WiFi interface
   * @return Current hostname as a string
   */
  std::string get_hostname() {
    const char *hostname;
    esp_err_t err = esp_netif_get_hostname(netif_, &hostname);
    if (err != ESP_OK) {
      logger_.error("Could not get hostname: {}", esp_err_to_name(err));
      return "";
    }
    return std::string(hostname);
  }

  /**
   * @brief Set the hostname of the WiFi interface
   * @param hostname New hostname to set
   * @return True if successful, false otherwise
   */
  virtual bool set_hostname(const std::string &hostname) {
    esp_err_t err = esp_netif_set_hostname(netif_, hostname.c_str());
    if (err != ESP_OK) {
      logger_.error("Could not set hostname: {}", esp_err_to_name(err));
      return false;
    }
    logger_.info("Hostname set to '{}'", hostname);
    return true;
  }

  /**
   * @brief Get the MAC address as a string
   * @return MAC address in format "XX:XX:XX:XX:XX:XX"
   */
  virtual std::string get_mac_address_string() = 0;

  /**
   * @brief Get the IP address as a string
   * @return IP address as a string
   */
  virtual std::string get_ip_address() {
    if (netif_ == nullptr) {
      return "";
    }
    esp_netif_ip_info_t ip_info;
    logger_.info("Getting IP address...");
    esp_err_t err = esp_netif_get_ip_info(netif_, &ip_info);
    if (err != ESP_OK) {
      logger_.error("Could not get IP address: {}", esp_err_to_name(err));
      return "";
    }
    return fmt::format("{}.{}.{}.{}", IP2STR(&ip_info.ip));
  }

  /**
   * @brief Check if the interface is connected/active
   * @return True if connected/active, false otherwise
   */
  virtual bool is_connected() const = 0;

  /**
   * @brief Get the SSID
   * @return Current SSID as a string
   */
  virtual std::string get_ssid() = 0;

  /**
   * @brief Start the WiFi interface
   * @return True if successful, false otherwise
   */
  virtual bool start() = 0;

  /**
   * @brief Stop the WiFi interface
   * @return True if successful, false otherwise
   */
  virtual bool stop() = 0;

  /**
   * @brief Get the network interface pointer
   * @return Pointer to the esp_netif_t structure
   */
  esp_netif_t *get_netif() const { return netif_; }

  /**
   * @brief Check if WiFi subsystem has been initialized
   * @return True if WiFi is initialized (esp_wifi_init() was called), false
   *         otherwise
   * @note This is a static method that checks global WiFi state
   * @note WiFi is initialized in any mode, including WIFI_MODE_NULL: that is
   *       the mode a destroyed (or stopped) access point or station leaves when
   *       no other interface is enabled.
   */
  static bool is_initialized() {
    wifi_mode_t mode = WIFI_MODE_NULL;
    return esp_wifi_get_mode(&mode) == ESP_OK;
  }

protected:
  /**
   * @brief The WiFi mode with an interface added to it.
   * @param mode The current WiFi mode.
   * @param interface_mode The interface's mode, WIFI_MODE_STA or WIFI_MODE_AP.
   * @return \p mode with \p interface_mode enabled too (e.g. AP + STA = APSTA).
   */
  static wifi_mode_t mode_with(wifi_mode_t mode, wifi_mode_t interface_mode) {
    if (mode == WIFI_MODE_NULL || mode == interface_mode) {
      return interface_mode;
    }
    if (mode == WIFI_MODE_APSTA) {
      return mode;
    }
    if ((mode == WIFI_MODE_STA && interface_mode == WIFI_MODE_AP) ||
        (mode == WIFI_MODE_AP && interface_mode == WIFI_MODE_STA)) {
      return WIFI_MODE_APSTA;
    }
    return interface_mode; // any other mode (e.g. NAN) is replaced
  }

  /**
   * @brief The WiFi mode with an interface removed from it.
   * @param mode The current WiFi mode.
   * @param interface_mode The interface's mode, WIFI_MODE_STA or WIFI_MODE_AP.
   * @return \p mode without \p interface_mode (e.g. APSTA - AP = STA, AP - AP =
   *         NULL); \p mode itself if \p interface_mode is not enabled in it.
   */
  static wifi_mode_t mode_without(wifi_mode_t mode, wifi_mode_t interface_mode) {
    if (mode == interface_mode) {
      return WIFI_MODE_NULL;
    }
    if (mode == WIFI_MODE_APSTA) {
      return interface_mode == WIFI_MODE_AP ? WIFI_MODE_STA : WIFI_MODE_AP;
    }
    return mode;
  }

  /**
   * @brief Enable an interface in the WiFi mode, keeping the other interface.
   * @param interface_mode The interface's mode, WIFI_MODE_STA or WIFI_MODE_AP.
   * @return True if the interface is enabled, false on error.
   * @note If WiFi is started, esp-wifi starts the interface right away.
   */
  bool enable_interface_mode(wifi_mode_t interface_mode) {
    wifi_mode_t mode = WIFI_MODE_NULL;
    esp_err_t err = esp_wifi_get_mode(&mode);
    if (err != ESP_OK) {
      logger_.error("Could not get WiFi mode: {}", esp_err_to_name(err));
      return false;
    }
    wifi_mode_t new_mode = mode_with(mode, interface_mode);
    if (new_mode == mode) {
      logger_.debug("WiFi mode already set to {}", mode);
      return true;
    }
    logger_.debug("Setting WiFi mode from {} to {}", mode, new_mode);
    err = esp_wifi_set_mode(new_mode);
    if (err != ESP_OK) {
      logger_.error("Could not set WiFi mode {}: {}", new_mode, esp_err_to_name(err));
      return false;
    }
    return true;
  }

  /**
   * @brief Remove an interface from the WiFi mode, keeping the other one.
   * @param interface_mode The interface's mode, WIFI_MODE_STA or WIFI_MODE_AP.
   * @return True if the interface is no longer enabled, false on error.
   * @note With the other interface enabled too (APSTA), only this interface is
   *       stopped: the mode is switched to the other one. Otherwise WiFi is
   *       stopped and its mode set to WIFI_MODE_NULL, so nothing that is
   *       created later takes the leftover mode for a running interface. If
   *       this interface is not enabled, nothing is changed.
   */
  bool disable_interface_mode(wifi_mode_t interface_mode) {
    wifi_mode_t mode = WIFI_MODE_NULL;
    esp_err_t err = esp_wifi_get_mode(&mode);
    if (err != ESP_OK) {
      logger_.error("Could not get WiFi mode: {}", esp_err_to_name(err));
      return false;
    }
    wifi_mode_t new_mode = mode_without(mode, interface_mode);
    if (new_mode == mode) {
      logger_.debug("WiFi mode {} does not enable this interface, nothing to stop", mode);
      return true;
    }
    if (new_mode == WIFI_MODE_NULL) {
      // no interface left: stop WiFi, then clear the mode
      logger_.debug("Stopping WiFi");
      err = esp_wifi_stop();
      if (err != ESP_OK) {
        logger_.error("Could not stop WiFi: {}", esp_err_to_name(err));
        return false;
      }
    }
    logger_.debug("Setting WiFi mode from {} to {}", mode, new_mode);
    err = esp_wifi_set_mode(new_mode);
    if (err != ESP_OK) {
      logger_.error("Could not set WiFi mode {}: {}", new_mode, esp_err_to_name(err));
      return false;
    }
    return true;
  }

  /**
   * @brief Constructor for WifiBase
   * @param tag Logger tag
   * @param log_level Logger verbosity level
   */
  explicit WifiBase(const std::string &tag, Logger::Verbosity log_level)
      : BaseComponent(tag, log_level) {}

  /**
   * @brief Constructor for WifiBase
   * @param tag Logger tag
   * @param log_level Logger verbosity level
   * @param netif Pointer to the network interface
   */
  explicit WifiBase(const std::string &tag, Logger::Verbosity log_level, esp_netif_t *netif)
      : BaseComponent(tag, log_level)
      , netif_(netif) {}

  esp_netif_t *netif_{nullptr};
};

} // namespace espp
