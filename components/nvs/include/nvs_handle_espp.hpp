#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

#include <nvs.h>
#include <nvs_flash.h>
#include <nvs_handle.hpp>

#include "base_component.hpp"
#include "nvs_errc.hpp"

namespace espp {
namespace detail {
/// NUL-terminated copy of an NVS key or namespace name (at most
/// NVS_KEY_NAME_MAX_SIZE - 1 = 15 characters)
using NvsName = std::array<char, NVS_KEY_NAME_MAX_SIZE>;

/// @brief Copy \p name into \p out with a terminating zero, for the NVS C/C++ APIs.
/// @details A std::string_view need not be NUL-terminated (a substring, a slice
///          of a buffer), so its data() can never go to an API that expects a C
///          string: it would read past the view's end.
/// @param[in] name Key or namespace name
/// @param[out] out Buffer that receives the NUL-terminated copy
/// @return false (and out untouched) if \p name is longer than 15 characters
inline bool to_nvs_name(std::string_view name, NvsName &out) {
  if (name.size() >= out.size())
    return false;
  std::memcpy(out.data(), name.data(), name.size());
  out[name.size()] = '\0';
  return true;
}
} // namespace detail

/**
 * @brief Class to manage NVS handles.
 * @details This class provides an interface for managing specific ESP NVS namespaces,
 * enabling operations like reading, writing, and committing key-value pairs. It
 * encapsulates all direct interactions with the NVS to ensure proper error handling
 * and namespace management.
 *
 * @section nvshandle_ex1 NvsHandle Example
 * @snippet nvs_example.cpp nvshandle example
 */
class NvsHandle : public BaseComponent {
public:
  /// @brief Default constructor for NvsHandle
  /// @details Initializes the NvsHandle without a specific namespace.
  NvsHandle()
      : BaseComponent("NvsHandle", espp::Logger::Verbosity::WARN)
      , handle_(nullptr) {}

  /// @brief Construct a new NvsHandle object
  /// @param[in] ns_name Namespace for NVS
  /// @param[out] ec Saves a std::error_code representing success or failure
  /// @details Create an NvsHandle object for the key-value pairs in the ns_name namespace
  explicit NvsHandle(const char *ns_name, std::error_code &ec)
      : BaseComponent("NvsHandle", espp::Logger::Verbosity::WARN) {
    if (!init(ns_name, ec)) {
      logger_.error("Failed to initialize NvsHandle with namespace '{}'", ns_name);
    }
  }

  /// @brief Construct a new NvsHandle object
  /// @param[in] ns_name Namespace for NVS
  /// @param[out] ec Saves a std::error_code representing success or failure
  /// @details Create an NvsHandle object for the key-value pairs in the ns_name namespace
  explicit NvsHandle(std::string_view ns_name, std::error_code &ec)
      : BaseComponent("NvsHandle", espp::Logger::Verbosity::WARN) {
    if (!init(ns_name, ec)) {
      logger_.error("Failed to initialize NvsHandle with namespace '{}'", ns_name);
    }
  }

  /// @brief Initializes the NvsHandle with a namespace
  /// @param[in] ns_name Namespace for NVS
  /// @param[out] ec Saves a std::error_code representing success or failure
  /// @details Initializes the NvsHandle object for the key-value pairs in the ns_name namespace
  /// @return true if successful, false otherwise
  bool init(const char *ns_name, std::error_code &ec) {
    if (strlen(ns_name) > 15) {
      logger_.error("Namespace too long, must be <= 15 characters: {}", ns_name);
      ec = make_error_code(NvsErrc::Namespace_Length_Too_Long);
      return false;
    }

    esp_err_t err;
    handle_ = nvs::open_nvs_handle(ns_name, NVS_READWRITE, &err);
    if (err != ESP_OK) {
      logger_.error("Error {} opening NVS handle for namespace '{}'!", esp_err_to_name(err),
                    ns_name);
      ec = make_error_code(NvsErrc::Open_NVS_Handle_Failed);
      return false;
    }
    return true;
  }

  /// @brief Initializes the NvsHandle with a namespace
  /// @param[in] ns_name Namespace for NVS
  /// @param[out] ec Saves a std::error_code representing success or failure
  /// @details Initializes the NvsHandle object for the key-value pairs in the ns_name namespace
  /// @return true if successful, false otherwise
  bool init(std::string_view ns_name, std::error_code &ec) {
    detail::NvsName name;
    if (!detail::to_nvs_name(ns_name, name)) {
      logger_.error("Namespace too long, must be <= 15 characters: {}", ns_name);
      ec = make_error_code(NvsErrc::Namespace_Length_Too_Long);
      return false;
    }
    return init(name.data(), ec);
  }

  /// @brief Reads a variable from the NVS
  /// @param[in] key NVS Key of the variable to read
  /// @param[out] value Variable to read
  /// @param[out] ec Saves a std::error_code representing success or failure
  /// @details Reads the value of key into value, if key exists
  template <typename T> void get(const char *key, T &value, std::error_code &ec) {
    if (!check_handle_initialized(ec))
      return;

    if (!check_key(key, ec))
      return;

    esp_err_t err;
    T readvalue;
    err = handle_->get_item(key, readvalue);
    switch (err) {
    case ESP_OK:
      value = readvalue;
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      ec = make_error_code(NvsErrc::Key_Not_Found);
      logger_.error("The value is not initialized in NVS, key = '{}'", key);
      break;
    default:
      logger_.error("Error {} reading!", esp_err_to_name(err));
      ec = make_error_code(NvsErrc::Read_NVS_Failed);
    }
    return;
  }

  /// @brief Reads a variable from the NVS
  /// @param[in] key NVS Key of the variable to read
  /// @param[out] value Variable to read
  /// @param[out] ec Saves a std::error_code representing success or failure
  template <typename T> void get(std::string_view key, T &value, std::error_code &ec) {
    detail::NvsName name;
    if (!copy_key(key, name, ec))
      return;
    get(name.data(), value, ec);
  }

  /// @brief Reads a bool from the NVS
  /// @param[in] key NVS Key of the bool to read
  /// @param[out] value bool to read
  /// @param[out] ec Saves a std::error_code representing success or failure
  /// @details Read the key/variable pair
  void get(const char *key, bool &value, std::error_code &ec) {
    uint8_t u8 = static_cast<uint8_t>(value);
    get<uint8_t>(key, u8, ec);
    if (!ec)
      value = static_cast<bool>(u8);
  }

  /// @brief Reads a bool from the NVS
  /// @param[in] key NVS Key of the bool to read
  /// @param[out] value bool to read
  /// @param[out] ec Saves a std::error_code representing success or failure
  void get(std::string_view key, bool &value, std::error_code &ec) {
    detail::NvsName name;
    if (!copy_key(key, name, ec))
      return;
    get(name.data(), value, ec);
  }

  /// @brief Reads a float from the NVS
  /// @param[in] key NVS Key of the variable to read
  /// @param[out] value Float variable to read
  /// @param[out] ec Saves a std::error_code representing success or failure
  void get(const char *key, float &value, std::error_code &ec) {
    uint32_t u32;
    get(key, u32, ec);
    if (!ec)
      memcpy(&value, &u32, sizeof(float));
  }

  /// @brief Reads a float from the NVS
  /// @param[in] key NVS Key of the variable to read
  /// @param[out] value Float variable to read
  /// @param[out] ec Saves a std::error_code representing success or failure
  void get(std::string_view key, float &value, std::error_code &ec) {
    detail::NvsName name;
    if (!copy_key(key, name, ec))
      return;
    get(name.data(), value, ec);
  }

  /// @brief Reads a string from the NVS
  /// @param[in] key NVS Key of the string to read
  /// @param[inout] value string to read
  /// @param[out] ec Saves a std::error_code representing success or failure
  void get(std::string_view key, std::string &value, std::error_code &ec) {
    detail::NvsName name;
    if (!copy_key(key, name, ec))
      return;
    get(name.data(), value, ec);
  }

  /// @brief Reads a string from the NVS
  /// @param[in] key NVS Key of the string to read
  /// @param[out] value string to read; its size() is the stored string's length
  ///             (the zero terminator NVS keeps with it is not part of the value)
  /// @param[out] ec Saves a std::error_code representing success or failure
  void get(const char *key, std::string &value, std::error_code &ec) {
    if (!check_handle_initialized(ec))
      return;

    if (!check_key(key, ec))
      return;

    esp_err_t err;
    std::size_t len = 0;
    err = handle_->get_item_size(nvs::ItemType::SZ, key, len);
    if (err != ESP_OK) {
      if (err == ESP_ERR_NVS_NOT_FOUND) {
        ec = make_error_code(NvsErrc::Key_Not_Found);
        logger_.error("The value is not initialized in NVS, key = '{}'", key);
      } else {
        ec = make_error_code(NvsErrc::Read_NVS_Failed);
        logger_.error("Error {} reading!", esp_err_to_name(err));
      }
      return;
    }
    value.resize(len);
    err = handle_->get_string(key, value.data(), len);
    if (err != ESP_OK) {
      ec = make_error_code(NvsErrc::Read_NVS_Failed);
      logger_.error("Error {} reading from NVS!", esp_err_to_name(err));
      return;
    }
    // get_item_size() counts the zero terminator for strings and get_string()
    // writes it: drop it, so value.size() is the stored string's length
    value.resize(len > 0 ? len - 1 : 0);
    return;
  }

  /// @brief Reads a binary blob from the NVS
  /// @param[in] key NVS Key of the blob to read
  /// @param[out] value Vector resized to the stored blob and filled with its bytes
  /// @param[out] ec Saves a std::error_code representing success or failure
  /// @details Use for arbitrary binary data / structs (unlike set/get<string>,
  ///          embedded null bytes are preserved).
  void get(const char *key, std::vector<uint8_t> &value, std::error_code &ec) {
    if (!check_handle_initialized(ec))
      return;

    if (!check_key(key, ec))
      return;

    std::size_t len = 0;
    esp_err_t err = handle_->get_item_size(nvs::ItemType::BLOB, key, len);
    if (err != ESP_OK) {
      if (err == ESP_ERR_NVS_NOT_FOUND) {
        ec = make_error_code(NvsErrc::Key_Not_Found);
        logger_.error("The value is not initialized in NVS, key = '{}'", key);
      } else {
        ec = make_error_code(NvsErrc::Read_NVS_Failed);
        logger_.error("Error {} reading blob size!", esp_err_to_name(err));
      }
      return;
    }
    value.resize(len);
    if (len == 0)
      return;
    err = handle_->get_blob(key, value.data(), len);
    if (err != ESP_OK) {
      ec = make_error_code(NvsErrc::Read_NVS_Failed);
      logger_.error("Error {} reading blob from NVS!", esp_err_to_name(err));
    }
  }

  /// @brief Reads a binary blob from the NVS
  /// @param[in] key NVS Key of the blob to read
  /// @param[out] value Vector resized to the stored blob and filled with its bytes
  /// @param[out] ec Saves a std::error_code representing success or failure
  void get(std::string_view key, std::vector<uint8_t> &value, std::error_code &ec) {
    detail::NvsName name;
    if (!copy_key(key, name, ec))
      return;
    get(name.data(), value, ec);
  }

  /// @brief Reads a binary blob from the NVS, storing default_value if the key is missing
  /// @param[in] key NVS Key of the blob to read
  /// @param[out] value Vector resized to the stored (or default) blob and filled with its bytes
  /// @param[in] default_value Bytes to store (and commit) and return if the key is not found
  /// @param[out] ec Saves a std::error_code representing success or failure
  void get(const char *key, std::vector<uint8_t> &value, const std::vector<uint8_t> &default_value,
           std::error_code &ec) {
    if (!check_handle_initialized(ec))
      return;

    if (!check_key(key, ec))
      return;

    std::size_t len = 0;
    esp_err_t err = handle_->get_item_size(nvs::ItemType::BLOB, key, len);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
      logger_.warn("The value is not initialized yet! key '{}' set to a {} byte blob", key,
                   default_value.size());
      if (!set_and_commit(key, default_value, ec))
        return;
      value = default_value;
      return;
    }
    if (err != ESP_OK) {
      ec = make_error_code(NvsErrc::Read_NVS_Failed);
      logger_.error("Error {} reading blob size!", esp_err_to_name(err));
      return;
    }
    value.resize(len);
    if (len == 0)
      return;
    err = handle_->get_blob(key, value.data(), len);
    if (err != ESP_OK) {
      ec = make_error_code(NvsErrc::Read_NVS_Failed);
      logger_.error("Error {} reading blob from NVS!", esp_err_to_name(err));
    }
  }

  /// @brief Reads a binary blob from the NVS, storing default_value if the key is missing
  /// @param[in] key NVS Key of the blob to read
  /// @param[out] value Vector resized to the stored (or default) blob and filled with its bytes
  /// @param[in] default_value Bytes to store (and commit) and return if the key is not found
  /// @param[out] ec Saves a std::error_code representing success or failure
  void get(std::string_view key, std::vector<uint8_t> &value,
           const std::vector<uint8_t> &default_value, std::error_code &ec) {
    detail::NvsName name;
    if (!copy_key(key, name, ec))
      return;
    get(name.data(), value, default_value, ec);
  }

  /// @brief Reads a variable from the NVS
  /// @param[in] key NVS Key of the variable to read
  /// @param[out] value Variable to read
  /// @param[in] default_value Default value to store (and commit) and return if key is not found
  /// @param[out] ec Saves a std::error_code representing success or failure
  /// @details Reads the value of key into value, if key exists
  template <typename T>
  void get(const char *key, T &value, const T default_value, std::error_code &ec) {
    if (!check_handle_initialized(ec))
      return;

    if (!check_key(key, ec))
      return;

    esp_err_t err;
    T readvalue;
    err = handle_->get_item(key, readvalue);
    switch (err) {
    case ESP_OK:
      value = readvalue;
      break;
    case ESP_ERR_NVS_NOT_FOUND:
      logger_.warn("The value is not initialized yet! key '{}' set to: {}", key, default_value);
      if (!set_and_commit(key, default_value, ec))
        return;
      value = default_value;
      break;
    default:
      logger_.error("Error {} reading!", esp_err_to_name(err));
      ec = make_error_code(NvsErrc::Read_NVS_Failed);
    }
    return;
  }

  /// @brief Reads a variable from the NVS
  /// @param[in] key NVS Key of the variable to read
  /// @param[out] value Variable to read
  /// @param[in] default_value Default value to store (and commit) and return if key is not found
  /// @param[out] ec Saves a std::error_code representing success or failure
  template <typename T>
  void get(std::string_view key, T &value, const T default_value, std::error_code &ec) {
    detail::NvsName name;
    if (!copy_key(key, name, ec))
      return;
    get(name.data(), value, default_value, ec);
  }

  /// @brief Reads a bool from the NVS
  /// @param[in] key NVS Key of the bool to read
  /// @param[out] value bool to read
  /// @param[in] default_value Default value to store (and commit) and return if key is not found
  /// @param[out] ec Saves a std::error_code representing success or failure
  /// @details Read the key/variable pair
  void get(const char *key, bool &value, const bool default_value, std::error_code &ec) {
    uint8_t u8 = static_cast<uint8_t>(value);
    uint8_t u8_default = static_cast<uint8_t>(default_value);
    get<uint8_t>(key, u8, u8_default, ec);
    if (!ec)
      value = static_cast<bool>(u8);
  }

  /// @brief Reads a bool from the NVS
  /// @param[in] key NVS Key of the bool to read
  /// @param[out] value bool to read
  /// @param[in] default_value Default value to store (and commit) and return if key is not found
  /// @param[out] ec Saves a std::error_code representing success or failure
  void get(std::string_view key, bool &value, const bool default_value, std::error_code &ec) {
    detail::NvsName name;
    if (!copy_key(key, name, ec))
      return;
    get(name.data(), value, default_value, ec);
  }

  /// @brief Reads a float from the NVS
  /// @param[in] key NVS Key of the bool to read
  /// @param[out] value float to read
  /// @param[in] default_value Default value to store (and commit) and return if key is not found
  /// @param[out] ec Saves a std::error_code representing success or failure
  /// @details Read the key/variable pair
  void get(const char *key, float &value, const float default_value, std::error_code &ec) {
    uint32_t u32;
    uint32_t u32_default;
    memcpy(&u32_default, &default_value, sizeof(uint32_t));
    get(key, u32, u32_default, ec);
    if (!ec)
      memcpy(&value, &u32, sizeof(float));
  }

  /// @brief Reads a float from the NVS
  /// @param[in] key NVS Key of the float to read
  /// @param[out] value float to read
  /// @param[in] default_value Default value to store (and commit) and return if key is not found
  /// @param[out] ec Saves a std::error_code representing success or failure
  void get(std::string_view key, float &value, const float default_value, std::error_code &ec) {
    detail::NvsName name;
    if (!copy_key(key, name, ec))
      return;
    get(name.data(), value, default_value, ec);
  }

  /// @brief Reads a string from the NVS
  /// @param[in] key NVS Key of the string to read
  /// @param[out] value string to read
  /// @param[in] default_value Default value to store (and commit) and return if key is not found
  /// @param[out] ec Saves a std::error_code representing success or failure
  void get(std::string_view key, std::string &value, const std::string &default_value,
           std::error_code &ec) {
    detail::NvsName name;
    if (!copy_key(key, name, ec))
      return;
    get(name.data(), value, default_value, ec);
  }

  /// @brief Reads a string from the NVS
  /// @param[in] key NVS Key of the string to read
  /// @param[out] value string to read; its size() is the stored string's length
  ///             (the zero terminator NVS keeps with it is not part of the value)
  /// @param[in] default_value Default value to store (and commit) and return if key is not found
  /// @param[out] ec Saves a std::error_code representing success or failure
  void get(const char *key, std::string &value, const std::string &default_value,
           std::error_code &ec) {
    if (!check_handle_initialized(ec))
      return;

    if (!check_key(key, ec))
      return;

    esp_err_t err;
    std::size_t len = 0;
    err = handle_->get_item_size(nvs::ItemType::SZ, key, len);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
      // a read error is not a missing key: leave the stored value alone
      ec = make_error_code(NvsErrc::Read_NVS_Failed);
      logger_.error("Error {} reading from NVS!", esp_err_to_name(err));
      return;
    }
    if (err == ESP_ERR_NVS_NOT_FOUND || len == 0) {
      logger_.warn("The value is not initialized yet! key '{}' set to: {}", key, default_value);
      if (!set_and_commit(key, default_value, ec))
        return;
      value = default_value;
    } else {
      value.resize(len);
      err = handle_->get_string(key, value.data(), len);
      if (err != ESP_OK) {
        ec = make_error_code(NvsErrc::Read_NVS_Failed);
        logger_.error("Error {} reading from NVS!", esp_err_to_name(err));
        return;
      }
      // get_item_size() counts the zero terminator for strings and get_string()
      // writes it: drop it, so value.size() is the stored string's length
      value.resize(len - 1);
    }
  }

  /// @brief Save a variable in the NVS
  /// @param[in] key NVS Key of the variable to read
  /// @param[in] value Variable to read
  /// @param[out] ec Saves a std::error_code representing success or failure
  /// @details Saves the key/variable pair without committing the NVS.
  template <typename T> void set(const char *key, T value, std::error_code &ec) {
    if (!check_handle_initialized(ec))
      return;

    if (!check_key(key, ec))
      return;

    esp_err_t err;
    err = handle_->set_item(key, value);
    if (err != ESP_OK) {
      ec = make_error_code(NvsErrc::Write_NVS_Failed);
      logger_.error("Error {} writing to NVS!", esp_err_to_name(err));
    }
    return;
  }

  /// @brief Save a variable in the NVS
  /// @param[in] key NVS Key of the variable to save
  /// @param[in] value Variable to save
  /// @param[out] ec Saves a std::error_code representing success or failure
  template <typename T> void set(std::string_view key, T value, std::error_code &ec) {
    detail::NvsName name;
    if (!copy_key(key, name, ec))
      return;
    set(name.data(), value, ec);
  }

  /// @brief Set a bool in the NVS
  /// @param[in] key NVS Key of the bool to set
  /// @param[in] value bool to set
  /// @param[out] ec Saves a std::error_code representing success or failure
  void set(std::string_view key, bool value, std::error_code &ec) {
    detail::NvsName name;
    if (!copy_key(key, name, ec))
      return;
    set(name.data(), value, ec);
  }

  /// @brief Set a bool in the NVS
  /// @param[in] key NVS Key of the bool to set
  /// @param[in] value bool to set
  /// @param[out] ec Saves a std::error_code representing success or failure
  void set(const char *key, bool value, std::error_code &ec) {
    uint8_t u8 = static_cast<uint8_t>(value);
    set<uint8_t>(key, u8, ec);
  }

  /// @brief Set a float in the NVS
  /// @param[in] key NVS Key of the float to set
  /// @param[in] value float to set
  /// @param[out] ec Saves a std::error_code representing success or failure
  void set(std::string_view key, float value, std::error_code &ec) {
    detail::NvsName name;
    if (!copy_key(key, name, ec))
      return;
    set(name.data(), value, ec);
  }

  /// @brief Set a float in the NVS
  /// @param[in] key NVS Key of the float to set
  /// @param[in] value float to set
  /// @param[out] ec Saves a std::error_code representing success or failure
  void set(const char *key, float value, std::error_code &ec) {
    uint32_t u32;
    memcpy(&u32, &value, sizeof(uint32_t));
    set(key, u32, ec);
  }

  /// @brief Set a string in the NVS
  /// @param[in] key NVS Key of the string to set
  /// @param[in] value string to set
  /// @param[out] ec Saves a std::error_code representing success or failure
  void set(std::string_view key, const std::string &value, std::error_code &ec) {
    detail::NvsName name;
    if (!copy_key(key, name, ec))
      return;
    set(name.data(), value, ec);
  }

  /// @brief Set a string in the NVS
  /// @param[in] key NVS Key of the string to set
  /// @param[in] value string to set
  /// @param[out] ec Saves a std::error_code representing success or failure
  void set(const char *key, const std::string &value, std::error_code &ec) {
    if (!check_handle_initialized(ec))
      return;

    if (!check_key(key, ec))
      return;

    esp_err_t err;
    err = handle_->set_string(key, value.data());
    if (err != ESP_OK) {
      ec = make_error_code(NvsErrc::Write_NVS_Failed);
      logger_.error("Error {} writing to NVS!", esp_err_to_name(err));
      return;
    }
    return;
  }

  /// @brief Save a binary blob in the NVS
  /// @param[in] key NVS Key of the blob to set
  /// @param[in] value Bytes to store
  /// @param[out] ec Saves a std::error_code representing success or failure
  /// @details Use for arbitrary binary data / structs (unlike set/get<string>,
  ///          embedded null bytes are preserved). Does not commit.
  void set(const char *key, const std::vector<uint8_t> &value, std::error_code &ec) {
    if (!check_handle_initialized(ec))
      return;

    if (!check_key(key, ec))
      return;

    esp_err_t err = handle_->set_blob(key, value.data(), value.size());
    if (err != ESP_OK) {
      ec = make_error_code(NvsErrc::Write_NVS_Failed);
      logger_.error("Error {} writing blob to NVS!", esp_err_to_name(err));
    }
  }

  /// @brief Save a binary blob in the NVS
  /// @param[in] key NVS Key of the blob to set
  /// @param[in] value Bytes to store
  /// @param[out] ec Saves a std::error_code representing success or failure
  void set(std::string_view key, const std::vector<uint8_t> &value, std::error_code &ec) {
    detail::NvsName name;
    if (!copy_key(key, name, ec))
      return;
    set(name.data(), value, ec);
  }

  /// @brief Commit changes
  /// @param[out] ec Saves a std::error_code representing success or failure
  /// @details Commits changes to the NVS
  void commit(std::error_code &ec) {
    if (!check_handle_initialized(ec))
      return;

    esp_err_t err = handle_->commit();
    if (err != ESP_OK) {
      logger_.error("Error {} committing to NVS!", esp_err_to_name(err));
      ec = make_error_code(NvsErrc::Commit_NVS_Failed);
    }
    return;
  }

  /// @brief Erase a key from the NVS
  /// @param[in] key NVS Key to erase
  /// @param[out] ec Saves a std::error_code representing success or failure
  /// @return true if successful, false otherwise
  /// @details Does not commit: call commit() (Nvs::erase() does both).
  bool erase(std::string_view key, std::error_code &ec) {
    detail::NvsName name;
    if (!copy_key(key, name, ec))
      return false;
    return erase(name.data(), ec);
  }

  /// @brief Erase a key from the NVS
  /// @param[in] key NVS Key to erase
  /// @param[out] ec Saves a std::error_code representing success or failure
  /// @return true if successful, false otherwise
  /// @details Does not commit: call commit() (Nvs::erase() does both).
  bool erase(const char *key, std::error_code &ec) {
    if (!check_handle_initialized(ec))
      return false;

    if (!check_key(key, ec))
      return false;

    esp_err_t err = handle_->erase_item(key);
    if (err != ESP_OK) {
      logger_.error("Error {} erasing key '{}' from NVS!", esp_err_to_name(err), key);
      ec = make_error_code(NvsErrc::Erase_NVS_Key_Failed);
      return false;
    }
    return true;
  }

  /// @brief Erase all keys from the NVS associated with the namespace / handle
  /// @param[out] ec Saves a std::error_code representing success or failure
  /// @return true if successful, false otherwise
  /// @details Does not commit: call commit() (Nvs::erase() does both).
  bool erase(std::error_code &ec) {
    if (!check_handle_initialized(ec))
      return false;

    esp_err_t err = handle_->erase_all();
    if (err != ESP_OK) {
      logger_.error("Error {} erasing all keys from NVS!", esp_err_to_name(err));
      ec = make_error_code(NvsErrc::Erase_NVS_Namespace_Failed);
      return false;
    }
    return true;
  }

protected:
  std::unique_ptr<nvs::NVSHandle> handle_;

  /// Copy a key into a NUL-terminated buffer, or fail with Key_Length_Too_Long
  bool copy_key(std::string_view key, detail::NvsName &out, std::error_code &ec) {
    if (!detail::to_nvs_name(key, out)) {
      logger_.error("Key too long, must be <= 15 characters: {}", key);
      ec = make_error_code(NvsErrc::Key_Length_Too_Long);
      return false;
    }
    return true;
  }

  bool check_key(const char *key, std::error_code &ec) {
    if (strlen(key) > 15) {
      logger_.error("Key too long, must be <= 15 characters: {}", key);
      ec = make_error_code(NvsErrc::Key_Length_Too_Long);
      return false;
    }
    return true;
  }

  /// Store a default value for a missing key and commit it: the get()
  /// overloads with a default write it, and their caller cannot tell that
  /// there is something to commit
  template <typename T> bool set_and_commit(const char *key, const T &value, std::error_code &ec) {
    set(key, value, ec);
    if (ec)
      return false;
    commit(ec);
    return !ec;
  }

  bool check_handle_initialized(std::error_code &ec) {
    if (!handle_) {
      ec = make_error_code(NvsErrc::Handle_Uninitialized);
      logger_.error("NVS Handle not initialized!");
      return false;
    }
    return true;
  }

  /**
   * @brief overload of std::make_error_code used by custom error codes.
   */
  static std::error_code make_error_code(NvsErrc e) {
    return {static_cast<int>(e), theNvsErrCategory};
  }

}; // Class NvsHandle
} // namespace espp
