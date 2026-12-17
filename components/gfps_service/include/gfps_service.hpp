#pragma once

#include <sdkconfig.h>

#include <atomic>

#if CONFIG_BT_NIMBLE_ENABLED || defined(_DOXYGEN_)

#include "NimBLEDevice.h"

#include "base_component.hpp"

#include "gfps.hpp"
#include "gfps_characteristic_callbacks.hpp"

namespace espp {
/// Google Fast Pair Service
/// This class is responsible for creating and managing the Google Fast Pair Service.
///
/// The service is created with the following characteristics:
/// - Model ID (read, unencrypted)
/// - KB Pairing (write and notify, unencrypted)
/// - Passkey (write and notify, unencrypted)
/// - Account Key (write, unencrypted)
///
/// Google fast pair service also requires the fast pair provider (device)
/// to support the Device Information Service (DIS, 0x180A) including the
/// Firmware Revision characteristic (0x2A26).
///
/// For more information see
/// https://developers.google.com/nearby/fast-pair/specifications/characteristics
///
/// If you need the DeviceInfoService and BatteryService, you can access
/// them through espp::BleGattServer.
///
/// @see BleGattServer
///
/// \section gfps_service_ex1 GFPS Service Example
/// \snippet gfps_service_example.cpp gfps service example
class GfpsService : public espp::BaseComponent {
public:
  /// Constructor
  /// \param log_level The log level for the service
  explicit GfpsService(espp::Logger::Verbosity log_level = espp::Logger::Verbosity::WARN)
      : BaseComponent("GfpsService", log_level) {
    set_service_data();
  }

  /// Constructor
  /// \param server The BLE server to attach the service to
  /// \param log_level The log level for the service
  /// \note This constructor will initialize the service with the given server
  /// \note This constructor will also initialize the nearby framework
  explicit GfpsService(NimBLEServer *server,
                       espp::Logger::Verbosity log_level = espp::Logger::Verbosity::WARN)
      : BaseComponent("GfpsService", log_level) {
    set_service_data();
    init(server);
  }

  /// Destructor
  /// \note If this service initialized the nearby framework (and no other
  ///       GfpsService has since), the destructor deinitializes it
  ///       (gfps::deinit()): its timers are stopped and its callbacks, which
  ///       call into this object, are cleared. gfps::deinit() waits for a
  ///       callback that is running on the NimBLE host task, so none calls
  ///       into this object after it is destroyed.
  /// \note The destructor does not touch NimBLE, so it may run before or
  ///       after NimBLEDevice::deinit(true): the GATT service and its
  ///       characteristics belong to the NimBLEServer and are freed by
  ///       NimBLEDevice::deinit(true). Their callbacks are not owned by this
  ///       object, so they stay valid after it is destroyed.
  ~GfpsService() { detach(); }

  // The nearby framework's notify callback points at this object, so it can
  // be neither copied nor moved.
  GfpsService(const GfpsService &) = delete;
  GfpsService &operator=(const GfpsService &) = delete;
  GfpsService(GfpsService &&) = delete;
  GfpsService &operator=(GfpsService &&) = delete;

  /// Set the passkey
  /// \param passkey The passkey to set
  /// \note This function will set the passkey for the service
  /// \note This function should be called in the ESP_GAP_BLE_NC_REQ_EVT GAP
  ///       event handler
  void set_passkey(uint32_t passkey) {
    logger_.info("new passkey: {}", passkey);
    NimBLEDevice::setSecurityPasskey(passkey);
  }

  /// Get the passkey
  /// \return The passkey for the service
  uint32_t get_passkey() const { return NimBLEDevice::getSecurityPasskey(); }

  /// On pairing request
  /// This function is called when a pairing request is received
  /// \param conn_info The connection information for the device
  /// \note This function will call the GFPS/nearby on_pairing_request
  ///       function
  /// \note This function should be called in the ESP_GAP_BLE_SEC_REQ_EVT GAP
  ///       event handler
  void on_pairing_request(NimBLEConnInfo &conn_info) {
    auto gfps_bt_interface = gfps::get_bt_interface();
    if (!gfps_bt_interface) {
      logger_.error("BLE interface not set");
      return;
    }
    // get the peer address from the connection info
    auto peer_address = uint64_t(conn_info.getAddress());
    gfps_bt_interface->on_pairing_request(peer_address);
  }

  /// Get the Service
  /// \return The BLE service for the Google Fast Pair Service
  NimBLEService *service() const { return service_; }

  /// Get the Service UUID
  /// \return The UUID for the Google Fast Pair Service
  NimBLEUUID uuid() const {
    if (service_) {
      return service_->getUUID();
    }
    return NimBLEUUID(SERVICE_UUID);
  }

  /// Get the Service Data
  /// \return The service data for the Google Fast Pair Service
  /// \note The service data is the 3 byte model ID
  /// \note This is the service data that is advertised
  std::string get_service_data() const {
    return std::string(reinterpret_cast<const char *>(service_data_), sizeof(service_data_));
  }

  /// Notify the characteristic
  /// \param characteristic The characteristic to notify
  /// \param value The value to notify
  /// \param length The length of the value
  /// \return True if the notification was successful, false otherwise
  /// \note This function will notify the given characteristic with the given
  ///       value
  bool notify(nearby_fp_Characteristic characteristic, const uint8_t *value, size_t length) {
    if (!service_) {
      logger_.error("Service not created");
      return false;
    }
    if (characteristic == kKeyBasedPairing && kb_pairing_) {
      kb_pairing_->notify(value, length);
      return true;
    } else if (characteristic == kPasskey && passkey_) {
      passkey_->notify(value, length);
      return true;
    } else if (characteristic == kAccountKey && account_key_) {
      account_key_->notify(value, length);
      return true;
    } else {
      logger_.error("Unknown characteristic");
    }
    return false;
  }

  /// Initialize the service with default GFPS configuration.
  /// \param server The BLE server to attach the service to
  /// \note This function will initialize the service with the given server
  /// \note This function will also initialize the nearby framework
  void init(NimBLEServer *server) {
    espp::gfps::Config config;
    config.notify = [this](nearby_fp_Characteristic characteristic, const uint8_t *value,
                           size_t length) {
      // notify the characteristic
      return notify(characteristic, value, length);
    };
    init(server, config);
  }

  /// Initialize the service with custom GFPS configuration.
  /// \param server The BLE server to attach the service to
  /// \param app_config Application-provided callbacks (e.g., passkey handling, Account Key, NDA
  /// advertisement) \note Use this overload to inject application-specific behavior into GFPS logic
  void init(NimBLEServer *server, const espp::gfps::Config &app_config) {
    // make the service
    make_service(server);

    espp::gfps::Config full_config = app_config;
    full_config.notify = [this](nearby_fp_Characteristic characteristic, const uint8_t *value,
                                size_t length) {
      // notify the characteristic
      return notify(characteristic, value, length);
    };

    // initialize gfps (its notify callback now points at this object)
    owner_ = this;
    espp::gfps::init(full_config);

    // register the gap event handler
    NimBLEDevice::setCustomGapHandler(gfps::ble_gap_event_handler);
  }

  /// Deinitialize the service
  /// \note This function will deinitialize the nearby framework (if this
  ///       service is the one that initialized it): its timers are stopped and
  ///       its callbacks cleared, see gfps::deinit(). It does not touch
  ///       NimBLE, so like the destructor it may be called before or after
  ///       NimBLEDevice::deinit(true).
  /// \note It also forgets the GATT service and its characteristics, which
  ///       belong to the NimBLEServer (NimBLEDevice::deinit(true) frees them).
  ///       To init() again, deinitialize and reinitialize NimBLE first: on the
  ///       same server, init() would add a second Fast Pair service.
  void deinit() {
    detach();
    service_ = nullptr;
    model_id_ = nullptr;
    kb_pairing_ = nullptr;
    passkey_ = nullptr;
    account_key_ = nullptr;
  }

  /// Start the service
  /// \note The GATT service itself is started with the server
  ///       (BleGattServer::start()); this sets the advertisement mode for the
  ///       nearby framework, which must still be called.
  void start() {
    if (!service_) {
      logger_.error("Service not created");
      return;
    }
    int advertisement_mode =
        NEARBY_FP_ADVERTISEMENT_DISCOVERABLE | NEARBY_FP_ADVERTISEMENT_PAIRING_UI_INDICATOR;
    logger_.info("Setting advertisement mode to {}", advertisement_mode);
    // set the advertisement mode
    nearby_fp_client_SetAdvertisement(advertisement_mode);
  }

protected:
  static constexpr uint16_t SERVICE_UUID = 0xFE2C;

  // Deinitialize the nearby framework if this object initialized it (the
  // framework is global, so another GfpsService may have taken it over).
  void detach() {
    GfpsService *self = this;
    if (owner_.compare_exchange_strong(self, nullptr)) {
      gfps::deinit();
    }
  }

  static const std::string MODEL_ID_UUID;
  static const std::string KB_PAIRING_UUID;
  static const std::string PASSKEY_UUID;
  static const std::string ACCOUNT_KEY_UUID;

  void make_service(NimBLEServer *server) {
    if (service_) {
      logger_.error("Service already created");
      return;
    }

    // make the service
    service_ = server->createService(SERVICE_UUID);
    if (!service_) {
      logger_.error("Failed to create service");
      return;
    }
    logger_.info("Service created");

    // now make the characteristics
    model_id_ = service_->createCharacteristic(MODEL_ID_UUID, NIMBLE_PROPERTY::READ);
    if (!model_id_) {
      logger_.error("Failed to create model id characteristic");
      return;
    }
    // model id is a uint32_t but we only want the lower 24 bits, so we
    auto model_id_value = gfps::get_model_id();
    model_id_->setValue(reinterpret_cast<uint8_t *>(&model_id_value), 3);

    kb_pairing_ = service_->createCharacteristic(KB_PAIRING_UUID,
                                                 NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::NOTIFY);
    if (!kb_pairing_) {
      logger_.error("Failed to create kb pairing characteristic");
      return;
    }

    passkey_ = service_->createCharacteristic(PASSKEY_UUID,
                                              NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::NOTIFY);
    if (!passkey_) {
      logger_.error("Failed to create passkey characteristic");
      return;
    }

    account_key_ = service_->createCharacteristic(ACCOUNT_KEY_UUID, NIMBLE_PROPERTY::WRITE);
    if (!account_key_) {
      logger_.error("Failed to create account key characteristic");
      return;
    }

    // set the characteristic callbacks. NimBLECharacteristic does not delete
    // its callbacks, and the characteristics may outlive this object (they
    // belong to the server), so the callbacks are shared instances (they hold
    // no per-service state) that live for the program: none leaks per init,
    // and none dangles.
    static GfpsModelIdCharacteristicCallbacks model_id_callbacks;
    static GfpsKbPairingCharacteristicCallbacks kb_pairing_callbacks;
    static GfpsPasskeyCharacteristicCallbacks passkey_callbacks;
    static GfpsAccountKeyCharacteristicCallbacks account_key_callbacks;
    model_id_->setCallbacks(&model_id_callbacks);
    kb_pairing_->setCallbacks(&kb_pairing_callbacks);
    passkey_->setCallbacks(&passkey_callbacks);
    account_key_->setCallbacks(&account_key_callbacks);

    logger_.info("Characteristics created");
  }

  void set_service_data() {
    uint32_t model_id = gfps::get_model_id();
    // 3 bytes of the model id (lower 24 bits, big endian)
    service_data_[0] = model_id >> 16;
    service_data_[1] = model_id >> 8;
    service_data_[2] = model_id & 0xFF;
  }

  NimBLEService *service_{nullptr};
  NimBLECharacteristic *model_id_{nullptr};
  NimBLECharacteristic *kb_pairing_{nullptr};
  NimBLECharacteristic *passkey_{nullptr};
  NimBLECharacteristic *account_key_{nullptr};

  uint8_t service_data_[3] = {0x00, 0x00, 0x00};

  // The GfpsService that initialized the (global) nearby framework, whose
  // notify callback points at it
  static inline std::atomic<GfpsService *> owner_{nullptr};
};
} // namespace espp

#endif // CONFIG_BT_NIMBLE_ENABLED || defined(_DOXYGEN_)
