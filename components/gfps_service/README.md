# Google Fast Pair Service (GFPS) BLE Service Component

[![Badge](https://components.espressif.com/components/espp/gfps_service/badge.svg)](https://components.espressif.com/components/espp/gfps_service)

The `GfpsService` implements the Google Fast Pair Service, allowing first-party
fast-pair experience on Android devices using the google nearby framework. This
also supports app matching / launching, as well as Google's `Find My Device`
service. Finally, GFPS supports sharing device pairing info across that
account's google devices and personalizing the name of the device.

The `gfps_service` component is designed to be used with a NimBLE host stack. It
adds its service to a `NimBLEServer`, for example the one of an
`espp::BleGattServer`.

## Features

- `init()` creates the service with its characteristics (model id, key-based
  pairing, passkey and account key) and initializes the nearby framework.
- `start()` sets the advertisement mode of the nearby framework.
- `uuid()` and `get_service_data()` return what has to be advertised as service
  data: the UUID of the service and the model id.
- `init()` also takes a `gfps::Config` with callbacks of your application: for
  the passkey, for a new account key, and for the advertisement of a device
  which is not discoverable.
- `deinit()`, and the destructor, stop the timers and callbacks of the
  framework.
- The security settings which Fast Pair requires are set by the component.

## Usage

```cpp
#include "ble_gatt_server.hpp"
#include "gfps_service.hpp"

espp::BleGattServer ble_gatt_server;
ble_gatt_server.set_callbacks({
    .get_passkey_callback = []() { return NimBLEDevice::getSecurityPasskey(); },
    .confirm_passkey_callback =
        [](const NimBLEConnInfo &conn_info, uint32_t passkey) {
          // GFPS compares with this passkey later, and confirms or rejects it
          NimBLEDevice::setSecurityPasskey(passkey);
        },
});
ble_gatt_server.init("ESP++ GFPS");

espp::GfpsService gfps_service;
gfps_service.init(ble_gatt_server.server());
gfps_service.start();
// this starts all services of the server
ble_gatt_server.start();

// Fast Pair needs the device information service with a firmware version
ble_gatt_server.device_info_service().set_firmware_version("1.0.0");

espp::BleGattServer::AdvertisedData adv_data;
adv_data.setFlags(BLE_HS_ADV_F_DISC_GEN);
adv_data.setName("ESP++ GFPS");
adv_data.setServiceData(gfps_service.uuid(), gfps_service.get_service_data());
adv_data.addTxPower();
ble_gatt_server.set_advertisement_data(adv_data);
ble_gatt_server.start_advertising();
```

You have to register your device with Google, on the [nearby devices
dashboard](https://developers.google.com/nearby/devices), and set its model id
(`CONFIG_GFPS_MODEL_ID`) and its anti-spoofing private key
(`CONFIG_GFPS_ANTISPOOFING_PRIVATE_KEY`) in the menuconfig. Extended advertising
(`CONFIG_BT_NIMBLE_EXT_ADV`) does not work with GFPS.

## Example

The [example](./example) shows how to use the `espp::GfpsService` class together
with the `espp::BleGattServer` class to create and manage a BLE GATT server that
provides support for Google Fast Pair Service (GFPS) using the
[nearby/embedded](https://github.com/google/nearby) framework.
