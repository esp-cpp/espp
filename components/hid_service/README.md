# BLE HID Service

[![Badge](https://components.espressif.com/components/espp/hid_service/badge.svg)](https://components.espressif.com/components/espp/hid_service)

The `HidService` implements the standard BLE HID (human interface device)
service, providing dynamic and configurable HID input, output, and feature
reports from a BLE peripheral to a BLE central. With it, your device can be a
gamepad, a keyboard or another input device of a phone or a computer.

The `hid_service` component is designed to be used with a NimBLE host stack. It
adds its service to a `NimBLEServer`, for example the one of an
`espp::BleGattServer`, which also has the device information and battery
services.

## Features

- `init()` creates the service with its characteristics on a server.
- `set_report_map()` sets the report map, which describes the reports to the
  host. It takes the bytes of any HID report descriptor.
- `set_info()` sets the country code and the flags of the HID information.
- `input_report()`, `output_report()` and `feature_report()` create the
  characteristic for a report id, or return the one which is there already.
- `remove_input_report()`, `remove_output_report()` and
  `remove_feature_report()` delete them again.
- `get_control()` and `get_protocol_mode()` return the characteristics for the
  control point and the protocol mode, to add callbacks.

## Usage

```cpp
#include <chrono>
#include <thread>

#include "ble_gatt_server.hpp"
#include "hid-rp-gamepad.hpp"
#include "hid_service.hpp"

espp::BleGattServer ble_gatt_server;
ble_gatt_server.init("ESP++ Gamepad");
// HID needs security: with bonding and secure connections, without MITM protection
ble_gatt_server.set_security(true, false, true);
ble_gatt_server.set_io_capabilities(BLE_HS_IO_NO_INPUT_OUTPUT);

espp::HidService hid_service;
hid_service.init(ble_gatt_server.server());
hid_service.set_info(0x00, 0x01); // country code, flags

// describe the report of a gamepad, with the hid-rp component
using Gamepad = espp::GamepadInputReport<>;
Gamepad gamepad;
using namespace hid::page;
using namespace hid::rdf;
auto raw_descriptor = descriptor(usage_page<generic_desktop>(), usage(generic_desktop::GAMEPAD),
                                 collection::application(gamepad.get_descriptor()));
hid_service.set_report_map(std::vector<uint8_t>(raw_descriptor.begin(), raw_descriptor.end()));
auto input_report = hid_service.input_report(Gamepad::ID);
ble_gatt_server.start();

espp::BleGattServer::AdvertisedData adv_data;
adv_data.setFlags(BLE_HS_ADV_F_DISC_GEN);
adv_data.setName("ESP++ Gamepad");
adv_data.setPartialServices16({hid_service.uuid()});
ble_gatt_server.set_advertisement_data(adv_data);
ble_gatt_server.start_advertising();

// press and release the first button once a second, while a host is connected
bool pressed = false;
while (true) {
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  if (ble_gatt_server.is_connected()) {
    pressed = !pressed;
    gamepad.set_button(1, pressed);
    input_report->notify(gamepad.get_report());
  }
}
```

Create all reports before `BleGattServer::start()`, which also starts the
services. The component needs NimBLE (`CONFIG_BT_NIMBLE_ENABLED`); without it,
its header is empty.

## Example

The [example](./example) shows how to use the `espp::HidService` class together
with the `espp::BleGattServer` class to create and manage a BLE GATT server that
provides an HID service. It uses the reports and report descriptors of the
`hid-rp` component to emulate an Xbox, Switch Pro, DualShock 4 or DualSense
gamepad, which you select in the menuconfig.
