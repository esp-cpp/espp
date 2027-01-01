# NDEF (NFC Data Exchange Format) Component

[![Badge](https://components.espressif.com/components/espp/ndef/badge.svg)](https://components.espressif.com/components/espp/ndef)

The `NDEF` component provides a utility class for dealing with NFC Data Exchange
Format (NDEF) records, which are used by NFC (near field communication) tags. An
`Ndef` object is one record. It makes the bytes to store on a tag or to send to
another NFC device; it needs no hardware itself, and does not parse the records
of others.

## Features

* Text (English only) and links: `make_text()`, `make_uri()`
* Start an Android app: `make_android_launcher()`
* Credentials of a WiFi network: `make_wifi_config()`
* Out of band (OOB) pairing of Bluetooth devices: `make_oob_pairing()` for BT
  classic, `make_le_oob_pairing()` for BLE
* Connection handover: `make_handover_select()`, `make_handover_request()`,
  `make_alternative_carrier()`
* Any other record with the constructor, from its type name format (`TNF`), type
  and payload
* `serialize()` returns the bytes of a record, and `get_size()` their number

## Usage

```cpp
#include "ndef.hpp"

// make some records
std::vector<espp::Ndef> records;
records.push_back(espp::Ndef::make_text("hello!"));
records.push_back(espp::Ndef::make_uri("github.com/esp-cpp/espp", espp::Ndef::Uic::HTTPS));
records.push_back(espp::Ndef::make_wifi_config({.ssid = "my network", .key = "my password"}));

// make one message of them: its first and its last record are marked as such
std::vector<uint8_t> message;
for (size_t i = 0; i < records.size(); i++) {
  bool is_first = i == 0;
  bool is_last = i == records.size() - 1;
  auto bytes = records[i].serialize(is_first, is_last);
  message.insert(message.end(), bytes.begin(), bytes.end());
}
```

`make_wifi_config()` does not write the `encryption` and the `mac_address` of
its configuration yet.

The [st25dv component](../st25dv) takes a vector of records, and does the second
half of this itself; its [example](../st25dv/example) writes several kinds of
records to an ST25DV tag.
