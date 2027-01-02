NDEF
****

The `NDEF` component provides a utility class for dealing with NFC Data Exchange
Format (NDEF) records, which are used by NFC Tags. An `Ndef` object is one
record. It makes the bytes to store on a tag or to send to another NFC device,
and does not parse the records of others.

* Text (English only) and links: `make_text()`, `make_uri()`
* Start an Android app: `make_android_launcher()`
* Credentials of a WiFi network: `make_wifi_config()`
* Out of band (OOB) pairing of Bluetooth devices: `make_oob_pairing()` for BT
  classic, `make_le_oob_pairing()` for BLE
* Connection handover: `make_handover_select()`, `make_handover_request()`,
  `make_alternative_carrier()`
* `serialize()` returns the bytes of a record, and `get_size()` their number

The `St25dv` component writes such records to an ST25DV tag, and its example
makes several kinds of them.

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/ndef.inc
