ST25DV
******

The `St25dv` provides a utility class for NFC communications using the ST25DV
Dynamic NFC / RFID tag. The tag includes 4Kb, 16Kb, or 64Kb EEPROM along with
support for fast transfer mode - which enables bi-directional communications
with other NFC/RFID enabled devices such as phones. This chip stores in its
EEPROM NFC T5T tag records - which include a CC header (that this class
maintains) followed by serialized NDEF records. The ESP is connected to the tag
over I2C, through the `write` and `read` functions in the `Config`.

* Write one or more `Ndef` records, with the headers that they need:
  `set_record()`, `set_records()`
* Read and write the bytes of the EEPROM: `read()`, `write()`
* `get_interrupt_status()` says what happened on the radio side since the last
  call, such as a field that appeared or went away, or a write to the EEPROM
* Fast transfer mode for messages of up to 255 bytes through the tag's mailbox:
  `start_fast_transfer_mode()`, `transfer()`, `get_ftm_length()`, `receive()`,
  `stop_fast_transfer_mode()`

`set_record()` and `set_records()` write the 4-byte CC header of tags with less
than 16 Kbit; they do not support the 8-byte header of larger tags yet.

.. ------------------------------- Example -------------------------------------

.. toctree::

   st25dv_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/st25dv.inc
