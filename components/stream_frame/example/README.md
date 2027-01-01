# Stream Frame Example

This example shows how to use the `espp::stream_frame` codec. It builds a request
with a payload of four bytes and a reply without one, puts both into one stream, and
feeds that to a `StreamParser` one byte at a time, as if it came from a slow link. It
logs the module, type and payload size of each frame that comes out, and the
CRC-32 of a known text.

## How to use example

### Hardware Required

Any ESP32 board. Nothing has to be connected to it.

### Build and Flash

Build the project and flash it to the board, then run the monitor to see its output:

```
idf.py -p PORT flash monitor
```

(Replace PORT with the name of the serial port to use.)

(To exit the serial monitor, type ``Ctrl-]``.)

## Example Output

The CRC-32 has to be `0xCBF43926`, and no byte may be dropped:

```
[stream_frame Example/I][0.000]: Starting stream_frame example
[stream_frame Example/I][0.000]: frame: module=4 type=0x42 reply=false payload=4 bytes
[stream_frame Example/I][0.000]: frame: module=4 type=0xC2 reply=true payload=0 bytes
[stream_frame Example/I][0.000]: crc32("123456789") = 0xCBF43926 (expect 0xCBF43926); dropped 0 bytes
```
