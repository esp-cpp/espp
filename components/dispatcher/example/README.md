# Dispatcher Example

This example shows how several protocols share one stream of bytes with
`espp::Dispatcher`. The stream is a buffer in memory. With a USB, socket or UART
link the received bytes go to `feed()` in the same way.

It

- registers two toy protocols, "control" on module 0 and "telemetry" on module 4,
  each with a name, a description and a protocol id,
- builds a stream with frames for both, and one for a module that is not
  registered, which is ignored,
- feeds it in two pieces that cut a frame in half, and logs what reaches each
  handler, and
- asks the dispatcher which modules there are, as a web app does when it connects,
  and logs the answer.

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

```
[Dispatcher Example/I][0.000]: Starting dispatcher example
[Dispatcher Example/I][0.000]: [control] request type=0x01 (5 payload bytes)
[Dispatcher Example/I][0.000]: [telemetry] type=0x01 value=42
[Dispatcher Example/I][0.000]: [control] reply type=0x81 (0 payload bytes)
[Dispatcher Example/I][0.000]: done (0 bytes dropped while resyncing)
[Dispatcher Example/I][0.000]: discovery v2: 'espp Dispatcher Example' (fw 1.0.0) advertises 2 module(s):
[Dispatcher Example/I][0.000]:   module 0: Control [app=control_console.html, protocol=example.control v1] — Device control channel
[Dispatcher Example/I][0.000]:   module 4: Telemetry [app=telemetry_console.html, protocol=example.telemetry v1] — Live telemetry stream
```
