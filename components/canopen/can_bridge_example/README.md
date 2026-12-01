# USB &lt;-&gt; CAN Bridge Example

Turns an ESP32-S3 into a **WebUSB / Web Serial CAN interface**: the hosted
[CAN bridge console web app](https://esp-cpp.github.io/espp/apps/can_bridge_console.html)
connects over the native USB and can

- **send** CAN frames as a normal, ACK-ing bus participant ("master"), and
- **inspect** the bus — stream every received frame; in *listen-only* mode the
  node is a passive sniffer that never ACKs or transmits.

It bridges the ESP32-S3 TWAI (CAN 2.0) controller to the host over USB using the
espp `stream_frame` framing and an `espp::Dispatcher` (this example uses
**module id 5** by default — `kCanBridgeModule` at the top of
`can_bridge_example.cpp` is the one place to change it; the hosted consoles
find it through discovery by its protocol id `espp.can-bridge`). The same
framed protocol is exposed
on both the USB **vendor**
interface (WebUSB) and a **CDC** interface (Web Serial), so the web app can use
either transport. The system console/logs go to **UART0** (set in
`sdkconfig.defaults`): on the S3 / P4, USB-Serial-JTAG shares the native USB
port's PHY with USB-OTG, which TinyUSB takes over.

## Wiring

Connect the TWAI TX/RX GPIOs to a CAN transceiver (e.g. SN65HVD230, TJA1050) on
a properly terminated (120 Ω) bus. Defaults (change in `can_bridge_example.cpp`):

| Signal | GPIO |
|--------|------|
| TWAI TX | 17 |
| TWAI RX | 16 |

Listen-only mode monitors an existing bus without a transceiver ACKing, but a
transceiver is still required to receive the differential signal.

## Protocol (module 5)

Framed with `stream_frame` and routed by `espp::Dispatcher`. The full base
header order on the wire (all multi-byte fields little-endian) is:

```
[magic u16 "OT"][flags u8][module u8][type u8][len u32][payload…][crc32 u32]
```

The base header is 9 bytes. `module` is **5** for this bridge. `flags` bit0 =
reply (0 = host→device request, 1 = device→host reply/event), bits 4-7 =
version = 1 — so a request `flags` byte is `0x10` and a reply is `0x11`. (v2
also defines an optional correlation-id field gated by `flags` bit1, inserted
between `type` and `len`; the CAN bridge never sets it, so its frames always use
the 9-byte base header.) `crc32` covers the header + payload. Host→device
requests use type high-nibble 5; device→host replies/events use high-nibble D.

| Type | Dir | Meaning |
|------|-----|---------|
| `0x50` CAN_TX | H→D | transmit a CAN frame |
| `0x51` SET_CONFIG | H→D | `[baudrate u32][mode u8][rsv u8]` (mode 0=normal, 1=listen-only) |
| `0x52` START | H→D | bring the bus up with the current config |
| `0x53` STOP | H→D | take the bus down |
| `0x54` GET_STATUS | H→D | request a STATUS reply |
| `0xD0` CAN_RX | D→H | a received CAN frame |
| `0xD1` OK | D→H | ack |
| `0xD2` ERROR | D→H | `[code u32][utf8 message]` |
| `0xD3` STATUS | D→H | `[baudrate u32][mode u8][running u8][rx u32][tx u32][err u32]` |

A CAN frame is encoded as `[id u32][flags u8][dlc u8]` optionally followed by
`dlc` data bytes, where `flags` bit0 = extended (29-bit) and bit1 = RTR. The
data bytes are present **only for non-RTR frames**: an RTR frame is just the
6-byte header even when its `dlc` is nonzero (the DLC is the requested response
length, not a data length). A client must therefore append no data for RTR
frames — the bridge encodes and expects none — so the payload is 6 bytes for RTR
and `6 + dlc` (6..14) otherwise.

The bus starts **stopped**: the host sets baudrate/mode with `SET_CONFIG`, then
`START`. `SET_CONFIG` is rejected while the bus is running (stop first).

## Build & flash

```
idf.py set-target esp32s3
idf.py build flash monitor   # console is on UART0 (USB-UART adapter)
```

Then open the CAN console web app and Connect (WebUSB or Web Serial).

## Standard USB services

Like every espp USB example, this one serves the standard service set on its
framed USB link(s) next to its own protocol, so the hosted consoles and the
[Device Hub](https://esp-cpp.github.io/espp/apps/dispatcher_hub.html) (which
finds each service through discovery, by protocol id) work against it:

| Service | Module (default) | Protocol id | Console |
|---|---|---|---|
| `espp::SystemService` -- device info, reboot, reboot into the bootloader | 7 | `espp.system` | [system console](https://esp-cpp.github.io/espp/apps/system_console.html) |
| `espp::MonitorService` -- heap regions + task table, on request or streamed | 8 | `espp.monitor` | system console |
| `espp::OtaService` -- firmware update (host-driven rollback confirmation) | 0 | `espp.ota` | [OTA console](https://esp-cpp.github.io/espp/apps/ota_console.html) |
| `espp::CoreDumpService` -- last-crash report, core dump download / erase | 4 | `espp.coredump` | [coredump console](https://esp-cpp.github.io/espp/apps/coredump_console.html) |

`partitions.csv` therefore carries the OTA layout (`otadata`, `ota_0`, `ota_1`)
plus a `coredump` partition, and `sdkconfig.defaults` enables core dumps to
flash, OTA rollback and the FreeRTOS run-time statistics the task monitor
reads. Every device->host write on a transport goes through one mutex, so the
services (and any streaming) never interleave frames.

## Simulated CANopen node (no CAN hardware)

To try the [CAN console](https://esp-cpp.github.io/espp/apps/can_bridge_console.html)
and the [DS402 panel](https://esp-cpp.github.io/espp/apps/ds402_panel.html)
without a transceiver, bus or drive, build the bridge with a **simulated
CANopen CiA 402 node** in place of the TWAI peripheral. It is off by default;
enable it in `idf.py menuconfig` under *CAN Bridge Example Configuration*, or
build with the extra defaults file:

```
idf.py -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.defaults.simulated" build flash
```

The USB side and the bridge protocol are unchanged, so the web apps connect and
work exactly as with real hardware (set a baudrate, START the bus, then talk to
node id 1 — `CONFIG_CAN_BRIDGE_SIMULATED_NODE_ID`). Frames the host sends are
answered by the node in firmware (`main/simulated_ds402_node.hpp`) instead of
going out on a bus, and the node's own traffic streams back as `CAN_RX`:

- **NMT** start / stop / pre-operational / reset node / reset communication,
  the boot-up message, and the producer heartbeat (`0x1017`, 1 s by default).
- **SDO** server on `0x600`/`0x580` + id: expedited and segmented upload and
  download (toggle bit checked) with the CiA 301 abort codes (unknown object /
  sub-index, read-only, length mismatch, value range, ...).
- An **object dictionary** with the CiA 301 communication and identity objects
  (`0x1000`, `0x1001`, `0x1008`–`0x100A`, `0x1010`/`0x1011` with the
  `save`/`load` signatures, `0x1017`, `0x1018`, `0x1200`, PDO parameters), its
  own **stored EDS** (`0x1021`, a DOMAIN generated from the dictionary; `0x1022`
  = 0) so a browser can read the device's object list from the device, the
  CiA 402 objects of a single-axis drive, and manufacturer objects: write `1`
  to `0x2000` to inject a fault (an EMCY is sent; clear it with the controlword
  fault-reset edge); `0x2002` is a writable string (up to 256 bytes) for trying
  segmented downloads, which no standard object of the node needs.
- The **DS402 state machine** driven by the controlword (`0x6040`) and reported
  in the statusword (`0x6041`): the enable sequence, disable / shutdown,
  quick-stop (transits to Switch On Disabled once stopped, `0x605A` = 2) and
  fault reset; the supported **modes** (`0x6502`) are profile position (with
  the new-set-point handshake, absolute / relative, halt), profile velocity
  (ramping at the profile acceleration / deceleration), profile torque and
  homing. Position / velocity / torque actual values (`0x6064`, `0x606C`,
  `0x6077`) follow a simple trapezoidal motion model.
- **TPDO1** (statusword + position actual) every `0x1800:5` ms (100 by
  default) while Operational (NMT start), also on an RTR; **RPDO1**
  (controlword + modes of operation) is applied.

The node is host-buildable and unit-tested against the `canopen` component's
client-side frame builders / parsers (`test/simulated_node_host_test.cpp`).
`test/can_bridge_protocol_host_test.cpp` tests the bridge protocol
(`main/can_bridge_protocol.hpp`) and checks `test/can_bridge_vectors.txt`, every
bridge message as bytes and as the web apps' JS value, still matches it;
`components/canopen/web/test/can_bridge_codec_test.js` checks the CAN bridge
console's and DS402 panel's shared codec against the same file.
`test/sdo_vectors_host_test.cpp` records SDO conversations with the simulated
node (expedited and segmented uploads and downloads, aborts, a declined
oversized upload) in `test/sdo_vectors.txt`;
`components/canopen/web/test/sdo_codec_test.js` checks the DS402 panel's SDO
codec against every recorded frame and replays its `sdoUpload` / `sdoDownload`
against every conversation. They run with the other host tests, from the
repository root:

```
./run_host_tests.sh can_bridge
./run_host_tests.sh simulated_node
./run_host_tests.sh sdo
```

The simulation has no bit timing, so the baudrate is only reported; in
listen-only mode the bridge refuses to transmit (as a real listen-only node
cannot) while the node's heartbeat and boot-up traffic is still observed.

## Virtual CAN bridge (no hardware at all)

`virtual/` builds the bridge's protocol side (`main/can_bridge_service.hpp`, the
same code the firmware runs) with the simulated node on a manual bus, behind the
stream_frame dispatcher, into a WebAssembly module the CAN bridge console and the
DS402 panel use as a **virtual device**:

```
source <emsdk>/emsdk_env.sh   # emsdk install 4.0.10 && emsdk activate 4.0.10
components/canopen/can_bridge_example/virtual/build_wasm.sh
```

That writes `components/canopen/web/virtual_can_bridge.js` (gitignored), so
opening either page from the repository offers **Connect virtual device**; the
published apps carry it too (the docs build runs the script). While connected, a
**simulated node plugged in** switch unplugs the node, to see SDO timeouts; plugging
it back in boots it. Everything else is the real page talking to the real
protocol code over its byte stream.

The same module runs the web apps' end-to-end tests:

- `components/canopen/web/test/virtual_can_bridge_e2e_test.js`: the apps' own
  code (the shared stream frame, CAN bridge and virtual device blocks, the DS402
  panel's `sdoUpload` / `sdoDownload`) over the virtual device: discovery, bus
  configuration and its errors, CAN_TX / CAN_RX, NMT, every recorded SDO
  conversation live through the bridge, the stored EDS with progress and
  cancellation, and an unplugged node's timeout.
- `components/canopen/web/test/virtual_device_ui_test.js`: both pages in headless
  Chrome, clicked through like a bench retest.

Both skip when the module (or Chrome) is missing; CI builds it and requires them
(`.github/workflows/host_tests.yml`, job `virtual-devices`).
`test/virtual_can_bridge_host_test.cpp` tests the virtual device itself in C++.
