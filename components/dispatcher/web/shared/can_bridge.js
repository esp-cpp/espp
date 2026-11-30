// The CAN bridge module's messages (components/canopen/can_bridge_example/main/
// can_bridge_protocol.hpp), shared by the CAN bridge console and the DS402
// panel; checked against the C++ codec's golden vectors by
// components/canopen/web/test/can_bridge_codec_test.js.
// Host -> device
const T_CAN_TX = 0x50, T_SET_CONFIG = 0x51, T_START = 0x52, T_STOP = 0x53, T_GET_STATUS = 0x54;
// Device -> host
const T_CAN_RX = 0xD0, T_OK = 0xD1, T_ERROR = 0xD2, T_STATUS = 0xD3;
// CAN frame flag bits
const FLAG_EXT = 0x01, FLAG_RTR = 0x02;
// SET_CONFIG / STATUS mode byte
const MODE_NAME = { 0: "Normal", 1: "Listen-only" };

// CAN_TX / CAN_RX payload: [id u32 LE][flags u8: bit0 extended, bit1 RTR][dlc u8][data: dlc bytes]
// (an RTR frame carries a dlc but no data bytes)
function encodeCanFrame(frame) {
  const rtr = !!frame.rtr;
  const data = rtr ? new Uint8Array(0) : (frame.data || new Uint8Array(0));
  const dlc = (frame.dlc != null) ? frame.dlc : data.length;
  const out = new Uint8Array(6 + data.length);
  const view = new DataView(out.buffer);
  view.setUint32(0, frame.id >>> 0, true);
  let flags = 0;
  if (frame.ext) flags |= FLAG_EXT;
  if (rtr) flags |= FLAG_RTR;
  out[4] = flags;
  out[5] = dlc & 0xFF;
  out.set(data, 6);
  return out;
}
function decodeCanFrame(payload) {
  if (payload.length < 6) return null;
  const view = new DataView(payload.buffer, payload.byteOffset, payload.length);
  const id = view.getUint32(0, true);
  const flags = payload[4];
  const dlc = payload[5];
  const ext = !!(flags & FLAG_EXT);
  const rtr = !!(flags & FLAG_RTR);
  // RTR frames carry no data; otherwise take up to dlc bytes actually present.
  let data = new Uint8Array(0);
  if (!rtr) {
    const n = Math.min(dlc, payload.length - 6);
    data = payload.subarray(6, 6 + n);
  }
  return { id, ext, rtr, dlc, data };
}

// SET_CONFIG payload: [baud u32 LE][mode u8][reserved u8 = 0]
function encodeConfig(baud, mode) {
  const out = new Uint8Array(6);
  const view = new DataView(out.buffer);
  view.setUint32(0, baud >>> 0, true);
  out[4] = mode & 0xFF;
  out[5] = 0;
  return out;
}
// STATUS payload: [baud u32][mode u8][running u8][rx u32][tx u32][err u32]  (18 bytes)
function decodeStatus(payload) {
  if (payload.length < 18) return null;
  const view = new DataView(payload.buffer, payload.byteOffset, payload.length);
  return {
    baud: view.getUint32(0, true),
    mode: payload[4],
    running: payload[5],
    rx: view.getUint32(6, true),
    tx: view.getUint32(10, true),
    err: view.getUint32(14, true),
  };
}
// ERROR payload: [code u32 LE][utf8 message...] (a short payload reads as code 0)
function decodeError(payload) {
  if (payload.length < 4) return { code: 0, message: "" };
  const code = new DataView(payload.buffer, payload.byteOffset, 4).getUint32(0, true);
  let message = "";
  try { message = new TextDecoder().decode(payload.subarray(4)); } catch (_) {}
  return { code, message };
}
