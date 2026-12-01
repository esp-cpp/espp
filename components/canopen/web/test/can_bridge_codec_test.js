#!/usr/bin/env node
// The CAN bridge codec the CAN bridge console and the DS402 panel share
// (components/dispatcher/web/shared/can_bridge.js, spliced into both pages)
// against the C++ codec's golden vectors,
// components/canopen/can_bridge_example/test/can_bridge_vectors.txt, which
// can_bridge_protocol_host_test writes from main/can_bridge_protocol.hpp and
// checks still match it: every device -> host payload must decode to the C++
// value, every host -> device value encode to the C++ payload.
//
//   node components/canopen/web/test/can_bridge_codec_test.js
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");

const root = path.resolve(__dirname, "..", "..", "..", "..");
const code = fs.readFileSync(path.join(root, "components/dispatcher/web/shared/can_bridge.js"), "utf8");
const C = new Function(code + `
  return { T_CAN_TX, T_SET_CONFIG, T_START, T_STOP, T_GET_STATUS, T_CAN_RX, T_OK, T_ERROR, T_STATUS, FLAG_EXT, FLAG_RTR,
           encodeCanFrame, decodeCanFrame, encodeConfig, decodeStatus, decodeError };`)();

let passed = 0;
function test(name, fn) {
  try { fn(); passed++; console.log("ok   " + name); }
  catch (e) { console.log("FAIL " + name + "\n     " + (e && e.stack ? e.stack : e)); process.exitCode = 1; }
}
const vectors = fs.readFileSync(path.join(root, "components/canopen/can_bridge_example/test/can_bridge_vectors.txt"), "utf8")
  .split("\n").filter((l) => l && !l.startsWith("#")).map((line) => {
    const f = line.split("\t");
    assert.strictEqual(f.length, 5, "malformed vector line: " + line);
    return { name: f[0], dir: f[1], type: Number.parseInt(f[2], 16),
             payload: Uint8Array.from(f[3].match(/../g) || [], (b) => Number.parseInt(b, 16)), value: JSON.parse(f[4]) };
  });
const frameValue = (f) => ({ id: f.id, ext: f.ext, rtr: f.rtr, dlc: f.dlc, data: Array.from(f.data) });

test("the vectors cover every message type, in its direction", () => {
  const seen = new Set(vectors.map((v) => v.type));
  for (const t of [C.T_CAN_TX, C.T_SET_CONFIG, C.T_START, C.T_STOP, C.T_GET_STATUS, C.T_CAN_RX, C.T_OK, C.T_ERROR, C.T_STATUS])
    assert.ok(seen.has(t), "no vector for type 0x" + t.toString(16));
  for (const v of vectors) assert.strictEqual(v.dir, v.type & 0x80 ? "d2h" : "h2d", v.name);
});

test("every device -> host payload decodes to the C++ value", () => {
  for (const v of vectors.filter((x) => x.dir === "d2h")) {
    if (v.type === C.T_CAN_RX) assert.deepStrictEqual(frameValue(C.decodeCanFrame(v.payload)), v.value, v.name);
    else if (v.type === C.T_STATUS) assert.deepStrictEqual(C.decodeStatus(v.payload), v.value, v.name);
    else if (v.type === C.T_ERROR) assert.deepStrictEqual(C.decodeError(v.payload), v.value, v.name);
    else if (v.type === C.T_OK) assert.strictEqual(v.payload.length, 0, v.name);
    else assert.fail(v.name + ": unexpected type");
  }
});

test("every host -> device value encodes to the C++ payload", () => {
  for (const v of vectors.filter((x) => x.dir === "h2d")) {
    let bytes;
    if (v.type === C.T_CAN_TX) bytes = C.encodeCanFrame({ ...v.value, data: Uint8Array.from(v.value.data) });
    else if (v.type === C.T_SET_CONFIG) bytes = C.encodeConfig(v.value.baud, v.value.mode);
    else bytes = new Uint8Array(0); // START / STOP / GET_STATUS carry no payload
    assert.deepStrictEqual(Array.from(bytes), Array.from(v.payload), v.name);
  }
});

test("the C++ and JS CAN_TX encodings of a frame decode back to it", () => {
  for (const v of vectors.filter((x) => x.type === C.T_CAN_TX)) {
    const f = C.decodeCanFrame(v.payload);
    assert.deepStrictEqual(Array.from(C.encodeCanFrame(f)), Array.from(v.payload), v.name);
  }
});

test("short STATUS / ERROR / CAN frame payloads", () => {
  assert.strictEqual(C.decodeStatus(new Uint8Array(17)), null);
  assert.deepStrictEqual(C.decodeError(new Uint8Array(3)), { code: 0, message: "" });
  assert.strictEqual(C.decodeCanFrame(new Uint8Array(5)), null);
});

console.log(passed + " passed");
