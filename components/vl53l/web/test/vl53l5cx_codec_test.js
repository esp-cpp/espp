#!/usr/bin/env node
// The VL53L5CX console's codec (the block of vl53l5cx_console.html between
// `// --- begin vl53l5cx codec` and `// --- end vl53l5cx codec ---`) against
// the C++ codec's golden vectors, components/vl53l/test/vl53l5cx_vectors.txt,
// which vl53l5cx_protocol_host_test writes from vl53l5cx_protocol.hpp and
// checks still match it: every reply payload must decode to the C++ value,
// every request value encode to the C++ payload.
//
//   node components/vl53l/web/test/vl53l5cx_codec_test.js
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");

const root = path.resolve(__dirname, "..", "..", "..", "..");
const html = fs.readFileSync(path.join(__dirname, "..", "vl53l5cx_console.html"), "utf8");
const begin = html.indexOf("    // --- begin vl53l5cx codec");
const end = html.indexOf("    // --- end vl53l5cx codec ---");
assert.ok(begin > 0 && end > begin, "codec block markers not found in vl53l5cx_console.html");
const block = html.slice(begin, end);
assert.ok(!/\b(document|window|els|navigator|location)\b/.test(block.replace(/\/\/.*$/gm, "")),
          "the codec block must not touch the DOM / page state");
const C = new Function(block + `
  return { T_GET_STATUS, T_SET_RESOLUTION, T_SET_FREQUENCY, T_SET_INTEGRATION, T_SET_SHARPENER, T_SET_TARGET_ORDER,
           T_SET_RANGING_MODE, T_SET_POWER_MODE, T_ENABLE_MOTION, T_START, T_STOP, T_INITIALIZE, T_SET_STREAM, T_GET_FRAME,
           T_SET_ADDRESS, T_STATUS, T_FRAME, T_OK, T_ERROR,
           encU8, encU32, encMotion, encStream, parseStatus, parseFrame, decodeOk, decodeError };`)();

let passed = 0;
function test(name, fn) {
  try { fn(); passed++; console.log("ok   " + name); }
  catch (e) { console.log("FAIL " + name + "\n     " + (e && e.stack ? e.stack : e)); process.exitCode = 1; }
}
const vectors = fs.readFileSync(path.join(root, "components/vl53l/test/vl53l5cx_vectors.txt"), "utf8").split("\n")
  .filter((l) => l && !l.startsWith("#")).map((line) => {
    const f = line.split("\t");
    assert.strictEqual(f.length, 5, "malformed vector line: " + line);
    return { name: f[0], dir: f[1], type: Number.parseInt(f[2], 16),
             payload: Uint8Array.from(f[3].match(/../g) || [], (b) => Number.parseInt(b, 16)), value: JSON.parse(f[4]) };
  });
// typed arrays -> plain arrays, for comparison with the JSON
const plain = (x) => ArrayBuffer.isView(x) ? Array.from(x)
  : x && typeof x === "object" ? Object.fromEntries(Object.entries(x).map(([k, v]) => [k, plain(v)])) : x;
const BYTE_ARG = () => [C.T_SET_RESOLUTION, C.T_SET_FREQUENCY, C.T_SET_SHARPENER, C.T_SET_TARGET_ORDER, C.T_SET_RANGING_MODE,
                        C.T_SET_POWER_MODE, C.T_SET_ADDRESS];

test("the vectors cover every message type, in its direction", () => {
  const seen = new Set(vectors.map((v) => v.type));
  for (const t of [C.T_GET_STATUS, ...BYTE_ARG(), C.T_SET_INTEGRATION, C.T_ENABLE_MOTION, C.T_START, C.T_STOP,
                   C.T_INITIALIZE, C.T_SET_STREAM, C.T_GET_FRAME, C.T_STATUS, C.T_FRAME, C.T_OK, C.T_ERROR])
    assert.ok(seen.has(t), "no vector for type 0x" + t.toString(16));
  for (const v of vectors) assert.strictEqual(v.dir, v.type >= 0x90 ? "d2h" : "h2d", v.name);
});

test("every reply decodes to the C++ value", () => {
  const decoders = { [C.T_STATUS]: C.parseStatus, [C.T_FRAME]: C.parseFrame, [C.T_OK]: C.decodeOk, [C.T_ERROR]: C.decodeError };
  for (const v of vectors.filter((x) => x.dir === "d2h")) assert.deepStrictEqual(plain(decoders[v.type](v.payload)), v.value, v.name);
});

test("every request is what the console sends for the C++ value", () => {
  const encoders = {
    [C.T_SET_INTEGRATION]: (j) => C.encU32(j.timeMs),
    [C.T_ENABLE_MOTION]: (j) => C.encMotion(j.min, j.max),
    [C.T_SET_STREAM]: (j) => C.encStream(j.enable, j.divider),
  };
  for (const t of BYTE_ARG()) encoders[t] = (j) => C.encU8(j.value);
  for (const v of vectors.filter((x) => x.dir === "h2d")) {
    const encode = encoders[v.type];
    if (!encode) { assert.strictEqual(v.payload.length, 0, v.name + ": a request without a payload"); continue; }
    assert.deepStrictEqual(Array.from(encode(v.value)), Array.from(v.payload), v.name);
  }
});

test("a short STATUS or FRAME, or a FRAME with a zone count other than 16 / 64, is rejected", () => {
  const st = vectors.find((v) => v.name === "status, ranging").payload;
  for (let n = 0; n < st.length; n++) assert.strictEqual(C.parseStatus(st.subarray(0, n)), null, "status " + n);
  for (const name of ["frame 4x4", "frame 8x8 with motion"]) {
    const fr = vectors.find((v) => v.name === name).payload;
    for (let n = 0; n < fr.length; n += 7) assert.strictEqual(C.parseFrame(fr.subarray(0, n)), null, name + " " + n);
    const odd = fr.slice(); odd[8] = 32;
    assert.strictEqual(C.parseFrame(odd), null, name + ": 32 zones");
  }
});

console.log(passed + " passed");
