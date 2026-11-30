#!/usr/bin/env node
// The MCP266 console's codec (the block of mcp266_console.html between
// `// --- begin mcp266 codec` and `// --- end mcp266 codec ---`) against the
// C++ codec's golden vectors, components/mcp266/test/mcp266_vectors.txt, which
// mcp266_protocol_host_test writes from mcp266_protocol.hpp and checks still
// match it: every reply payload must decode to the C++ value, every request
// value encode to the C++ payload.
//
//   node components/mcp266/web/test/mcp266_codec_test.js
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");

const root = path.resolve(__dirname, "..", "..", "..", "..");
const html = fs.readFileSync(path.join(__dirname, "..", "mcp266_console.html"), "utf8");
const begin = html.indexOf("    // --- begin mcp266 codec");
const end = html.indexOf("    // --- end mcp266 codec ---");
assert.ok(begin > 0 && end > begin, "codec block markers not found in mcp266_console.html");
const block = html.slice(begin, end);
assert.ok(!/\b(document|window|els|navigator|location)\b/.test(block.replace(/\/\/.*$/gm, "")),
          "the codec block must not touch the DOM / page state");
const C = new Function(block + `
  return { T_START, T_RESET_FAULTS, T_RESET_ESTOP, T_CONFIG_POS, T_SET_LIMITS, T_MOVE, T_SPEED, T_DUTY, T_GET_STATUS,
           T_SET_STREAM, T_GET_INFO, T_STATUS, T_OK, T_ERROR, T_DEVINFO,
           encAxisI32s, encMove, encSpeed, encDuty, streamPayload, decodeStatus, decodeOk, decodeError, decodeDeviceInfo };`)();

let passed = 0;
function test(name, fn) {
  try { fn(); passed++; console.log("ok   " + name); }
  catch (e) { console.log("FAIL " + name + "\n     " + (e && e.stack ? e.stack : e)); process.exitCode = 1; }
}
const vectors = fs.readFileSync(path.join(root, "components/mcp266/test/mcp266_vectors.txt"), "utf8").split("\n")
  .filter((l) => l && !l.startsWith("#")).map((line) => {
    const f = line.split("\t");
    assert.strictEqual(f.length, 5, "malformed vector line: " + line);
    return { name: f[0], dir: f[1], type: Number.parseInt(f[2], 16),
             payload: Uint8Array.from(f[3].match(/../g) || [], (b) => Number.parseInt(b, 16)), value: JSON.parse(f[4]) };
  });

test("the vectors cover every message type, in its direction", () => {
  const types = [C.T_START, C.T_RESET_FAULTS, C.T_RESET_ESTOP, C.T_CONFIG_POS, C.T_SET_LIMITS, C.T_MOVE, C.T_SPEED, C.T_DUTY,
                 C.T_GET_STATUS, C.T_SET_STREAM, C.T_GET_INFO, C.T_STATUS, C.T_OK, C.T_ERROR, C.T_DEVINFO];
  const seen = new Set(vectors.map((v) => v.type));
  for (const t of types) assert.ok(seen.has(t), "no vector for type 0x" + t.toString(16));
  for (const v of vectors) assert.strictEqual(v.dir, v.type >= 0xE0 ? "d2h" : "h2d", v.name);
});

test("every reply decodes to the C++ value", () => {
  const decoders = { [C.T_STATUS]: C.decodeStatus, [C.T_OK]: C.decodeOk, [C.T_ERROR]: C.decodeError, [C.T_DEVINFO]: C.decodeDeviceInfo };
  for (const v of vectors.filter((x) => x.dir === "d2h")) assert.deepStrictEqual(decoders[v.type](v.payload), v.value, v.name);
});

test("every request is what the console sends for the C++ value", () => {
  const encoders = {
    [C.T_CONFIG_POS]: (j) => C.encAxisI32s(j.axis, j.min, j.max, j.fallbackP),
    [C.T_SET_LIMITS]: (j) => C.encAxisI32s(j.axis, j.min, j.max),
    [C.T_MOVE]: (j) => C.encMove(j.axis, j.target, j.velocity, j.accel, j.decel),
    [C.T_SPEED]: (j) => C.encSpeed(j.axis, j.qpps),
    [C.T_DUTY]: (j) => C.encDuty(j.axis, j.duty),
    [C.T_SET_STREAM]: (j) => C.streamPayload(j.enable, j.periodMs),
  };
  for (const v of vectors.filter((x) => x.dir === "h2d")) {
    const encode = encoders[v.type];
    if (!encode) { assert.strictEqual(v.payload.length, 0, v.name + ": a request without a payload"); continue; }
    assert.deepStrictEqual(Array.from(encode(v.value)), Array.from(v.payload), v.name);
  }
});

test("a STATUS shorter than 25 bytes is ignored", () => {
  const st = vectors.find((v) => v.name === "status").payload;
  for (let n = 0; n < st.length; n++) assert.strictEqual(C.decodeStatus(st.subarray(0, n)), null, n + " bytes");
});

console.log(passed + " passed");
