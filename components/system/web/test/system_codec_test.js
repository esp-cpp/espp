#!/usr/bin/env node
// The system console's codec (the block of system_console.html between
// `// --- begin system codec` and `// --- end system codec ---`) against the
// C++ codecs' golden vectors: components/system/test/system_vectors.txt
// (espp.system, system_protocol.hpp) and components/monitor/test/
// monitor_vectors.txt (espp.monitor, monitor_protocol.hpp). The C++ host tests
// write those files and check they still match the C++ codecs; here every
// device -> host payload must decode to the C++ value and every host -> device
// value encode to the C++ payload.
//
//   node components/system/web/test/system_codec_test.js
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");

const root = path.resolve(__dirname, "..", "..", "..", "..");
const html = fs.readFileSync(path.join(__dirname, "..", "system_console.html"), "utf8");
const begin = html.indexOf("    // --- begin system codec");
const end = html.indexOf("    // --- end system codec ---");
assert.ok(begin > 0 && end > begin, "codec block markers not found in system_console.html");
const block = html.slice(begin, end);
assert.ok(!/\b(document|window|els|navigator|location)\b/.test(block.replace(/\/\/.*$/gm, "")),
          "the codec block must not touch the DOM / page state");
const C = new Function(block + `
  return { SYS, MON, TAG, STREAM_HEAP, STREAM_TASKS, CAP_REBOOT, CAP_BOOTLOADER,
           encodeDelay, encodeSetStream, parseInfo, parseHeap, parseTasks, parseErrorReply };`)();

let passed = 0;
function test(name, fn) {
  try { fn(); passed++; console.log("ok   " + name); }
  catch (e) { console.log("FAIL " + name + "\n     " + (e && e.stack ? e.stack : e)); process.exitCode = 1; }
}
const eq = (a, b, msg) => assert.deepStrictEqual(Array.from(a), Array.from(b), msg);

function readVectors(rel) {
  return fs.readFileSync(path.join(root, rel), "utf8").split("\n").filter((l) => l && !l.startsWith("#")).map((line) => {
    const f = line.split("\t");
    assert.strictEqual(f.length, 5, rel + ": malformed vector line: " + line);
    return { name: f[0], dir: f[1], type: Number.parseInt(f[2], 16),
             payload: Uint8Array.from(f[3].match(/../g) || [], (b) => Number.parseInt(b, 16)), value: JSON.parse(f[4]) };
  });
}
const system = readVectors("components/system/test/system_vectors.txt");
const monitor = readVectors("components/monitor/test/monitor_vectors.txt");

// INFO as a plain object, for comparison with the JSON
const infoValue = (info) => ({ rec: Object.fromEntries([...info.rec].map(([k, v]) => [String(k), v])), unknown: info.unknown });

function checkVectors(vectors, types, decoders, encoders) {
  const seen = new Set(vectors.map((v) => v.type));
  for (const t of Object.values(types)) assert.ok(seen.has(t), "no vector for type 0x" + t.toString(16));
  for (const v of vectors) {
    assert.strictEqual(v.dir, v.type & 0x80 ? "d2h" : "h2d", v.name + ": direction");
    if (v.dir === "d2h") {
      if (v.type === types.OK) { assert.deepStrictEqual({ requestType: v.payload[0] }, v.value, v.name); continue; }
      if (v.type === types.ERROR) {
        const e = C.parseErrorReply(v.payload);
        assert.deepStrictEqual({ requestType: v.payload[0], code: e.code, message: e.message }, v.value, v.name);
        continue;
      }
      const decode = decoders[v.type];
      assert.ok(decode, v.name + ": no decoder");
      assert.deepStrictEqual(decode(v.payload), v.value, v.name);
    } else {
      const encode = encoders[v.type];
      if (!encode) { assert.strictEqual(v.payload.length, 0, v.name + ": a request without a payload"); continue; }
      eq(encode(v.value), v.payload, v.name);
    }
  }
}

test("espp.system: every vector decodes / encodes like the C++ codec", () => {
  checkVectors(system, C.SYS,
               { [C.SYS.INFO]: (p) => infoValue(C.parseInfo(p)) },
               { [C.SYS.REBOOT]: (j) => C.encodeDelay(j.delayMs), [C.SYS.REBOOT_TO_BOOTLOADER]: (j) => C.encodeDelay(j.delayMs) });
});

test("espp.monitor: every vector decodes / encodes like the C++ codec", () => {
  checkVectors(monitor, C.MON,
               { [C.MON.HEAP]: C.parseHeap, [C.MON.TASKS]: C.parseTasks },
               { [C.MON.SET_STREAM]: (j) => C.encodeSetStream(j.enable, j.periodMs, j.what) });
});

test("a truncated INFO record, HEAP or TASKS payload is an error", () => {
  const info = system.find((v) => v.name === "info, every tag").payload;
  assert.throws(() => C.parseInfo(info.subarray(0, 1)), /truncated INFO record header/);
  assert.throws(() => C.parseInfo(info.subarray(0, 5)), /truncated INFO record/);
  for (const v of monitor.filter((x) => x.type === C.MON.HEAP || x.type === C.MON.TASKS)) {
    for (let n = 0; n < v.payload.length; n++)
      assert.throws(() => (v.type === C.MON.HEAP ? C.parseHeap : C.parseTasks)(v.payload.subarray(0, n)), Error,
                    v.name + ": a " + n + "-byte prefix was accepted");
  }
});

test("constants mirror system_protocol.hpp / monitor_protocol.hpp", () => {
  assert.deepStrictEqual([C.CAP_REBOOT, C.CAP_BOOTLOADER, C.STREAM_HEAP, C.STREAM_TASKS], [1, 2, 1, 2]);
  assert.strictEqual(C.TAG.CHIP_MODEL, 1);
  assert.strictEqual(C.TAG.CAPABILITIES, 22);
});

console.log(passed + " passed");
