#!/usr/bin/env node
// The OTA console's codec (the block of ota_console.html between
// `// --- begin ota codec` and `// --- end ota codec ---`) against the C++
// codec's golden vectors, components/ota/test/ota_vectors.txt, which the OTA
// protocol host test writes from detail/ota_stream_protocol.hpp and checks
// still match it: every reply payload must decode to the C++ value, every
// request value encode to the C++ payload.
//
//   node components/ota/web/test/ota_codec_test.js
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");

const root = path.resolve(__dirname, "..", "..", "..", "..");
const html = fs.readFileSync(path.join(__dirname, "..", "ota_console.html"), "utf8");
const begin = html.indexOf("    // --- begin ota codec");
const end = html.indexOf("    // --- end ota codec ---");
assert.ok(begin > 0 && end > begin, "codec block markers not found in ota_console.html");
const block = html.slice(begin, end);
assert.ok(!/\b(document|window|els|navigator|location)\b/.test(block.replace(/\/\/.*$/gm, "")),
          "the codec block must not touch the DOM / page state");
const C = new Function(block + `
  return { TYPE, STATUS_PENDING_VERIFY, STATUS_ROLLBACK_SUPPORTED, u32Payload, parseU32, parseError, parseProgress, parseStatus };`)();

let passed = 0;
function test(name, fn) {
  try { fn(); passed++; console.log("ok   " + name); }
  catch (e) { console.log("FAIL " + name + "\n     " + (e && e.stack ? e.stack : e)); process.exitCode = 1; }
}
const fromHex = (h) => Uint8Array.from(h.match(/../g) || [], (b) => Number.parseInt(b, 16));
const vectors = fs.readFileSync(path.join(root, "components/ota/test/ota_vectors.txt"), "utf8").split("\n")
  .filter((l) => l && !l.startsWith("#")).map((line) => {
    const f = line.split("\t");
    assert.strictEqual(f.length, 5, "malformed vector line: " + line);
    return { name: f[0], dir: f[1], type: Number.parseInt(f[2], 16), payload: fromHex(f[3]), value: JSON.parse(f[4]) };
  });
const REPLIES = new Set([C.TYPE.OK, C.TYPE.ERROR, C.TYPE.PROGRESS, C.TYPE.STATUS]);

test("the vectors cover every message type, in its direction", () => {
  const seen = new Set(vectors.map((v) => v.type));
  for (const t of Object.values(C.TYPE)) assert.ok(seen.has(t), "no vector for type 0x" + t.toString(16));
  for (const v of vectors) assert.strictEqual(v.dir, REPLIES.has(v.type) ? "d2h" : "h2d", v.name);
});

test("every reply decodes to the C++ value", () => {
  for (const v of vectors.filter((x) => x.dir === "d2h")) {
    switch (v.type) {
      case C.TYPE.OK: assert.strictEqual(C.parseU32(v.payload), v.value, v.name); break;
      case C.TYPE.ERROR: assert.deepStrictEqual(C.parseError(v.payload), v.value, v.name); break;
      case C.TYPE.PROGRESS: assert.deepStrictEqual(C.parseProgress(v.payload), v.value, v.name); break;
      case C.TYPE.STATUS: {
        const st = C.parseStatus(v.payload);
        assert.deepStrictEqual({ flags: st.flags, version: st.version, project: st.project }, v.value, v.name);
        assert.strictEqual(st.pendingVerify, (st.flags & C.STATUS_PENDING_VERIFY) !== 0, v.name);
        assert.strictEqual(st.rollbackSupported, (st.flags & C.STATUS_ROLLBACK_SUPPORTED) !== 0, v.name);
        break;
      }
      default: assert.fail(v.name + ": unexpected reply type");
    }
  }
});

test("every request is what the console sends for the C++ value", () => {
  for (const v of vectors.filter((x) => x.dir === "h2d")) {
    if (v.type === C.TYPE.BEGIN) assert.deepStrictEqual(Array.from(C.u32Payload(v.value.imageSize)), Array.from(v.payload), v.name);
    else if (v.type === C.TYPE.DATA) assert.deepStrictEqual(Array.from(fromHex(v.value.data)), Array.from(v.payload), v.name); // raw image bytes
    else assert.strictEqual(v.payload.length, 0, v.name + ": a request without a payload");
  }
});

test("payloads of the wrong size are rejected, like the C++ parsers", () => {
  assert.strictEqual(C.parseU32(Uint8Array.of(1, 2, 3)), null);
  assert.strictEqual(C.parseU32(Uint8Array.of(1, 2, 3, 4, 5)), null);
  assert.strictEqual(C.parseError(Uint8Array.of(1, 2, 3)), null);
  assert.strictEqual(C.parseProgress(new Uint8Array(7)), null);
  assert.strictEqual(C.parseProgress(new Uint8Array(9)), null);
  assert.strictEqual(C.parseStatus(new Uint8Array(0)), null);
});

console.log(passed + " passed");
