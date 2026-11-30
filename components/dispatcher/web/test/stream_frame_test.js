#!/usr/bin/env node
// The stream_frame codec every web app embeds (components/dispatcher/web/shared/
// stream_frame.js) against the C++ codec: encodeFrame must produce, and
// StreamParser accept, exactly the frames in
// components/stream_frame/test/stream_frame_vectors.txt, which the C++ host
// test checks against stream_frame.hpp. Plus the parser behaviours the C++
// tests document: chunking, resync past garbage / corrupt frames / oversized
// lengths, and the non-frame text a console+protocol stream carries.
//
//   node components/dispatcher/web/test/stream_frame_test.js
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");

const root = path.resolve(__dirname, "..", "..", "..", "..");
const code = fs.readFileSync(path.join(__dirname, "..", "shared", "stream_frame.js"), "utf8");
const SF = new Function(code + `
  return { MAGIC0, MAGIC1, HEADER_SIZE, CRC_SIZE, CORRELATION_SIZE, MAX_PAYLOAD, FLAGS_VERSION,
           FLAGS_REQUEST, FLAGS_REPLY_BIT, FLAG_CORRELATION, crc32, encodeFrame, StreamParser };`)();

let passed = 0;
function test(name, fn) {
  try { fn(); passed++; console.log("ok   " + name); }
  catch (e) { console.log("FAIL " + name + "\n     " + (e && e.stack ? e.stack : e)); process.exitCode = 1; }
}
const fromHex = (h) => Uint8Array.from(h.match(/../g) || [], (b) => Number.parseInt(b, 16));
const concat = (...parts) => {
  const out = new Uint8Array(parts.reduce((n, p) => n + p.length, 0));
  let o = 0;
  for (const p of parts) { out.set(p, o); o += p.length; }
  return out;
};

// ---- the C++ vectors ----------------------------------------------------------
const vectorsPath = path.join(root, "components", "stream_frame", "test", "stream_frame_vectors.txt");
const vectors = fs.readFileSync(vectorsPath, "utf8").split("\n").filter((l) => l && !l.startsWith("#")).map((line) => {
  const f = line.split("\t");
  assert.strictEqual(f.length, 7, "malformed vector line: " + line);
  return { name: f[0], module: Number.parseInt(f[1], 16), type: Number.parseInt(f[2], 16), reply: f[3] === "1",
           correlation: f[4] === "-" ? null : Number.parseInt(f[4], 16), payload: fromHex(f[5]), frame: fromHex(f[6]) };
});

test("the vectors cover requests, replies, correlation ids and the maximum payload", () => {
  assert.ok(vectors.length >= 9, "only " + vectors.length + " vectors");
  assert.ok(vectors.some((v) => v.reply) && vectors.some((v) => !v.reply));
  assert.ok(vectors.some((v) => v.correlation != null) && vectors.some((v) => v.correlation == null));
  assert.ok(vectors.some((v) => v.payload.length === SF.MAX_PAYLOAD));
});

test("the constants match stream_frame.hpp", () => {
  assert.deepStrictEqual([SF.MAGIC0, SF.MAGIC1, SF.HEADER_SIZE, SF.CRC_SIZE, SF.CORRELATION_SIZE, SF.MAX_PAYLOAD],
                         [0x54, 0x4F, 9, 4, 2, 4096]);
  assert.strictEqual(SF.FLAGS_REQUEST, 0x10);
  assert.strictEqual(SF.FLAGS_REPLY_BIT, 0x01);
  assert.strictEqual(SF.FLAG_CORRELATION, 0x02);
});

test("crc32 is zlib's and chains like the C++ crc32(data, crc)", () => {
  const data = new TextEncoder().encode("123456789");
  assert.strictEqual(SF.crc32(data), 0xCBF43926);
  assert.strictEqual(SF.crc32(data.subarray(4), SF.crc32(data.subarray(0, 4))), 0xCBF43926);
  assert.strictEqual(SF.crc32(new Uint8Array(0)), 0);
});

test("encodeFrame produces each C++ vector byte for byte", () => {
  for (const v of vectors) {
    const frame = SF.encodeFrame(v.module, v.type, v.payload, { reply: v.reply, correlation: v.correlation });
    assert.deepStrictEqual(frame, v.frame, v.name);
  }
});

test("StreamParser decodes each C++ vector to its fields", () => {
  for (const v of vectors) {
    const { frames, text } = new SF.StreamParser().feed(v.frame);
    assert.strictEqual(frames.length, 1, v.name);
    const f = frames[0];
    assert.deepStrictEqual([f.module, f.type, f.reply, f.correlation], [v.module, v.type, v.reply, v.correlation], v.name);
    assert.strictEqual(f.flags, v.frame[2], v.name);
    assert.deepStrictEqual(f.payload, v.payload, v.name);
    assert.strictEqual(text.length, 0, v.name);
  }
});

test("every vector, back to back, one byte at a time", () => {
  const stream = concat(...vectors.map((v) => v.frame));
  const parser = new SF.StreamParser();
  const frames = [];
  for (let i = 0; i < stream.length; i++) frames.push(...parser.feed(stream.subarray(i, i + 1)).frames);
  assert.deepStrictEqual(frames.map((f) => f.type), vectors.map((v) => v.type));
  assert.strictEqual(parser.buf.length, 0);
});

// ---- parser behaviour -------------------------------------------------------------
const a = SF.encodeFrame(1, 0x10, Uint8Array.of(1, 2, 3));
const b = SF.encodeFrame(2, 0x20, new Uint8Array(0), { reply: true, correlation: 7 });

test("garbage and console text around frames come back as text, in order", () => {
  const hello = new TextEncoder().encode("boot log\n"), bye = new TextEncoder().encode("> ");
  const { frames, text } = new SF.StreamParser().feed(concat(hello, a, bye, b));
  assert.deepStrictEqual(frames.map((f) => f.module), [1, 2]);
  assert.strictEqual(new TextDecoder().decode(text), "boot log\n> ");
});

test("a corrupted frame is skipped and the next intact one is found", () => {
  const bad = a.slice();
  bad[bad.length - 1] ^= 0xFF; // CRC
  const { frames } = new SF.StreamParser().feed(concat(bad, b));
  assert.deepStrictEqual(frames.map((f) => f.module), [2]);
});

test("a length over MAX_PAYLOAD is resynced past, not waited for", () => {
  const huge = Uint8Array.of(SF.MAGIC0, SF.MAGIC1, SF.FLAGS_REQUEST, 1, 1, 0x01, 0x10, 0x00, 0x00); // len 4097
  const { frames } = new SF.StreamParser().feed(concat(huge, b));
  assert.deepStrictEqual(frames.map((f) => f.module), [2]);
});

test("a split frame waits for the rest; a split magic too", () => {
  const p = new SF.StreamParser();
  assert.strictEqual(p.feed(a.subarray(0, 1)).frames.length, 0); // just 'T'
  assert.strictEqual(p.feed(a.subarray(1, 6)).frames.length, 0);
  const { frames } = p.feed(a.subarray(6));
  assert.strictEqual(frames.length, 1);
  assert.deepStrictEqual(frames[0].payload, Uint8Array.of(1, 2, 3));
});

test("flushStale hands back console text that only looked like a frame start", () => {
  const p = new SF.StreamParser();
  assert.strictEqual(p.feed(new TextEncoder().encode("TO")).frames.length, 0); // 'T' 'O' = the magic
  assert.strictEqual(p.flushStale(60 * 1000), null); // too recent
  p.lastActivity -= 1000;
  assert.strictEqual(new TextDecoder().decode(p.flushStale(500)), "TO");
  assert.strictEqual(p.buf.length, 0);
});

test("encodeFrame refuses a payload over MAX_PAYLOAD and accepts the maximum", () => {
  assert.throws(() => SF.encodeFrame(1, 1, new Uint8Array(SF.MAX_PAYLOAD + 1)), /exceeds 4096/);
  assert.strictEqual(SF.encodeFrame(1, 1, new Uint8Array(SF.MAX_PAYLOAD)).length,
                     SF.HEADER_SIZE + SF.MAX_PAYLOAD + SF.CRC_SIZE);
});

test("reset drops a partial frame", () => {
  const p = new SF.StreamParser();
  p.feed(a.subarray(0, 5));
  p.reset();
  assert.deepStrictEqual(p.feed(b).frames.map((f) => f.module), [2]);
});

console.log(passed + " passed");
