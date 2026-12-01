#!/usr/bin/env node
// The DS402 panel's SDO client against conversations with the C++ simulated
// DS402 node (the SDO server), recorded by sdo_vectors_host_test in
// components/canopen/can_bridge_example/test/sdo_vectors.txt:
//   - each request the codec block (`// --- begin sdo codec` ...) builds is
//     byte for byte the recorded one, and each recorded response parses to the
//     recorded value;
//   - the panel's sdoUpload / sdoDownload themselves, replayed against each
//     conversation, send exactly the recorded requests (aborts included) and
//     return the recorded result.
//
//   node components/canopen/web/test/sdo_codec_test.js
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");

const root = path.resolve(__dirname, "..", "..", "..", "..");
const html = fs.readFileSync(path.join(__dirname, "..", "ds402_panel.html"), "utf8");
const begin = html.indexOf("    // --- begin sdo codec");
const end = html.indexOf("    // --- end sdo codec ---");
assert.ok(begin > 0 && end > begin, "sdo codec block markers not found in ds402_panel.html");
const block = html.slice(begin, end);
assert.ok(!/\b(document|window|els|navigator|location)\b/.test(block.replace(/\/\/.*$/gm, "")),
          "the codec block must not touch the DOM / page state");
const C = new Function(block + `
  return { sdoUploadRequest, sdoUploadSegmentRequest, sdoExpeditedDownloadRequest, sdoDownloadInitiateRequest,
           sdoDownloadSegmentRequest, sdoAbortRequest, sdoIsAbort, sdoAbortCode, sdoParseUploadResponse,
           sdoParseUploadSegment, sdoCheckDownloadResponse, sdoCheckDownloadSegmentResponse };`)();

let passed = 0;
async function test(name, fn) {
  try { await fn(); passed++; console.log("ok   " + name); }
  catch (e) { console.log("FAIL " + name + "\n     " + (e && e.stack ? e.stack : e)); process.exitCode = 1; }
}
const fromHex = (h) => Uint8Array.from(h.match(/../g) || [], (b) => Number.parseInt(b, 16));
const bytes = (a) => Array.from(a);

// conversations: [{ name, call, steps: [{ dir, data, value }], result }]
const conversations = [];
for (const line of fs.readFileSync(path.join(root, "components/canopen/can_bridge_example/test/sdo_vectors.txt"), "utf8").split("\n")) {
  if (!line || line.startsWith("#")) continue;
  const f = line.split("\t");
  assert.strictEqual(f.length, 4, "malformed vector line: " + line);
  const [name, kind, hex, json] = f;
  let c = conversations[conversations.length - 1];
  if (kind === "call") { c = { name, call: JSON.parse(json), steps: [], result: null }; conversations.push(c); continue; }
  assert.ok(c && c.name === name, "vector line outside its conversation: " + line);
  if (kind === "result") c.result = JSON.parse(json);
  else c.steps.push({ dir: kind, data: fromHex(hex), value: JSON.parse(json) });
}

(async () => {
  await test("the conversations cover expedited and segmented uploads and downloads, and aborts", () => {
    assert.ok(conversations.length >= 15, conversations.length + " conversations");
    const kinds = new Set(conversations.flatMap((c) => c.steps.map((s) => s.value.request || s.value.response)));
    for (const k of ["upload", "uploadSegment", "expeditedDownload", "downloadInitiate", "downloadSegment", "abort", "download"])
      assert.ok(kinds.has(k), "no " + k + " step");
    for (const c of conversations) assert.ok(c.result, c.name + ": no result");
  });

  await test("every request the codec builds is the recorded one", () => {
    const build = {
      upload: (v) => C.sdoUploadRequest(v.index, v.sub),
      uploadSegment: (v) => C.sdoUploadSegmentRequest(v.toggle),
      expeditedDownload: (v) => C.sdoExpeditedDownloadRequest(v.index, v.sub, Uint8Array.from(v.data)),
      downloadInitiate: (v) => C.sdoDownloadInitiateRequest(v.index, v.sub, v.total),
      downloadSegment: (v) => C.sdoDownloadSegmentRequest(v.toggle, Uint8Array.from(v.data), v.last),
      abort: (v) => C.sdoAbortRequest(v.index, v.sub, v.code),
    };
    let n = 0;
    for (const c of conversations) for (const s of c.steps.filter((x) => x.dir === "c2s")) {
      assert.deepStrictEqual(bytes(build[s.value.request](s.value)), bytes(s.data), c.name + ": " + s.value.request);
      n++;
    }
    assert.ok(n >= 30, n + " requests");
  });

  await test("every recorded response parses to the recorded value", () => {
    for (const c of conversations) for (const s of c.steps.filter((x) => x.dir === "s2c")) {
      const v = s.value, d = s.data;
      const where = c.name + ": " + v.response;
      assert.strictEqual(C.sdoIsAbort(d), v.response === "abort", where);
      if (v.response === "abort") assert.strictEqual(C.sdoAbortCode(d), v.code, where);
      else if (v.response === "upload") {
        const r = C.sdoParseUploadResponse(d);
        assert.strictEqual(r.expedited, v.expedited, where);
        if (v.expedited) assert.deepStrictEqual(bytes(r.data), v.data, where); else assert.strictEqual(r.total, v.total, where);
      } else if (v.response === "uploadSegment") {
        const r = C.sdoParseUploadSegment(d, v.toggle);
        assert.deepStrictEqual({ data: bytes(r.data), last: r.last }, { data: v.data, last: v.last }, where);
        assert.throws(() => C.sdoParseUploadSegment(d, v.toggle ^ 1), /toggle mismatch/, where + " (wrong toggle)");
      } else if (v.response === "download") C.sdoCheckDownloadResponse(d, "download response");
      else if (v.response === "downloadSegment") {
        C.sdoCheckDownloadSegmentResponse(d, v.toggle);
        assert.throws(() => C.sdoCheckDownloadSegmentResponse(d, v.toggle ^ 1), /toggle mismatch/, where + " (wrong toggle)");
      } else assert.fail(where);
    }
  });

  await test("a response with the wrong command specifier is an error", () => {
    const z = new Uint8Array(8);
    assert.throws(() => C.sdoParseUploadResponse(Uint8Array.of(0x60, 0, 0, 0, 0, 0, 0, 0)), /unexpected SDO upload response 0x60/);
    assert.throws(() => C.sdoParseUploadSegment(Uint8Array.of(0x20, 0, 0, 0, 0, 0, 0, 0), 0), /unexpected SDO upload segment 0x20/);
    assert.throws(() => C.sdoCheckDownloadResponse(z, "download init response"), /unexpected SDO download init response 0x00/);
    assert.throws(() => C.sdoCheckDownloadSegmentResponse(Uint8Array.of(0x60, 0, 0, 0, 0, 0, 0, 0), 0),
                  /unexpected SDO download segment response 0x60/);
  });

  // ---- the panel's own transfers, replayed against each conversation ---------------
  function grab(start) {
    const i = html.indexOf(start);
    assert.ok(i >= 0, "no " + start.trim());
    return html.slice(i, html.indexOf("\n    }\n", i) + 7);
  }
  const abortTable = html.slice(html.indexOf("    const SDO_ABORT = {"), html.indexOf("    };\n", html.indexOf("    const SDO_ABORT = {")) + 7);
  const panelCode = block + abortTable + grab("    function sdoAbortError(") + grab("    async function sendSdoAbort(") +
                    grab("    async function sdoUpload(") + grab("    async function sdoDownload(");
  function replay(c) {
    const responses = c.steps.filter((s) => s.dir === "s2c");
    const sent = [];
    const env = {
      hex: (n, w) => "0x" + (n >>> 0).toString(16).padStart(w || 0, "0"),
      validateAddress: () => {}, withSdo: (fn) => fn(7), transport: {}, SDO_MAX_TRANSFER: 64 * 1024,
      sdoTxId: (n) => 0x600 + n,
      sendCanRaw: async (f) => { sent.push(Uint8Array.from(f.data)); },          // sendSdoAbort: no response
      sdoSendAndWait: async (req) => {
        sent.push(Uint8Array.from(req));
        const r = responses.shift();
        assert.ok(r, c.name + ": a request past the end of the conversation");
        return Uint8Array.from(r.data);
      },
    };
    const names = Object.keys(env);
    const api = new Function(...names, panelCode + "\n return { sdoUpload, sdoDownload };")(...names.map((k) => env[k]));
    return { api, sent, responses };
  }

  await test("the panel's sdoUpload / sdoDownload replay every conversation exactly", async () => {
    for (const c of conversations) {
      const { api, sent, responses } = replay(c);
      let value, error = null;
      try {
        value = c.call.fn === "upload"
          ? await api.sdoUpload(c.call.index, c.call.sub, 7, c.call.maxBytes ? { maxBytes: c.call.maxBytes } : undefined)
          : await api.sdoDownload(c.call.index, c.call.sub, Uint8Array.from(c.call.data), 7);
      } catch (e) { error = e; }
      assert.deepStrictEqual(sent.map(bytes), c.steps.filter((s) => s.dir === "c2s").map((s) => bytes(s.data)), c.name + ": requests");
      assert.strictEqual(responses.length, 0, c.name + ": responses left over");
      if (c.result.abort != null) {
        assert.ok(error, c.name + ": no error");
        assert.ok(error.message.includes("0x" + c.result.abort.toString(16).padStart(8, "0")), c.name + ": " + error.message);
      } else if (c.result.declined != null) {
        assert.ok(error && /declined: declared size/.test(error.message), c.name + ": " + (error && error.message));
      } else {
        assert.strictEqual(error, null, c.name + ": " + (error && error.message));
        if (c.call.fn === "upload") assert.deepStrictEqual(bytes(value), c.result.data, c.name);
        else assert.strictEqual(value, undefined, c.name);
      }
    }
  });

  console.log(passed + " passed");
})();
