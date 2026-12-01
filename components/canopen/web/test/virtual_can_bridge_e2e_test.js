#!/usr/bin/env node
// End to end against the virtual CAN bridge: the bridge firmware's protocol
// side and the simulated DS402 node, compiled to WebAssembly
// (can_bridge_example/virtual/build_wasm.sh), driven through the web apps' own
// code -- the shared stream frame, CAN bridge and virtual device blocks, and
// the DS402 panel's sdoUpload / sdoDownload -- over the same byte stream the
// apps use with hardware. It covers the CAN bridge console's and the DS402
// panel's bench retest without a bench:
//
//   - discovery, SET_CONFIG / START / STOP / GET_STATUS, the error replies
//     (reconfiguring a running bus, CAN_TX on a stopped or listen-only bus);
//   - standard, extended and RTR CAN_TX, the counters, CAN_RX (boot-up,
//     heartbeat) and NMT;
//   - every recorded SDO conversation (sdo_vectors.txt, recorded against the
//     node directly), replayed live: the same requests, responses and results
//     through the bridge (expedited / segmented uploads and downloads, a
//     string written and read back, aborts);
//   - the stored EDS (0x1021) with progress, and cancelling it mid-transfer;
//   - an unplugged node: the SDO timeout; plugged back in, it boots and answers.
//
// Needs the built module: components/canopen/web/virtual_can_bridge.js (or
// $VIRTUAL_CAN_BRIDGE_JS). Without it the test is skipped, unless
// REQUIRE_VIRTUAL_DEVICES=1 (CI builds it first).
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");

const root = path.resolve(__dirname, "..", "..", "..", "..");
const moduleJs = process.env.VIRTUAL_CAN_BRIDGE_JS || path.join(__dirname, "..", "virtual_can_bridge.js");
if (!fs.existsSync(moduleJs)) {
  const msg = "virtual CAN bridge not built (" + path.relative(root, moduleJs) +
              "): run components/canopen/can_bridge_example/virtual/build_wasm.sh";
  if (process.env.REQUIRE_VIRTUAL_DEVICES === "1") { console.log("FAIL " + msg); process.exit(1); }
  console.log("skip " + msg);
  process.exit(0);
}
globalThis.VirtualCanBridgeModule = require(moduleJs);

const shared = (f) => fs.readFileSync(path.join(root, "components/dispatcher/web/shared", f), "utf8");
const P = new Function(shared("stream_frame.js") + shared("can_bridge.js") + shared("module_discovery.js") +
                       shared("virtual_device.js") + `
  return { encodeFrame, StreamParser, encodeCanFrame, decodeCanFrame, encodeConfig, decodeStatus, decodeError,
           parseDiscovery, VirtualDeviceTransport, T_CAN_TX, T_SET_CONFIG, T_START, T_STOP, T_GET_STATUS,
           T_CAN_RX, T_OK, T_ERROR, T_STATUS };`)();

// ---- the DS402 panel's SDO client, as in sdo_codec_test.js -------------------
const html = fs.readFileSync(path.join(__dirname, "..", "ds402_panel.html"), "utf8");
function grab(start, close = "\n    }\n") {
  const i = html.indexOf(start);
  assert.ok(i >= 0, "no " + start.trim() + " in ds402_panel.html");
  return html.slice(i, html.indexOf(close, i) + close.length);
}
const sdoBlock = html.slice(html.indexOf("    // --- begin sdo codec"), html.indexOf("    // --- end sdo codec ---"));
const panelCode = sdoBlock + grab("    const SDO_ABORT = {", "\n    };\n") + grab("    function sdoAbortError(") +
                  grab("    async function sendSdoAbort(") + grab("    async function sdoUpload(") +
                  grab("    async function sdoDownload(");
const SDO_TIMEOUT_MS = Number(/const SDO_TIMEOUT_MS = (\d+);/.exec(html)[1]);
const NODE = 7; // the recorded conversations' node id

const CAN_MODULE = 5;
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const bytes = (a) => Array.from(a);
const fromHex = (h) => Uint8Array.from(h.match(/../g) || [], (b) => Number.parseInt(b, 16));

// A host on the virtual device's byte stream: requests, replies and CAN_RX.
class Link {
  async open() {
    this.t = new P.VirtualDeviceTransport({ script: "virtual_can_bridge.js", factory: "VirtualCanBridgeModule",
                                           prefix: "vcb", name: "Virtual CAN bridge", args: [NODE], tickMs: 5 });
    await this.t.open();
    this.parser = new P.StreamParser();
    this.frames = [];   // every frame received, in order
    this.waiters = [];  // { pred, resolve }
    this.t.readLoop((chunk) => {
      for (const f of this.parser.feed(chunk).frames) {
        this.frames.push(f);
        this.waiters = this.waiters.filter((w) => !(w.pred(f) && (w.resolve(f), true)));
      }
    });
  }
  close() { return this.t.close(); }
  wait(pred, ms, what) {
    const seen = this.frames.find(pred);
    if (seen) { this.frames.splice(this.frames.indexOf(seen), 1); return Promise.resolve(seen); }
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => { this.waiters = this.waiters.filter((x) => x !== w); reject(new Error("timeout: " + what)); }, ms);
      const w = { pred, resolve: (f) => { clearTimeout(timer); this.frames.splice(this.frames.indexOf(f), 1); resolve(f); } };
      this.waiters.push(w);
    });
  }
  async request(type, payload) {
    this.frames = this.frames.filter((f) => f.module !== CAN_MODULE || f.type === P.T_CAN_RX);
    await this.t.send(P.encodeFrame(CAN_MODULE, type, payload));
    const first = await this.wait((f) => f.module === CAN_MODULE && f.type !== P.T_CAN_RX, 500, "reply to 0x" + type.toString(16));
    return first;
  }
  async status() {
    const f = await this.request(P.T_GET_STATUS);
    assert.strictEqual(f.type, P.T_STATUS);
    return P.decodeStatus(f.payload);
  }
  async canTx(cf) { return this.request(P.T_CAN_TX, P.encodeCanFrame(cf)); }
  canRx(pred, ms, what) {
    return this.wait((f) => f.module === CAN_MODULE && f.type === P.T_CAN_RX && pred(P.decodeCanFrame(f.payload)), ms, what)
      .then((f) => P.decodeCanFrame(f.payload));
  }
  clearCanRx() { this.frames = this.frames.filter((f) => f.type !== P.T_CAN_RX); }
}

// The panel's sdoUpload / sdoDownload over the link: sdoSendAndWait sends the
// request as CAN_TX to 0x600 + node and waits for the 8-byte response on
// 0x580 + node, like the panel's.
function panelSdo(link, log) {
  const env = {
    hex: (n, w) => "0x" + (n >>> 0).toString(16).padStart(w || 0, "0"),
    validateAddress: () => {}, withSdo: (fn) => fn(NODE), transport: link.t, SDO_MAX_TRANSFER: 64 * 1024,
    sdoTxId: (n) => 0x600 + n,
    sendCanRaw: async (f) => { log.push({ dir: "c2s", data: bytes(f.data) }); await link.canTx(f); },
    sdoSendAndWait: async (req, node) => {
      log.push({ dir: "c2s", data: bytes(req) });
      const response = link.canRx((cf) => cf.id === 0x580 + node && cf.data.length === 8, SDO_TIMEOUT_MS,
                                  "SDO timeout (no response from node " + node + ")");
      const ok = await link.canTx({ id: 0x600 + node, ext: false, rtr: false, dlc: 8, data: req });
      assert.strictEqual(ok.type, P.T_OK, "CAN_TX not acknowledged");
      const cf = await response;
      log.push({ dir: "s2c", data: bytes(cf.data) });
      return Uint8Array.from(cf.data);
    },
  };
  const names = Object.keys(env);
  return new Function(...names, panelCode + "\n return { sdoUpload, sdoDownload };")(...names.map((k) => env[k]));
}

let passed = 0;
async function test(name, fn) {
  try { await fn(); passed++; console.log("ok   " + name); }
  catch (e) { console.log("FAIL " + name + "\n     " + (e && e.stack ? e.stack : e)); process.exitCode = 1; }
}

(async () => {
  const link = new Link();
  await link.open();

  await test("discovery lists the CAN bridge module", async () => {
    await link.t.send(P.encodeFrame(0xFF, 0x00, new Uint8Array(0)));
    const f = await link.wait((x) => x.module === 0xFF && x.reply, 500, "discovery reply");
    const info = P.parseDiscovery(f.payload);
    assert.strictEqual(info.device, "Virtual CAN bridge");
    const m = info.modules.find((x) => x.id === CAN_MODULE);
    assert.ok(m, "no module " + CAN_MODULE);
    assert.strictEqual(m.protocol, "espp.can-bridge");
    assert.strictEqual(m.app, "can_bridge_console.html");
  });

  await test("bus configuration, start / stop and the error replies", async () => {
    let st = await link.status();
    assert.strictEqual(st.running, 0);
    let f = await link.request(P.T_SET_CONFIG, P.encodeConfig(250000, 1)); // listen-only
    assert.strictEqual(f.type, P.T_OK);
    st = P.decodeStatus((await link.wait((x) => x.type === P.T_STATUS, 500, "status after SET_CONFIG")).payload);
    assert.deepStrictEqual([st.baud, st.mode], [250000, 1]);
    f = await link.request(P.T_START);
    assert.strictEqual(f.type, P.T_OK);
    f = await link.canTx({ id: 0x123, ext: false, rtr: false, dlc: 1, data: Uint8Array.of(1) });
    assert.strictEqual(f.type, P.T_ERROR, "listen-only CAN_TX");
    f = await link.request(P.T_SET_CONFIG, P.encodeConfig(500000, 0));
    assert.strictEqual(f.type, P.T_ERROR, "SET_CONFIG while running");
    assert.match(P.decodeError(f.payload).message, /stop the bus before reconfiguring/);
    f = await link.request(P.T_STOP);
    assert.strictEqual(f.type, P.T_OK);
    f = await link.canTx({ id: 0x123, ext: false, rtr: false, dlc: 1, data: Uint8Array.of(1) });
    assert.strictEqual(f.type, P.T_ERROR, "CAN_TX on a stopped bus");
    assert.match(P.decodeError(f.payload).message, /bus not started/);
    assert.strictEqual((await link.request(P.T_SET_CONFIG, P.encodeConfig(500000, 0))).type, P.T_OK);
    link.clearCanRx();
    assert.strictEqual((await link.request(P.T_START)).type, P.T_OK);
    st = await link.status();
    assert.deepStrictEqual([st.baud, st.mode, st.running], [500000, 0, 1]);
  });

  await test("the node boots, then sends its heartbeat; NMT start makes it operational", async () => {
    const boot = await link.canRx((cf) => cf.id === 0x700 + NODE, 500, "boot-up");
    assert.deepStrictEqual(bytes(boot.data), [0x00]);
    const hb = await link.canRx((cf) => cf.id === 0x700 + NODE, 1500, "heartbeat");
    assert.deepStrictEqual(bytes(hb.data), [0x7F]); // pre-operational
    await link.canTx({ id: 0x000, ext: false, rtr: false, dlc: 2, data: Uint8Array.of(0x01, NODE) });
    link.clearCanRx();
    const op = await link.canRx((cf) => cf.id === 0x700 + NODE, 1500, "heartbeat after NMT start");
    assert.deepStrictEqual(bytes(op.data), [0x05]); // operational
  });

  await test("standard, extended and RTR frames are sent and counted", async () => {
    const before = await link.status();
    for (const cf of [{ id: 0x123, ext: false, rtr: false, dlc: 3, data: Uint8Array.of(1, 2, 3) },
                      { id: 0x18FF0001, ext: true, rtr: false, dlc: 8, data: Uint8Array.of(1, 2, 3, 4, 5, 6, 7, 8) },
                      { id: 0x124, ext: false, rtr: true, dlc: 2, data: new Uint8Array(0) },
                      { id: 0x125, ext: false, rtr: false, dlc: 0, data: new Uint8Array(0) }])
      assert.strictEqual((await link.canTx(cf)).type, P.T_OK, "CAN_TX id 0x" + cf.id.toString(16));
    let after = await link.status();
    assert.strictEqual(after.tx - before.tx, 4);
    // the bridge's own frames are not received back; the node's heartbeat is
    link.clearCanRx();
    await link.canRx((cf) => cf.id === 0x700 + NODE, 1500, "heartbeat");
    after = await link.status();
    assert.ok(after.rx > before.rx, "CAN_RX counted");
  });

  // the recorded conversations, live, in order (they build on each other:
  // a string is written, then read back)
  const conversations = [];
  for (const line of fs.readFileSync(path.join(root, "components/canopen/can_bridge_example/test/sdo_vectors.txt"), "utf8").split("\n")) {
    if (!line || line.startsWith("#")) continue;
    const [name, kind, hex, json] = line.split("\t");
    let c = conversations[conversations.length - 1];
    if (kind === "call") { conversations.push({ name, call: JSON.parse(json), steps: [], result: null }); continue; }
    if (kind === "result") c.result = JSON.parse(json);
    else c.steps.push({ dir: kind, data: bytes(fromHex(hex)) });
  }
  await test("every recorded SDO conversation, live through the bridge: same frames, same result", async () => {
    assert.ok(conversations.length >= 15, conversations.length + " conversations");
    for (const c of conversations) {
      const log = [];
      const api = panelSdo(link, log);
      let value, error = null;
      try {
        value = c.call.fn === "upload"
          ? await api.sdoUpload(c.call.index, c.call.sub, NODE, c.call.maxBytes ? { maxBytes: c.call.maxBytes } : undefined)
          : await api.sdoDownload(c.call.index, c.call.sub, Uint8Array.from(c.call.data), NODE);
      } catch (e) { error = e; }
      assert.deepStrictEqual(log, c.steps, c.name + ": frames");
      if (c.result.abort != null) {
        assert.ok(error && error.message.includes("0x" + c.result.abort.toString(16).padStart(8, "0")),
                  c.name + ": " + (error && error.message));
      } else if (c.result.declined != null) {
        assert.ok(error && /declined: declared size/.test(error.message), c.name + ": " + (error && error.message));
      } else {
        assert.strictEqual(error, null, c.name + ": " + (error && error.message));
        if (c.call.fn === "upload") assert.deepStrictEqual(bytes(value), c.result.data, c.name);
      }
    }
  });

  await test("the stored EDS (0x1021): read with progress, and cancelled mid-transfer", async () => {
    const api = panelSdo(link, []);
    const progress = [];
    const eds = await api.sdoUpload(0x1021, 0, NODE, { maxBytes: 1024 * 1024, progress: (n, total) => progress.push([n, total]) });
    const text = new TextDecoder().decode(eds);
    assert.match(text, /\[FileInfo\]/);
    assert.match(text, /\[1021\]/);
    assert.ok(eds.length > 4000, eds.length + " bytes");
    assert.ok(progress.length >= 1 && progress.every(([n, total]) => n <= total && total === eds.length),
              JSON.stringify(progress.slice(0, 3)));
    let segments = 0;
    const log = [];
    const cancelling = panelSdo(link, log);
    await assert.rejects(cancelling.sdoUpload(0x1021, 0, NODE, { maxBytes: 1024 * 1024, cancelled: () => ++segments > 5 }),
                         /SDO upload cancelled/);
    const abort = log[log.length - 1].data;
    assert.strictEqual(abort[0], 0x80, "the transfer is aborted on the bus");
    assert.deepStrictEqual(abort.slice(4), [0x00, 0x00, 0x00, 0x08]); // 0x08000000 general error
    // the node is free again
    const v = await api.sdoUpload(0x1000, 0, NODE);
    assert.deepStrictEqual(bytes(v), [0x92, 0x01, 0x02, 0x00]);
  });

  await test("an unplugged node times out; plugged back in, it boots and answers", async () => {
    const api = panelSdo(link, []);
    link.t.call("set_node_connected", 0);
    const t0 = Date.now();
    await assert.rejects(api.sdoUpload(0x1000, 0, NODE), /SDO timeout \(no response from node 7\)/);
    assert.ok(Date.now() - t0 >= SDO_TIMEOUT_MS - 50);
    link.clearCanRx();
    link.t.call("set_node_connected", 1);
    const boot = await link.canRx((cf) => cf.id === 0x700 + NODE, 500, "boot-up after re-plug");
    assert.deepStrictEqual(bytes(boot.data), [0x00]);
    const v = await api.sdoUpload(0x1000, 0, NODE);
    assert.deepStrictEqual(bytes(v), [0x92, 0x01, 0x02, 0x00]);
  });

  await link.close();
  console.log(passed + " passed");
})();
