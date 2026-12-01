#!/usr/bin/env node
// The CAN bridge console and the DS402 panel, the real pages in headless
// Chrome, against the virtual CAN bridge (the bridge firmware's protocol side
// and the simulated DS402 node compiled to WebAssembly, see
// can_bridge_example/virtual): their bench retest, clicked through as a user
// would.
//
//   CAN bridge console: connect; set baud and mode; start; the node's frames
//   in the monitor; standard, extended and RTR frames sent and counted; stop;
//   the error a frame sent on a listen-only bus gets.
//   DS402 panel: connect and start the bus; identity; reads (u8, u16, u32,
//   the segmented device name); writes (controlword, a segmented string read
//   back); the abort codes for a read-only object and a missing one; an
//   unplugged node's timeout, then plugged back in; the DS402 enable sequence;
//   the device's stored EDS, cancelled and read in full; an object dictionary
//   scan.
//
// Needs the built module (components/canopen/web/virtual_can_bridge.js, from
// build_wasm.sh) and Google Chrome (or $CHROME); skipped without either unless
// REQUIRE_VIRTUAL_DEVICES=1.
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");
const { openPage, findChrome } = require("../../../dispatcher/web/test/headless_page.js");

const web = path.join(__dirname, "..");
const missing = [!fs.existsSync(path.join(web, "virtual_can_bridge.js")) && "the virtual CAN bridge (run components/canopen/can_bridge_example/virtual/build_wasm.sh)",
                 !findChrome() && "Google Chrome (set CHROME)"].filter(Boolean);
if (missing.length) {
  if (process.env.REQUIRE_VIRTUAL_DEVICES === "1") { console.log("FAIL missing " + missing.join(", ")); process.exit(1); }
  console.log("skip: missing " + missing.join(", "));
  process.exit(0);
}

let passed = 0;
async function test(name, fn) {
  try { await fn(); passed++; console.log("ok   " + name); }
  catch (e) { console.log("FAIL " + name + "\n     " + (e && e.stack ? e.stack : e)); process.exitCode = 1; }
}
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const url = (page) => "file://" + path.join(web, page);

async function connectVirtual(page) {
  await page.waitFor(() => !document.getElementById("connectVirtualBtn").hidden, 5000, "the virtual device button");
  await page.click("#connectVirtualBtn");
  await page.waitFor(() => !document.getElementById("startBtn").disabled, 5000, "connected controls");
  assert.match(await page.text("#devInfo"), /Virtual CAN bridge/);
  assert.strictEqual(await page.eval(() => !document.getElementById("virtualRow").hidden), true, "the node switch shows");
}
const logText = (page) => page.text("#log");

async function canBridgeConsole() {
  const page = await openPage(url("can_bridge_console.html"));
  try {
    await test("console: connect the virtual device", () => connectVirtual(page));
    await test("console: set baud and mode, start; the node's frames reach the monitor", async () => {
      await page.set("#baud", "250000");
      await page.set("#mode", "0");
      await page.click("#applyBtn");
      await page.waitFor(() => document.getElementById("stBaud").textContent === "250,000", 3000, "250 kbit/s in the status");
      await page.click("#startBtn");
      await page.waitFor(() => document.getElementById("stRunning").textContent === "running", 3000, "running");
      // boot-up then heartbeat from node 1 (0x701)
      await page.waitFor(() => [...document.querySelectorAll("#monBody tr")]
        .some((tr) => tr.children[1].textContent === "RX" && /701/.test(tr.children[2].textContent)), 3000, "an RX 0x701 row");
    });
    await test("console: standard, extended and RTR frames are sent and counted", async () => {
      const tx0 = Number((await page.text("#stTx")).replace(/,/g, ""));
      const send = async (id, ext, rtr, dlc, data) => {
        await page.set("#txId", id); await page.set("#txExt", ext); await page.set("#txRtr", rtr);
        await page.set("#txDlc", dlc); await page.set("#txData", data);
        await page.click("#sendBtn");
        await sleep(150);
        assert.strictEqual((await page.text("#txError")).trim(), "", "no send error for id " + id);
      };
      await send("123", false, false, "", "DE AD BE EF");
      await send("18FF0001", true, false, "", "01 02 03 04 05 06 07 08");
      await send("124", false, true, "2", "");
      await page.waitFor((t0) => Number(document.getElementById("stTx").textContent.replace(/,/g, "")) === t0 + 3, 3000,
                         "the TX counter +3", tx0).catch(async () => { throw new Error("stTx " + (await page.text("#stTx")) + ", was " + tx0); });
    });
    await test("console: stop", async () => {
      await page.click("#stopBtn");
      await page.waitFor(() => document.getElementById("stRunning").textContent === "stopped", 3000, "stopped");
    });
    await test("console: a frame sent on a listen-only bus shows the device's error", async () => {
      await page.set("#mode", "1");
      await page.click("#applyBtn");
      await page.waitFor(() => /Listen/i.test(document.getElementById("stMode").textContent), 3000, "listen-only in the status");
      await page.click("#startBtn");
      await page.waitFor(() => document.getElementById("stRunning").textContent === "running", 3000, "running");
      await page.set("#txId", "123"); await page.set("#txExt", false); await page.set("#txRtr", false);
      await page.set("#txDlc", ""); await page.set("#txData", "01");
      await page.click("#sendBtn");
      await page.waitFor(() => /Device error \(code \d+\): transmit failed/.test(document.getElementById("log").textContent),
                         3000, "the error in the log");
      await page.click("#stopBtn");
      await page.waitFor(() => document.getElementById("stRunning").textContent === "stopped", 3000, "stopped");
    });
    await test("console: no script errors", async () => assert.deepStrictEqual(page.errors, []));
  } finally { await page.close(); }
}

async function ds402Panel() {
  const page = await openPage(url("ds402_panel.html"));
  const read = async (index, type) => {
    await page.set("#odIndex", index); await page.set("#odSub", "0"); await page.set("#odType", type);
    await page.eval(() => { document.getElementById("odResult").textContent = ""; }); // not the last result
    await page.click("#odReadBtn");
    return page.waitFor(() => { const t = document.getElementById("odResult").textContent; return /^(error|0x)/.test(t) && !/\.\.\.$/.test(t) && t; },
                        3000, "the read of " + index);
  };
  const write = async (index, type, value) => {
    await page.set("#odIndex", index); await page.set("#odSub", "0"); await page.set("#odType", type); await page.set("#odValue", value);
    await page.eval(() => { document.getElementById("odResult").textContent = ""; }); // not the last result
    await page.click("#odWriteBtn");
    return page.waitFor(() => { const t = document.getElementById("odResult").textContent; return /^(error|wrote)/.test(t) && t; },
                        3000, "the write of " + index);
  };
  try {
    await test("panel: connect the virtual device and start the bus", async () => {
      await connectVirtual(page);
      await page.set("#nodeId", "1");
      await page.click("#startBtn");
      await page.waitFor(() => document.getElementById("stRunning").textContent === "running", 3000, "running");
    });
    await test("panel: identity", async () => {
      await page.click("#readIdentityBtn");
      await page.waitFor(() => /simulated/i.test(document.getElementById("idDeviceName").textContent), 5000, "the device name");
      assert.match(await page.text("#idDeviceType"), /0x00020192|131474|402/);
    });
    await test("panel: reads (u8, u16, u32, a segmented string)", async () => {
      assert.match(await read("1001", "u8"), /= 0 /);
      assert.match(await read("1017", "u16"), /= 1000 /);
      assert.match(await read("1000", "u32"), /= 131474 /);
      assert.match(await read("1008", "string"), /simulated/);
    });
    await test("panel: writes (controlword; a segmented string, read back)", async () => {
      assert.match(await write("6040", "u16", "6"), /^wrote 0x6040:0/);
      assert.match(await write("2002", "string", "hello from the virtual bench"), /^wrote 0x2002:0/);
      assert.strictEqual(await read("2002", "string"), '0x2002:0 [string] = "hello from the virtual bench"');
    });
    await test("panel: aborts for a read-only and a missing object", async () => {
      assert.match(await write("1000", "u32", "1"), /error: SDO abort 0x06010002/);
      assert.match(await read("5555", "u8"), /error: SDO abort 0x06020000/);
    });
    await test("panel: an unplugged node times out; plugged back in, it answers", async () => {
      await page.set("#virtualNode", false);
      assert.match(await read("1000", "u32"), /error: SDO timeout \(no response from node 1\)/);
      await page.set("#virtualNode", true);
      await sleep(100); // the node boots
      assert.match(await read("1000", "u32"), /= 131474 /);
    });
    await test("panel: the DS402 enable sequence reaches Operation enabled", async () => {
      await page.click("#cwEnableOp");
      await page.waitFor(() => document.getElementById("ds402State").textContent === "Operation enabled", 8000, "Operation enabled");
    });
    await test("panel: the device's stored EDS, cancelled by another source, then read in full; a scan", async () => {
      await page.click("#odDeviceEdsBtn");
      await page.waitFor(() => /reading 0x1021/.test(document.getElementById("odSourceInfo").textContent), 3000, "the EDS upload under way");
      await page.click("#odBuiltinBtn"); // another source: the upload is aborted on the bus
      await page.waitFor(() => /superseded/.test(document.getElementById("log").textContent), 5000, "the superseded notice");
      assert.match(await read("1000", "u32"), /= 131474 /, "the SDO channel is free again");
      await page.waitFor(() => !document.getElementById("odDeviceEdsBtn").disabled, 3000, "the EDS button back");
      await page.click("#odDeviceEdsBtn");
      await page.waitFor(() => / bytes in [\d.]+ s/.test(document.getElementById("odSourceInfo").textContent), 20000, "the EDS read in full");
      await page.waitFor(() => !document.getElementById("odScanBtn").disabled, 3000, "the scan button");
      await page.click("#odScanBtn");
      await page.waitFor(() => /^done in/.test(document.getElementById("odProgress").textContent), 30000, "the scan done");
      const present = Number(await page.text("#odCountPresent"));
      const errors = Number(await page.text("#odCountErrors"));
      assert.ok(present > 20, present + " objects present");
      assert.strictEqual(errors, 0, "scan errors");
    });
    await test("panel: no script errors", async () => assert.deepStrictEqual(page.errors, []));
  } finally { await page.close(); }
}

(async () => {
  await canBridgeConsole();
  await ds402Panel();
  console.log(passed + " passed");
})().catch((e) => { console.log("FAIL " + (e && e.stack ? e.stack : e)); process.exit(1); });
