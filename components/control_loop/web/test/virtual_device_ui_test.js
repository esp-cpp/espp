#!/usr/bin/env node
// The Control Lab, the real page in headless Chrome, against the virtual
// control loop (the control loop example's device side -- a PI speed loop
// around a simulated DC motor -- compiled to WebAssembly, see
// components/control_loop/virtual): connect; STATE renders and the signals
// plot; the step-response metrics; a gain and the reference changed; a plant
// spec applied; a disturbance pulsed; stop / run / reset; a run pinned; the
// controller switched to ADRC (its internals plot).
//
// Needs the built module (components/control_loop/web/virtual_control_loop.js,
// from components/control_loop/virtual/build_wasm.sh) and Google Chrome (or
// $CHROME); skipped without either unless REQUIRE_VIRTUAL_DEVICES=1.
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");
const { openPage, findChrome } = require("../../../dispatcher/web/test/headless_page.js");

const web = path.join(__dirname, "..");
const missing = [!fs.existsSync(path.join(web, "virtual_control_loop.js")) && "the virtual control loop (run components/control_loop/virtual/build_wasm.sh)",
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
// a click a user could make: the element is what is under its centre (a
// programmatic click() would bypass any layer covering it)
const realClick = (page, sel) => page.eval((s) => {
  const el = document.querySelector(s);
  if (!el) throw new Error("no " + s);
  if (el.disabled) throw new Error(s + " is disabled");
  el.scrollIntoView({ block: "center" });
  const r = el.getBoundingClientRect();
  const hit = document.elementFromPoint(r.left + r.width / 2, r.top + r.height / 2);
  if (hit !== el && !el.contains(hit)) throw new Error(s + " is covered by " + (hit ? hit.tagName + "#" + hit.id + "." + hit.className : "nothing"));
  el.click();
  return true;
}, sel);
const log = (page) => page.text("#log");
const recorded = (page) => page.eval(() => document.querySelectorAll("#plotResponse canvas").length > 0 &&
                                         !/^-$/.test(document.getElementById("rateText").textContent));

(async () => {
  const page = await openPage("file://" + path.join(web, "control_lab.html"));
  try {
    await test("connect the virtual device: STATE renders (PID, simulated DC motor, running)", async () => {
      await page.waitFor(() => document.body.dataset.ready === "control_lab" && !document.getElementById("connectVirtualBtn").hidden, 5000, "the virtual device button");
      await realClick(page, "#connectVirtualBtn");
      await page.waitFor(() => /simulated/.test(document.getElementById("plantKind").textContent), 5000, "STATE");
      assert.strictEqual(await page.eval(() => document.getElementById("ctlType").value), "1");
      assert.strictEqual(await page.eval(() => document.querySelector('[data-p="pid.kp"]').value), "50");
      assert.match(await page.text("#runBadge"), /running/);
      assert.match(await page.text("#plantKind"), /order 2/);
      assert.match(await page.text("#titleResponse"), /speed \(rad\/s\)/);
      assert.strictEqual(await page.eval(() => JSON.parse(document.getElementById("plantSpec").value).model.type), "ss",
                         "the editor starts with the device's plant");
    });
    await test("the signals stream and plot (schema: reference ... p, i, d ... disturbance)", async () => {
      await page.waitFor(() => /Signals: reference, measurement, output, error, p, i, d, plant output, disturbance/.test(document.getElementById("log").textContent), 5000, "the schema");
      await page.waitFor(() => /\d+ \/s/.test(document.getElementById("rateText").textContent) && Number(document.getElementById("rateText").textContent.split(" ")[0]) > 50, 5000, "about 100 samples/s");
      assert.ok(await recorded(page));
      assert.strictEqual(await page.eval(() => document.getElementById("plotInternals").hidden), false, "PID terms plot");
    });
    await test("the square wave's step gives step-response metrics", async () => {
      // the reference steps at 0.5 s (and every 2 s): a measured step within a few seconds
      await page.waitFor(() => / → /.test(document.getElementById("mStep").textContent), 8000, "a step");
      await page.waitFor(() => /ms|s$/.test(document.getElementById("mRise").textContent), 4000, "a rise time");
      assert.match(await page.text("#mOvershoot"), /%$/);
      assert.ok(!(await page.eval(() => document.getElementById("pinBtn").disabled)), "Pin enabled");
    });
    await test("pin the response: listed, and overlaid on the step plot", async () => {
      await realClick(page, "#pinBtn");
      await page.waitFor(() => document.querySelectorAll("#pinList .pin").length === 1, 2000, "the pin");
      assert.match(await page.text("#pinList"), /PID kp 50 ki 150 kd 0/);
      assert.ok(await page.eval(() => [...document.querySelectorAll("#plotStep .u-legend th")].some((th) => /PID kp 50/.test(th.textContent))), "the pin in the step plot's legend");
    });
    await test("a gain change is applied (apply on change) and comes back in STATE", async () => {
      await page.set('[data-p="pid.kp"]', "20");
      await page.waitFor(() => /Applied: PID/.test(document.getElementById("ctlMsg").textContent), 3000, "applied");
      await page.waitFor(() => /set controller/.test(document.getElementById("log").textContent), 2000, "the request logged");
      // the next STATE poll keeps the value
      await sleep(2300);
      assert.strictEqual(await page.eval(() => document.querySelector('[data-p="pid.kp"]').value), "20");
    });
    await test("an invalid value is refused in the page, not sent", async () => {
      await page.set('[data-p="pid.output_min"]', "20");
      await page.waitFor(() => /output min must be < output max/.test(document.getElementById("ctlMsg").textContent), 2000, "the problem shown");
      assert.ok(await page.eval(() => !/failed/.test(document.getElementById("log").textContent)), "nothing refused by the device");
      await realClick(page, "#ctlRevertBtn");
      assert.strictEqual(await page.eval(() => document.querySelector('[data-p="pid.output_min"]').value), "-12");
    });
    await test("the reference: a sine has no step metrics", async () => {
      await page.set("#refWave", "3");
      await page.waitFor(() => /Applied: Sine/.test(document.getElementById("refMsg").textContent), 3000, "applied");
      // the next STATE poll keeps the waveform (another client would see it too)
      await sleep(2300);
      assert.strictEqual(await page.eval(() => document.getElementById("refWave").value), "3");
      await page.waitFor(() => /No step in the recorded reference/.test(document.getElementById("metricsNote").textContent), 6000, "no step");
      await page.set("#refWave", "2"); // back to the square wave
      await page.waitFor(() => /Applied: Square/.test(document.getElementById("refMsg").textContent), 3000, "applied");
    });
    await test("a plant spec: a template parsed, applied, the labels follow it", async () => {
      await page.set("#plantTemplate", "5"); // Mass-spring-damper
      await page.waitFor(() => /Valid: order 2 — Cart on a spring/.test(document.getElementById("plantParse").textContent), 2000, "parsed");
      await realClick(page, "#plantApplyBtn");
      await page.waitFor(() => /Applied: Cart on a spring \(order 2\)/.test(document.getElementById("plantMsg").textContent), 3000, "applied");
      assert.match(await page.text("#titleResponse"), /position \(m\)/);
      assert.match(await page.text("#titleOutput"), /force \(N\)/);
      // a broken spec is refused in the page
      await page.set("#plantSpec", '{"format":"espp.plant/1","model":{"type":"tf","num":[1,0,0],"den":[1,1]}}');
      await page.waitFor(() => /improper/.test(document.getElementById("plantParse").textContent), 2000, "the parse error");
      assert.ok(await page.eval(() => document.getElementById("plantApplyBtn").disabled));
    });
    await test("a disturbance pulse is applied, then cleared", async () => {
      await page.set("#distValue", "5");
      await page.waitFor(() => /now: 5/.test(document.getElementById("distNow").textContent), 3000, "the disturbance in STATE");
      await page.set("#distValue", "-3");
      await realClick(page, "#distPulseBtn");
      await page.waitFor(() => /Pulsed -3/.test(document.getElementById("distMsg").textContent), 2000, "pulsed");
      await page.waitFor(() => /now: 0\b/.test(document.getElementById("distNow").textContent), 4000, "cleared after the pulse");
    });
    await test("stop, run and reset", async () => {
      await realClick(page, "#stopBtn");
      await page.waitFor(() => /stopped/.test(document.getElementById("runBadge").textContent), 3000, "stopped");
      const t1 = await page.text("#timeText");
      await sleep(1200);
      assert.strictEqual(await page.text("#timeText"), t1, "the loop time holds while stopped");
      await realClick(page, "#resetBtn");
      await page.waitFor(() => /^0\.0\d s$/.test(document.getElementById("timeText").textContent), 3000, "time 0");
      await realClick(page, "#runBtn");
      await page.waitFor(() => /running/.test(document.getElementById("runBadge").textContent), 3000, "running");
      await page.waitFor(() => parseFloat(document.getElementById("timeText").textContent) > 0.5, 4000, "time advancing");
    });
    await test("switching to second-order ADRC: its observer states plot", async () => {
      await page.set("#ctlType", "3");
      await page.waitFor(() => /Applied: ADRC \(second order\)/.test(document.getElementById("ctlMsg").textContent), 3000, "applied");
      await page.waitFor(() => /z3 \(disturbance estimate\)/.test(document.getElementById("log").textContent), 3000, "the new schema");
      assert.ok(await page.eval(() => [...document.querySelectorAll("#plotInternals .u-legend th")].some((th) => /z3/.test(th.textContent))), "z3 plotted");
      assert.strictEqual(await page.eval(() => document.getElementById("params3").hidden), false);
    });
    await test("disconnect", async () => {
      await realClick(page, "#disconnectBtn");
      await page.waitFor(() => /Disconnected/.test(document.getElementById("status").textContent), 3000, "disconnected");
      assert.ok(await page.eval(() => document.getElementById("runBtn").disabled));
    });
    await test("no script errors, no device errors", async () => {
      assert.deepStrictEqual(page.errors, []);
      assert.doesNotMatch(await log(page), /failed \(|malformed|parse error/);
    });
  } finally { await page.close(); }
  console.log(passed + " passed");
})().catch((e) => { console.log("FAIL " + (e && e.stack ? e.stack : e)); process.exit(1); });
