#!/usr/bin/env node
// The Drive Lab, the real page in headless Chrome, against the virtual
// differential drive (the drive example's device side -- a trajectory planner
// and two wheel speed loops around simulated DC motors -- compiled to
// WebAssembly, see components/control_loop/virtual): connect; STATE renders
// and the signals stream; drive with the on-screen joystick (pointer drags on
// the pad, hit-tested) and the keyboard, and see the pose and the map follow;
// turn; stop; a planner limit, the wheel controller, a wheel motor and the
// geometry changed; a drag on one wheel turns the base until its loop
// rejects it; pause / run / reset.
//
// Needs the built module (components/control_loop/web/virtual_drive.js, from
// components/control_loop/virtual/build_wasm.sh) and Google Chrome (or
// $CHROME); skipped without either unless REQUIRE_VIRTUAL_DEVICES=1.
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");
const { openPage, findChrome } = require("../../../dispatcher/web/test/headless_page.js");

const web = path.join(__dirname, "..");
const missing = [!fs.existsSync(path.join(web, "virtual_drive.js")) && "the virtual drive (run components/control_loop/virtual/build_wasm.sh)",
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
// press on the joystick pad at (fx, fy) of its radius from the centre (y down)
// and hold: pointer events at the point, which must hit the pad itself
const padDown = (page, fx, fy) => page.eval((fx, fy) => {
  const pad = document.getElementById("pad");
  pad.scrollIntoView({ block: "center" });
  const r = pad.getBoundingClientRect(), radius = r.width / 2 - 28;
  const cx = r.left + r.width / 2, cy = r.top + r.height / 2;
  const hit = document.elementFromPoint(cx, cy);
  if (hit !== pad && !pad.contains(hit)) throw new Error("the pad is covered by " + (hit ? hit.tagName + "#" + hit.id : "nothing"));
  const ev = (type, x, y) => pad.dispatchEvent(new PointerEvent(type, { bubbles: true, cancelable: true, pointerId: 7, pointerType: "mouse", clientX: x, clientY: y, buttons: 1 }));
  ev("pointerdown", cx, cy);
  ev("pointermove", cx + fx * radius, cy + fy * radius);
  return true;
}, fx, fy);
const padUp = (page) => page.eval(() => {
  const pad = document.getElementById("pad");
  pad.dispatchEvent(new PointerEvent("pointerup", { bubbles: true, pointerId: 7, pointerType: "mouse" }));
  return true;
});
// (+ 0: a "-0.00" reading is -0, which the DevTools protocol cannot return by value)
const num = (page, id) => page.eval((id) => parseFloat(document.getElementById(id).textContent) + 0, id);
const log = (page) => page.text("#log");

(async () => {
  const page = await openPage("file://" + path.join(web, "drive_lab.html"));
  try {
    await test("connect the virtual device: STATE renders (simulated wheels, PID loops, the planner, the geometry)", async () => {
      await page.waitFor(() => document.body.dataset.ready === "drive_lab" && !document.getElementById("connectVirtualBtn").hidden, 5000, "the virtual device button");
      await realClick(page, "#connectVirtualBtn");
      await page.waitFor(() => /simulated/.test(document.getElementById("wheelKind").textContent), 5000, "STATE");
      assert.match(await page.text("#wheelKind"), /motor order 2/);
      assert.match(await page.text("#runBadge"), /running/);
      assert.strictEqual(await page.eval(() => document.getElementById("ctlType").value), "1");
      assert.strictEqual(await page.eval(() => document.querySelector('[data-p="pid.kp"]').value), "2");
      assert.strictEqual(await page.eval(() => document.querySelector('[data-pl="max_linear_velocity"]').value), "1");
      assert.strictEqual(await page.eval(() => document.getElementById("plPeriod").value), "20");
      assert.strictEqual(await page.eval(() => document.getElementById("geoRadius").value), "0.05");
      assert.match(await page.text("#titleWheels"), /wheel speed \(rad\/s\)/);
      assert.ok(!(await page.eval(() => document.getElementById("pad").classList.contains("off"))), "the pad is live");
    });
    await test("the signals stream (15 channels, about 50 samples/s) and plot", async () => {
      await page.waitFor(() => /Signals: target linear, target angular, planned linear, .* x, y, heading\./.test(document.getElementById("log").textContent), 5000, "the schema");
      await page.waitFor(() => Number(document.getElementById("rateText").textContent.split(" ")[0]) > 30, 5000, "samples");
      assert.ok(await page.eval(() => document.querySelectorAll("#plotLinear canvas").length > 0 && document.querySelectorAll("#plotOutputs canvas").length > 0));
    });
    await test("the joystick drives forward: the pose, the speed and the map follow", async () => {
      const before = await page.eval(() => document.getElementById("map").toDataURL());
      await padDown(page, 0, -1); // full forward
      await page.waitFor(() => /linear 1\.00/.test(document.getElementById("stickText").textContent), 1000, "the stick shown");
      await sleep(2500);
      assert.ok(await num(page, "poseX") > 0.8, "x " + await page.text("#poseX"));
      assert.ok(Math.abs(await num(page, "poseY")) < 0.02, "straight: y " + await page.text("#poseY"));
      assert.ok(await num(page, "poseV") > 0.9, "speed " + await page.text("#poseV"));
      assert.ok(await page.eval(() => trail.length > 20), "the path is recorded");
      assert.notStrictEqual(await page.eval(() => document.getElementById("map").toDataURL()), before, "the map redrew");
      // the knob sits at the top of the pad
      assert.match(await page.eval(() => document.getElementById("knob").style.transform), /translate\(0(\.0)?px,\s*-\d+(\.\d)?px\)/);
      await padUp(page);
      await page.waitFor(() => /linear 0\.00 · angular 0\.00/.test(document.getElementById("stickText").textContent), 1000, "recentred");
      await page.waitFor(() => Math.abs(parseFloat(document.getElementById("poseV").textContent)) < 0.02, 3000, "stopped (the stopping profile)");
    });
    await test("turning: left on the pad turns left", async () => {
      const h0 = await num(page, "poseH");
      await padDown(page, -0.5, 0);
      await sleep(1000);
      assert.ok(await num(page, "poseW") > 1, "turn rate " + await page.text("#poseW"));
      await padUp(page);
      await sleep(800);
      assert.ok(await num(page, "poseH") > h0 + 30, "heading " + await page.text("#poseH"));
    });
    await test("the keyboard drives (W), and Stop recentres a held pad", async () => {
      const x0 = await num(page, "poseX"), y0 = await num(page, "poseY");
      await page.eval(() => { window.dispatchEvent(new KeyboardEvent("keydown", { code: "KeyW", key: "w", bubbles: true })); return true; });
      await page.waitFor(() => /linear 0\.60/.test(document.getElementById("stickText").textContent), 1000, "W = 0.6 stick");
      await sleep(1500);
      await page.eval(() => { window.dispatchEvent(new KeyboardEvent("keyup", { code: "KeyW", key: "w", bubbles: true })); return true; });
      const x1 = await num(page, "poseX"), y1 = await num(page, "poseY");
      const moved = Math.hypot(x1 - x0, y1 - y0);
      assert.ok(moved > 0.3, "moved from " + [x0, y0] + " to " + [x1, y1]);
      await padDown(page, 0, -1);
      await sleep(300);
      await realClick(page, "#stopBtn");
      await page.waitFor(() => /linear 0\.00 · angular 0\.00/.test(document.getElementById("stickText").textContent), 1000, "stopped");
      await page.waitFor(() => Math.abs(parseFloat(document.getElementById("poseV").textContent)) < 0.02, 3000, "at rest");
    });
    await test("a planner limit: max speed 0.5 m/s caps a full stick", async () => {
      await page.set('[data-pl="max_linear_velocity"]', "0.5");
      await page.waitFor(() => /Applied: max 0\.5 m\/s/.test(document.getElementById("plMsg").textContent), 3000, "applied");
      await padDown(page, 0, -1);
      await sleep(2500);
      const v = await num(page, "poseV");
      assert.ok(v > 0.45 && v < 0.53, "speed " + v);
      await padUp(page);
      // an invalid planner is refused in the page
      await page.set("#plPeriod", "0.1");
      await page.waitFor(() => /at least the wheel loop period/.test(document.getElementById("plMsg").textContent), 2000, "the problem");
      await realClick(page, "#plRevertBtn");
      assert.strictEqual(await page.eval(() => document.getElementById("plPeriod").value), "20");
    });
    await test("the wheel controller and a heavier wheel motor", async () => {
      await page.set('[data-p="pid.kp"]', "4");
      await page.waitFor(() => /Applied: PID/.test(document.getElementById("ctlMsg").textContent), 3000, "controller applied");
      await page.set("#plantTemplate", "1"); // Heavier wheel
      await page.waitFor(() => /Valid: order 2 — Heavy wheel/.test(document.getElementById("plantParse").textContent), 2000, "parsed");
      await realClick(page, "#plantApplyBtn");
      await page.waitFor(() => /Applied: Heavy wheel \(order 2\)/.test(document.getElementById("plantMsg").textContent), 3000, "motor applied");
      assert.match(await page.text("#titleWheels"), /wheel speed \(rad\/s\)/);
    });
    await test("a drag on the left wheel turns the base left, then its loop rejects it", async () => {
      await padDown(page, 0, -1);
      await sleep(2000);
      await page.set("#distLeft", "-1");
      await realClick(page, "#distApplyBtn");
      await page.waitFor(() => parseFloat(document.getElementById("poseW").textContent) > 0.02, 2000, "a left turn");
      await page.waitFor(() => /now: left -1/.test(document.getElementById("distNow").textContent), 3000, "the disturbance in STATE");
      await page.waitFor(() => Math.abs(parseFloat(document.getElementById("poseW").textContent)) < 0.01, 5000, "straight again");
      await padUp(page);
      await realClick(page, "#distClearBtn");
      await page.waitFor(() => /now: left 0( V)?, right 0( V)?$/.test(document.getElementById("distNow").textContent), 3000, "cleared");
    });
    await test("geometry: a bigger wheel radius is applied", async () => {
      await page.set("#geoRadius", "0.08");
      await realClick(page, "#geoApplyBtn");
      await page.waitFor(() => /Applied: wheels 0\.08 m, track 0\.3 m/.test(document.getElementById("geoMsg").textContent), 3000, "applied");
    });
    await test("pause, run and reset: back to the origin, the path cleared", async () => {
      await realClick(page, "#pauseBtn");
      await page.waitFor(() => /paused/.test(document.getElementById("runBadge").textContent), 3000, "paused");
      await realClick(page, "#runBtn");
      await page.waitFor(() => /running/.test(document.getElementById("runBadge").textContent), 3000, "running");
      assert.ok(Math.hypot(await num(page, "poseX"), await num(page, "poseY")) > 1, "away from the origin");
      await realClick(page, "#resetBtn");
      await page.waitFor(() => document.getElementById("poseX").textContent === "0.00 m" && document.getElementById("poseY").textContent === "0.00 m", 3000, "the origin");
      await sleep(500);
      assert.ok(await page.eval(() => trail.length <= 2), "the path cleared");
      assert.ok(await num(page, "timeText") < 1.5, "time restarted");
    });
    await test("disconnect", async () => {
      await realClick(page, "#disconnectBtn");
      await page.waitFor(() => /Disconnected/.test(document.getElementById("status").textContent), 3000, "disconnected");
      assert.ok(await page.eval(() => document.getElementById("pad").classList.contains("off")));
      assert.ok(await page.eval(() => document.getElementById("stopBtn").disabled));
    });
    await test("no script errors, no device errors", async () => {
      assert.deepStrictEqual(page.errors, []);
      assert.doesNotMatch(await log(page), /failed \(|malformed|parse error|does not match/);
    });
  } finally { await page.close(); }
  console.log(passed + " passed");
})().catch((e) => { console.log("FAIL " + (e && e.stack ? e.stack : e)); process.exit(1); });
