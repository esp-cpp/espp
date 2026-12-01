#!/usr/bin/env node
// The Gamepad Map console, the real page in headless Chrome, against the
// virtual gamepad map device (the gamepad map web app example's device side
// with its demo controller, compiled to WebAssembly, see
// components/gamepad_map/virtual): connect; the demo controller's input live,
// raw and mapped; a button held on the virtual controller; a map edited
// (a preset), saved for the connected controller and applied at once; the
// profile listed; the rumble test; erasing the profile restores the default.
//
// Needs the built module (components/gamepad_map/web/virtual_gamepad_map.js,
// from components/gamepad_map/virtual/build_wasm.sh) and Google Chrome (or
// $CHROME); skipped without either unless REQUIRE_VIRTUAL_DEVICES=1.
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");
const { openPage, findChrome } = require("../../../dispatcher/web/test/headless_page.js");

const web = path.join(__dirname, "..");
const missing = [!fs.existsSync(path.join(web, "virtual_gamepad_map.js")) && "the virtual gamepad map device (run components/gamepad_map/virtual/build_wasm.sh)",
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
// button i of a live view ("sideRaw" / "sideMapped") is lit
const lit = (page, side, i) => page.eval((s, n) => document.querySelectorAll("#" + s + " .btn-grid .ind")[n].classList.contains("on"), side, i);
const SOUTH = 0, EAST = 1;

(async () => {
  const page = await openPage("file://" + path.join(web, "gamepad_map_console.html"));
  try {
    await test("connect the virtual device: the virtual controller is connected", async () => {
      await page.waitFor(() => !document.getElementById("connectVirtualBtn").hidden, 5000, "the virtual device button");
      await page.click("#connectVirtualBtn");
      await page.waitFor(() => /Virtual controller/.test(document.getElementById("ctlName").textContent), 5000, "the controller name");
      assert.strictEqual(await page.eval(() => !document.getElementById("virtualPad").hidden), true, "the virtual controller row shows");
    });
    await test("live input: the demo controller's sticks move, raw and mapped", async () => {
      const xy = () => page.eval(() => [...document.querySelectorAll("#sideRaw .xy")].map((e) => e.textContent).join(" | "));
      await page.waitFor(() => document.querySelector("#sideRaw .xy").textContent !== "-", 5000, "a first INPUT");
      const a = await xy();
      await sleep(400);
      const b = await xy();
      assert.notStrictEqual(a, b, "the raw sticks moved (" + a + ")");
      assert.notStrictEqual(await page.text("#sideMapped .xy"), "-", "the mapped view shows input too");
    });
    await test("a button held on the virtual controller shows raw and mapped", async () => {
      await page.eval(() => [...document.querySelectorAll("#virtualButtons button")].find((b) => b.textContent === "South").click());
      await page.waitFor((i) => document.querySelectorAll("#sideRaw .btn-grid .ind")[i].classList.contains("on"), 3000, "South raw", SOUTH);
      await page.waitFor((i) => document.querySelectorAll("#sideMapped .btn-grid .ind")[i].classList.contains("on"), 3000, "South mapped", SOUTH);
      assert.strictEqual(await lit(page, "sideMapped", EAST), false);
    });
    await test("swap South / East for the connected controller: saved and applied at once", async () => {
      await page.set("#targetSel", "controller");
      await page.click("#loadBtn");
      await page.waitFor(() => !/nothing loaded/.test(document.getElementById("editTitle").textContent) &&
                               !document.getElementById("addRuleBtn").disabled, 5000, "the map loaded");
      await page.eval(() => [...document.querySelectorAll("#presets button")].find((b) => /Swap South \/ East/.test(b.textContent)).click());
      await page.waitFor(() => !document.getElementById("saveBtn").disabled, 3000, "Save enabled");
      await page.click("#saveBtn");
      await page.waitFor(() => /^Saved /.test(document.getElementById("editStatus").textContent), 5000, "Saved");
      // the held South now comes out as East
      await page.waitFor((s, e) => { const m = document.querySelectorAll("#sideMapped .btn-grid .ind");
                                     return !m[s].classList.contains("on") && m[e].classList.contains("on"); }, 3000, "East mapped", SOUTH, EAST);
      assert.strictEqual(await lit(page, "sideRaw", SOUTH), true, "raw is still South");
    });
    await test("the controller's profile is listed", async () => {
      await page.waitFor(() => /Virtual controller/.test(document.getElementById("profileList").textContent), 5000, "the profile in the list");
      assert.match(await page.text("#ctlProfile"), /profile|own/i);
    });
    await test("the rumble test plays on the virtual controller", async () => {
      await page.waitFor(() => !document.getElementById("rumbleTestBtn").disabled, 3000, "the Test button");
      await page.click("#rumbleTestBtn");
      await page.waitFor(() => /Played a rumble test/.test(document.getElementById("editStatus").textContent), 3000, "the test played");
    });
    await test("erasing the profile gives the controller the default map back", async () => {
      await page.waitFor(() => !document.getElementById("eraseBtn").disabled, 3000, "Erase enabled");
      await page.click("#eraseBtn"); // asks "Click again to erase ..."
      await page.click("#eraseBtn");
      // the device's OK (the status line "Erased." is replaced at once by the reload of the map)
      await page.waitFor(() => /ok: erase profile/.test(document.getElementById("log").textContent), 5000, "the erase acknowledged");
      await page.waitFor((s) => document.querySelectorAll("#sideMapped .btn-grid .ind")[s].classList.contains("on"), 3000, "South mapped again", SOUTH);
    });
    await test("no script errors", async () => assert.deepStrictEqual(page.errors, []));
  } finally { await page.close(); }
  console.log(passed + " passed");
})().catch((e) => { console.log("FAIL " + (e && e.stack ? e.stack : e)); process.exit(1); });
