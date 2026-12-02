#!/usr/bin/env node
// The HID Descriptor Inspector in headless Chrome, with its WebAssembly module
// (the firmware's hid-rp ReportMap and decoders, components/hid-rp/inspector):
// the presets parse, a real controller's descriptor is classified and its
// report decoded (pass-through and combined), hex with commas / 0x / comments
// is read, a truncated descriptor is refused with where it is cut, and every
// JSON string the module returns parses.
//
// Needs the built module (components/hid-rp/web/hid_inspector.js, from
// components/hid-rp/inspector/build_wasm.sh) and Google Chrome (or $CHROME);
// skipped without either unless REQUIRE_VIRTUAL_DEVICES=1.
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");
const { openPage, findChrome } = require("../../../dispatcher/web/test/headless_page.js");

const web = path.join(__dirname, "..");
const missing = [!fs.existsSync(path.join(web, "hid_inspector.js")) && "the inspector module (run components/hid-rp/inspector/build_wasm.sh)",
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
const pick = (page, prefix) => page.eval((p) => {
  const sel = document.getElementById("preset");
  const opt = [...sel.options].find((o) => o.textContent.startsWith(p));
  if (!opt) throw new Error("no preset " + p);
  sel.value = opt.value;
  sel.dispatchEvent(new Event("change"));
  return opt.textContent;
}, prefix);
const summary = (page) => page.text("#summary");

(async () => {
  const page = await openPage("file://" + path.join(web, "hid_descriptor_inspector.html"));
  try {
    await test("the module loads and lists the presets", async () => {
      await page.waitFor(() => document.body.dataset.ready === "hid-inspector", 10000, "the module");
      const n = await page.eval(() => document.getElementById("preset").options.length);
      assert.ok(n >= 5, n + " options");
      assert.strictEqual(await page.eval(() => document.getElementById("missing").hidden), true);
    });
    await test("every preset parses", async () => {
      const names = await page.eval(() => [...document.getElementById("preset").options].slice(1).map((o) => o.textContent));
      for (const name of names) {
        await pick(page, name);
        assert.match(await summary(page), /^parses/, name);
      }
    });
    await test("a real controller: classified, its fields mapped, its report decoded", async () => {
      await pick(page, "ShanWan");
      const s = await summary(page);
      assert.match(s, /gamepad \(Android layout\)/);
      assert.match(s, /#4: 10 B/);
      assert.strictEqual(Number((await page.text("#itemCount")).replace(/\D/g, "")), 60);
      assert.ok(await page.eval(() => document.querySelectorAll("#fields tr").length) >= 24);
      // the preset's report: A pressed, hat up, right trigger full, left stick full right (pass-through)
      await page.waitFor(() => document.getElementById("decodedButtons"), 3000, "the decoded state");
      assert.strictEqual(await page.text("#decodedButtons"), "southup");
      const axes = await page.eval(() => Object.fromEntries([...document.querySelectorAll("#decodedAxes tr")].map((tr) => [tr.children[0].textContent, Number(tr.children[1].textContent)])));
      assert.strictEqual(axes.left_x, 32767);
      assert.strictEqual(axes.right_trigger, 32767);
      // combined, the full trigger also presses R2
      await page.set("#combine", true);
      await page.waitFor(() => /r2/.test(document.getElementById("decodedButtons").textContent), 3000, "R2 combined");
      await page.set("#combine", false);
    });
    await test("the item list names usages and nests collections", async () => {
      const rows = await page.eval(() => [...document.querySelectorAll("#items tr")].map((tr) => [...tr.children].map((td) => td.textContent)));
      assert.ok(rows.some((r) => r[2] === "Usage" && r[3] === "Gamepad"), "a Usage named Gamepad");
      assert.ok(rows.some((r) => r[2] === "Usage Page" && r[3] === "Button"), "the Button page");
      assert.ok(rows.some((r) => r[2] === "Input" && /Data, Var, Abs/.test(r[3])), "an Input's flags");
    });
    await test("hex with commas, 0x and comments is read", async () => {
      await page.set("#descriptor", "0x05, 0x01, // Generic Desktop\n0x09, 0x05, 0xa1, 0x01, # Gamepad\n0x75 0x01 0x95 0x01 0x15 0x00 0x25 0x01 0x05 0x09 0x09 0x01 0x81 0x02 0xc0");
      await page.click("#inspectBtn");
      await page.waitFor(() => /^parses/.test(document.getElementById("summary").textContent), 3000, "parses");
      assert.match(await summary(page), /21 bytes, 11 items/);
    });
    await test("a truncated descriptor is refused, saying where", async () => {
      await page.set("#descriptor", "05 01 26 ff");
      await page.click("#inspectBtn");
      await page.waitFor(() => /^refused/.test(document.getElementById("summary").textContent), 3000, "refused");
      assert.match(await summary(page), /the item at byte 2 needs 3 bytes, 2 are left/);
      assert.strictEqual(await page.eval(() => document.getElementById("decodeBtn").disabled), true);
    });
    await test("bad hex is reported, not inspected", async () => {
      await page.set("#descriptor", "05 01 zz");
      await page.click("#inspectBtn");
      await page.waitFor(() => /not hex/.test(document.getElementById("summary").textContent), 3000, "the hex error");
    });
    await test("no script errors", async () => assert.deepStrictEqual(page.errors, []));
  } finally { await page.close(); }
  console.log(passed + " passed");
})().catch((e) => { console.log("FAIL " + (e && e.stack ? e.stack : e)); process.exit(1); });
