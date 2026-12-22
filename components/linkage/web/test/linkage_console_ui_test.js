#!/usr/bin/env node
// The Linkage Console in headless Chrome, with its WebAssembly module (the
// firmware's espp::FiveBar, components/linkage/console): the presets load,
// forward kinematics from the joint sliders lands on the STEM seat's golden
// pose (and its holding torques), inverse kinematics finds its angles and
// lists all four assemblies, picking another assembly reconfigures the
// geometry, a target out of reach is reported (and why), a bad geometry is
// refused with its reason, an espp.linkage/1 file round-trips through save and
// open, the workspace is drawn, the solver switches to float (as a
// microcontroller runs it), and the page has no script errors.
//
// Needs the built module (components/linkage/web/linkage_solver.js, from
// components/linkage/console/build_wasm.sh) and Google Chrome (or $CHROME);
// skipped without either unless REQUIRE_VIRTUAL_DEVICES=1.
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");
const { openPage, findChrome } = require("../../../dispatcher/web/test/headless_page.js");

const web = path.join(__dirname, "..");
const missing = [!fs.existsSync(path.join(web, "linkage_solver.js")) && "the solver module (run components/linkage/console/build_wasm.sh)",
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
const near = (a, b, tol, what) => assert.ok(Math.abs(a - b) <= tol, (what || "") + ": " + a + " vs " + b + " (tol " + tol + ")");
// the numbers in a table row whose first cell starts with `label`
const row = (page, tbody, label) => page.eval((t, l) => {
  const tr = [...document.querySelectorAll("#" + t + " tr")].find((r) => r.children[0].textContent.startsWith(l));
  if (!tr) throw new Error("no row " + l + " in #" + t);
  return [...tr.children].slice(1).map((td) => td.textContent).join(" ").match(/-?\d+(\.\d+)?/g).map(Number);
}, tbody, label);
const status = (page) => page.text("#poseStatus");
const golden = JSON.parse(fs.readFileSync(path.join(__dirname, "..", "..", "test", "golden_poses.json"), "utf8"));
const stem = golden.linkages.find((l) => l.name === "stem_seat");

(async () => {
  // a fresh profile: no geometry saved from an earlier run
  const page = await openPage("file://" + path.join(web, "linkage_console.html"));
  try {
    await test("the module loads and lists the presets", async () => {
      await page.waitFor(() => document.body.dataset.ready === "linkage-console", 10000, "the module");
      assert.strictEqual(await page.eval(() => document.getElementById("missing").hidden), true);
      const names = await page.eval(() => [...document.getElementById("preset").options].map((o) => o.textContent));
      assert.ok(names.includes("STEM seat lift") && names.includes("Lift-drive base middle leg"), names.join(", "));
      assert.match(await page.text("#geomStatus"), /usable/);
    });
    await test("the STEM preset's geometry is the golden one", async () => {
      await page.set("#preset", "0");
      const c = stem.config;
      const v = (id) => page.eval((i) => Number(document.getElementById(i).value), id);
      near(await v("pivot_bx"), c.pivot_b[0] * 1000, 1e-9, "pivot B");
      near(await v("proximal_a"), c.proximal_a * 1000, 1e-9, "proximal A");
      near(await v("tool_x"), c.tool[0] * 1000, 1e-9, "tool");
      assert.strictEqual(await page.eval(() => document.getElementById("closure").value), c.closure);
    });
    await test("forward: the joint angles of each golden pose put every point where it is", async () => {
      for (const p of stem.poses) {
        await page.set("#qaNum", String(p.q[0] * 180 / Math.PI));
        await page.set("#qbNum", String(p.q[1] * 180 / Math.PI));
        const tool = await row(page, "poseTable", "tool");
        near(tool[0], p.tool[0] * 1000, 0.1, p.name + " tool x");
        near(tool[1], p.tool[1] * 1000, 0.1, p.name + " tool y");
        const ka = await row(page, "poseTable", "knee A");
        near(ka[0], p.knee_a[0] * 1000, 0.1, p.name + " knee A x");
        const j = await row(page, "poseTable", "joint");
        near(j[1], p.joint[1] * 1000, 0.1, p.name + " joint y");
      }
    });
    await test("inverse: the tool position gives the golden angles and four labelled assemblies", async () => {
      const home = stem.poses.find((p) => p.name === "home");
      await page.set("#tx", String(home.tool[0] * 1000));
      await page.set("#ty", String(home.tool[1] * 1000));
      await page.click("#solveBtn");
      near(await page.eval(() => Number(document.getElementById("qaNum").value)), home.q[0] * 180 / Math.PI, 0.02, "q_a");
      near(await page.eval(() => Number(document.getElementById("qbNum").value)), home.q[1] * 180 / Math.PI, 0.02, "q_b");
      const rows = await page.eval(() => [...document.querySelectorAll("#asmTable tr")].map((tr) => ({
        configured: tr.classList.contains("configured"), cells: [...tr.children].map((td) => td.textContent) })));
      assert.strictEqual(rows.length, 4);
      const configured = rows.filter((r) => r.configured);
      assert.strictEqual(configured.length, 1);
      assert.deepStrictEqual(configured[0].cells.slice(0, 3), ["↺ ccw", "↻ cw", "right"]);
      assert.strictEqual(await status(page), "");
    });
    await test("the holding torques for the STEM seat's design load (Geometry.md section 10)", async () => {
      await page.set("#fx", "0");
      await page.set("#fy", "2001.7");
      const a = await row(page, "torqueTable", "joint A");
      const b = await row(page, "torqueTable", "joint B");
      near(a[0], 428.0, 0.1, "tau A");
      near(b[0], -529.3, 0.1, "tau B");
      const cond = await row(page, "singTable", "condition");
      near(cond[0], 1.81, 0.01, "condition number");
    });
    await test("out of reach: refused, the last pose kept, the reason given", async () => {
      await page.set("#tx", "0");
      await page.set("#ty", "2000");
      await page.click("#solveBtn");
      assert.match(await status(page), /Out of reach: no assembly gets the tool there/);
      const tool = await row(page, "poseTable", "tool");
      near(tool[1], 208.5, 0.1, "the last pose stays");
      // reachable, but only in other assemblies (below the pivots)
      await page.set("#tx", "85");
      await page.set("#ty", "-150");
      await page.click("#solveBtn");
      assert.match(await status(page), /Out of reach in the configured assembly \(\d other assembl/);
    });
    await test("picking another assembly makes it the configured one", async () => {
      await page.set("#tx", "66");
      await page.set("#ty", "208.5");
      await page.click("#solveBtn");
      await page.eval(() => {
        const tr = [...document.querySelectorAll("#asmTable tr")].find((r) => r.children[0].textContent === "↻ cw" && r.children[1].textContent === "↻ cw");
        tr.click();
      });
      assert.strictEqual(await page.eval(() => document.getElementById("bend_a").value), "cw");
      assert.strictEqual(await page.eval(() => document.getElementById("bend_b").value), "cw");
      assert.strictEqual(await page.eval(() => document.getElementById("closure").value), "left");
      const tool = await row(page, "poseTable", "tool");
      near(tool[0], 66, 0.05, "same tool x"); near(tool[1], 208.5, 0.05, "same tool y");
    });
    await test("a knee stop: inverse refuses past it, forward reports it", async () => {
      await page.set("#preset", "0");
      await page.set("#knee_a_on", true);
      await page.set("#knee_a_min", "-10");
      await page.set("#knee_a_max", "100"); // home's knee A is at 136 degrees
      await page.set("#tx", "66");
      await page.set("#ty", "208.5");
      await page.click("#solveBtn");
      assert.match(await status(page), /knee past its stop/);
      await page.set("#qaNum", "14.03");
      await page.set("#qbNum", "168.88");
      assert.match(await status(page), /Past a knee stop/);
      await page.set("#knee_a_on", false);
    });
    await test("a bad geometry is refused with its reason", async () => {
      await page.set("#pivot_bx", "5000");
      assert.match(await page.text("#geomStatus"), /not usable the pivots are farther apart than the two arms reach/);
      assert.strictEqual(await page.eval(() => document.getElementById("saveBtn").disabled), true);
      await page.set("#proximal_a", "0");
      assert.match(await page.text("#geomStatus"), /every link must be longer than 0/);
      await page.set("#preset", "0");
      assert.match(await page.text("#geomStatus"), /usable/);
    });
    await test("an espp.linkage/1 file: saved, opened, and bad ones refused", async () => {
      // what Save writes
      const saved = await page.eval(() => {
        let text = null;
        const orig = URL.createObjectURL;
        URL.createObjectURL = (blob) => { blob.text().then((t) => { text = t; }); return "blob:x"; };
        HTMLAnchorElement.prototype.click = function () {};
        document.getElementById("saveBtn").click();
        URL.createObjectURL = orig;
        return new Promise((r) => setTimeout(() => r(text), 100));
      });
      const obj = JSON.parse(saved);
      assert.strictEqual(obj.format, "espp.linkage/1");
      assert.strictEqual(obj.type, "five_bar");
      for (const k of ["pivot_a", "pivot_b", "proximal_a", "distal_a", "proximal_b", "distal_b", "tool", "bend_a", "bend_b", "closure"])
        assert.deepStrictEqual(obj[k], stem.config[k], k);
      // opened again, with a change and a key this console does not know (kept)
      obj.name = "edited"; obj.distal_b = 0.3; obj.mounting = { x: 1 };
      const open = (o) => page.eval((text) => {
        const dt = new DataTransfer();
        dt.items.add(new File([text], "linkage.json", { type: "application/json" }));
        const input = document.getElementById("fileInput");
        input.files = dt.files;
        input.dispatchEvent(new Event("change"));
        return new Promise((r) => setTimeout(r, 200));
      }, typeof o === "string" ? o : JSON.stringify(o));
      await open(obj);
      assert.strictEqual(await page.eval(() => document.getElementById("distal_b").value), "300");
      assert.strictEqual(await page.eval(() => document.getElementById("name").value), "edited");
      assert.match(await page.text("#presetDesc"), /linkage\.json/);
      // a pose was found in the new geometry's workspace
      assert.ok((await row(page, "poseTable", "tool")).length === 2);
      await open("{\"format\": \"espp.plant/1\"}");
      assert.match(await page.text("#geomStatus"), /Could not open linkage\.json: not an espp\.linkage\/1 file/);
      await open("{nope");
      assert.match(await page.text("#geomStatus"), /not JSON/);
      await open({ format: "espp.linkage/1", type: "five_bar", pivot_a: [0, 0], pivot_b: [1, 0], proximal_a: "x" });
      assert.match(await page.text("#geomStatus"), /proximal_a must be a number/);
    });
    await test("the workspace is drawn: reachable cells, and the toggle hides them", async () => {
      await page.set("#preset", "1");
      const coloured = () => page.eval(() => {
        const c = document.getElementById("view");
        const d = c.getContext("2d").getImageData(0, 0, c.width, c.height).data;
        let n = 0;
        for (let i = 0; i < d.length; i += 4) if (Math.abs(d[i] - d[i + 1]) > 30 || Math.abs(d[i + 1] - d[i + 2]) > 30) n++;
        return n;
      });
      const shown = await coloured();
      assert.ok(shown > 10000, shown + " coloured pixels");
      await page.set("#showWorkspace", false);
      const hidden = await coloured();
      assert.ok(hidden < shown / 5, hidden + " coloured pixels with the workspace hidden, " + shown + " shown");
      await page.set("#showWorkspace", true);
    });
    await test("dragging the tool solves for the joints", async () => {
      const before = await page.eval(() => [Number(document.getElementById("qaNum").value), Number(document.getElementById("qbNum").value)]);
      await page.eval(() => {
        const c = document.getElementById("view"), r = c.getBoundingClientRect();
        // press on the tool (the page's own screen position of it), move 10 px right
        const fire = (type, x, y) => c.dispatchEvent(new PointerEvent(type, { clientX: x, clientY: y, pointerId: 1, bubbles: true }));
        const [sx, sy] = toScreen(pose.tool); // eslint-disable-line no-undef
        const x = r.left + sx, y = r.top + sy;
        fire("pointerdown", x, y); fire("pointermove", x + 10, y); fire("pointerup", x + 10, y);
      });
      const after = await page.eval(() => [Number(document.getElementById("qaNum").value), Number(document.getElementById("qbNum").value)]);
      assert.notDeepStrictEqual(after, before);
    });
    await test("float: the microcontroller's solver gives the same poses, to its rounding", async () => {
      await page.set("#preset", "0");
      await page.set("#precision", "float");
      const home = stem.poses.find((p) => p.name === "home");
      await page.set("#qaNum", String(home.q[0] * 180 / Math.PI));
      await page.set("#qbNum", String(home.q[1] * 180 / Math.PI));
      const tool = await row(page, "poseTable", "tool");
      near(tool[0], home.tool[0] * 1000, 0.1, "float tool x");
      near(tool[1], home.tool[1] * 1000, 0.1, "float tool y");
      // the top of the reach at x = 66 mm, where float rounds knee A straight:
      // it solves, in the configured assembly, labelled as configured
      await page.set("#tx", "66");
      await page.set("#ty", "576.266");
      await page.click("#solveBtn");
      assert.strictEqual(await status(page), "");
      const configured = await page.eval(() => [...document.querySelectorAll("#asmTable tr.configured")].map((tr) => tr.children[0].textContent));
      assert.deepStrictEqual(configured, ["↺ ccw"]);
      await page.set("#precision", "double");
      assert.strictEqual(await page.eval(() => document.getElementById("precision").value), "double");
    });
    await test("no script errors", async () => assert.deepStrictEqual(page.errors, []));
  } finally { await page.close(); }
  console.log(passed + " passed");
})().catch((e) => { console.log("FAIL " + (e && e.stack ? e.stack : e)); process.exit(1); });
