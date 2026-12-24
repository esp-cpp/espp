#!/usr/bin/env node
// The Linkage Console in headless Chrome, with its WebAssembly module (the
// firmware's espp::FiveBar and espp::FourBar, components/linkage/console): the
// presets load, forward kinematics from the joint sliders lands on the STEM
// seat's golden pose (and its holding torques), inverse kinematics finds its
// angles and lists all four assemblies, picking another assembly reconfigures the
// geometry, a target out of reach is reported (and why), a bad geometry is
// refused with its reason, an espp.linkage/1 file round-trips through save and
// open, the reach is drawn, the solver switches to float (as a
// microcontroller runs it). Then a four-bar, the base's corner leg: its golden
// poses both ways, dragging the tool along its path and past the crank's stop, a
// height the tool passes twice, the other assembly, a dead point, a coupler tool,
// its file, a parallelogram, a tool that goes to and fro on an arc, and changing
// between the two types. And the page has no script errors. (The limits of a machine are
// linkage_workspace_ui_test.js's.)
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
const corner = golden.linkages.find((l) => l.name === "base_corner");
const DEG = Math.PI / 180;
const visible = (page, sel) => page.eval((s) => document.querySelector(s).offsetParent !== null, sel);
const cells = (page, tbody) => page.eval((t) => [...document.querySelectorAll("#" + t + " tr")].map((tr) => ({
  configured: tr.classList.contains("configured"), cells: [...tr.children].map((td) => td.textContent) })), tbody);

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
      // a pose was found in the new geometry's reach
      assert.ok((await row(page, "poseTable", "tool")).length === 2);
      await open("{\"format\": \"espp.plant/1\"}");
      assert.match(await page.text("#geomStatus"), /Could not open linkage\.json: not an espp\.linkage\/1 file/);
      await open("{nope");
      assert.match(await page.text("#geomStatus"), /not JSON/);
      await open({ format: "espp.linkage/1", type: "five_bar", pivot_a: [0, 0], pivot_b: [1, 0], proximal_a: "x" });
      assert.match(await page.text("#geomStatus"), /proximal_a must be a number/);
    });
    await test("the reach is drawn: its cells, and the toggle hides them", async () => {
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
      await page.set("#showReach", false);
      const hidden = await coloured();
      assert.ok(hidden < shown / 5, hidden + " coloured pixels with the reach hidden, " + shown + " shown");
      await page.set("#showReach", true);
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
    // --- a four-bar ---
    await test("four-bar: the corner leg's preset shows its form, and the golden geometry", async () => {
      const i = await page.eval(() => [...document.getElementById("preset").options].find((o) => o.textContent === "Lift-drive base corner leg").value);
      await page.set("#preset", i);
      assert.strictEqual(await visible(page, "#crank"), true);
      assert.strictEqual(await visible(page, "#proximal_a"), false);
      assert.strictEqual(await visible(page, "#qb"), false);
      const v = (id) => page.eval((k) => Number(document.getElementById(k).value), id);
      for (const k of ["crank", "coupler", "rocker"]) near(await v(k), corner.config[k] * 1000, 1e-4, k);
      near(await v("travel_min"), corner.config.travel[0] / DEG, 1e-3, "lowest stop");
      assert.match(await page.text("#geomStatus"), /^usable/);
    });
    await test("four-bar: each golden pose, by crank angle and by wheel height", async () => {
      for (const p of corner.poses) {
        await page.set("#qaNum", String(p.q / DEG));
        for (const [label, key] of [["tool", "tool"], ["crank's pin", "crank_pin"], ["joint", "joint"]]) {
          const at = await row(page, "poseTable", label);
          near(at[0], p[key][0] * 1000, 0.03, p.name + " " + label + " x"); near(at[1], p[key][1] * 1000, 0.03, p.name + " " + label + " y");
        }
        await page.set("#qaNum", "120");
        await page.set("#ty", String(p.tool[1] * 1000));
        await page.click("#solveYBtn");
        near(await page.eval(() => Number(document.getElementById("qaNum").value)), p.q / DEG, 0.03, p.name + " q");
        assert.strictEqual(await status(page), "", p.name);
      }
    });
    await test("four-bar: the crank torque for a load, and its transmission", async () => {
      await page.set("#qaNum", String(corner.poses[0].q / DEG));
      await page.set("#fx", "0"); await page.set("#fy", "500");
      near((await row(page, "torqueTable", "crank torque"))[0], -42.72, 0.02, "torque");
      near((await row(page, "singTable", "transmission"))[0], 0.982, 0.001, "transmission");
    });
    await test("four-bar: dragging the tool follows its path, and stops at the crank's stop", async () => {
      const drag = (dx, dy) => page.eval((x, y) => {
        const c = document.getElementById("view"), r = c.getBoundingClientRect();
        const fire = (type, px, py) => c.dispatchEvent(new PointerEvent(type, { clientX: px, clientY: py, pointerId: 1, bubbles: true }));
        const [sx, sy] = toScreen(pose.tool); // eslint-disable-line no-undef
        fire("pointerdown", r.left + sx, r.top + sy);
        for (let i = 1; i <= 40; i++) fire("pointermove", r.left + sx + x * i / 40, r.top + sy + y * i / 40);
        fire("pointerup", r.left + sx + x, r.top + sy + y);
        return [q[0], pose.tool[0], pose.tool[1]]; // eslint-disable-line no-undef
      }, dx, dy);
      const start = await page.eval(() => pose.tool); // eslint-disable-line no-undef
      const up = await drag(5, -30);
      assert.ok(up[2] > start[1] + 0.005, "the wheel rose: " + start[1] + " to " + up[2]);
      const top = await drag(0, -2000);
      near(top[0], corner.config.travel[0], 1e-4, "at the lowest crank angle");
      assert.strictEqual(await status(page), "", "on the stop is inside it");
      assert.strictEqual((await cells(page, "crossTable")).filter((r) => r.configured).length, 1, "and its crank angle is listed");
      await page.set("#qaNum", "55");
      assert.match(await status(page), /Past the crank's stop/);
    });
    await test("four-bar: a height the tool passes twice has no single answer, until a stop decides", async () => {
      await page.set("#qaNum", "100");
      await page.set("#travel_on", false);
      await page.set("#ty", "150");
      await page.click("#solveYBtn");
      assert.match(await status(page), /passes y = 150\.0 mm 2 times a turn, so there is no single answer/);
      let list = await cells(page, "crossTable");
      assert.strictEqual(list.length, 2);
      near(Number(list[0].cells[0]), 14.17, 0.01, "the other crank angle");
      assert.strictEqual(list[1].configured, true, "the nearest is shown");
      await page.eval(() => document.querySelector("#crossTable tr").click());
      near(await page.eval(() => Number(document.getElementById("qaNum").value)), 14.17, 0.01, "picked");
      await page.set("#travel_on", true); await page.set("#travel_min", "59.645"); await page.set("#travel_max", "263.962");
      await page.set("#ty", "150");
      await page.click("#solveYBtn");
      list = await cells(page, "crossTable");
      assert.strictEqual(list.length, 1);
      assert.strictEqual(await status(page), "");
      await page.set("#ty", "300");
      await page.click("#solveYBtn");
      assert.match(await status(page), /never gets to y = 300\.0 mm between the crank's stops/);
    });
    await test("four-bar: picking the other assembly, and a dead point", async () => {
      await page.set("#qaNum", "109.26");
      const list = await cells(page, "closeTable");
      assert.deepStrictEqual(list.map((r) => [r.cells[0], r.configured]), [["left", true], ["right", false]]);
      await page.eval(() => document.querySelectorAll("#closeTable tr")[1].click());
      assert.strictEqual(await page.eval(() => document.getElementById("closure").value), "right");
      near((await row(page, "poseTable", "tool"))[1], Number(list[1].cells[2].replace("−", "-")), 0.02, "the other assembly's tool");
      await page.set("#closure", "left");
      await page.set("#qaNum", "0");
      assert.match(await status(page), /No pose at this angle: the crank is past a dead point/);
      await page.set("#qaNum", "109.26");
    });
    await test("four-bar: a bad geometry is refused with its reason", async () => {
      await page.set("#rocker", "2000");
      assert.match(await page.text("#geomStatus"), /not usable the coupler and the rocker differ too much to meet/);
      await page.set("#rocker", "170.0081");
      assert.match(await page.text("#geomStatus"), /^usable/);
    });
    await test("four-bar: its espp.linkage/1 file, saved and opened", async () => {
      const obj = JSON.parse(await page.eval(() => JSON.stringify(writeLinkage(formToGeometry())))); // eslint-disable-line no-undef
      assert.strictEqual(obj.type, "four_bar");
      for (const k of ["crank", "coupler", "rocker"]) near(obj[k], corner.config[k], 1e-7, k);
      assert.strictEqual(obj.closure, "left"); assert.strictEqual(obj.tool_link, "rocker");
      near(obj.parallel_offset[0], corner.config.parallel_offset[0], 1e-9, "offset");
      assert.ok(!("bend_a" in obj) && !("knee_a" in obj), "no five-bar fields");
      // the golden file's own config opens as it is
      const open = (o) => page.eval((text) => {
        const dt = new DataTransfer();
        dt.items.add(new File([text], "leg.json", { type: "application/json" }));
        const input = document.getElementById("fileInput");
        input.files = dt.files;
        input.dispatchEvent(new Event("change"));
        return new Promise((r) => setTimeout(r, 200));
      }, JSON.stringify(o));
      await open(Object.assign({ format: "espp.linkage/1", type: "four_bar", name: "leg" }, corner.config));
      assert.match(await page.text("#presetDesc"), /leg\.json/);
      near(await page.eval(() => q[0]), (corner.config.travel[0] + corner.config.travel[1]) / 2, 0.02, "starts mid-travel"); // eslint-disable-line no-undef
      await open({ format: "espp.linkage/1", type: "six_bar" });
      assert.match(await page.text("#geomStatus"), /handles five_bar and four_bar linkages/);
    });
    await test("four-bar: Hoeken's coupler point runs level, and its file says so", async () => {
      const i = await page.eval(() => [...document.getElementById("preset").options].find((o) => o.textContent.startsWith("Hoeken")).value);
      await page.set("#preset", i);
      assert.strictEqual(await page.eval(() => document.getElementById("tool_link").value), "coupler");
      for (const a of ["100", "140", "180", "-140", "-100"]) {
        await page.set("#qaNum", a);
        near((await row(page, "poseTable", "tool"))[1], 200, 1, "height at " + a);
      }
      // in float, where much of the line is within rounding of one height
      await page.set("#precision", "float");
      for (const a of ["175", "180", "-100", "-90"]) {
        await page.set("#qaNum", a);
        const list = await cells(page, "crossTable");
        assert.ok(list.length <= 6, list.length + " crank angles at " + a);
        assert.strictEqual(list.filter((r) => r.configured).length, 1, "the one shown is listed at " + a);
      }
      // between the stops of the straight half turn: a linear drive
      await page.set("#travel_on", true); await page.set("#travel_min", "90"); await page.set("#travel_max", "270");
      for (const x of [20, 90, 170]) {
        await page.set("#tx", String(x));
        await page.click("#solveXBtn");
        assert.strictEqual(await status(page), "");
        const at = await row(page, "poseTable", "tool");
        near(at[0], x, 0.01, "tool x"); near(at[1], 200.25, 0.26, "on the line at " + x);
      }
      await page.set("#precision", "double");
    });
    await test("four-bar: a parallelogram stays one past the line through its pivots", async () => {
      const i = await page.eval(() => [...document.getElementById("preset").options].find((o) => o.textContent === "Parallelogram leg").value);
      await page.set("#preset", i);
      assert.strictEqual(await page.eval(() => { const s = document.getElementById("closure"); return s.options[s.selectedIndex].textContent; }), "parallelogram");
      for (const a of ["0", "80", "90", "100", "170", "-80", "-90", "-100"]) {
        await page.set("#qaNum", a);
        near((await row(page, "poseTable", "rocker angle"))[0], Number(a), 0.01, "rocker at " + a);
        near((await row(page, "poseTable", "coupler angle"))[0], -90, 0.01, "coupler at " + a);
        near((await row(page, "poseTable", "tool"))[1] - 20, 150 * Math.sin(Number(a) * DEG), 0.01, "wheel height at " + a);
      }
    });
    await test("four-bar: the assemblies are named as in the form", async () => {
      assert.deepStrictEqual((await cells(page, "closeTable")).map((r) => r.cells[0]), ["parallelogram", "crossed"]);
      await page.eval(() => document.querySelectorAll("#closeTable tr")[1].click());
      assert.strictEqual(await page.eval(() => document.getElementById("closure").value), "right");
      assert.deepStrictEqual((await cells(page, "closeTable")).map((r) => r.configured), [false, true]);
    });
    await test("four-bar: editing one field leaves the others exact, so a parallelogram stays one", async () => {
      // pivots and links that do not fit the form's decimals
      const a = [0.0123454, 0.0987654], b = [0.0456746, 0.0012346];
      const g = { format: "espp.linkage/1", type: "four_bar", name: "slanted", pivot_a: a, pivot_b: b, crank: 0.05000003, rocker: 0.05000003,
                  coupler: Math.hypot(b[0] - a[0], b[1] - a[1]), closure: "left", tool_link: "coupler", tool: [0.01234567, 0], parallel_offset: [0, 0], travel: [-1.23456789, 1.23456789] };
      await page.eval((text) => loadText(text, "slanted.json"), JSON.stringify(g)); // eslint-disable-line no-undef
      await page.set("#name", "renamed");
      const now = () => page.eval(() => JSON.parse(JSON.stringify(writeLinkage(geometry)))); // eslint-disable-line no-undef
      assert.deepStrictEqual(await now(), Object.assign({}, g, { name: "renamed" }));
      await page.set("#tool_x", "20");
      assert.deepStrictEqual(await now(), Object.assign({}, g, { name: "renamed", tool: [0.02, 0] }));
      assert.strictEqual(await page.eval(() => document.getElementById("closure").selectedOptions[0].textContent), "parallelogram");
    });
    await test("four-bar: a tool that passes each point twice keeps the crank on its side", async () => {
      const i = await page.eval(() => [...document.getElementById("preset").options].find((o) => o.textContent === "Crank-rocker").value);
      await page.set("#preset", i);
      const turned = await page.eval(() => {
        /* eslint-disable no-undef */
        const c = document.getElementById("view"), r = c.getBoundingClientRect();
        const fire = (type, [x, y]) => c.dispatchEvent(new PointerEvent(type, { clientX: r.left + x, clientY: r.top + y, pointerId: 1, bubbles: true }));
        const turn = (a, b) => Math.abs(Math.atan2(Math.sin(a - b), Math.cos(a - b))) / DEG;
        let pressed = 0, dragged = 0;
        for (let a = -179.63; a < 180; a += 7.31) {
          fourForward(a * DEG);
          const [x, y] = toScreen(pose.tool);
          fire("pointerdown", [x + 2, y - 2]); fire("pointerup", [x + 2, y - 2]);
          pressed = Math.max(pressed, turn(q[0], a * DEG));
        }
        // along the arc, to near its ends (30.8 and -121.3 degrees)
        for (const [from, to] of [[90, 33], [-60, -118]]) {
          fourForward(from * DEG);
          fire("pointerdown", toScreen(pose.tool));
          for (let k = 1; k <= 40; k++) {
            const before = q[0];
            const [x, y] = toScreen(call("four_forward", (from + (to - from) * k / 40) * DEG, 0, 0).pose.tool);
            fire("pointermove", [x + 2, y - 2]);
            dragged = Math.max(dragged, turn(q[0], before));
          }
          fire("pointerup", [0, 0]);
          dragged = Math.max(dragged, turn(q[0], to * DEG));
        }
        /* eslint-enable no-undef */
        return { pressed, dragged };
      });
      assert.ok(turned.pressed < 25, "pressing on the tool turned the crank " + turned.pressed + " degrees");
      assert.ok(turned.dragged < 15, "dragging along the arc turned it " + turned.dragged + " degrees at once");
    });
    await test("four-bar: the nearest crank angle is found across half a turn", async () => {
      await page.set("#qaNum", "-179");
      const y = await page.eval(() => pose.tool[1] * 1000); // eslint-disable-line no-undef
      await page.set("#qaNum", "179");
      await page.set("#ty", String(y));
      await page.click("#solveYBtn");
      near(await page.eval(() => Number(document.getElementById("qaNum").value)), -179, 0.01, "q");
      assert.strictEqual((await cells(page, "crossTable")).filter((r) => r.configured).length, 1);
    });
    await test("out of reach: the pose shown is of the geometry and load there are now", async () => {
      await page.set("#fx", "0"); await page.set("#fy", "100");
      await page.set("#qaNum", "60");
      await page.set("#ty", "89");
      await page.click("#solveYBtn");
      await page.set("#rocker", "70"); // the height is out of its reach
      assert.match(await status(page), /Out of reach/);
      const length = () => page.eval(() => Math.hypot(pose.joint[0] - geometry.pivot_b[0], pose.joint[1] - geometry.pivot_b[1]) * 1000); // eslint-disable-line no-undef
      near(await length(), 70, 1e-6, "the rocker drawn");
      const light = (await row(page, "torqueTable", "crank torque"))[0];
      await page.set("#fy", "1000");
      near((await row(page, "torqueTable", "crank torque"))[0], 10 * light, 0.06, "four-bar torque");
      // a five-bar's too
      await page.set("#preset", "0");
      await page.set("#fy", "100");
      await page.set("#tx", "0"); await page.set("#ty", "2000");
      await page.click("#solveBtn");
      const joint = (await row(page, "torqueTable", "joint A"))[0];
      await page.set("#fy", "1000");
      near((await row(page, "torqueTable", "joint A"))[0], 10 * joint, 0.06, "five-bar torque");
    });
    await test("back to a five-bar: its form, reach and file again", async () => {
      await page.set("#preset", "0");
      assert.strictEqual(await visible(page, "#proximal_a"), true);
      assert.strictEqual(await visible(page, "#crank"), false);
      const obj = JSON.parse(await page.eval(() => JSON.stringify(writeLinkage(formToGeometry())))); // eslint-disable-line no-undef
      assert.strictEqual(obj.type, "five_bar");
      assert.ok(!("crank" in obj) && !("travel" in obj), "no four-bar fields");
      assert.strictEqual(await page.eval(() => document.getElementById("qa").min), "-180");
    });
    await test("no script errors", async () => assert.deepStrictEqual(page.errors, []));
  } finally { await page.close(); }
  console.log(passed + " passed");
})().catch((e) => { console.log("FAIL " + (e && e.stack ? e.stack : e)); process.exit(1); });
