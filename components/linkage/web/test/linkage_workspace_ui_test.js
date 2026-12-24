#!/usr/bin/env node
// The Linkage Console's workspace in headless Chrome, with its WebAssembly module
// (espp::Workspace, components/linkage/console/workspace_console.hpp): the STEM seat's
// limits come with its preset and leave the part of its reach the firmware allows; a
// pose outside is refused, by which limit and how far; a limit switched off is still in the
// file, and what is said then is of the ones that are on; one of each type can be added to either type of linkage and is usable as it is;
// corners are edited as text and by dragging them in the drawings, a part stays where
// it is when it is put on another link, and what is wrong with a limit, or with what is typed,
// is said; every change can be taken back, another preset too; moves are
// checked from one pose to another; and the limits round-trip through a file (the README's
// example too), a reload and the float solver, while a file with a limit this does not know
// is not opened. And the page has no script errors.
//
// Needs the built module and Google Chrome, as linkage_console_ui_test.js.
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

/* the functions given to page.eval() run in the page, whose variables they use */
/* eslint-disable no-undef */
(async () => {
  const page = await openPage("file://" + path.join(web, "linkage_console.html"));
  const ready = () => page.waitFor(() => document.body.dataset.ready === "linkage-console", 10000, "the module");
  const usePreset = (name) => page.eval((n) => {
    const o = [...document.getElementById("preset").options].find((x) => x.textContent === n);
    if (!o) throw new Error("no preset " + n);
    o.parentElement.closest("select").value = o.value;
    document.getElementById("preset").dispatchEvent(new Event("change"));
  }, name);
  const status = () => page.eval(() => (els.limitStatus.hidden ? "" : els.limitStatus.textContent));
  // the table of limits: [{on, name, checks, margin, how}]
  const limits = () => page.eval(() => [...document.querySelectorAll("#limitTable tr")].map((tr) => ({
    on: tr.querySelector("input").checked, name: tr.children[1].textContent, checks: tr.children[2].textContent,
    margin: tr.children[3].textContent, how: tr.className })));
  const goTo = async (x, y) => { await page.set("#tx", String(x)); await page.set("#ty", String(y)); await page.click("#solveBtn"); };
  const pickLimit = (i) => page.eval((n) => document.querySelectorAll("#limitTable button")[n].click(), i);
  const labelled = (label) => '#editor [aria-label="' + label + '"]';
  const saved = async () => JSON.parse(await page.eval(() => JSON.stringify(writeLinkage(formToGeometry()))));
  // a drag in one of the drawings, from and to points of it (m, or rad)
  const drag = (canvas, from, to, steps = 4) => page.eval((id, a, b, n) => {
    const which = id === "view" ? planeView : jointView, el = els[id], r = el.getBoundingClientRect();
    const at = (p) => on(which, () => toScreen(p));
    const fire = (type, [x, y]) => el.dispatchEvent(new PointerEvent(type, { pointerId: 1, clientX: r.left + x, clientY: r.top + y, bubbles: true }));
    fire("pointerdown", at(a));
    for (let k = 1; k <= n; k++) fire("pointermove", at([a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n]));
    fire("pointerup", at(b));
  }, canvas, from, to, steps);
  try {
    await ready();
    await test("the STEM's limits come with it, and leave 11 % of its reach", async () => {
      await usePreset("STEM seat lift");
      const rows = await limits();
      assert.deepStrictEqual(rows.map((r) => r.name), ["knee B's pin on crank A", "knee A's pin on crank B", "bench study", "clearance region"]);
      assert.ok(rows.every((r) => r.on && r.how === ""), JSON.stringify(rows));
      assert.match(await page.text("#spaceShare"), /^Of the poses looked at, 7\.0 mm apart, they leave about 11 %\.$/);
      assert.strictEqual(await status(), "in the workspace");
    });
    await test("a pose outside is refused: by which limit and how far", async () => {
      await goTo(66, 208.5); // home, which is lower than the region
      assert.match(await status(), /^refused clearance region, by 40\.\d mm\.$/);
      const rows = await limits();
      assert.deepStrictEqual(rows.map((r) => r.how), ["", "", "", "refuses"]);
      assert.match(rows[3].margin, /^-40\.\d mm$/);
      assert.match(rows[2].margin, /°$/);
      // the edge itself is where it changes
      await goTo(70, 249.5);
      assert.strictEqual(await status(), "in the workspace");
      await goTo(70, 248.5);
      assert.match(await status(), /^refused clearance region, by 0\.5 mm/);
    });
    await test("what is shaded as allowed is what the workspace allows", async () => {
      const wrong = await page.eval(() => {
        let bad = 0, asked = 0;
        const { nx, ny, min, max, cells } = allowed;
        for (let i = 0; i < cells.length; i += 97) {
          const p = [min[0] + (max[0] - min[0]) * (i % nx + 0.5) / nx, min[1] + (max[1] - min[1]) * (Math.floor(i / nx) + 0.5) / ny];
          const r = call("inverse", p[0], p[1], 0, 0);
          if (!r.reachable) { bad += cells[i] !== null; continue; }
          const v = call("check", ...r.solutions[r.chosen].q);
          asked++;
          bad += v.ok !== (cells[i] === ALLOWED) || (!v.ok && v.limit !== cells[i]);
        }
        return [bad, asked];
      });
      assert.strictEqual(wrong[0], 0);
      assert.ok(wrong[1] > 100, wrong[1] + " cells asked about");
    });
    await test("a limit switched off is out of the answers here, and still in the file", async () => {
      await goTo(66, 208.5);
      await page.eval(() => document.querySelectorAll("#limitTable input")[3].click());
      assert.strictEqual(await status(), "inside the 3 limits that are on One limit is switched off here.");
      assert.strictEqual(await page.eval(() => els.limitStatus.firstElementChild.className), "badge warn"); // not green
      assert.match(await page.text("#spaceShare"), /those switched on leave/);
      const rows = await limits();
      assert.strictEqual(rows[3].margin, "off");
      const share = Number(/about (\d+) %/.exec(await page.text("#spaceShare"))[1]);
      assert.ok(share > 12, "only " + share + " % without it");
      assert.strictEqual((await saved()).workspace.limits.length, 4);
      await page.eval(() => document.querySelectorAll("#limitTable input")[3].click());
      assert.match(await status(), /^refused clearance region/);
    });
    await test("a move says which limits it was checked against, when that is not all of them", async () => {
      await usePreset("STEM seat lift");
      await page.click("#startBtn");
      await goTo(70, 260);
      assert.match(await page.text("#moveStatus"), /Straight line: allowed\.Joints together: allowed\.$/);
      await page.eval(() => document.querySelectorAll("#limitTable input")[3].click());
      await goTo(66, 208.5); // out of the one that is off
      assert.match(await page.text("#moveStatus"), /Straight line: allowed by the 3 limits that are on\./);
      await page.eval(() => { for (const i of [0, 1, 2]) document.querySelectorAll("#limitTable input")[i].click(); });
      assert.match(await page.text("#moveStatus"), /allowed by the linkage's stops alone\./);
      await usePreset("Symmetric five-bar");
      await page.click("#startBtn");
      await goTo(110, -300);
      assert.match(await page.text("#moveStatus"), /Straight line: allowed by the linkage alone: no limits are entered\./);
    });
    await test("the calibration error counts without any limits, on the linkage's stops", async () => {
      await usePreset("Lift-drive base middle leg");
      await page.set("#knee_a_on", true);
      await page.set("#knee_a_max", "139");
      assert.strictEqual(await status(), "");
      await page.set("#error_a", "5"); await page.set("#error_b", "5");
      assert.match(await status(), /^refused Past the linkage's stops, by 7\.\d\d°\. No limits are entered: only the linkage's stops and the calibration error count\.$/);
      assert.match(await page.text("#spaceShare"), /they leave (about \d+|less than 1) %/);
      await page.set("#error_a", "-1");
      assert.match(await status(), /^limits not usable .*the joint error must be 0 or more/);
      await usePreset("Lift-drive base corner leg");
      await page.set("#error_a", "5");
      await page.set("#qaNum", "61");
      assert.match(await status(), /^refused Past the linkage's stops/);
    });
    await test("a corner edited as text: the others stay exact, and what is not corners is not taken", async () => {
      await usePreset("STEM seat lift");
      await goTo(66, 208.5);
      await pickLimit(3);
      const area = labelled("Corners, x and y (mm)");
      const text = await page.eval((s) => document.querySelector(s).value, area);
      assert.strictEqual(text.split("\n").length, 36);
      const before = (await saved()).workspace.limits[3].outline;
      await page.set(area, text.replace("88, 249", "88 200").replace("52, 249", "52;200"));
      const after = (await saved()).workspace.limits[3].outline;
      assert.deepStrictEqual(after.map((p, i) => p[0] === before[i][0] && p[1] === before[i][1]).flatMap((same, i) => (same ? [] : [i])), [29, 30]);
      assert.deepStrictEqual(after[29], [0.088, 0.2]);
      assert.strictEqual(await status(), "in the workspace"); // home is in it now
      for (const [bad, line] of [["1, 2\n3", 2], ["1, 2\n\n3, x\n4, 5", 3], ["x, y\n1, 2", 1]]) {
        await page.set(area, bad);
        assert.strictEqual(await page.eval((s) => document.querySelector(s).getAttribute("aria-invalid"), area), "true");
        assert.strictEqual(await page.eval((s) => document.querySelector(s).nextElementSibling.textContent, area),
          "Line " + line + " is not two numbers. The 36 corners from before are still the ones used.");
        // it is not thrown away by looking at another limit, and the list says so
        await pickLimit(0);
        assert.match((await limits())[3].checks, /^tool in 36 corners The corners typed for it cannot be read yet: these are the ones from before\.$/);
        await pickLimit(3);
        assert.strictEqual(await page.eval((s) => document.querySelector(s).value, area), bad);
        assert.strictEqual(await page.eval((s) => document.querySelector(s).getAttribute("aria-invalid"), area), "true");
        assert.deepStrictEqual((await saved()).workspace.limits[3].outline, after);
      }
      await page.set(area, text);
      assert.deepStrictEqual((await saved()).workspace.limits[3].outline, before);
      assert.strictEqual((await limits())[3].checks, "tool in 36 corners");
    });
    await test("a number field left empty shows the number that is still used", async () => {
      const left = (selector) => page.eval((s) => {
        const el = document.querySelector(s);
        el.value = ""; el.dispatchEvent(new Event("input", { bubbles: true }));
        const bad = el.classList.contains("bad");
        el.dispatchEvent(new Event("change", { bubbles: true })); // as the browser does when it is left
        return [bad, el.value];
      }, selector);
      await page.set(labelled("Keep"), "5");
      assert.deepStrictEqual(await left(labelled("Keep")), [true, "5"]);
      assert.strictEqual((await saved()).workspace.limits[3].keep, 0.005);
      await page.set(labelled("Keep"), "0");
      await page.set("#error_a", "0.5");
      assert.strictEqual((await left("#error_a"))[1], "0.5");
      assert.ok(Math.abs((await saved()).workspace.joint_error[0] - 0.5 * Math.PI / 180) < 1e-12);
      await page.set("#error_a", "0");
    });
    await test("corners dragged in the drawing: moved, added in an edge, and removed", async () => {
      const outline = () => page.eval(() => selected.outline.map((p) => p.slice()));
      await goTo(66, 420); // the tool out of the way
      const before = await outline();
      await drag("view", before[4], [-0.10, 0.52]);
      let now = await outline();
      near(now[4][0], -0.10, 0.002, "x"); near(now[4][1], 0.52, 0.002, "y");
      assert.strictEqual(now.length, 36);
      near(parseFloat(await page.eval((s) => document.querySelector(s).value.split("\n")[4], labelled("Corners, x and y (mm)"))), -100, 2, "in the text");
      // pressed beside it, it does not jump to the pointer: not for a click, nor when dragged
      const beside = [now[4][0] + 0.006, now[4][1]];
      await drag("view", beside, [beside[0] + 0.001, beside[1]], 1);
      assert.deepStrictEqual((await outline())[4], now[4]);
      await drag("view", beside, [beside[0] - 0.05, beside[1]]);
      near((await outline())[4][0], now[4][0] - 0.05, 0.002, "it keeps its distance");
      await page.click("#undoBtn");
      assert.deepStrictEqual((await outline())[4], now[4]);
      const middle = [(now[4][0] + now[5][0]) / 2, (now[4][1] + now[5][1]) / 2];
      await drag("view", middle, middle, 1); // a click only
      assert.strictEqual((await outline()).length, 36);
      await drag("view", middle, [-0.12, 0.62]);
      now = await outline();
      assert.strictEqual(now.length, 37);
      near(now[5][1], 0.62, 0.002, "the new one");
      await page.eval((p) => {
        const r = els.view.getBoundingClientRect(), [x, y] = toScreen(p);
        els.view.dispatchEvent(new MouseEvent("dblclick", { clientX: r.left + x, clientY: r.top + y }));
      }, now[5]);
      assert.strictEqual((await outline()).length, 36);
      // each is a step to go back: the corner removed, the one added, and the first drag
      await page.click("#undoBtn");
      assert.strictEqual((await outline()).length, 37);
      await page.click("#undoBtn");
      assert.strictEqual((await outline()).length, 36);
      await page.eval(() => document.body.dispatchEvent(new KeyboardEvent("keydown", { key: "z", ctrlKey: true, bubbles: true })));
      assert.deepStrictEqual(await outline(), before);
      const tool = await page.eval(() => pose.tool);
      near(tool[1], 0.42, 1e-6, "the tool was not dragged");
    });
    await test("joint angles: the bench study's corners are dragged there, and both joints", async () => {
      await usePreset("STEM seat lift");
      await pickLimit(2);
      const corner = await page.eval(() => selected.outline[0].slice());
      await drag("jointView", corner, [corner[0] + 0.1, corner[1] + 0.1]);
      const moved = await page.eval(() => selected.outline[0].slice());
      near(moved[0], corner[0] + 0.1, 0.01, "q_A"); near(moved[1], corner[1] + 0.1, 0.01, "q_B");
      // the pose is dragged from where it is, also where it is on an edge of the outline
      const edge = await page.eval(() => { const [a, b] = [selected.outline[1], selected.outline[2]]; return [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2]; });
      await page.set("#qaNum", String(edge[0] * 180 / Math.PI)); await page.set("#qbNum", String(edge[1] * 180 / Math.PI));
      await drag("jointView", edge, [0.8, 2.6]);
      assert.strictEqual(await page.eval(() => selected.outline.length), 6);
      near(await page.eval(() => num(els.qaNum) * DEG), 0.8, 0.001, "q_A");
      await page.click("#limitTable button"); // another limit: no corners in the way
      await drag("jointView", [0.8, 2.6], [0.5, 2.45]);
      const q = await page.eval(() => [num(els.qaNum) * DEG, num(els.qbNum) * DEG]);
      near(q[0], 0.5, 0.001, "q_A"); near(q[1], 2.45, 0.001, "q_B");
      // the view is of the poses this one can go to
      assert.ok(await page.eval(() => on(jointView, () => { const [x, y] = toScreen(nearView(q)); return x > 0 && y > 0 && x < W() && y < H(); })));
    });
    await test("joint angles: nothing is left of a geometry that is not usable", async () => {
      await usePreset("STEM seat lift");
      const green = () => page.eval(() => {
        const c = els.jointView, d = c.getContext("2d").getImageData(0, 0, c.width, c.height).data;
        let n = 0;
        for (let i = 0; i < d.length; i += 4) if (d[i + 1] > d[i] + 25 && d[i + 1] > d[i + 2] + 25) n++;
        return n;
      });
      assert.ok(await green() > 1000);
      await page.set("#proximal_a", "");
      assert.match(await page.text("#geomStatus"), /not usable/);
      assert.strictEqual(await green(), 0);
      await page.click("#undoBtn");
      assert.ok(await green() > 1000);
    });
    await test("zoomed in, the shading is as fine as the view; and the zoom has its bounds", async () => {
      const wheel = (canvas, at, turns) => page.eval((id, p, n) => {
        const r = els[id].getBoundingClientRect(), [x, y] = on(id === "view" ? planeView : jointView, () => toScreen(p));
        for (let i = 0; i < Math.abs(n); i++) els[id].dispatchEvent(new WheelEvent("wheel", { clientX: r.left + x, clientY: r.top + y, deltaY: n > 0 ? -100 : 100, cancelable: true }));
      }, canvas, at, turns);
      const rest = () => new Promise((done) => setTimeout(done, 150)); // the finer cells come when it rests
      const cell = () => page.eval(() => (shown.reach.max[0] - shown.reach.min[0]) / shown.reach.nx);
      near(await cell(), 0.007, 0.001, "a cell");
      await wheel("view", [0.07, 0.249], 20);
      await rest();
      assert.ok(await cell() < 0.001, "a cell " + await cell() + " m wide");
      // the edge drawn is where the limit is, to a cell
      const edge = await page.eval(() => {
        const g = shown.allowed, c = Math.floor((0.07 - g.min[0]) / (g.max[0] - g.min[0]) * g.nx);
        let r = 0;
        while (g.cells[r * g.nx + c] !== ALLOWED) r++;
        return g.min[1] + (g.max[1] - g.min[1]) * r / g.ny;
      });
      near(edge, 0.249, 0.001, "the edge");
      for (const n of [400, -800]) for (const [canvas, at] of [["view", [0.07, 0.249]], ["jointView", [0.7, 2.5]]]) await wheel(canvas, at, n);
      await rest();
      assert.ok(await page.eval(() => [planeView, jointView].every((v) => v.scale > 0.1 && v.scale < 1e7 && isFinite(v.cx))));
      await page.click("#fitBtn");
      near(await cell(), 0.007, 0.001, "a cell");
      // over a geometry that is not usable, which has no size, it does nothing
      await page.set("#proximal_a", "");
      const scales = () => page.eval(() => [planeView.scale, jointView.scale]);
      const fitted = await scales();
      for (const canvas of ["view", "jointView"]) await wheel(canvas, [0.07, 0.249], 3);
      assert.deepStrictEqual(await scales(), fitted);
      await page.click("#undoBtn");
    });
    await test("two fingers zoom and pan, and do not move the tool", async () => {
      const [before, scale, after, now] = await page.eval(() => {
        const r = els.view.getBoundingClientRect(), tool = pose.tool.slice(), scale = planeView.scale, middle = toWorld(300, 250);
        const fire = (type, id, x, y) => els.view.dispatchEvent(new PointerEvent(type, { pointerId: id, pointerType: "touch", clientX: r.left + x, clientY: r.top + y, bubbles: true }));
        fire("pointerdown", 1, 250, 250); fire("pointerdown", 2, 350, 250);
        for (let k = 1; k <= 10; k++) { fire("pointermove", 1, 250 - 5 * k, 250); fire("pointermove", 2, 350 + 5 * k, 250); }
        fire("pointerup", 1, 200, 250); fire("pointermove", 2, 420, 260); fire("pointerup", 2, 420, 260);
        const at = toScreen(middle);
        return [tool, scale, [pose.tool.slice(), at], planeView.scale];
      });
      near(now / scale, 2, 0.01, "zoom");
      assert.deepStrictEqual(after[0], before);
      near(after[1][0], 300, 1, "the middle stays"); near(after[1][1], 250, 1, "the middle stays");
      // one finger still drags the tool there
      const tool = await page.eval(() => {
        const r = els.view.getBoundingClientRect(), [x, y] = toScreen([0.05, 0.4]);
        for (const type of ["pointerdown", "pointerup"]) els.view.dispatchEvent(new PointerEvent(type, { pointerId: 1, pointerType: "touch", clientX: r.left + x, clientY: r.top + y, bubbles: true }));
        return pose.tool;
      });
      near(tool[0], 0.05, 1e-6, "x"); near(tool[1], 0.4, 1e-6, "y");
      await page.click("#fitBtn");
    });
    await test("one of each type can be added to a five-bar and a four-bar, usable as it is", async () => {
      for (const [preset, types] of [["Lift-drive base middle leg", 7], ["Crank-rocker", 6]]) {
        await usePreset(preset);
        assert.strictEqual((await limits()).length, 0);
        assert.strictEqual(await status(), "");
        const options = await page.eval(() => [...els.addType.options].map((o) => o.value));
        assert.strictEqual(options.length, types, preset);
        for (const [i, type] of options.entries()) {
          await page.set("#addType", type);
          await page.click("#addBtn");
          const rows = await limits();
          assert.strictEqual(rows.length, i + 1);
          assert.strictEqual(rows[i].how, "picked", type + " on " + preset + ": " + JSON.stringify(rows[i]));
          assert.doesNotMatch(rows[i].checks, /Not usable/);
          assert.strictEqual(await page.eval(() => els.editor.hidden), false);
          assert.strictEqual(await page.eval(() => els.addType.value), type); // for another of the same
        }
        assert.match(await status(), /^in the workspace/, preset);
        // and all of them survive the file
        const file = await saved();
        assert.deepStrictEqual(file.workspace.limits.map((l) => l.type), options);
        await page.eval((t) => loadText(t, "a test"), JSON.stringify(file));
        assert.deepStrictEqual(await saved(), file);
      }
      // the usual name of a joint's travel says which joint it is
      await usePreset("Lift-drive base middle leg");
      await page.set("#addType", "joint_range");
      await page.click("#addBtn");
      await page.set(labelled("Joint"), "1");
      assert.strictEqual((await limits())[0].name, "q_B's travel");
    });
    await test("a part stays where it is drawn when it is put on another link", async () => {
      await usePreset("Symmetric five-bar with limits");
      await pickLimit(2);
      const corners = () => page.eval(() => { const f = verdict.bodies[selected.b.body]; return selected.b.outline.map((p) => toPlane(f, p)); });
      const before = await corners();
      await page.set(labelled("Part B is on"), "proximal_b");
      const file = (await saved()).workspace.limits[2];
      assert.strictEqual(file.b.body, "proximal_b");
      assert.ok(Math.abs(file.b.outline[0][0] - before[0][0]) > 0.05, "in the link's own frame now");
      (await corners()).forEach((p, i) => { near(p[0], before[i][0], 1e-8, "x"); near(p[1], before[i][1], 1e-8, "y"); });
      assert.match(await page.eval((s) => document.querySelector(s).value, labelled("Part B's corners (mm)")), new RegExp("^" + +(file.b.outline[0][0] * 1000).toFixed(4)));
    });
    await test("a limit that is not usable refuses everything, and says what is wrong", async () => {
      await page.set(labelled("Part B is on"), "distal_a");
      assert.match(await status(), /^limits not usable Every pose is refused until this is right: link A to post: both parts are on one body, so the gap never changes\.$/);
      const rows = await limits();
      assert.match(rows[2].checks, /^Not usable: both parts are on one body/);
      assert.ok(rows[2].how.includes("unusable"));
      assert.strictEqual(await page.eval(() => allowed.cells.filter((v) => v === ALLOWED).length), 0);
      await page.set(labelled("Part B is on"), "ground");
      assert.strictEqual(await status(), "in the workspace");
      await page.set("#error_a", "-1");
      assert.match(await status(), /the joint error must be 0 or more/);
      await page.set("#error_a", "0.5");
    });
    await test("the rest of the workspace: calibration error, the middle of the travel, the step", async () => {
      const share = async () => Number(/about (\d+) %/.exec(await page.text("#spaceShare"))[1]);
      const small = await share();
      await page.set("#error_a", "5"); await page.set("#error_b", "5");
      assert.ok(await share() < small - 3, "a larger error leaves less");
      await page.set("#error_a", "0"); await page.set("#error_b", "0");
      await page.set("#center_on", true);
      await page.set("#center_a", "-150");
      await page.set("#max_step", "0.5");
      const w = (await saved()).workspace;
      assert.deepStrictEqual(w.joint_error, [0, 0]);
      near(w.center[0], -150 * Math.PI / 180, 1e-12, "center");
      near(w.max_step, 0.5 * Math.PI / 180, 1e-12, "max_step");
      await page.set("#center_on", false);
      assert.ok(!("center" in (await saved()).workspace));
    });
    await test("deleting a limit, and undoing it", async () => {
      const before = (await saved()).workspace.limits;
      await pickLimit(1);
      await page.eval(() => [...document.querySelectorAll("#editor button")].find((b) => b.textContent === "Delete").click());
      assert.deepStrictEqual((await limits()).map((l) => l.name), ["too near singular", "link A to post", "too heavy to hold"]);
      assert.strictEqual(await page.text("#limitNote"), "Deleted “bench”. Undo brings it back.");
      await page.click("#undoBtn");
      assert.deepStrictEqual((await saved()).workspace.limits, before);
      assert.strictEqual(await page.eval(() => selected.name), "bench"); // as it was, being edited
      await page.eval(() => [...document.querySelectorAll("#editor button")].find((b) => b.textContent === "Move up").click());
      assert.deepStrictEqual((await limits()).map((l) => l.name).slice(0, 2), ["bench", "too near singular"]);
    });
    await test("undo takes back another preset or file, with all that was worked on", async () => {
      await usePreset("STEM seat lift");
      await page.set("#name", "mine");
      await pickLimit(3);
      await page.set(labelled("Keep"), "33");
      assert.strictEqual(await page.eval(() => els.preset.value), ""); // not the preset's any more
      assert.strictEqual(await page.text("#presetDesc"), "Edited from “STEM seat lift”.");
      const mine = await saved();
      await usePreset("Crank-rocker");
      await page.eval((t) => loadText(t, "a file"), JSON.stringify(Object.assign({}, mine, { name: "theirs", workspace: null })));
      assert.strictEqual((await limits()).length, 0);
      await page.click("#undoBtn");
      assert.strictEqual(await page.eval(() => geometry.type + els.preset.selectedOptions[0].textContent), "four_barCrank-rocker");
      await page.click("#undoBtn");
      assert.deepStrictEqual(await saved(), mine);
      assert.strictEqual(await page.eval((s) => document.querySelector(s).value, labelled("Keep")), "33");
      assert.strictEqual(await page.text("#presetDesc"), "Edited from “STEM seat lift”.");
      // typing in one field is one step
      for (const v of ["3", "33", "334"]) await page.set("#proximal_a", v);
      await page.click("#undoBtn");
      assert.deepStrictEqual(await saved(), mine);
      // and can be made again, until something else is changed
      await page.click("#redoBtn");
      near((await saved()).proximal_a, 0.334, 1e-12, "made again");
      await page.eval(() => document.body.dispatchEvent(new KeyboardEvent("keydown", { key: "z", ctrlKey: true, bubbles: true })));
      await page.eval(() => document.body.dispatchEvent(new KeyboardEvent("keydown", { key: "Z", ctrlKey: true, shiftKey: true, bubbles: true })));
      near((await saved()).proximal_a, 0.334, 1e-12, "made again");
      await page.click("#undoBtn");
      await page.set("#distal_a", "171");
      assert.strictEqual(await page.eval(() => els.redoBtn.disabled), true);
      // the same field again after an undo is a step of its own
      const select = (v) => page.eval((x) => { els.closure.value = x; els.closure.dispatchEvent(new Event("change", { bubbles: true })); }, v);
      await select("left");
      await page.eval(() => document.body.dispatchEvent(new KeyboardEvent("keydown", { key: "z", ctrlKey: true, bubbles: true })));
      await select("left");
      await page.click("#undoBtn");
      const now = await saved();
      assert.deepStrictEqual([now.closure, now.distal_a], ["right", 0.171]);
    });
    await test("undo keeps the limits that are on, and the pose and start of the machine it is", async () => {
      await usePreset("STEM seat lift");
      const toggle = (i) => page.eval((n) => document.querySelectorAll("#limitTable input")[n].click(), i);
      await toggle(3);
      await page.set("#name", "mine");
      await toggle(3);
      await goTo(66, 208.5);
      await page.click("#undoBtn");
      assert.match(await status(), /^refused clearance region, by 40\.\d mm\.$/); // not switched off again
      // one that comes back is as it was when it was deleted
      await toggle(1);
      await pickLimit(1);
      await page.eval(() => [...document.querySelectorAll("#editor button")].find((b) => b.textContent === "Delete").click());
      await page.click("#undoBtn");
      assert.deepStrictEqual((await limits()).map((l) => l.on), [true, false, true, true]);
      // another machine of the same type
      await usePreset("Lift-drive base middle leg");
      await page.click("#startBtn");
      await page.click("#undoBtn");
      assert.strictEqual(await page.eval(() => geometry.name), "STEM seat lift");
      assert.strictEqual(await page.eval(() => !!pose && moveFrom === null), true);
      assert.strictEqual(await page.text("#poseStatus"), "");
    });
    await test("a reload with an empty field brings back the last geometry that could be used", async () => {
      await usePreset("STEM seat lift");
      await page.set("#name", "mine");
      await page.set("#pivot_bx", "171");
      await page.set("#pivot_bx", "");
      await pickLimit(3);
      await page.set(labelled("Keep"), "25"); // which is kept all the same
      const mine = await saved();
      mine.pivot_b = [0.171, 0];
      assert.match(await page.text("#geomStatus"), /not usable/);
      const again = async () => { await page.eval(() => { delete document.body.dataset.ready; location.reload(); }); await ready(); };
      await again();
      assert.deepStrictEqual(await saved(), mine);
      // one that cannot be read is said so, and kept
      const text = '{"format":"espp.linkage/1","type":"later","name":"x"}';
      await page.eval((t) => localStorage.setItem(STORAGE_KEY, t), text);
      await again();
      assert.match(await page.text("#presetDesc"), /^Your last geometry could not be opened \(.*"later".*\)\. A copy is kept in this browser's storage, as espp\.linkage_console\.geometry\.unread\. prototype-fw STEM_V3/);
      assert.strictEqual(await page.eval(() => localStorage.getItem(STORAGE_KEY + ".unread")), text);
    });
    await test("out of reach: what is said of the workspace is of the last pose, and says so", async () => {
      await usePreset("STEM seat lift");
      await page.click("#startBtn");
      await goTo(2000, 2000);
      assert.match(await page.text("#moveStatus"), /^From .* mm, the last pose: what was asked for is out of reach\./);
      assert.match(await page.text("#poseStatus"), /^Out of reach/);
      assert.strictEqual(await status(), "in the workspace That is the last pose, which is still shown.");
      assert.strictEqual(await page.eval(() => els.limitStatus.firstElementChild.className.trim()), "badge");
      await goTo(66, 420);
      assert.strictEqual(await status(), "in the workspace");
      await page.click("#clearBtn");
    });
    await test("a move: allowed in a straight line, stopped with the joints together, and where", async () => {
      await usePreset("Symmetric five-bar with limits");
      await page.click("#startBtn");
      await goTo(-130, -180);
      const said = await page.text("#moveStatus");
      assert.match(said, /From \(100\.0, -308\.4\) to \(-130\.0, -180\.0\) mm/);
      assert.match(said, /Straight line: allowed\./);
      assert.match(said, /Joints together: stops after \d\d %, at \(-?\d+\.\d, -?\d+\.\d\): link A to post\./);
      assert.strictEqual(await page.eval(() => moves.joints.fraction > 0.3 && moves.joints.fraction < 0.7), true);
      await page.click("#clearBtn");
      assert.match(await page.text("#moveStatus"), /Set a start/);
      assert.strictEqual(await page.eval(() => moves), null);
      // found outside: it may come back in, and not go further out
      await usePreset("STEM seat lift");
      await goTo(66, 208.5);
      await page.click("#startBtn");
      await goTo(66, 300);
      assert.match(await page.text("#moveStatus"), /Straight line: allowed: it comes back in\./);
      await goTo(66, 230);
      assert.match(await page.text("#moveStatus"), /Straight line: allowed: back towards the workspace, and still outside at the end\./);
      await goTo(66, 190);
      assert.match(await page.text("#moveStatus"), /Straight line: stops after 0 %.*clearance region/);
      // stopped where it starts, it still ends at the pose shown
      await page.set("#qaNum", "-20.975"); await page.set("#qbNum", "143.88");
      const [to, fraction] = await page.eval(() => [moves.joints.to.map((v) => v / DEG), moves.joints.fraction]);
      assert.strictEqual(fraction, 0);
      near(to[0], -20.975, 1e-6, "q_A"); near(to[1], 143.88, 1e-6, "q_B");
    });
    await test("four-bar: what its limits leave of the crank's travel, refused past it, and a move", async () => {
      await usePreset("Lift-drive base corner leg");
      await page.set("#addType", "joint_range");
      await page.click("#addBtn");
      await page.set(labelled("Lowest angle (deg)"), "90");
      await page.set(labelled("Highest angle (deg)"), "180");
      assert.match(await page.text("#spaceShare"), /every 0\.5° of the crank, they leave about 4[34567] %/); // 90 of its 204 degrees
      await page.set("#qaNum", "100");
      assert.strictEqual(await status(), "in the workspace");
      await page.click("#startBtn");
      await page.set("#qaNum", "200");
      assert.match(await status(), /^refused q's travel, by 20\.00°\.$/);
      assert.match(await page.text("#moveStatus"), /The crank turning: stops after 80 %.*q's travel/);
      await page.set("#qaNum", "50");
      assert.match(await status(), /^refused Past the linkage's stops, by 9\.6\d°\.$/);
    });
    await test("the README's example is a file it opens, and is usable", async () => {
      const readme = fs.readFileSync(path.join(web, "..", "README.md"), "utf8");
      const examples = [...readme.matchAll(/```json\n([\s\S]*?)```/g)].map((m) => JSON.parse(m[1]));
      const whole = examples.filter((e) => e.format === "espp.linkage/1");
      assert.ok(whole.length >= 2 && whole.some((e) => e.workspace), whole.length + " files");
      for (const file of whole) {
        await page.eval((t) => loadText(t, "the README"), JSON.stringify(file));
        assert.match(await page.text("#geomStatus"), /^usable/);
        if (!file.workspace) continue;
        assert.ok((await limits()).every((l) => !l.how.includes("unusable")), JSON.stringify(await limits()));
        assert.strictEqual((await saved()).workspace.limits.length, file.workspace.limits.length);
      }
    });
    await test("a file with a limit this does not know is not opened, and says why", async () => {
      await usePreset("Crank-rocker");
      const before = await saved();
      const open = (workspace) => page.eval((t) => { try { loadText(t, "a test"); return null; } catch (e) { return e.message; } }, JSON.stringify(Object.assign({}, before, { workspace })));
      assert.match(await open({ limits: [{ name: "cable", type: "cable_length", max: 1 }] }), /its workspace cannot be read: limit 1 \(cable\): "cable_length" is not a type of limit/);
      assert.match(await open({ limits: [{ name: "x", type: "conditioning", holding: 0.5, holding_max: 1 }] }), /"holding_max" is not something this version knows/);
      assert.deepStrictEqual(await saved(), before);
      // a key given twice, of which a browser would keep the last: the limits would be gone
      const text = JSON.stringify(Object.assign({}, before, { workspace: { limits: [{ type: "conditioning", holding: 0.6 }] } }));
      for (const twice of [text.replace(/\}\]\}\}$/, '}],"limits":[]}}'), text.replace(/\}$/, ',"workspace":{}}'), text.replace('"holding":0.6', '"holding":0.6,"holding":0')]) {
        JSON.parse(twice); // which JavaScript does not mind
        const why = await page.eval((t) => { try { loadText(t, "a test"); return null; } catch (e) { return e.message; } }, twice);
        assert.match(why, /^"(limits|workspace|holding)" is in it twice$/);
      }
      assert.deepStrictEqual(await saved(), before);
      assert.strictEqual(await open(null), null); // none at all is fine
      assert.strictEqual(await page.eval(() => els.fileNote.hidden), true);
      // a stop or a workspace under another name limits nothing: it is kept, and said
      const near_miss = Object.assign({}, before, { Workspace: { limits: [] }, knee_a: [0, 1] });
      await page.eval((t) => loadText(t, "a test"), JSON.stringify(near_miss));
      assert.strictEqual(await page.text("#fileNote"), "Not used here, and kept in the file: “Workspace”, “knee_a”.");
      assert.deepStrictEqual(await saved(), near_miss);
      await usePreset("Crank-rocker");
      assert.strictEqual(await page.eval(() => els.fileNote.hidden), true);
    });
    await test("in float, and after a reload: the same limits", async () => {
      await usePreset("STEM seat lift");
      await pickLimit(3);
      await page.set(labelled("Keep"), "10");
      await page.set("#precision", "float");
      assert.match(await page.text("#spaceShare"), /leave about (9|10) %/);
      await goTo(66, 208.5);
      assert.match(await status(), /^refused clearance region, by 50\.\d mm\.$/);
      const file = await saved();
      await page.eval(() => { delete document.body.dataset.ready; location.reload(); });
      await ready();
      assert.strictEqual(await page.text("#presetDesc"), "Your last geometry.");
      assert.deepStrictEqual(await saved(), file);
      assert.strictEqual((await limits()).length, 4);
      assert.strictEqual(await status(), "in the workspace"); // it starts in the middle of what is left
      await page.set("#precision", "double");
    });
    await test("no script errors", async () => assert.deepStrictEqual(page.errors, []));
  } finally { await page.close(); }
  console.log(passed + " passed");
})().catch((e) => { console.log("FAIL " + (e && e.stack ? e.stack : e)); process.exit(1); });
