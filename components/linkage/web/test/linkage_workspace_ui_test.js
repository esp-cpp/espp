#!/usr/bin/env node
// The Linkage Console's workspace in headless Chrome, with its WebAssembly module
// (espp::Workspace, components/linkage/console/workspace_console.hpp): the STEM seat's
// limits come with its preset and leave the part of its reach the firmware allows; a
// pose outside is refused, by which limit and how far; a limit switched off is still in the
// file; one of each type can be added to either type of linkage and is usable as it is;
// corners are edited as text and by dragging them in the drawings, a part stays where
// it is when it is put on another link, and what is wrong with a limit is said; moves are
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
      assert.match(await page.text("#spaceShare"), /leave about 11 % of it/);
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
      assert.match(await status(), /^in the workspace One limit is switched off here\.$/);
      const rows = await limits();
      assert.strictEqual(rows[3].margin, "off");
      const share = Number(/about (\d+) %/.exec(await page.text("#spaceShare"))[1]);
      assert.ok(share > 12, "only " + share + " % without it");
      assert.strictEqual((await saved()).workspace.limits.length, 4);
      await page.eval(() => document.querySelectorAll("#limitTable input")[3].click());
      assert.match(await status(), /^refused clearance region/);
    });
    await test("a corner edited as text: the others stay exact, and what is not corners is not taken", async () => {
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
      for (const bad of ["1, 2\n3", "1, 2\n3, x\n4, 5"]) {
        await page.set(area, bad);
        assert.ok(await page.eval((s) => document.querySelector(s).classList.contains("bad"), area), bad);
        assert.deepStrictEqual((await saved()).workspace.limits[3].outline, after);
      }
      await page.set(area, text);
      assert.deepStrictEqual((await saved()).workspace.limits[3].outline, before);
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
      await page.click("#limitTable button"); // another limit: no corners in the way
      await drag("jointView", [0.8, 2.6], [0.5, 2.45]);
      const q = await page.eval(() => [num(els.qaNum) * DEG, num(els.qbNum) * DEG]);
      near(q[0], 0.5, 0.001, "q_A"); near(q[1], 2.45, 0.001, "q_B");
      // the view is of the poses this one can go to
      assert.ok(await page.eval(() => on(jointView, () => { const [x, y] = toScreen(nearView(q)); return x > 0 && y > 0 && x < W() && y < H(); })));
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
        }
        assert.match(await status(), /^in the workspace/, preset);
        // and all of them survive the file
        const file = await saved();
        assert.deepStrictEqual(file.workspace.limits.map((l) => l.type), options);
        await page.eval((t) => loadText(t, "a test"), JSON.stringify(file));
        assert.deepStrictEqual(await saved(), file);
      }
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
      await page.click("#limitNote button");
      assert.deepStrictEqual((await saved()).workspace.limits, before);
      await page.eval(() => [...document.querySelectorAll("#editor button")].find((b) => b.textContent === "Move up").click());
      assert.deepStrictEqual((await limits()).map((l) => l.name).slice(0, 2), ["bench", "too near singular"]);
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
    });
    await test("four-bar: what its limits leave of the crank's travel, refused past it, and a move", async () => {
      await usePreset("Lift-drive base corner leg");
      await page.set("#addType", "joint_range");
      await page.click("#addBtn");
      await page.set(labelled("Lowest angle (deg)"), "90");
      await page.set(labelled("Highest angle (deg)"), "180");
      assert.match(await page.text("#spaceShare"), /about 4[34567] % of the crank's travel/); // 90 of its 204 degrees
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
      assert.strictEqual(await open(null), null); // none at all is fine
    });
    await test("in float, and after a reload: the same limits", async () => {
      await usePreset("STEM seat lift");
      await pickLimit(3);
      await page.set(labelled("Keep"), "10");
      await page.set("#precision", "float");
      assert.match(await page.text("#spaceShare"), /leave about (9|10) % of it/);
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
