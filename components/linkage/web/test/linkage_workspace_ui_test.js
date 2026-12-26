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
// is not opened. What is drawn is checked against the solver, every field of the editor
// against the file, and a page that fails says so. And the page has no script errors.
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
  const ready = () => page.waitFor(() => !!document.body && document.body.dataset.ready === "linkage-console", 20000, "the module"); // (there is no body for a moment in a reload)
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
  // everything one render draws: [{canvas: "view" | "jointView" | "layer", how: "stroke" | "fill" | "box",
  // style, width, dashed, points: [[x, y]] in the drawing's units, arcs: [{at, r, from, to, back}]}]
  const drawn = () => page.eval(() => {
    const P = CanvasRenderingContext2D.prototype, was = {}, out = [], paths = new Map();
    const names = ["beginPath", "moveTo", "lineTo", "arc", "stroke", "fill", "strokeRect"];
    const which = (c) => (c.canvas === els.view ? "view" : c.canvas === els.jointView ? "jointView" : "layer");
    const world = (c, x, y) => on(which(c) === "jointView" ? jointView : view, () => toWorld(x, y));
    const put = (c, how, path) => out.push(Object.assign({ canvas: which(c), how, style: how === "fill" ? c.fillStyle : c.strokeStyle, width: c.lineWidth, dashed: c.getLineDash().length > 0 }, path));
    for (const n of names) was[n] = P[n];
    P.beginPath = function () { paths.set(this, { points: [], arcs: [] }); return was.beginPath.call(this); };
    for (const n of ["moveTo", "lineTo"]) P[n] = function (x, y) { paths.get(this).points.push(world(this, x, y)); return was[n].call(this, x, y); };
    P.arc = function (x, y, r, from, to, back) { paths.get(this).arcs.push({ at: world(this, x, y), r: r / view.scale, from, to, back: !!back }); return was.arc.call(this, x, y, r, from, to, back); };
    for (const n of ["stroke", "fill"]) P[n] = function () { put(this, n, paths.get(this)); return was[n].call(this); };
    P.strokeRect = function (x, y, w, h) { put(this, "box", { points: [world(this, x + w / 2, y + h / 2)], arcs: [] }); return was.strokeRect.call(this, x, y, w, h); };
    try { render(); } finally { for (const n of names) P[n] = was[n]; }
    return out;
  });
  const colour = (name) => page.eval((n) => { const c = document.createElement("canvas").getContext("2d"); c.fillStyle = css(n); return c.fillStyle; }, name);
  const nearPoint = (a, b, tol, what) => { near(a[0], b[0], tol, what + " x"); near(a[1], b[1], tol, what + " y"); };
  try {
    await ready();
    await test("the STEM's limits come with it, and leave 11 % of its reach", async () => {
      await usePreset("STEM seat lift");
      const rows = await limits();
      assert.deepStrictEqual(rows.map((r) => r.name), ["knee B's pin on crank A", "knee A's pin on crank B", "bench study", "clearance region"]);
      assert.ok(rows.every((r) => r.on && r.how === ""), JSON.stringify(rows));
      assert.match(await page.text("#spaceShare"), /^Of the poses looked at, 7\.0 mm apart, they leave about 11\.\d %\.$/);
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
    await test("a tool position that is typed is not what the badge is about until it is solved for", async () => {
      await usePreset("STEM seat lift");
      await page.eval(() => { els.tx.value = "-150"; els.tx.dispatchEvent(new Event("input", { bubbles: true })); });
      assert.strictEqual(await status(), "in the workspace That is the pose shown: the tool position typed is not solved for yet.");
      assert.strictEqual(await page.eval(() => els.limitStatus.firstElementChild.className.trim()), "badge");
      await goTo(-150, 300);
      assert.match(await status(), /^refused bench study, by 20\.5\d°\.$/);
      // one a hair past the reach is solved to the nearest pose, and that is what was asked for
      const edge = await page.eval(() => { let lo = 0.5, hi = 0.7; for (let i = 0; i < 60; i++) { const y = (lo + hi) / 2; if (call("inverse", 0.05, y, 0, 0).reachable) lo = y; else hi = y; } return lo; });
      await page.eval((y) => { target = [0.05, y + 1e-5]; els.tx.value = "50"; els.ty.value = String((y + 1e-5) * 1000); pose = call("forward", ...call("inverse", 0.05, y - 1e-4, 0, 0).solutions[0].q, 0, 0).pose; renderWorkspace(); }, edge);
      assert.doesNotMatch(await status(), /not solved for yet/);
      await goTo(66.123, 300); // (shown to a hundredth, and that is no other position)
      assert.strictEqual(await status(), "in the workspace");
      // exactly on an edge it is on it, by nothing
      await pickLimit(3);
      await page.set(labelled("Corners, x and y (mm)"), "0, 250\n300, 250\n300, 500\n0, 500");
      for (const x of [31, 57.3, 112.7]) { await goTo(x, 250); assert.strictEqual((await limits())[3].margin, "0.0 mm"); assert.strictEqual(await status(), "in the workspace"); }
    });
    await test("a pose that is none is refused, and nothing is left of the one before", async () => {
      // right at the edge of the reach inverse() has a pose whose angles, rounded, have none in float
      await page.set("#precision", "float");
      await goTo(-196, 525);
      const [has, ok] = await page.eval(() => [verdict.pose, verdict.ok]);
      assert.deepStrictEqual([has, ok], [false, false], "this shows nothing now: find another such pose");
      assert.strictEqual(await status(), "refused Right at the edge of the reach: rounded, these angles have no pose.");
      assert.strictEqual(await page.eval(() => els.limitStatus.firstElementChild.className), "badge bad");
      assert.deepStrictEqual((await limits()).map((l) => l.margin), ["—", "—", "—", "—"]);
      assert.strictEqual(await page.eval(() => els.startBtn.disabled), true); // nor can a move start there
      await page.set("#precision", "double");
      await goTo(66, 208.5);
      assert.match(await status(), /^refused clearance region/);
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
      const share = Number(/about ([\d.]+) %/.exec(await page.text("#spaceShare"))[1]);
      assert.ok(share > 12, "only " + share + " % without it");
      assert.strictEqual((await saved()).workspace.limits.length, 4);
      await page.eval(() => document.querySelectorAll("#limitTable input")[3].click());
      assert.match(await status(), /^refused clearance region/);
    });
    await test("with an earlier limit off, the others keep their names, margins and shading", async () => {
      await usePreset("STEM seat lift");
      await goTo(66, 208.5);
      const whole = await limits();
      for (const i of [0, 2]) await page.eval((n) => document.querySelectorAll("#limitTable input")[n].click(), i);
      assert.match(await status(), /^refused clearance region, by 40\.\d mm\. 2 limits are switched off here\.$/);
      const rows = await limits();
      assert.deepStrictEqual(rows.map((r) => r.margin), ["off", whole[1].margin, "off", whole[3].margin]);
      assert.deepStrictEqual(rows.map((r) => r.how), ["off", "", "off", "refuses"]);
      await goTo(66, 300);
      await page.click("#startBtn");
      await goTo(66, 208.5);
      assert.match(await page.text("#moveStatus"), /Straight line: stops after \d\d %, at \(66\.0, 249\.\d\): clearance region\./);
      assert.strictEqual(await page.eval(() => els.moveStatus.querySelectorAll(".error").length), 2); // in red
      const [ok, danger] = [await colour("--ok"), await colour("--danger")];
      const line = (await drawn()).filter((d) => d.canvas === "view" && d.how === "stroke" && d.points.length === 2 && [ok, danger].includes(d.style) && d.points.every((p) => Math.abs(p[0] - 0.066) < 1e-6));
      near(line.find((d) => d.style === ok).points[1][1], 0.249, 0.001, "drawn to where it stops");
      near(line.find((d) => d.style === danger).points[1][1], 0.2085, 1e-6, "and the rest");
      // what is shaded for the one picked is where the tool is out of its region: in all of the
      // reach, zoomed in on a part of it, and among the joint angles
      await pickLimit(3);
      const shading = () => page.eval(() => {
        const region = geometry.workspace.limits[3].outline, wrong = [0, 0], seen = [0, 0];
        const within = (p) => { let is = false; region.forEach((a, i) => { const b = region[(i + 1) % region.length]; if ((a[1] > p[1]) !== (b[1] > p[1]) && p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0]) is = !is; }); return is; };
        for (const [n, grid] of [shown.picked, jointsPicked].entries()) for (let i = 0; i < grid.cells.length; i += 7) {
          if (grid.cells[i] === null) continue;
          const at = [0, 1].map((k) => grid.min[k] + (grid.max[k] - grid.min[k]) * ((k ? Math.floor(i / grid.nx) : i % grid.nx) + 0.5) / (k ? grid.ny : grid.nx));
          const tool = n ? call("forward", ...at, 0, 0).pose.tool : at;
          const alpha = grid.image.getContext("2d").getImageData(i % grid.nx, grid.ny - 1 - Math.floor(i / grid.nx), 1, 1).data[3];
          wrong[n] += within(tool) ? alpha > 0 : alpha === 0; seen[n]++;
        }
        return [wrong, seen, shown.reach === reach];
      });
      let [wrong, seen, whole_] = await shading();
      assert.deepStrictEqual(wrong, [0, 0]); assert.ok(seen.every((n) => n > 200) && whole_, JSON.stringify([seen, whole_]));
      await page.eval(() => { Object.assign(planeView, { cx: 0.066, cy: 0.25, scale: planeView.scale * 8 }); computeShown(); render(); });
      [wrong, seen, whole_] = await shading();
      assert.deepStrictEqual(wrong, [0, 0]); assert.ok(seen.every((n) => n > 200) && !whole_, JSON.stringify([seen, whole_]));
      await page.click("#fitBtn");
      await pickLimit(3);
      await page.click("#clearBtn");
      await usePreset("STEM seat lift");
    });
    await test("what is drawn is what is there: the edge, parts, a joint's travel, corners and moves", async () => {
      const [ok, danger, accent] = [await colour("--ok"), await colour("--danger"), await colour("--accent")];
      await usePreset("Symmetric five-bar with limits");
      let all = await drawn();
      // the edge: an answer changes across each piece of it
      const edge = all.filter((d) => d.canvas === "view" && d.how === "stroke" && d.style === ok && d.width === 1.5);
      assert.strictEqual(edge.length, 1);
      const pieces = edge[0].points;
      assert.ok(pieces.length > 400, pieces.length + " points");
      const same = await page.eval((p) => {
        const cell = (reach.max[0] - reach.min[0]) / reach.nx, says = (x, y) => { const r = call("inverse", x, y, 0, 0); return r.reachable && call("check", ...r.solutions[r.chosen].q).ok; };
        let bad = 0;
        for (let i = 0; i < p.length; i += 14) {
          const [a, b] = [p[i], p[i + 1]], m = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2], up = Math.abs(a[0] - b[0]) < 1e-9;
          bad += says(m[0] + (up ? cell / 2 : 0), m[1] + (up ? 0 : cell / 2)) === says(m[0] - (up ? cell / 2 : 0), m[1] - (up ? 0 : cell / 2));
        }
        return bad;
      }, pieces);
      assert.strictEqual(same, 0);
      // a part on a link runs along it; one on the frame is where the file has it
      const pose = await page.eval(() => pose);
      const parts = all.filter((d) => d.canvas === "layer");
      const bar = parts.find((d) => d.how === "stroke" && d.points.length === 2);
      nearPoint(bar.points[0], pose.knee_a, 1e-6, "the bar's start"); nearPoint(bar.points[1], pose.joint, 1e-6, "the bar's end");
      near(bar.width, await page.eval(() => 2 * 0.008 * planeView.scale), 1e-6, "the bar's width");
      const post = parts.find((d) => d.how === "stroke" && d.points.length === 4 && Math.abs(d.points[0][0] + 0.09) < 1e-6);
      nearPoint(post.points[2], [-0.05, -0.25], 1e-6, "the post");
      assert.ok(parts.some((d) => d.how === "fill" && Math.abs(d.points[0][0] + 0.5) < 1e-6), "the bench, a zone, is filled");
      // the corners of the limit picked, where they are
      assert.strictEqual(all.filter((d) => d.how === "box").length, 0);
      await pickLimit(2);
      all = await drawn();
      const handles = all.filter((d) => d.how === "box" && d.canvas === "view");
      assert.strictEqual(handles.length, 6);
      assert.ok(handles.every((d) => d.style === accent));
      nearPoint(handles[0].points[0], pose.knee_a, 1e-6, "a corner"); nearPoint(handles[5].points[0], [-0.09, -0.25], 1e-6, "a corner");
      // a corner of a part on a link is dragged in the link's own frame
      const knee = pose.knee_a, along = [(pose.joint[0] - knee[0]) / 0.25, (pose.joint[1] - knee[1]) / 0.25];
      await page.set(labelled("Part A's corners (mm)"), "50, 0\n200, 0");
      const at = (x, y) => [knee[0] + along[0] * x - along[1] * y, knee[1] + along[1] * x + along[0] * y];
      await drag("view", at(0.05, 0), at(0.08, 0.03));
      const moved = (await saved()).workspace.limits[2].a.outline;
      nearPoint(moved[0], [0.08, 0.03], 0.002, "in the link's frame");
      await page.click("#undoBtn");
      // the last corner of a pin stays, whatever is double-clicked
      await page.set(labelled("Part A's corners (mm)"), "125, 0");
      const remove = (p) => page.eval((w) => { const r = els.view.getBoundingClientRect(), [x, y] = toScreen(w); els.view.dispatchEvent(new MouseEvent("dblclick", { clientX: r.left + x, clientY: r.top + y })); }, p);
      await remove(at(0.125, 0));
      assert.strictEqual((await saved()).workspace.limits[2].a.outline.length, 1);
      // nor is a corner that lies under the tool removed: that is what is dragged there
      await usePreset("Symmetric five-bar with limits");
      await pickLimit(1);
      await page.set(labelled("Corners, x and y (mm)"), "100, -308.4\n400, -600\n-400, -600\n-300, -500");
      await remove([0.1, -0.3084]);
      assert.strictEqual((await saved()).workspace.limits[1].outline.length, 4);
      // a move that is stopped: up to there, and the rest
      await usePreset("Symmetric five-bar with limits");
      await page.click("#startBtn");
      await goTo(-130, -180);
      all = await drawn();
      const { joints: way } = await page.eval(() => moves);
      const ways = all.filter((d) => d.canvas === "view" && d.how === "stroke" && d.points.length > 2 && d.dashed);
      const done = ways.find((d) => d.style === ok), rest = ways.find((d) => d.style === danger);
      nearPoint(done.points[0], [0.1, -0.30844], 1e-4, "from"); nearPoint(done.points.at(-1), way.tool, 0.002, "to where it stops");
      nearPoint(rest.points[0], way.tool, 0.002, "from there"); nearPoint(rest.points.at(-1), [-0.13, -0.18], 1e-4, "to the end");
      const line = all.find((d) => d.canvas === "view" && d.style === ok && d.width === 2.5 && !d.dashed);
      nearPoint(line.points.at(-1), [-0.13, -0.18], 1e-6, "the straight line, all of it");
      // the same in joint angles, where the joints' way is straight
      const turned = all.filter((d) => d.canvas === "jointView" && [ok, danger].includes(d.style) && d.how === "stroke" && d.points.length === 2);
      assert.deepStrictEqual(turned.map((d) => d.style), [ok, danger]);
      const share = (turned[0].points[1][0] - turned[0].points[0][0]) / (turned[1].points[1][0] - turned[0].points[0][0]);
      near(share, way.fraction, 1e-6, "the share of it");
      await page.click("#clearBtn");
      // a joint's travel: an arc about its pivot, counter-clockwise from +x (the screen's y is down)
      await usePreset("Lift-drive base middle leg");
      await page.set("#addType", "joint_range"); await page.click("#addBtn");
      await page.set(labelled("Joint"), "1");
      await page.set(labelled("Lowest angle (deg)"), "-40"); await page.set(labelled("Highest angle (deg)"), "10");
      all = await drawn();
      const arc = all.find((d) => d.canvas === "view" && d.how === "stroke" && d.arcs.length && d.arcs[0].r > 0.05).arcs[0];
      nearPoint(arc.at, [0.065, 0.2607], 1e-9, "pivot B");
      // the grid: a line at each of its steps, over all of the drawing
      const grid = await page.eval((shapes) => {
        const [x0] = toWorld(0, 0), [x1] = toWorld(W(), 0), step = niceStep(60 / view.scale);
        const at = shapes.map((x) => x / step).sort((a, b) => a - b);
        return [at.length, Math.floor(x1 / step) - Math.ceil(x0 / step) + 1, Math.max(...at.map((v) => Math.abs(v - Math.round(v)))) * step * view.scale];
      }, all.filter((d) => d.canvas === "view" && d.how === "stroke" && d.width === 1 && !d.dashed && d.points.length === 2 && d.points[0][0] === d.points[1][0]).map((d) => d.points[0][0]));
      assert.strictEqual(grid[0], grid[1]); assert.ok(grid[2] < 1.01, "a line " + grid[2] + " pixels off");
      near(arc.from, 40 * Math.PI / 180, 1e-9, "from"); near(arc.to, -10 * Math.PI / 180, 1e-9, "to"); assert.strictEqual(arc.back, true);
      // none of it with the limits not shown
      await page.set("#showLimits", false);
      all = await drawn();
      assert.ok(!all.some((d) => d.canvas === "layer" || d.how === "box" || (d.style === ok && d.width === 1.5) || (d.canvas === "view" && d.arcs.some((a) => a.r > 0.05))));
      // and then no pose among the joint angles is said to be allowed, nor painted as if it were
      const legend = () => page.eval(() => [...els.jointView.closest("[data-for]").querySelectorAll(".legend span")].filter((el) => el.offsetParent).map((el) => el.textContent).join("|"));
      assert.match(await legend(), /the links close \(limits not shown\)/); assert.doesNotMatch(await legend(), /allowed|refused/);
      const cell = () => page.eval(() => { render(); const i = joints.cells.findIndex((v) => v === ALLOWED); return [...joints.image.getContext("2d").getImageData(i % joints.nx, joints.ny - 1 - Math.floor(i / joints.nx), 1, 1).data]; });
      const plain = await cell();
      assert.ok(plain[1] - Math.max(plain[0], plain[2]) < 20, "it is green: " + plain);
      await page.set("#showLimits", true);
      assert.match(await legend(), /allowed\|refused/);
      const green = await cell();
      assert.ok(green[1] - Math.max(green[0], green[2]) > 60, "it is not green: " + green);
    });
    await test("a joint region given some turns away is drawn, and dragged, where the pose is", async () => {
      await usePreset("STEM seat lift");
      const file = await saved(), turn = 2 * Math.PI;
      file.workspace.limits[2].outline = file.workspace.limits[2].outline.map((p) => [p[0] + turn, p[1] - turn]);
      file.workspace.center = [0.7, 2.6];
      await page.eval((t) => loadText(t, "a test"), JSON.stringify(file));
      await pickLimit(2);
      const corner = (await saved()).workspace.limits[2].outline[0];
      const box = (await drawn()).find((d) => d.canvas === "jointView" && d.how === "box").points[0];
      const q = await page.eval(() => nearView(q));
      assert.ok(Math.abs(box[0] - q[0]) < 2 && Math.abs(box[1] - q[1]) < 2, JSON.stringify([box, q]));
      assert.ok(await page.eval(() => on(jointView, () => W() / view.scale) < 3), "the view is of the region, not of the turns between");
      await drag("jointView", box, [box[0] + 0.1, box[1] + 0.1]);
      nearPoint((await saved()).workspace.limits[2].outline[0], [corner[0] + 0.1, corner[1] + 0.1], 0.01, "the corner");
    });
    await test("a four-bar's path is dashed where a limit refuses it, and it starts where none does", async () => {
      await usePreset("Crank-rocker");
      const file = Object.assign(await saved(), { workspace: { limits: [{ name: "r", type: "joint_range", joint: 0, range: [2, 2.6] }] } });
      await page.eval((t) => loadText(t, "a test"), JSON.stringify(file));
      assert.strictEqual(await status(), "in the workspace");
      const q = await page.eval(() => q[0]);
      assert.ok(q >= 2 && q <= 2.6, "starts at " + q);
      const danger = await colour("--danger");
      const red = (await drawn()).filter((d) => d.canvas === "view" && d.how === "stroke" && d.style === danger && d.width === 2);
      near(red.length, 720 * (1 - 0.6 / (2 * Math.PI)), 3, "pieces of the turn that are refused");
      assert.ok(red.some((d) => d.dashed));
      // also a stretch of a degree has a dash, wherever it is
      for (let k = 0; k < 6; k++) {
        const short = Object.assign({}, file, { workspace: { limits: [{ name: "r", type: "joint_range", joint: 0, range: [(33 + k / 2) * Math.PI / 180, (391.9 + k / 2) * Math.PI / 180] }] } });
        await page.eval((t) => loadText(t, "a test"), JSON.stringify(short));
        const stretch = (await drawn()).filter((d) => d.canvas === "view" && d.how === "stroke" && d.style === danger && d.width === 2);
        assert.ok(stretch.length >= 2 && stretch.length <= 6 && !stretch[0].dashed, JSON.stringify(stretch.map((d) => d.dashed)));
      }
      // and where the tool passes twice, what is refused is drawn over what is not
      const pieces = (await drawn()).filter((d) => d.canvas === "view" && d.how === "stroke" && d.points.length === 2 && [2, 4].includes(d.width) && d.arcs.length === 0);
      const first = pieces.findIndex((d) => d.style === danger);
      assert.ok(first > 600 && pieces.slice(first).filter((d) => d.width === 4).length === 0, first + " of " + pieces.length);
    });
    await test("a four-bar's path past its stops is grey, with limits or without", async () => {
      await usePreset("Hoeken's straight line");
      await page.set("#showOthers", false);
      await page.set("#travel_on", true); await page.set("#travel_min", "90"); await page.set("#travel_max", "270");
      const grey = await colour("--ghost");
      const past = async () => (await drawn()).filter((d) => d.canvas === "view" && d.how === "stroke" && d.style === grey && d.width === 1.5).length;
      const without = await past();
      near(without, 360, 3, "half of the turn");
      await page.set("#error_a", "0.5");
      assert.strictEqual(await past(), without);
      await page.set("#addType", "joint_range"); await page.click("#addBtn");
      assert.strictEqual(await past(), without);
      await page.set("#showOthers", true);
    });
    await test("parts that overlap when one is not convex: that, as there is no telling how far", async () => {
      await usePreset("Symmetric five-bar");
      const bracket = [[-1, -1], [1, -1], [1, 1], [0.9, 1], [0.9, -0.2], [-1, -0.2]];
      const file = Object.assign(await saved(), { workspace: { limits: [{ name: "bracket", type: "clearance", a: { body: "tool", outline: [[0, 0]], radius: 0.01 }, b: { body: "ground", outline: bracket } }] } });
      await page.eval((t) => loadText(t, "a test"), JSON.stringify(file));
      await goTo(100, -308);
      assert.strictEqual(await status(), "refused bracket: the parts overlap.");
      assert.strictEqual((await limits())[0].margin, "overlap");
    });
    await test("changing the precision asks everything again", async () => {
      await usePreset("Symmetric five-bar");
      const file = await saved();
      for (const k of ["proximal_a", "distal_a", "proximal_b", "distal_b"]) file[k] *= 1e7;
      file.pivot_b[0] *= 1e7;
      file.workspace = { limits: [{ name: "c", type: "conditioning", holding: 0.1 }] };
      await page.eval((t) => loadText(t, "a test"), JSON.stringify(file));
      assert.strictEqual(await status(), "in the workspace");
      await page.set("#precision", "float"); // for which this is too large
      assert.match(await status(), /^limits not usable .*the linkage's size, in its unit of length/);
      await page.set("#precision", "double");
      assert.strictEqual(await status(), "in the workspace");
      await usePreset("STEM seat lift");
    });
    await test("the shading: what is refused is fainter, and grey among the joint angles", async () => {
      await usePreset("STEM seat lift");
      const seen = await page.eval(() => {
        const look = (image, grid, i) => [...image.getContext("2d").getImageData(i % grid.nx, grid.ny - 1 - Math.floor(i / grid.nx), 1, 1).data];
        const pickCell = (cells, is) => cells.findIndex(is);
        render();
        const inside = pickCell(allowed.cells, (v) => v === ALLOWED), out = pickCell(allowed.cells, (v, i) => v >= 0 && reach.cells[i] > 0 && Math.abs(reach.cells[i] - reach.cells[inside]) < 0.3);
        const j = pickCell(joints.cells, (v) => v === ALLOWED), k = pickCell(joints.cells, (v) => v !== null && v >= 0);
        return { inside: look(shown.image, shown.reach, inside), out: look(shown.image, shown.reach, out), j: look(joints.image, joints, j), k: look(joints.image, joints, k) };
      });
      assert.ok(seen.inside[3] > 2 * seen.out[3] && seen.out[3] > 0, JSON.stringify(seen));
      const greener = (c) => c[1] - Math.max(c[0], c[2]);
      assert.ok(greener(seen.j) > 60 && Math.abs(greener(seen.k)) < 40, JSON.stringify(seen));
      // in the other theme's colours when that is changed
      const colours = () => page.eval(() => { const c = (grid) => [...grid.image.getContext("2d").getImageData(0, 0, grid.nx, grid.ny).data]; render(); const g = joints.cells.findIndex((v) => v === ALLOWED), i = 4 * ((joints.ny - 1 - Math.floor(g / joints.nx)) * joints.nx + g % joints.nx); return c(joints).slice(i, i + 4).join(); });
      // (the page is told of it by an event, which comes with a frame: this one after the page's own)
      const now = await page.eval(() => { const dark = matchMedia("(prefers-color-scheme: dark)"); window.themes = 0; dark.addEventListener("change", () => { window.themes++; }); return dark.matches ? "dark" : "light"; });
      const change = async (value) => {
        const n = await page.eval(() => window.themes);
        await page.send("Emulation.setEmulatedMedia", { features: [{ name: "prefers-color-scheme", value }] });
        await page.waitFor((was) => window.themes > was, 10000, "the " + value + " theme", n);
        return colours();
      };
      const first = await colours(), other = await change(now === "dark" ? "light" : "dark");
      assert.notStrictEqual(other, first);
      assert.strictEqual(await change(now), first);
    });
    await test("a move says which limits it was checked against, when that is not all of them", async () => {
      await usePreset("STEM seat lift");
      await page.click("#startBtn");
      await goTo(70, 260);
      assert.match(await page.text("#moveStatus"), /Straight line: allowed, turning q_A 42\.0° → 19\.9°, q_B 147\.0° → 162\.9°\.Joints together: allowed, turning q_A 42\.0° → 19\.9°, q_B 147\.0° → 162\.9°\.On the way what is limited can be up to 7\.4 mm from the poses that are checked/);
      await page.eval(() => document.querySelectorAll("#limitTable input")[3].click());
      await goTo(66, 208.5); // out of the one that is off
      assert.match(await page.text("#moveStatus"), /Straight line: allowed by the 3 limits that are on, turning/);
      await page.eval(() => { for (const i of [0, 1, 2]) document.querySelectorAll("#limitTable input")[i].click(); });
      assert.match(await page.text("#moveStatus"), /allowed by the linkage's stops alone, turning/);
      await usePreset("Symmetric five-bar");
      await page.click("#startBtn");
      await goTo(110, -300);
      assert.match(await page.text("#moveStatus"), /Straight line: allowed by the linkage alone: no limits are entered, turning/);
    });
    await test("the calibration error counts without any limits, on the linkage's stops", async () => {
      await usePreset("Lift-drive base middle leg");
      await page.set("#knee_a_on", true);
      await page.set("#knee_a_max", "139");
      assert.strictEqual(await status(), "");
      await page.set("#error_a", "5"); await page.set("#error_b", "5");
      assert.match(await status(), /^refused Past the linkage's stops, by 7\.\d\d°\. No limits are entered: only the linkage's stops and the calibration error count\.$/);
      assert.match(await page.text("#spaceShare"), /they leave (about [\d.]+|less than 1) %/);
      await page.set("#error_a", "-1");
      assert.match(await status(), /^limits not usable .*the joint error must be from 0 to 180 degrees/);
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
      assert.deepStrictEqual(await left("#error_a"), [true, "0.5"]);
      assert.ok(Math.abs((await saved()).workspace.joint_error[0] - 0.5 * Math.PI / 180) < 1e-12);
      await page.set("#error_a", "0");
    });
    await test("fields without a number move nothing, and make no limit that is none", async () => {
      await usePreset("STEM seat lift");
      const angles = () => page.eval(() => q.slice());
      const before = await angles();
      for (const id of ["#qaNum", "#qbNum"]) await page.set(id, "");
      for (const id of ["#tx", "#ty"]) { await page.set(id, ""); await page.click("#solveBtn"); }
      assert.deepStrictEqual(await angles(), before);
      assert.strictEqual(await page.eval(() => els.qaNum.value + "," + els.tx.value), "42,68.8");
      await page.eval(() => { q = [NaN, NaN]; }); // whatever else may come to it
      for (const type of ["joint_range", "joint_region"]) { await page.set("#addType", type); await page.click("#addBtn"); }
      const file = await saved();
      assert.ok(!JSON.stringify(file).includes("null"), JSON.stringify(file.workspace.limits.slice(4)));
      await usePreset("STEM seat lift");
    });
    await test("scrolling the page over the field typed in last does not change its number", async () => {
      await usePreset("Symmetric five-bar with limits");
      await pickLimit(2);
      const wheel = (selector) => page.eval((sel) => {
        const el = document.querySelector(sel);
        el.focus();
        const had = document.activeElement === el;
        el.dispatchEvent(new WheelEvent("wheel", { deltaY: 100, bubbles: true, cancelable: true }));
        return [had, document.activeElement === el];
      }, selector);
      // (the browser changes the number of a field that has the focus, so it must not have it)
      for (const selector of [labelled("Keep"), "#proximal_a"]) assert.deepStrictEqual(await wheel(selector), [true, false], selector);
    });
    await test("round parts are drawn: a wheel and a post", async () => {
      await usePreset("Symmetric five-bar with limits");
      const part = { limits: [{ type: "clearance", name: "wheel", a: { body: "tool", outline: [[0.05, -0.02]], radius: 0.03 }, b: { body: "ground", outline: [[-0.2, 0.2]], radius: 0.04 } }] };
      const without = JSON.stringify(Object.assign(await saved(), { workspace: null }));
      await page.eval((t) => loadText(t, "a test"), without);
      await page.set("#showReach", false);
      const at = (p) => page.eval((world) => {
        const [x, y] = toScreen(world), k = window.devicePixelRatio || 1;
        return [...planeView.ctx.getImageData(Math.round(x * k), Math.round(y * k), 1, 1).data];
      }, p);
      const places = async () => { const t = await page.eval(() => pose.tool); return [[t[0] + 0.05 + 0.025, t[1] - 0.02], [-0.2 + 0.03, 0.2 + 0.01]]; };
      await page.eval(() => { geometry.workspace = null; });
      const empty = [];
      for (const p of await places()) empty.push(await at(p));
      const file = Object.assign(JSON.parse(without), { workspace: part });
      const view = await page.eval(() => ({ cx: planeView.cx, cy: planeView.cy, scale: planeView.scale }));
      const same = await page.eval(() => pose.tool);
      await page.eval((t, v, tool) => { loadText(t, "a test"); solveInverse(...tool); Object.assign(planeView, v); render(); }, JSON.stringify(file), view, same);
      const spots = await places();
      for (let i = 0; i < 2; i++) assert.notDeepStrictEqual(await at(spots[i]), empty[i], "part " + "AB"[i]);
      const discs = (await drawn()).filter((d) => d.canvas === "layer" && d.how === "fill").map((d) => d.arcs[0]);
      assert.deepStrictEqual(discs.map((a) => +a.r.toFixed(6)), [0.03, 0.04]);
      nearPoint(discs[1].at, [-0.2, 0.2], 1e-9, "the post");
      await page.set("#showReach", true);
      await usePreset("STEM seat lift");
    });
    await test("corners dragged in the drawing: moved, added in an edge, and removed", async () => {
      await pickLimit(3);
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
    await test("each field of the editor changes what it says, in the file's units", async () => {
      const DEG = Math.PI / 180;
      const fields = {
        joint_range: [["Limit's name", "a name", "name", "a name"], ["Joint", "1", "joint", 1], ["Lowest angle (deg)", "-30", "range.0", -30 * DEG], ["Highest angle (deg)", "45", "range.1", 45 * DEG], ["Keep", "2", "keep", 2 * DEG]],
        joint_region: [["Corners, q_A and q_B (deg)", "10, 20\n30, 20\n30, 50", "outline", [[10 * DEG, 20 * DEG], [30 * DEG, 20 * DEG], [30 * DEG, 50 * DEG]]], ["Keep", "1", "keep", DEG]],
        point_region: [["Point", "knee_b", "point", "knee_b"], ["Inside or outside", "out", "keep_out", true], ["Inside or outside", "in", "keep_out", false], ["Corners, x and y (mm)", "0, 0\n100, 0\n100, 50", "outline", [[0, 0], [0.1, 0], [0.1, 0.05]]], ["Keep", "7", "keep", 0.007]],
        point_side: [["The line starts at", "pivot_b", "start", "pivot_b"], ["The line goes through", "knee_b", "end", "knee_b"], ["Point", "tool", "point", "tool"], ["Side", "right", "side", "right"], ["Side", "left", "side", "left"], ["Keep", "3", "keep", 0.003]],
        clearance: [["Part A is on", "distal_b", "a.body", "distal_b"], ["Part A's radius (mm)", "11", "a.radius", 0.011], ["Part A's corners (mm)", "5, 6", "a.outline", [[0.005, 0.006]]],
                    ["Part B is on", "tool", "b.body", "tool"], ["Part B's radius (mm)", "12", "b.radius", 0.012], ["Part B's corners (mm)", "7, 8\n9, 10", "b.outline", [[0.007, 0.008], [0.009, 0.01]]], ["Keep", "4", "keep", 0.004]],
        conditioning: [["Holding: least sine between the distal links (parallel)", "0.4", "holding", 0.4], ["Moving: least sine between each arm's links (serial)", "0.3", "moving", 0.3], ["Keep", "0.05", "keep", 0.05]],
        holding_torque: [["Force, x (N)", "-20", "force.0", -20], ["Force, y (N)", "1962.4", "force.1", 1962.4], ["The most q_A can hold (N m)", "330", "max.0", 330], ["The most q_B can hold (N m)", "340", "max.1", 340], ["Keep", "15", "keep", 15]],
      };
      await usePreset("Symmetric five-bar");
      for (const [i, [type, list]] of Object.entries(fields).entries()) {
        await page.set("#addType", type); await page.click("#addBtn");
        for (const [label, value, where, want] of list) {
          const before = (await saved()).workspace.limits[i];
          await page.set(labelled(label), value);
          const limit = (await saved()).workspace.limits[i];
          const put = (o, keys, v) => { if (keys.length === 1) o[keys[0]] = v; else put(o[keys[0]], keys.slice(1), v); };
          // that and nothing else (a part put on another link is given in its frame, as another test has it)
          put(before, where.split("."), want);
          if (where.endsWith(".body")) put(before, [where[0], "outline"], limit[where[0]].outline);
          if (label === "Joint") before.name = limit.name;
          const same = (a, b) => (typeof a === "number" ? Math.abs(a - b) < 1e-9 : a && typeof a === "object" ? Object.keys(a).length === Object.keys(b).length && Object.keys(a).every((k) => same(a[k], b[k])) : a === b);
          assert.ok(same(limit, before), type + ", " + label + ": " + JSON.stringify(limit) + " is not " + JSON.stringify(before));
        }
      }
      assert.strictEqual((await limits()).at(-1).checks, "1962.5 N with 330, 340 N·m, keeping 15.0 N·m");
      assert.ok((await limits()).every((l) => !l.how.includes("unusable")), JSON.stringify(await limits()));
      // each joint's error is its own; and they are in the file without any limits, as are the others
      await usePreset("Symmetric five-bar");
      await page.set("#error_b", "2");
      near((await saved()).workspace.joint_error[1], 2 * DEG, 1e-12, "q_B"); assert.strictEqual((await saved()).workspace.joint_error[0], 0);
      await page.set("#error_b", "0");
      assert.ok(!("workspace" in await saved()));
      await page.set("#max_step", "0.1");
      near((await saved()).workspace.max_step, 0.1 * DEG, 1e-12, "max_step");
      await page.set("#max_step", "0.25"); await page.set("#center_on", true); await page.set("#center_b", "12");
      near((await saved()).workspace.center[1], 12 * DEG, 1e-12, "center");
    });
    await test("what is typed for one part stays when the other is changed", async () => {
      await usePreset("Symmetric five-bar with limits");
      await pickLimit(2);
      await page.set(labelled("Part B's corners (mm)"), "1, 2\n3");
      await page.set(labelled("Part A is on"), "proximal_a");
      const pose = await page.eval(() => pose);
      const corner = await page.eval(() => toPlane(verdict.bodies.proximal_a, selected.a.outline[0]));
      await drag("view", [corner[0] * 0.5 + pose.joint[0] * 0.5, corner[1] * 0.5 + pose.joint[1] * 0.5], [0, -0.1]);
      assert.strictEqual(await page.eval((sel) => document.querySelector(sel).value, labelled("Part B's corners (mm)")), "1, 2\n3");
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
    await test("a part is not put on another link while there is no pose to say where it is", async () => {
      const limit = async () => (await saved()).workspace.limits[2];
      const was = await limit();
      const none = await page.eval(() => {
        for (let a = -170; a < 180; a += 20) for (let b = -170; b < 180; b += 20) if (!call("forward", a * DEG, b * DEG, 0, 0).ok) return [a, b];
      });
      await page.set("#qaNum", String(none[0])); await page.set("#qbNum", String(none[1]));
      assert.strictEqual(await page.eval(() => pose), null);
      await page.set(labelled("Part B is on"), "ground");
      assert.deepStrictEqual(await limit(), was);
      assert.strictEqual(await page.eval((sel) => document.querySelector(sel).value, labelled("Part B is on")), "proximal_b");
      assert.match(await page.text("#limitNote"), /^Go to a pose first/);
      await page.set("#qaNum", "-120"); await page.set("#qbNum", "-60");
      await page.set(labelled("Part B is on"), "distal_b");
      assert.strictEqual(await page.text("#limitNote"), "");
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
      assert.match(await status(), /the joint error must be from 0 to 180 degrees/);
      await page.set("#error_a", "0.5");
    });
    await test("the rest of the workspace: calibration error, the middle of the travel, the step", async () => {
      const share = async () => Number(/about ([\d.]+) %/.exec(await page.text("#spaceShare"))[1]);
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
    await test("the middle of the travel starts from where it is taken: the limit's, on a four-bar too", async () => {
      await usePreset("Crank-rocker");
      await page.set("#addType", "joint_range"); await page.click("#addBtn");
      await page.set(labelled("Lowest angle (deg)"), "100"); await page.set(labelled("Highest angle (deg)"), "260");
      await page.set("#qaNum", "120");
      await page.click("#startBtn");
      await page.set("#qaNum", "-110");
      assert.match(await page.text("#moveStatus"), /The crank turning: allowed, turning q 120\.0° → 250\.0°\.A joint turns up to 0\.38°/);
      await page.set("#center_on", true);
      assert.strictEqual(await page.eval(() => els.center_a.value), "180");
      assert.match(await page.text("#moveStatus"), /The crank turning: allowed, turning q 120\.0° → 250\.0°\./);
      await page.click("#clearBtn");
      // with nothing that says so the way round is a guess, and it says that
      await usePreset("Parallelogram leg");
      await page.set("#qaNum", "170");
      await page.click("#startBtn");
      await page.set("#qaNum", "-150");
      assert.match(await page.text("#moveStatus"), /allowed by the linkage alone: no limits are entered, turning q 170\.0° → 210\.0°\.With the joints together q goes the shorter way round, which is a guess/);
      await page.set("#center_on", true); await page.set("#center_a", "0");
      assert.match(await page.text("#moveStatus"), /turning q 170\.0° → -150\.0°\.$/);
      await page.click("#clearBtn");
    });
    await test("a straight line has the angles it turns itself, which can be the other way round", async () => {
      await page.eval((t) => loadText(t, "a test"), JSON.stringify({ format: "espp.linkage/1", name: "x", type: "five_bar",
        pivot_a: [-0.015487835090607416, 0.2837360034696758], pivot_b: [0.033261197619140204, 0.24106415114365515],
        proximal_a: 0.2978416766505689, distal_a: 0.3871609860099853, proximal_b: 0.3568078273441643, distal_b: 0.4734935605898499,
        bend_a: "cw", bend_b: "ccw", closure: "left" }));
      const go = async (a, b) => { await page.set("#qaNum", String(a)); await page.set("#qbNum", String(b)); };
      await go(0.5819634, -55.5023214);
      await page.click("#startBtn");
      await go(-178.4393505, 71.9849804);
      const said = await page.text("#moveStatus");
      assert.match(said, /Straight line: allowed by the linkage alone: no limits are entered, turning q_A 0\.6° → 181\.6°, q_B/);
      assert.match(said, /Joints together: .*turning q_A 0\.6° → -178\.4°, q_B/);
      await page.click("#clearBtn");
    });
    await test("how thin a limit a move could miss: more for a part that is further out than its link", async () => {
      await usePreset("STEM seat lift");
      const file = await saved();
      const plate = [[1.26, 0.308], [1.26, 0.314], [1.36, 0.314], [1.36, 0.308]];
      file.workspace = { limits: [{ name: "plate", type: "clearance", a: { body: "distal_a", outline: [[1.2, 0]] }, b: { body: "ground", outline: plate } }] };
      await page.eval((t) => loadText(t, "a test"), JSON.stringify(file));
      await page.set("#qaNum", "-39"); await page.set("#qbNum", "24");
      await page.click("#startBtn");
      await page.set("#qaNum", "-47"); await page.set("#qbNum", "34");
      const said = await page.text("#moveStatus");
      assert.match(said, /Joints together: allowed/); // though the pin goes through 6 mm of it
      assert.ok(Number(/up to ([\d.]+) mm from the poses/.exec(said)[1]) > 6, said);
      // it says which limit that is of, and of limits on angles in degrees
      const move = async () => { await page.click("#startBtn"); await goTo(100, 420); const text = await page.text("#moveStatus"); await page.click("#clearBtn"); return text; };
      const two = Object.assign({}, file, { workspace: { limits: file.workspace.limits.concat({ name: "box", type: "point_region", outline: [[-1, -1], [1, -1], [1, 1], [-1, 1]] }) } });
      await page.eval((t) => loadText(t, "a test"), JSON.stringify(two));
      assert.match(await move(), /up to 64\.1 mm from the poses that are checked \(for “plate”, and less for the others\)/);
      two.workspace.limits = [two.workspace.limits[1], { name: "a", type: "joint_range", joint: 0, range: [-1, 3] }];
      await page.eval((t) => loadText(t, "a test"), JSON.stringify(two));
      assert.match(await move(), /up to 7\.4 mm from the poses that are checked: .*A joint turns up to 0\.38° between them/);
      assert.doesNotMatch(await move(), /the joint error moves it|through two points/);
      // with a joint error, or a side of a line, more is needed than that
      const more = Object.assign({}, file, { workspace: { limits: [two.workspace.limits[0], { name: "s", type: "point_side", start: "pivot_a", end: "knee_a", point: "knee_b", side: "left" }], joint_error: [0.01, 0] } });
      await page.eval((t) => loadText(t, "a test"), JSON.stringify(more));
      assert.match(await move(), /as much to keep, and half of how far the joint error moves it as well, and draw nothing thinner than twice that\. A side of a line through two points that are near each other needs more\./);
      two.workspace.limits.shift();
      await page.eval((t) => loadText(t, "a test"), JSON.stringify(two));
      const angles = await move();
      assert.match(angles, /A joint turns up to 0\.38° between two poses that are checked/); assert.doesNotMatch(angles, / mm from the poses/);
      two.workspace.limits = [{ name: "c", type: "conditioning", holding: 0.1 }];
      await page.eval((t) => loadText(t, "a test"), JSON.stringify(two));
      assert.doesNotMatch(await move(), /poses that are checked/);
      await usePreset("STEM seat lift");
    });
    await test("a bar on a link that has another length says so, and new limits suit a small machine", async () => {
      await usePreset("Symmetric five-bar with limits");
      const checks = async () => (await limits())[2].checks;
      assert.strictEqual(await checks(), "arm A, distal to the frame, keeping 5.0 mm");
      await page.set("#distal_a", "330");
      assert.strictEqual(await checks(), "arm A, distal (its bar is 250 mm long, the link 330) to the frame, keeping 5.0 mm");
      await usePreset("Symmetric five-bar");
      const small = await saved();
      for (const k of ["proximal_a", "distal_a", "proximal_b", "distal_b"]) small[k] /= 100;
      small.pivot_b[0] /= 100;
      await page.eval((t) => loadText(t, "a test"), JSON.stringify(small));
      for (const type of ["point_region", "clearance"]) { await page.set("#addType", type); await page.click("#addBtn"); }
      await page.click("#startBtn");
      const [said, step] = await page.eval(() => [Number(/up to ([\d.]+) mm from the poses/.exec(els.moveStatus.textContent)[1]), space.steps[0] * 1000]);
      assert.ok(said >= step && said < 1.1 * step && step < 0.08, said + " mm for " + step);
      await page.click("#clearBtn");
      assert.ok((await limits()).every((l) => !l.how.includes("unusable")), JSON.stringify(await limits()));
    });
    await test("a clearance that can refuse nothing is not usable, and says why", async () => {
      await usePreset("Symmetric five-bar");
      await page.set("#addType", "clearance"); await page.click("#addBtn");
      const checks = async () => (await limits())[0].checks;
      await page.set(labelled("Part A's corners (mm)"), "250, 0"); await page.set(labelled("Part A's radius (mm)"), "0");
      assert.doesNotMatch(await checks(), /Not usable/);
      await page.set(labelled("Part B's corners (mm)"), "0, -300\n200, -300");
      assert.strictEqual(await checks(), "Not usable: a point is never in a line or another point: give one a radius, or more to keep.");
      assert.match(await status(), /^limits not usable/);
      // (two thin bars do refuse, where they cross)
      await page.set(labelled("Part A's corners (mm)"), "0, 0\n250, 0");
      assert.doesNotMatch(await checks(), /Not usable/);
      await page.set(labelled("Part A's corners (mm)"), "250, 0");
      await page.set(labelled("Keep"), "2");
      assert.doesNotMatch(await checks(), /Not usable/);
    });
    await test("an angle that cannot be meant does not hang the page", async () => {
      await usePreset("STEM seat lift");
      await page.set("#center_on", true);
      await page.set("#center_a", "1e22");
      await page.click("#fitBtn");
      assert.match(await status(), /^limits not usable .*the middle of the travel must be within 8 turns/);
      await page.eval(() => { on(planeView, () => { view.cx = 1e19; }); render(); on(planeView, () => { view.cx = 0; }); fit(); });
      await page.click("#undoBtn");
      const text = await page.eval(() => JSON.stringify(writeLinkage(Object.assign({}, geometry, { workspace: { limits: [{ type: "joint_region", name: "x", outline: [[0, 0], [1e17, 0], [1e17, 1]], keep: 0 }], joint_error: [0, 0], max_step: 0.004 } }))));
      await page.eval((t) => loadText(t, "a test"), text);
      assert.match(await status(), /^limits not usable .*x: an angle is over 8 turns/);
      assert.ok(await page.eval(() => Math.abs(jointView.cx) < 10), "the view is not of the limit that cannot be meant");
      await usePreset("STEM seat lift");
    });
    await test("a limit on what the linkage does not have is said, and leaves nothing of the machine before", async () => {
      for (const [preset, limit, why] of [
        ["Crank-rocker", { type: "point_region", point: "knee_b", outline: [[0, 0], [1, 0], [1, 1]] }, "this linkage has no knee_b"],
        ["Crank-rocker", { type: "point_side", start: "pivot_a", end: "knee_a", point: "joint", side: "left" }, "this linkage has no knee_a"],
        ["Crank-rocker", { type: "clearance", a: { body: "distal_a", outline: [[0, 0]], radius: 0.01 }, b: { body: "ground", outline: [[0, 0]] } }, "this linkage has no distal_a"],
        ["Crank-rocker", { type: "joint_range", joint: 1, range: [1, 4] }, "this linkage has one joint"],
        ["Symmetric five-bar", { type: "point_region", point: "crank_pin", outline: [[0, 0], [1, 0], [1, 1]] }, "this linkage has no crank_pin"]]) {
        await usePreset(preset);
        const file = Object.assign(await saved(), { name: "another", workspace: { limits: [Object.assign({ name: "odd" }, limit)] } });
        await usePreset("STEM seat lift");
        await page.eval((t) => openFile(new File([t], "x.json")), JSON.stringify(file));
        assert.match(await page.text("#geomStatus"), /^usable/);
        assert.strictEqual(await page.eval(() => els.fileError.hidden), true);
        assert.strictEqual(await status(), "limits not usable Every pose is refused until this is right: odd: " + why + ".");
        await pickLimit(0); // and it can be put right
        if (limit.type === "joint_range") {
          await page.set(labelled("Joint"), "0");
          assert.ok(!(await limits())[0].how.includes("unusable"));
          continue;
        }
        const select = limit.point === "joint" ? "The line goes through" : limit.point ? "Point" : "Part A is on";
        assert.match(await page.eval((sel) => document.querySelector(sel).selectedOptions[0].textContent, labelled(select)), /\(not on this linkage\)$/);
        if (select === "Part A is on") {
          await page.set(labelled(select), "rocker");
          assert.strictEqual(await page.text("#limitNote"), "Its corners are taken as they are, now on rocker: this linkage has no arm A, distal.");
          const part = (await saved()).workspace.limits[0].a;
          assert.deepStrictEqual([part.body, part.outline], ["rocker", [[0, 0]]]);
          assert.ok(!(await limits())[0].how.includes("unusable"));
        }
      }
      assert.strictEqual(await page.eval(() => els.fault.hidden), true);
    });
    await test("should drawing fail, the page takes its answers down and says so", async () => {
      await usePreset("STEM seat lift");
      assert.strictEqual(await status(), "in the workspace");
      await page.eval(() => { const was = drawPose; window.putBack = () => { drawPose = was; }; drawPose = () => { throw new Error("a test"); }; });
      await goTo(66, 208.5);
      assert.strictEqual(await status(), "");
      assert.match(await page.text("#fault"), /^This page has failed \(a test\): nothing it shows now can be relied on\./);
      assert.strictEqual(await page.eval(() => els.fault.hidden), false);
      assert.ok((await limits()).every((l) => l.margin === "—" && l.how === ""));
      await page.eval(() => putBack());
      await goTo(66, 208.5);
      assert.match(await status(), /^refused clearance region/);
      assert.strictEqual(await page.eval(() => els.fault.hidden), true);
      assert.ok(page.errors.length > 0 && page.errors.every((e) => e.includes("a test")), page.errors.join("\n"));
      page.errors.length = 0; // those were meant
      // one that comes from elsewhere is said too, but not those that do not matter
      await page.eval(() => { document.body.dispatchEvent(new KeyboardEvent("keydown", { bubbles: true })); const e = new Event("keydown", { bubbles: true }); document.body.dispatchEvent(e); window.dispatchEvent(new ErrorEvent("error", { message: "ResizeObserver loop completed with undelivered notifications." })); });
      assert.strictEqual(await page.eval(() => els.fault.hidden), true);
      await page.eval(() => { setTimeout(() => { throw new Error("from elsewhere"); }); return new Promise((done) => setTimeout(done, 50)); });
      assert.match(await page.text("#fault"), /from elsewhere/);
      assert.strictEqual(await status(), "");
      // a solver that failed half way through the limits is told them again before anything is said
      await usePreset("STEM seat lift");
      await pickLimit(3);
      await page.eval(() => { const was = M._lk_limits; M._lk_limits = () => { M._lk_limits = was; throw new Error("once"); }; });
      try { await page.set(labelled("Keep"), "9"); } catch (_) { /* as it should */ }
      await new Promise((done) => setTimeout(done, 50));
      assert.strictEqual(await page.eval(() => els.fault.hidden), false);
      await goTo(68.8, 423.75);
      assert.strictEqual(await page.eval(() => els.fault.hidden), true);
      assert.strictEqual((await limits())[3].margin, "98.8 mm");
      page.errors.length = 0;
    });
    await test("real files, keys and mice: a dropped file, rows by the keyboard, a drag that ends unseen", async () => {
      await usePreset("STEM seat lift");
      const name = await page.eval(async () => {
        const text = JSON.stringify(Object.assign({}, presets[1].linkage, { name: "dropped" })), files = new DataTransfer(), words = new DataTransfer();
        files.items.add(new File([text], "a.json")); files.items.add(new File(["{"], "b.json")); words.setData("text/plain", "1, 2");
        const over = (data) => { const e = new DragEvent("dragover", { dataTransfer: data, bubbles: true, cancelable: true }); document.body.dispatchEvent(e); return e.defaultPrevented; };
        const taken = [over(files), over(words)];
        document.body.dispatchEvent(new DragEvent("drop", { dataTransfer: files, bubbles: true, cancelable: true }));
        await new Promise((done) => setTimeout(done, 100));
        return [taken, geometry.name, els.fileNote.textContent];
      });
      assert.deepStrictEqual(name, [[true, false], "dropped", "Of the 2 files dropped only the first was opened."]);
      const bends = () => page.eval(() => [els.bend_a.value, els.bend_b.value, els.closure.value].join());
      const was = await bends();
      await page.eval(() => { const tr = [...document.querySelectorAll("#asmTable tr")].find((row) => !row.classList.contains("configured")); tr.focus(); tr.dispatchEvent(new KeyboardEvent("keydown", { key: "Enter", bubbles: true })); });
      assert.notStrictEqual(await bends(), was);
      await usePreset("STEM seat lift");
      const [x, y] = await page.eval(() => { els.view.scrollIntoView(); const r = els.view.getBoundingClientRect(), [a, b] = toScreen(pose.tool); return [r.left + a, r.top + b]; });
      const mouse = (type, px, py, buttons) => page.send("Input.dispatchMouseEvent", { type, x: px, y: py, button: type === "mouseMoved" ? "none" : "left", buttons, clickCount: 1 });
      await mouse("mouseMoved", x, y, 0); await mouse("mousePressed", x, y, 1); await mouse("mouseMoved", x + 20, y, 1);
      const dragged = await page.eval(() => pose.tool[0]);
      assert.ok(dragged > 0.08, "dragged to " + dragged);
      await mouse("mouseMoved", x + 60, y, 0); // let go where the page did not see it
      assert.strictEqual(await page.eval(() => pose.tool[0]), dragged);
      await mouse("mouseReleased", x + 60, y, 0);
    });
    await test("a geometry that comes back not usable has a pose, in view, once it is put right", async () => {
      await usePreset("Lift-drive base middle leg");
      const file = Object.assign(await saved(), { proximal_a: 0 });
      await usePreset("STEM seat lift");
      await page.eval((t) => loadText(t, "a test"), JSON.stringify(file));
      await page.eval(() => { delete document.body.dataset.ready; location.reload(); });
      await ready();
      await page.set("#proximal_a", "160.01");
      assert.strictEqual(await page.text("#poseStatus"), "");
      assert.ok(await page.eval(() => { const [x, y] = toScreen(pose.tool); return x > 0 && y > 0 && x < W() && y < H(); }));
      // but another machine after one that was not usable keeps the pose it is given
      await page.eval((t) => loadText(t, "a test"), JSON.stringify(file));
      await usePreset("STEM seat lift");
      await goTo(66, 208.5);
      for (const [id, value] of [["#fy", "200"], ["#precision", "float"], ["#precision", "double"], ["#fy", "100"]]) {
        await page.set(id, value);
        assert.match(await status(), /^refused clearance region, by 40\.\d mm/, id);
      }
    });
    await test("a pose just past a limit is not said to be refused by nothing", async () => {
      await usePreset("STEM seat lift");
      await pickLimit(3);
      await page.set(labelled("Corners, x and y (mm)"), "0, 250\n300, 250\n300, 500\n0, 500");
      await goTo(66, 249.99);
      assert.strictEqual(await status(), "refused clearance region, by 0.01 mm.");
      assert.strictEqual((await limits())[3].margin, "-0.01 mm");
    });
    await test("deleting a limit, and undoing it", async () => {
      await usePreset("Symmetric five-bar with limits");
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
      // (in a field it is the browser's, for what was typed there)
      await page.eval(() => els.name.dispatchEvent(new KeyboardEvent("keydown", { key: "z", ctrlKey: true, bubbles: true })));
      near((await saved()).proximal_a, 0.334, 1e-12, "not taken back");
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
    await test("two tabs keep to their own machine, and a new one starts from the last", async () => {
      await usePreset("STEM seat lift");
      await page.set("#name", "in this tab");
      // another tab writes the storage they share, and has a session of its own
      await page.eval(() => localStorage.setItem(STORAGE_KEY, localStorage.getItem(STORAGE_KEY).replace("in this tab", "in the other")));
      const again = async () => { await page.eval(() => { delete document.body.dataset.ready; location.reload(); }); await ready(); };
      await again();
      assert.strictEqual(await page.eval(() => geometry.name), "in this tab");
      await page.eval(() => { sessionStorage.clear(); localStorage.setItem(STORAGE_KEY, localStorage.getItem(STORAGE_KEY).replace("in this tab", "in the other")); });
      await again();
      assert.strictEqual(await page.eval(() => geometry.name), "in the other");
      // and when nothing can be kept, it says so
      assert.strictEqual(await page.eval(() => els.keepNote.hidden), true);
      await page.eval(() => { Storage.prototype.setItem = () => { throw new Error("full"); }; });
      await page.set("#name", "x");
      assert.match(await page.eval(() => (els.keepNote.hidden ? "" : els.keepNote.textContent)), /^This browser does not keep what you do here for the next time: save it to a file\.$/);
      await again();
      await page.eval(() => { const set = Storage.prototype.setItem; Storage.prototype.setItem = function (k, v) { if (this === localStorage) throw new Error("full"); set.call(this, k, v); }; });
      await page.set("#name", "y");
      assert.match(await page.eval(() => (els.keepNote.hidden ? "" : els.keepNote.textContent)), /^This browser keeps what you do here only for as long as this tab is open/);
      await again();
    });
    await test("a reload with an empty field brings back the last geometry that could be used", async () => {
      await usePreset("STEM seat lift");
      await page.set("#name", "mine");
      await page.set("#pivot_bx", "171");
      await page.set("#pivot_bx", "");
      assert.match(await page.text("#poseStatus"), /^The geometry is not usable: .*must be numbers\.$/); // in view, under the drawing
      await pickLimit(3);
      await page.set("#name", "mine all the same");
      await page.set(labelled("Keep"), "25"); // both of which are kept
      const mine = await saved();
      mine.pivot_b = [0.171, 0];
      assert.match(await page.text("#geomStatus"), /not usable/);
      const again = async () => { await page.eval(() => { delete document.body.dataset.ready; location.reload(); }); await ready(); };
      await again();
      assert.deepStrictEqual(await saved(), mine);
      // one that cannot be read is said so, and kept
      const text = '{"format":"espp.linkage/1","type":"later","name":"x"}';
      await page.eval((t) => { sessionStorage.clear(); localStorage.setItem(STORAGE_KEY, t); }, text);
      await again();
      assert.match(await page.text("#presetDesc"), /^Your last geometry could not be opened \(.*"later".*\)\. A copy is kept in this browser's storage, as espp\.linkage_console\.geometry\.unread\. prototype-fw STEM_V3/);
      assert.strictEqual(await page.eval(() => localStorage.getItem(STORAGE_KEY + ".unread")), text);
    });
    await test("what comes back after a reload is one machine, whatever was done before", async () => {
      const again = async () => { await page.eval(() => { delete document.body.dataset.ready; location.reload(); }); await ready(); };
      // a file that is not usable, after another machine of its type
      await usePreset("STEM seat lift");
      const odd = Object.assign(await saved(), { name: "machine B", pivot_b: [0.4, 0], distal_a: 0 });
      await page.eval((t) => loadText(t, "a test"), JSON.stringify(odd));
      await again();
      assert.deepStrictEqual(await saved(), odd);
      assert.match(await page.text("#geomStatus"), /^not usable/);
      assert.strictEqual(await page.eval(() => els.addBtn.disabled), true);
      // nor are the links of the one before saved with these limits when a field is empty
      await usePreset("STEM seat lift");
      await page.eval((t) => loadText(t, "a test"), JSON.stringify(odd));
      await page.set("#pivot_bx", "");
      await again();
      assert.deepStrictEqual(await saved(), odd);
      // back to one with an empty field, after another
      await usePreset("STEM seat lift");
      await page.set("#name", "A");
      const mine = await saved();
      await page.set("#pivot_bx", "");
      await usePreset("Lift-drive base middle leg");
      await page.click("#undoBtn");
      await again();
      assert.deepStrictEqual(await saved(), mine);
      await usePreset("STEM seat lift");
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
      assert.match(said, /Straight line: allowed, turning q_A -120\.0° → -207\.8°, q_B -60\.0° → -125\.3°\./);
      assert.match(said, /Joints together: stops after \d\d %, at \(-?\d+\.\d, -?\d+\.\d\): link A to post, turning q_A -120\.0° → -207\.8°, q_B -60\.0° → -125\.3°\./);
      assert.match(said, /With the joints together q_A and q_B go the shorter way round, which is a guess/);
      assert.strictEqual(await page.eval(() => moves.joints.fraction > 0.3 && moves.joints.fraction < 0.7), true);
      await page.click("#clearBtn");
      assert.match(await page.text("#moveStatus"), /Set a start/);
      assert.strictEqual(await page.eval(() => moves), null);
      // found outside: it may come back in, and not go further out
      await usePreset("STEM seat lift");
      await goTo(66, 208.5);
      await page.click("#startBtn");
      await goTo(66, 300);
      assert.match(await page.text("#moveStatus"), /Straight line: allowed: it comes back in, turning/);
      await goTo(66, 230);
      assert.match(await page.text("#moveStatus"), /Straight line: allowed: back towards the workspace, and still outside at the end, turning/);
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
      assert.match(await page.text("#spaceShare"), /every 0\.5° of the crank, they leave about 4[34567]\.\d %/); // 90 of its 204 degrees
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
    await test("Save: the file's name, the corners it has, and nothing that could not be opened", async () => {
      await usePreset("STEM seat lift");
      const save = () => page.eval(async () => {
        let name = null, blob = null;
        const click = HTMLAnchorElement.prototype.click, make = URL.createObjectURL;
        HTMLAnchorElement.prototype.click = function () { name = this.download; };
        URL.createObjectURL = (b) => { blob = b; return make.call(URL, b); };
        els.saveBtn.click();
        HTMLAnchorElement.prototype.click = click; URL.createObjectURL = make;
        return [name, blob && await blob.text(), els.fileNote.hidden ? "" : els.fileNote.textContent];
      });
      await page.set("#name", "座椅 Lift #2 " + "x".repeat(200));
      const [name, text, note] = await save();
      assert.ok(name.startsWith("座椅_lift_2_xxx") && name.length < 100, name);
      assert.strictEqual(note, "");
      assert.deepStrictEqual(JSON.parse(text), await saved());
      await pickLimit(3);
      const corners = await page.eval((sel) => document.querySelector(sel).value, labelled("Corners, x and y (mm)"));
      await page.set(labelled("Corners, x and y (mm)"), "1, 2\n3");
      assert.strictEqual((await save())[2], "Saved with the corners from before for “clearance region”: the ones typed cannot be read yet.");
      await page.set(labelled("Corners, x and y (mm)"), corners);
      assert.strictEqual((await save())[2], "");
      await page.eval(() => { selected.keep = NaN; });
      const [none, , why] = await save();
      assert.strictEqual(none, null);
      assert.match(why, /^Not saved: it could not be opened again \(.*keep must be a number\)\.$/);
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
      // a file that cannot be opened says so at the top, and that what is shown is not it
      await page.eval((t) => openFile(new File([t], "seat.json")), text.replace("conditioning", "conditoning"));
      const failure = () => page.eval(() => (els.fileError.hidden ? "" : els.fileError.textContent.replace(/ OK$/, "")));
      const why = 'Could not open seat.json: its workspace cannot be read: limit 1: "conditoning" is not a type of limit this version knows. What this page shows is not that file, but what was open before.';
      assert.strictEqual(await failure(), why);
      assert.ok(await page.eval(() => { const b = els.fileError.getBoundingClientRect(); return b.top >= 0 && b.bottom < innerHeight; }), "it is in view");
      await page.set("#name", "Crank-rocker "); // and stays there
      assert.strictEqual(await failure(), why);
      await page.click("#fileError button");
      assert.strictEqual(await failure(), "");
      await page.eval((t) => openFile(new File([t], "seat.json")), "{");
      assert.match(await failure(), /^Could not open seat\.json: not JSON/);
      await page.click("#undoBtn"); // which does not show that file either
      assert.match(await failure(), /^Could not open seat\.json: not JSON.*What this page shows is not that file, but what was open before\.$/);
      assert.match(await failure(), /^Could not open seat\.json: not JSON/);
      await usePreset("Crank-rocker");
      assert.strictEqual(await failure(), "");
      // stops in degrees would stop nothing
      const degrees = await page.eval(() => { loadText(JSON.stringify(Object.assign({}, presets[1].linkage, { knee_a: [-60, 60] })), "a test"); return els.geomStatus.textContent; });
      assert.strictEqual(degrees, "not usable a knee's range is wider than a whole turn, or over 8 turns away (a file has it in rad)");
      await usePreset("Crank-rocker");
      assert.strictEqual(await open(null), null); // none at all is fine
      assert.strictEqual(await page.eval(() => els.fileNote.hidden), true);
      // a stop or a workspace under another name limits nothing: it is kept, and said
      const near_miss = Object.assign({}, before, { Workspace: { limits: [] }, knee_a: [0, 1] });
      await page.eval((t) => loadText(t, "a test"), JSON.stringify(near_miss));
      assert.strictEqual(await page.eval(() => els.fileNote.hidden), false);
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
      assert.match(await page.text("#spaceShare"), /leave about (9|10)\.\d %/);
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
    await test("no script errors", async () => {
      assert.deepStrictEqual(page.errors, []);
      assert.strictEqual(await page.eval(() => els.fault.hidden), true);
    });
  } finally { await page.close(); }
  console.log(passed + " passed");
})().catch((e) => { console.log("FAIL " + (e && e.stack ? e.stack : e)); process.exit(1); });
