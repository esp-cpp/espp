#!/usr/bin/env node
// The Scene Lab in headless Chrome, with its WebAssembly module (espp's gltf, render3d and
// collision, components/render3d/console): the rocket is there and is drawn, with what it takes;
// dragging turns it and the wheel comes nearer; smaller textures take less memory; displays of
// other sizes; a .gltf that is opened with its other files, one of them a JPEG that the browser
// decodes; files that cannot be read say why. Then the scene: the crates fall asleep, a click
// throws a ball, what is dragged moves, the fields put, resize and turn it, things touch and are
// told, and gravity. And the page has no script errors, and works at the width of a phone.
//
// Needs the built module (components/render3d/web/scene_lab_wasm.js, from
// components/render3d/console/build_wasm.sh) and Google Chrome (or $CHROME); skipped without
// either unless REQUIRE_VIRTUAL_DEVICES=1.
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");
const { openPage, findChrome } = require("../../../dispatcher/web/test/headless_page.js");

const web = path.join(__dirname, "..");
const missing = [!fs.existsSync(path.join(web, "scene_lab_wasm.js")) && "the module (run components/render3d/console/build_wasm.sh)",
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

(async () => {
  const page = await openPage("file://" + path.join(web, "scene_lab.html"));
  // the next pictures are drawn
  const drawn = () => page.eval(() => new Promise((r) => requestAnimationFrame(() => requestAnimationFrame(() => requestAnimationFrame(r)))));
  // how many pixels are not as at the top left, and a sum of them all to tell pictures apart
  const picture = async () => {
    await drawn();
    return page.eval(() => {
      const c = document.getElementById("view"), d = c.getContext("2d").getImageData(0, 0, c.width, c.height).data;
      let seen = 0, sum = 0;
      for (let i = 0; i < d.length; i += 4) {
        if (d[i] !== d[0] || d[i + 1] !== d[1] || d[i + 2] !== d[2]) seen++;
        sum = (sum * 31 + d[i] * 65536 + d[i + 1] * 256 + d[i + 2]) % 4294967291;
      }
      return { width: c.width, height: c.height, seen, sum };
    });
  };
  // real input at a place in the picture, 0 to 1 from its left and top
  const at = (x, y) => page.eval((fx, fy) => {
    const el = document.getElementById("marks");
    el.scrollIntoView({ block: "center" });
    const b = el.getBoundingClientRect();
    return [b.left + b.width * fx, b.top + b.height * fy];
  }, x, y);
  const mouse = (type, [x, y], more = {}) => page.send("Input.dispatchMouseEvent", { type, x, y, button: "left", buttons: type === "mouseReleased" ? 0 : 1, clickCount: 1, ...more });
  const drag = async (from, to, more = {}) => {
    const a = await at(...from), b = await at(...to);
    await mouse("mousePressed", a, more);
    for (let i = 1; i <= 8; i++) await mouse("mouseMoved", [a[0] + (b[0] - a[0]) * i / 8, a[1] + (b[1] - a[1]) * i / 8], more);
    await mouse("mouseReleased", b, more);
  };
  const click = async (x, y) => { const p = await at(x, y); await mouse("mousePressed", p); await mouse("mouseReleased", p); };
  const wheel = async (deltaY) => { const [x, y] = await at(0.5, 0.5); await page.send("Input.dispatchMouseEvent", { type: "mouseWheel", x, y, deltaX: 0, deltaY }); };
  const cost = (row) => page.eval((r) => { const t = document.querySelectorAll("#costTable tr")[r].children[1].textContent; return parseFloat(t) * (/MB/.test(t) ? 1000 : 1); }, row);
  // give the page files, as the button does
  const openFiles = (files) => page.eval(async (list) => {
    const bytes = (text) => Uint8Array.from(atob(text), (c) => c.charCodeAt(0));
    await openFiles(list.map(([name, data]) => new File([bytes(data)], name)));
  }, files.map(([name, data]) => [name, Buffer.from(data).toString("base64")]));
  const things = () => page.eval(() => { readThings(); return things.map((t) => ({ ...t, name: names.get(t.id) })); });
  const number = (id) => page.eval((i) => Number(document.getElementById(i).value), id);

  try {
    await test("the module loads and draws the rocket", async () => {
      await page.waitFor(() => document.body.dataset.ready === "scene-lab", 20000, "the module");
      assert.strictEqual(await page.eval(() => document.getElementById("missing").hidden), true);
      const p = await picture();
      assert.deepStrictEqual([p.width, p.height], [320, 240]);
      assert.ok(p.seen > 4000 && p.seen < 40000, "pixels of it: " + p.seen);
      assert.match(await page.text("#fileName"), /rocket\.glb · 12 KB · 333 vertices, 344 triangles/);
      assert.strictEqual(await page.eval(() => document.querySelectorAll("#partTable tr").length), 6);
    });
    await test("dragging turns it, the wheel comes nearer, and the view is reset", async () => {
      const first = await picture();
      await drag([0.5, 0.5], [0.8, 0.45]);
      const turned = await picture();
      assert.notStrictEqual(turned.sum, first.sum);
      await wheel(-600);
      const nearer = await picture();
      assert.ok(nearer.seen > 1.5 * turned.seen, nearer.seen + " and " + turned.seen);
      await drag([0.5, 0.5], [0.5, 0.95], { modifiers: 8 });
      assert.notStrictEqual((await picture()).sum, nearer.sum);
      await page.click("#resetView");
      assert.strictEqual((await picture()).sum, first.sum);
    });
    await test("what it takes: smaller textures less, and whether it fits", async () => {
      const model = await cost(0), total = await cost(3);
      near(model + await cost(1) + await cost(2), total, 1.5, "the sum");
      assert.strictEqual(await page.text("#fits"), "fits");
      await page.set("#texture", "16");
      await page.waitFor(() => document.getElementById("code").textContent.includes("largest_texture = 16"), 3000, "the smaller textures");
      assert.ok(await cost(0) < model - 5, "the model takes less");
      await page.set("#memory", "200");
      await page.set("#display", "1280x720");
      await drawn();
      assert.strictEqual(await page.text("#fits"), "does not fit");
      const p = await picture();
      assert.deepStrictEqual([p.width, p.height], [1280, 720]);
      await page.set("#memory", "8000");
      await page.set("#display", "custom");
      await page.set("#customW", "200");
      await page.set("#customH", "300");
      const portrait = await picture();
      assert.deepStrictEqual([portrait.width, portrait.height], [200, 300]);
      const shape = await page.eval(() => { const b = document.getElementById("canvasWrap").getBoundingClientRect(); return b.width / b.height; });
      near(shape, 200 / 300, 0.01, "it is as wide as high as the display");
      await page.set("#display", "320x240");
      await page.set("#texture", "128");
      await drawn();
      const code = await page.text("#code");
      for (const part of [".width = 320", ".to_middle = true", "Camera::looking({", "camera.field_of_view = 0.9f"]) assert.ok(code.includes(part), part);
      assert.ok(!/NaN|undefined|e-/.test(code), code);
    });
    await test("a .gltf with the files that belong to it, one of them a JPEG", async () => {
      const jpeg = await page.eval(async () => {
        const c = document.createElement("canvas"); c.width = c.height = 32;
        const g = c.getContext("2d"); g.fillStyle = "#00ff00"; g.fillRect(0, 0, 32, 32);
        const blob = await new Promise((r) => c.toBlob(r, "image/jpeg", 1));
        return btoa(String.fromCharCode(...new Uint8Array(await blob.arrayBuffer())));
      });
      const points = Buffer.alloc(92);
      [-1, 1, 0, -1, -1, 0, 1, -1, 0, 1, 1, 0, 0, 0, 0, 1, 1, 1, 1, 0].forEach((v, i) => points.writeFloatLE(v, 4 * i));
      [0, 1, 2, 0, 2, 3].forEach((v, i) => points.writeUInt16LE(v, 80 + 2 * i));
      const scene = JSON.stringify({
        asset: { version: "2.0" }, nodes: [{ mesh: 0, name: "Würfel <b>" }],
        meshes: [{ primitives: [{ attributes: { POSITION: 0, TEXCOORD_0: 1 }, indices: 2, material: 0 }] }],
        materials: [{ pbrMetallicRoughness: { baseColorTexture: { index: 0 } }, extensions: { KHR_materials_unlit: {} } }],
        textures: [{ source: 0 }], images: [{ uri: "textures/a%20picture.jpg" }], buffers: [{ byteLength: 92, uri: "points.bin" }],
        bufferViews: [{ buffer: 0, byteLength: 48 }, { buffer: 0, byteOffset: 48, byteLength: 32 }, { buffer: 0, byteOffset: 80, byteLength: 12 }],
        accessors: [{ bufferView: 0, componentType: 5126, count: 4, type: "VEC3" }, { bufferView: 1, componentType: 5126, count: 4, type: "VEC2" }, { bufferView: 2, componentType: 5123, count: 6, type: "SCALAR" }],
      });
      await openFiles([["square.gltf", scene]]);
      assert.match(await page.text("#problem"), /another file/);
      await drawn();
      assert.strictEqual(await page.text("#fits"), "no model");
      await openFiles([["a picture.jpg", Buffer.from(jpeg, "base64")], ["square.gltf", scene], ["points.bin", points]]);
      assert.strictEqual(await page.eval(() => document.getElementById("problem").hidden), true);
      assert.strictEqual(await page.eval(() => document.getElementById("note").hidden), true, await page.text("#note"));
      assert.match(await page.text("#partTable"), /Würfel <b>/);
      await drawn();
      const middle = await page.eval(() => [...document.getElementById("view").getContext("2d").getImageData(160, 120, 1, 1).data]);
      assert.ok(middle[1] > 240 && middle[0] < 20 && middle[2] < 20, "green: " + middle);
      // without its picture it is told, and drawn all the same
      await openFiles([["square.gltf", scene], ["points.bin", points]]);
      assert.match(await page.text("#note"), /pictures cannot be read/);
    });
    await test("files that cannot be read say why", async () => {
      for (const [files, why] of [[[["a.txt", "x"]], /no \.glb or \.gltf/], [[["a.glb", "something else, that is long enough"]], /no glTF 2\.0/], [[["a.gltf", "{"], ["b.bin", "x"]], /./]]) {
        await openFiles(files);
        assert.match(await page.text("#problem"), why);
      }
      await page.click("#sampleBtn");
      await page.waitFor(() => document.getElementById("problem").hidden, 3000, "the rocket again");
    });

    await test("the scene: the crates fall, and calm down", async () => {
      await page.click("#tabScene");
      const p = await picture();
      assert.ok(p.seen > 60000, "the room fills the picture: " + p.seen);
      assert.strictEqual((await things()).length, 14);
      // (not all of them: a ball may roll about for a minute)
      await page.waitFor(() => { readThings(); return things.filter((t) => t.asleep).length >= 9; }, 30000, "most of them to lie still");
      assert.match(await page.text("#touchCount"), /\d+ places, \d+ pairs/);
      assert.ok(await page.eval(() => document.querySelectorAll("#touchTable tr").length) >= 14);
    });
    await test("a click throws a ball there", async () => {
      await click(0.5, 0.4);
      assert.ok((await things()).some((t) => t.kind === "ball" && !t.asleep && t.position[2] < 1.1));
      assert.strictEqual((await things()).length, 14);
    });
    await test("with the time stopped things are dragged, put, resized and turned", async () => {
      await page.click("#emptyBtn");
      await page.click("#playBtn");
      assert.strictEqual(await page.text("#playBtn"), "Let time go on");
      await page.click("#addBox");
      assert.strictEqual(await page.text("#pickedTitle"), "Box 1");
      for (const [id, v] of [["#px", "0"], ["#py", "1080"], ["#pz", "0"]]) await page.set(id, v);
      await drawn();
      // (with the view reset the middle of the picture is 1.08 m up)
      await page.click("#resetView");
      await drawn();
      await drag([0.5, 0.5], [0.7, 0.35]);
      await drawn();
      let box = (await things())[0];
      assert.ok(box.position[0] > 0.4 && box.position[1] > 1.3, "it moved with the pointer: " + box.position);
      near(await number("px"), box.position[0] * 1000, 1, "and the field tells where to");
      await drag([0.7, 0.35], [0.3, 0.5]);
      box = (await things())[0];
      assert.ok(box.position[0] < -0.4, "and back: " + box.position);
      await page.set("#sx", "600");
      near((await things())[0].size[0], 0.3, 1e-6, "half its size");
      await page.click("[data-turn='2']");
      // a ball 100 mm from the floor
      await page.click("#addBall");
      for (const [id, v] of [["#sx", "150"], ["#px", "900"], ["#py", "250"], ["#pz", "0"]]) await page.set(id, v);
      await drawn();
      const row = (name) => page.eval((n) => { const tr = [...document.querySelectorAll("#nearTable tr")].find((r) => r.children[0].textContent === n); return tr && { text: tr.children[1].textContent, deep: tr.className === "deep" }; }, name);
      assert.deepStrictEqual(await row("floor"), { text: "100.0 mm", deep: false });
      assert.deepStrictEqual(await row("right wall"), { text: "550.0 mm", deep: false });
      assert.ok(await row("Box 1"));
      await page.set("#py", "100");
      await drawn();
      assert.deepStrictEqual(await row("floor"), { text: "-50.0 mm", deep: true });
      assert.match(await page.text("#touchTable"), /floor – Ball 1/);
      // the marks are drawn, and only when they are wanted
      const marks = () => page.eval(() => { const c = document.getElementById("marks"); const d = c.getContext("2d").getImageData(0, 0, c.width, c.height).data; let n = 0; for (let i = 0; i < d.length; i += 4) n += d[i] > 230 && d[i + 1] < 110 && d[i + 2] < 110 && d[i + 3] > 200; return n; });
      assert.ok(await marks() > 10, "red marks where it is into the floor");
      await page.set("#showMarks", false);
      await drawn();
      assert.strictEqual(await marks(), 0);
      await page.set("#showMarks", true);
      await page.click("#removeBtn");
      assert.strictEqual((await things()).length, 1);
      assert.strictEqual(await page.text("#pickedTitle"), "Nothing picked");
    });
    await test("the model and a capsule fall, and stand up to another gravity", async () => {
      await page.click("#emptyBtn");
      await page.click("#addModel");
      await page.click("#addCapsule");
      const before = await things();
      assert.deepStrictEqual(before.map((t) => t.name), ["Model 1", "Capsule 1"]);
      await page.click("#playBtn");
      await page.waitFor(() => { readThings(); return things.every((t) => t.position[1] < 0.6); }, 10000, "them to fall");
      await page.set("#tiltX", "90");
      await page.waitFor(() => { readThings(); return things.every((t) => t.position[0] > 0.9); }, 10000, "them to fall to the right");
      await page.click("#levelBtn");
      await page.set("#gravity", false);
      await page.waitFor(() => { readThings(); return things.some((t) => t.position[1] > 0.8); }, 15000, "one to float up");
      await page.set("#gravity", true);
      await page.set("#collider", "4");
      await page.click("#addModel");
      assert.strictEqual((await things()).pop().kind, "model_in_ball");
    });
    await test("the keyboard turns it and stops the time", async () => {
      await page.eval(() => document.getElementById("marks").focus());
      const key = async (k, code) => { for (const type of ["keyDown", "keyUp"]) await page.send("Input.dispatchKeyEvent", { type, key: k, code, text: type === "keyDown" && k.length === 1 ? k : undefined }); };
      await key(" ", "Space");
      assert.strictEqual(await page.text("#playBtn"), "Let time go on");
      const first = await picture();
      await key("ArrowLeft", "ArrowLeft");
      assert.notStrictEqual((await picture()).sum, first.sum);
      const count = (await things()).length;
      await page.eval(() => pick(things[0].id));
      await key("Delete", "Delete");
      assert.strictEqual((await things()).length, count - 1);
    });
    await test("it fits onto a phone, and into a dark theme", async () => {
      await page.send("Emulation.setDeviceMetricsOverride", { width: 390, height: 800, deviceScaleFactor: 2, mobile: true });
      await drawn();
      for (const tab of ["#tabModel", "#tabScene"]) {
        await page.click(tab);
        await drawn();
        const [wide, there] = await page.eval(() => [document.documentElement.scrollWidth, innerWidth]);
        assert.ok(wide <= there, tab + ": " + wide + " wide on " + there);
      }
      const color = () => page.eval(() => getComputedStyle(document.body).backgroundColor);
      await page.eval(() => { document.documentElement.dataset.theme = "light"; });
      const light = await color();
      await page.eval(() => { document.documentElement.dataset.theme = "dark"; });
      assert.notStrictEqual(await color(), light);
    });
    await test("what was chosen is there again", async () => {
      await page.set("#display", "240x135");
      await page.set("#texture", "32");
      await page.send("Page.reload");
      await new Promise((r) => setTimeout(r, 500));
      await page.waitFor(() => document.body && document.body.dataset.ready === "scene-lab", 20000, "the page again");
      const p = await picture();
      assert.deepStrictEqual([p.width, p.height], [240, 135]);
      assert.strictEqual(await page.eval(() => document.getElementById("texture").value), "32");
    });
    await test("no script errors", async () => assert.deepStrictEqual(page.errors, []));
  } finally {
    await page.close();
  }
  console.log(passed + " passed");
})().catch((e) => { console.log("FAIL " + (e && e.stack ? e.stack : e)); process.exitCode = 1; });
