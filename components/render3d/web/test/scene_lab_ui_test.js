#!/usr/bin/env node
// The Scene Lab in headless Chrome, with its WebAssembly module (espp's gltf, render3d and
// collision, components/render3d/console): the rocket is there and is drawn, with what it takes;
// dragging turns it and the wheel comes nearer; smaller textures take less memory; displays of
// other sizes; a .gltf that is opened with its other files, one of them a JPEG that the browser
// decodes; files that cannot be read say why. Then the scene: the crates fall asleep, a click
// throws a ball, what is dragged moves, the fields put, resize and turn it, things touch and are
// told, and gravity; the dark, shadows and fog, and what a thing looks like. Then 2D: the pinball
// table is played on with keys and fingers, and a scene is put together, of an image too, whose
// colors get fewer. And the page has no script errors, and works at the width of a phone.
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
      assert.ok(await cost(4) > 1.2 * model && await cost(4) < 3 * model, "and while it is read some more: " + await cost(4));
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
      // (that it is right is the host test's to tell, which compiles it)
      for (const part of ["// file: ", "rocket.glb", ".width = 320", "Camera::looking(Vector(", "camera.field_of_view = 0.9f", ".ambient = 0.4f"]) assert.ok(code.includes(part), part);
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
      assert.match(await page.text("#note"), /^1 of its pictures is no PNG\./);
      assert.match(await page.text("#partTable"), /Würfel <b>/);
      await drawn();
      const middle = await page.eval(() => [...document.getElementById("view").getContext("2d").getImageData(160, 120, 1, 1).data]);
      assert.ok(middle[1] > 240 && middle[0] < 20 && middle[2] < 20, "green: " + middle);
      const code = await page.text("#code");
      for (const part of ["// path: ", "model.load_file(path", ".decode_picture = decode_picture", "// decode_picture: a function"]) assert.ok(code.includes(part), part);
      // where the files beside it are large they have to be in memory while it is read
      assert.strictEqual(await page.text("#fits"), "fits");
      await page.set("#memory", "200");
      await openFiles([["square.gltf", scene.replace(/"byteLength":92/, '"byteLength":400000')], ["points.bin", Buffer.concat([points], 400000)], ["a picture.jpg", Buffer.from(jpeg, "base64")]]);
      await drawn();
      assert.ok(await cost(3) < 150 && await cost(4) > 400, "to draw it " + await cost(3) + " KB, to read it " + await cost(4));
      assert.strictEqual(await page.text("#fits"), "does not fit");
      assert.match(await page.text("#fitsWhy"), /Export it as a \.glb/);
      await page.set("#memory", "8000");
      // without its picture it is told, and drawn all the same
      await openFiles([["square.gltf", scene], ["points.bin", points]]);
      assert.match(await page.text("#note"), /pictures cannot be read/);
    });
    await test("a model with its folders is dropped", async () => {
      // what a browser gives for a folder, and for a file beside it
      await page.eval(async () => {
        const png = await new Promise((r) => { const c = document.createElement("canvas"); c.width = c.height = 16; const g = c.getContext("2d"); g.fillStyle = "#0000ff"; g.fillRect(0, 0, 16, 16); c.toBlob(r, "image/png"); });
        const points = new DataView(new ArrayBuffer(92));
        [-1, 1, 0, -1, -1, 0, 1, -1, 0, 1, 1, 0, 0, 0, 0, 1, 1, 1, 1, 0].forEach((v, i) => points.setFloat32(4 * i, v, true));
        [0, 1, 2, 0, 2, 3].forEach((v, i) => points.setUint16(80 + 2 * i, v, true));
        const scene = JSON.stringify({ asset: { version: "2.0" }, nodes: [{ mesh: 0 }], meshes: [{ primitives: [{ attributes: { POSITION: 0, TEXCOORD_0: 1 }, indices: 2, material: 0 }] }],
          materials: [{ pbrMetallicRoughness: { baseColorTexture: { index: 0 } }, extensions: { KHR_materials_unlit: {} } }], textures: [{ source: 0 }], images: [{ uri: "textures/base.png" }],
          buffers: [{ byteLength: 92, uri: "scene.bin" }], bufferViews: [{ buffer: 0, byteLength: 48 }, { buffer: 0, byteOffset: 48, byteLength: 32 }, { buffer: 0, byteOffset: 80, byteLength: 12 }],
          accessors: [{ bufferView: 0, componentType: 5126, count: 4, type: "VEC3" }, { bufferView: 1, componentType: 5126, count: 4, type: "VEC2" }, { bufferView: 2, componentType: 5123, count: 6, type: "SCALAR" }] });
        const file = (name, data) => ({ isFile: true, name, file: (yes) => yes(new File([data], name)) });
        const folder = (name, inside) => ({ isFile: false, name, createReader: () => { const parts = [inside, []]; return { readEntries: (yes) => yes(parts.shift()) }; } });
        const items = [file("scene.gltf", scene), file("scene.bin", points), folder("other", [file("base.png", "no picture")]), folder("textures", [file("base.png", png)])];
        await openFiles(await dropped({ items: items.map((entry) => ({ kind: "file", webkitGetAsEntry: () => entry })), files: [] }));
      });
      assert.strictEqual(await page.eval(() => document.getElementById("problem").hidden && document.getElementById("note").hidden), true, await page.text("#problem") + await page.text("#note"));
      await drawn();
      const middle = await page.eval(() => [...document.getElementById("view").getContext("2d").getImageData(160, 120, 1, 1).data]);
      assert.ok(middle[2] > 240 && middle[0] < 20, "blue: " + middle);
      // a file that is dropped by itself, by the page's own events
      await page.eval(() => {
        const transfer = new DataTransfer();
        transfer.items.add(new File(["something else, that is long enough"], "dropped.glb"));
        dispatchEvent(new DragEvent("drop", { dataTransfer: transfer, bubbles: true, cancelable: true }));
      });
      await page.waitFor(() => /no glTF/.test(document.getElementById("problem").textContent), 3000, "the dropped file to be read");
    });
    await test("what was chosen last counts, however long the others take", async () => {
      // squares with a picture each, which the browser takes a while to decode when it is told to
      const result = await page.eval(async () => {
        const square = async (color, kind) => {
          const c = document.createElement("canvas"); c.width = c.height = 16;
          const g = c.getContext("2d"); g.fillStyle = color; g.fillRect(0, 0, 16, 16);
          const picture = new Uint8Array(await (await new Promise((r) => c.toBlob(r, kind, 1))).arrayBuffer());
          let text = ""; for (const b of picture) text += String.fromCharCode(b);
          const points = new DataView(new ArrayBuffer(92));
          [-1, 1, 0, -1, -1, 0, 1, -1, 0, 1, 1, 0, 0, 0, 0, 1, 1, 1, 1, 0].forEach((v, i) => points.setFloat32(4 * i, v, true));
          [0, 1, 2, 0, 2, 3].forEach((v, i) => points.setUint16(80 + 2 * i, v, true));
          let numbers = ""; for (const b of new Uint8Array(points.buffer)) numbers += String.fromCharCode(b);
          return new File([JSON.stringify({ asset: { version: "2.0" }, nodes: [{ mesh: 0 }], meshes: [{ primitives: [{ attributes: { POSITION: 0, TEXCOORD_0: 1 }, indices: 2, material: 0 }] }],
            materials: [{ pbrMetallicRoughness: { baseColorTexture: { index: 0 } }, extensions: { KHR_materials_unlit: {} } }], textures: [{ source: 0 }], images: [{ uri: `data:${kind};base64,${btoa(text)}` }],
            buffers: [{ byteLength: 92, uri: "data:application/octet-stream;base64," + btoa(numbers) }], bufferViews: [{ buffer: 0, byteLength: 48 }, { buffer: 0, byteOffset: 48, byteLength: 32 }, { buffer: 0, byteOffset: 80, byteLength: 12 }],
            accessors: [{ bufferView: 0, componentType: 5126, count: 4, type: "VEC3" }, { bufferView: 1, componentType: 5126, count: 4, type: "VEC2" }, { bufferView: 2, componentType: 5123, count: 6, type: "SCALAR" }] })], color + ".gltf");
        };
        const wait = (ms) => new Promise((r) => setTimeout(r, ms));
        const middle = async () => { dirty = true; for (let i = 0; i < 3; i++) await new Promise((r) => requestAnimationFrame(r)); const d = document.getElementById("view").getContext("2d").getImageData(160, 120, 1, 1).data; return d[0] > 200 && d[1] < 60 ? "red" : d[1] > 100 && d[0] < 60 ? "green" : "other " + d; };
        const name = () => document.getElementById("fileName").textContent.split(" ")[0];
        const red = await square("red", "image/jpeg"), green = await square("green", "image/jpeg");
        const real = window.createImageBitmap, said = [];
        let slow = 300;
        window.createImageBitmap = async (...a) => { const ms = slow; slow = 0; await wait(ms); return real(...a); };
        try {
          // the first one's picture is still being decoded when the second is there already
          const first = openFiles([red]); await wait(30); await openFiles([green]);
          said.push([name(), await middle()]); await first; said.push([name(), await middle()]);
          await show(++opening, () => json(M._sl_reopen(32)), null); said.push([name(), await middle()]);
          // other textures while the picture is being decoded
          slow = 300;
          const third = openFiles([red]); await wait(30);
          document.getElementById("texture").value = "64"; document.getElementById("texture").onchange();
          await third; await wait(50); said.push([name(), await middle()]);
          // a file that takes long to read, and a short one after it
          const long = { path: "green.gltf", file: { size: 1, arrayBuffer: async () => { await wait(200); return green.arrayBuffer(); } } };
          const fourth = openFiles([long]); await openFiles([red]); await fourth;
          said.push([name(), await middle()]);
        } finally { window.createImageBitmap = real; }
        return said;
      });
      assert.deepStrictEqual(result, [["green.gltf", "green"], ["green.gltf", "green"], ["green.gltf", "green"], ["red.gltf", "red"], ["red.gltf", "red"]]);
      await page.set("#texture", "128");
    });
    await test("files that cannot be read say why", async () => {
      await page.eval(() => openFiles([{ path: "gone.glb", file: { size: 5, arrayBuffer: async () => { throw new Error("It is gone."); } } }]));
      assert.match(await page.text("#problem"), /gone\.glb cannot be read\. It is gone\./);
      await page.eval(() => openFiles([{ path: "huge.glb", file: { size: 2e9 } }]));
      assert.match(await page.text("#problem"), /too large/);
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
      // what is held is let go when the other tab is picked meanwhile
      const from = await at(0.3, 0.5);
      await mouse("mousePressed", from);
      await mouse("mouseMoved", [from[0] + 10, from[1]]);
      const there = (await things())[0].position;
      await page.click("#tabModel"); await drawn();
      assert.strictEqual(await page.eval(() => M._sl_drag(10, 10, 0, 0)), 0);
      for (let i = 1; i < 5; i++) await mouse("mouseMoved", [from[0] + 10 + 30 * i, from[1] - 20 * i]);
      await mouse("mouseReleased", from);
      await page.click("#tabScene"); await drawn();
      assert.deepStrictEqual((await things())[0].position, there);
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
      // and where the things are: the ball's circles round its middle, and as large as it is
      await page.set("#py", "1000"); await page.set("#pz", "0"); await page.set("#px", "0");
      await drawn();
      const round = await page.eval(() => {
        const c = document.getElementById("marks"), d = c.getContext("2d").getImageData(0, 0, c.width, c.height).data;
        let low = [1e9, 1e9], high = [-1, -1];
        for (let i = 3; i < d.length; i += 4) {
          if (d[i] < 100 || d[i - 1] < 200 || d[i - 2] < 200 || d[i - 3] < 200) continue; // the white lines
          const at = [(i >> 2) % c.width, Math.floor((i >> 2) / c.width)];
          low = low.map((v, k) => Math.min(v, at[k])); high = high.map((v, k) => Math.max(v, at[k]));
        }
        return { x: (low[0] + high[0]) / 2 / c.width, y: (low[1] + high[1]) / 2 / c.height, high: (high[1] - low[1]) / c.height };
      });
      // (3.4 m away and 80 mm below the middle of the view, which is 0.9 rad high)
      const all = 2 * 3.4 * Math.tan(0.45);
      near(round.x, 0.5, 0.01, "from left to right"); near(round.y, 0.5 + 0.08 / all, 0.02, "from the top"); near(round.high, 0.3 / all, 0.02, "its size");
      // a place out of the room is not taken, and the field says so
      await page.set("#px", "99999");
      assert.strictEqual(await number("px"), 1600);
      // names are not given again
      await page.click("#addBall"); await page.click("#addBall");
      await page.eval(() => pick(things.find((t) => names.get(t.id) === "Ball 2").id));
      await page.click("#removeBtn");
      await page.click("#addBall");
      assert.deepStrictEqual((await things()).map((t) => t.name), ["Box 1", "Ball 1", "Ball 3", "Ball 4"]);
      for (const name of ["Ball 4", "Ball 3"]) { await page.eval((n) => pick(things.find((t) => names.get(t.id) === n).id), name); await page.click("#removeBtn"); }
      await page.eval(() => pick(things.find((t) => names.get(t.id) === "Ball 1").id));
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
      await page.set("#tiltZ", "80");
      await page.waitFor(() => { readThings(); return things.every((t) => t.position[2] > 0.5); }, 10000, "them to fall to the front");
      await page.click("#levelBtn");
      await page.set("#gravity", false);
      await page.waitFor(() => { readThings(); return things.some((t) => t.position[1] > 0.8); }, 15000, "one to float up");
      await page.set("#gravity", true);
      await page.set("#collider", "4");
      await page.click("#addModel");
      assert.strictEqual((await things()).pop().kind, "model_in_ball");
      // there is room for so many, which is told until there is room again
      await page.eval(() => { for (let i = 0; i < 48; i++) document.getElementById("addBox").click(); });
      assert.match(await page.text("#putNote"), /48 things/);
      assert.strictEqual((await things()).length, 48);
      await page.click("#emptyBtn");
      assert.strictEqual(await page.eval(() => document.getElementById("putNote").hidden), true);
      await page.click("#addBall");
    });
    await test("the keyboard turns it and stops the time", async () => {
      await page.eval(() => document.getElementById("marks").focus());
      const key = async (k, code) => { for (const type of ["keyDown", "keyUp"]) await page.send("Input.dispatchKeyEvent", { type, key: k, code, text: type === "keyDown" && k.length === 1 ? k : undefined }); };
      await key(" ", "Space");
      assert.strictEqual(await page.text("#playBtn"), "Let time go on");
      const first = await picture();
      await key("ArrowLeft", "ArrowLeft");
      assert.notStrictEqual((await picture()).sum, first.sum);
      // but not the browser's own keys
      const taken = (init) => page.eval((o) => !document.getElementById("marks").dispatchEvent(new KeyboardEvent("keydown", { ...o, bubbles: true, cancelable: true })), init);
      assert.strictEqual(await taken({ key: "+" }), true);
      for (const keys of [{ key: "+", metaKey: true }, { key: "-", ctrlKey: true }, { key: "ArrowLeft", altKey: true }]) assert.strictEqual(await taken(keys), false, JSON.stringify(keys));
      const count = (await things()).length;
      await page.eval(() => pick(things[0].id));
      await key("Delete", "Delete");
      assert.strictEqual((await things()).length, count - 1);
    });
    await test("the light, the dark and fog, with the C++ for them", async () => {
      await page.eval(() => { if (playing) play(false); });
      await page.click("#emptyBtn");
      await page.click("#addBall");
      const code = () => page.text("#sceneCode"), day = await picture();
      assert.match(await code(), /draw_shadow\(mesh, frame, [^]*draw_sprites\(puffs/);
      await page.set("#shadows", false);
      assert.notStrictEqual((await picture()).sum, day.sum);
      assert.ok(!/draw_shadow/.test(await code()));
      await page.set("#shadows", true);
      assert.strictEqual((await picture()).sum, day.sum);
      await page.set("#dark", true);
      const dark = await picture();
      assert.notStrictEqual(dark.sum, day.sum);
      assert.match(await code(), /Lamp\{/);
      assert.strictEqual(await page.eval(() => document.getElementById("shadows").disabled), true);
      assert.strictEqual(await page.eval(() => document.getElementById("sightField").hidden), true);
      await page.set("#fog", true);
      const fog = await picture();
      assert.notStrictEqual(fog.sum, dark.sum);
      assert.match(await code(), /const Fog fog\{[^]*\.to = 8\.0f/);
      await page.set("#sight", "4");
      assert.notStrictEqual((await picture()).sum, fog.sum);
      assert.match(await code(), /\.to = 4\.0f/);
      await page.set("#fog", false); await page.set("#dark", false); await page.set("#sight", "8");
      assert.strictEqual((await picture()).sum, day.sum);
    });
    await test("what a thing looks like", async () => {
      await page.click("#emptyBtn");
      await page.click("#addBox");
      const look = () => page.eval(() => { const t = pickedThing(); return { color: t.color, blend: t.blend, wood: t.wood, opacity: Math.round(t.opacity * 100) / 100, value: document.getElementById("paintBlend").value, slider: !document.getElementById("opacityField").hidden }; });
      const wooden = await look();
      assert.deepStrictEqual([wooden.blend, wooden.wood, wooden.value], [0, true, "3"]);
      const wood = await picture();
      await page.set("#paintBlend", "1"); // it is seen through at once
      assert.deepStrictEqual(await look(), { ...wooden, blend: 1, wood: false, opacity: 0.4, value: "1", slider: true });
      assert.notStrictEqual((await picture()).sum, wood.sum);
      await page.set("#paintColor", "#00ff00");
      await page.set("#paintOpacity", "0.75");
      assert.deepStrictEqual(await look(), { color: "#00ff00", blend: 1, wood: false, opacity: 0.75, value: "1", slider: true });
      assert.match(await page.text("#sceneCode"), /rgb565\(0, 255, 0\)[^]*Blend::Mix, \.opacity = 0\.75f/);
      await page.set("#paintBlend", "3");
      assert.strictEqual((await picture()).sum, wood.sum);
      // only a box is of wood, and a model looks as its file says
      await page.click("#addBall");
      assert.strictEqual(await page.eval(() => document.getElementById("paintBlend").options[0].disabled), true);
      await page.click("#addModel");
      assert.strictEqual(await page.eval(() => document.getElementById("looks").hidden), true);
      assert.match(await page.text("#sceneCode"), /model\.draw\(renderer, frame\)/);
    });
    await test("what goes to the display", async () => {
      await page.click("#emptyBtn");
      await page.set("#showSent", true);
      const row = (n) => page.eval((i) => document.querySelectorAll("#sentTable tr")[i].children[1].textContent, n);
      const pink = () => page.eval(() => { const c = document.getElementById("marks"), d = c.getContext("2d").getImageData(0, 0, c.width, c.height).data; let n = 0; for (let i = 0; i < d.length; i += 4) n += d[i] > 200 && d[i + 1] < 120 && d[i + 2] > 180; return n; });
      await drawn();
      await page.eval(() => { dirty = true; }); await drawn();
      assert.deepStrictEqual([await row(0), await row(1), await row(2), await row(3)], ["0", "0 (0 %)", "0.0 ms", "32.2 ms"]);
      assert.strictEqual(await pink(), 0);
      await page.click("#addBall"); await drawn();
      assert.match(await row(1), /^\d{3,5} \(\d+(\.\d)? %\)$/);
      assert.ok(await pink() > 100, "it is marked");
      await page.set("#bus", "80"); await drawn();
      assert.strictEqual(await row(3), "16.8 ms");
      await page.set("#bus", "40");
      // while time goes on it is told in the mean
      await page.click("#playBtn");
      await page.waitFor(() => /^\d+\.\d$/.test(document.querySelector("#sentTable tr td.num").textContent), 3000, "a mean");
      await page.click("#playBtn");
      await page.set("#showSent", false);
    });

    await test("the pinball table is played on", async () => {
      await page.set("#display", "240x135");
      await page.click("#tabFlat");
      let p = await picture();
      assert.deepStrictEqual([p.width, p.height], [320, 240]); // whatever was chosen
      assert.strictEqual(await page.eval(() => document.getElementById("display").disabled), true);
      assert.match(await page.text("#drawn"), /^\d+ things in view/);
      await page.click("#newTableBtn"); // (and time goes on again)
      const table = () => page.eval(() => json(M._sl_flat_play(0, 0, 0, 0)));
      const colorAt = (x, y) => page.eval((a, b) => [...document.getElementById("view").getContext("2d").getImageData(a, b, 1, 1).data].slice(0, 3), x, y);
      // the tip of the left flipper is yellow above where it rests, when it is up: by a key or a finger
      const up = async (side) => { await drawn(); await new Promise((r) => setTimeout(r, 150)); await drawn(); return page.eval((x) => { const d = document.getElementById("view").getContext("2d").getImageData(x, 228, 24, 1).data; for (let i = 0; i < d.length; i += 4) if (d[i] > 240 && d[i + 1] > 180 && d[i + 2] < 100) return true; return false; }, side === "left" ? 98 : 178); };
      const hold = (type, key, code) => page.send("Input.dispatchKeyEvent", { type, key, code });
      const sides = async () => page.eval(() => [...keys].sort().join());
      const rest = await picture();
      await hold("keyDown", "ArrowLeft", "ArrowLeft");
      assert.strictEqual(await sides(), "left");
      await page.waitFor(() => true, 100, "a moment"); await drawn(); await drawn();
      assert.notStrictEqual((await picture()).sum, rest.sum);
      await hold("keyDown", "ArrowRight", "ArrowRight");
      assert.strictEqual(await sides(), "left,right");
      // a key that comes up somewhere else is let go as well
      await page.eval(() => document.getElementById("saveBtn").focus());
      await hold("keyUp", "ArrowLeft", "ArrowLeft"); await hold("keyUp", "ArrowRight", "ArrowRight");
      assert.strictEqual(await sides(), "");
      await page.eval(() => document.getElementById("marks").focus());
      // the space bar shoots the ball in
      assert.strictEqual((await table()).waiting, true);
      await hold("keyDown", " ", "Space"); await hold("keyUp", " ", "Space");
      await page.waitFor(() => !json(M._sl_flat_play(0, 0, 0, 0)).waiting, 3000, "the ball to be shot");
      // and so does a press on the picture, whose left half is the left flipper
      await page.click("#newTableBtn");
      assert.strictEqual((await table()).waiting, true);
      await page.eval(() => { window.asked = []; const real = M._sl_flat_play; M._sl_flat_play = (...a) => { asked.push(a[1]); return real(...a); }; });
      const left = await at(0.2, 0.5), right = await at(0.8, 0.5);
      await mouse("mousePressed", left); await drawn(); await mouse("mouseReleased", left); await drawn();
      await mouse("mousePressed", right); await drawn(); await mouse("mouseReleased", right); await drawn();
      const asked = await page.eval(() => asked);
      assert.ok(asked.includes(5) && asked.includes(1) && asked.includes(6) && asked.includes(2), asked.join());
      assert.deepStrictEqual(asked.map((v) => v & 3).filter((v, i, all) => v && v !== all[i - 1]), [1, 2], "the left one and then the right one");
      assert.strictEqual(asked[asked.length - 1], 0);
      assert.strictEqual((await table()).waiting, false);
      // on a stopped one nothing moves
      await page.click("#playBtn");
      p = await picture();
      assert.strictEqual((await picture()).sum, p.sum);
      await page.set("#display", "320x240");
    });

    const flat = () => page.eval(() => json(M._sl_flat_things()));
    await test("a 2D scene is put together", async () => {
      await page.click("#ownBtn");
      assert.strictEqual(await page.eval(() => document.getElementById("display").disabled), false);
      assert.deepStrictEqual((await flat()).map((t) => t.kind), ["box", "bar", "ball", "image", "text"]);
      assert.match(await page.text("#flatCode"), /^\/\/ kRocket: see "Save as C\+\+"\nusing namespace espp::render2d;/);
      await page.click("#clearBtn");
      assert.strictEqual((await flat()).length, 0);
      await page.set("#ground", false);
      assert.strictEqual((await picture()).seen, 0);
      await page.click("#flatBox");
      assert.strictEqual(await page.text("#flatTitle"), "Box");
      for (const [id, v] of [["#fx", "160"], ["#fy", "120"], ["#fa", "90"], ["#f0", "100"], ["#f1", "20"], ["#f2", "0"]]) await page.set(id, v);
      // 100 x 20 pixels, upright
      const box = await picture();
      assert.ok(Math.abs(box.seen - 2000) < 250, "pixels of it: " + box.seen);
      assert.match(await page.text("#flatCode"), /Box2<float>\{\.half = Vector\(50\.0f, 10\.0f\), \.radius = 0\},\n +frame_at\(Vector\(160\.0f, 120\.0f\), 1\.5708f\)/);
      await page.set("#flatColor", "#00ff00");
      await page.set("#flatOpacity", "0.5");
      const [one] = await flat();
      assert.deepStrictEqual([one.color, one.opacity], ["#00ff00", 0.5]);
      // an empty field changes nothing
      await page.set("#fx", "");
      assert.strictEqual((await flat())[0].at[0], 160);
      // it is dragged, and nothing else comes along
      await drag([0.5, 0.5], [0.75, 0.25]);
      let [moved] = await flat();
      near(moved.at[0], 240, 1, "to the right"); near(moved.at[1], 60, 1, "up");
      near(await number("fx"), moved.at[0], 0.1, "and the field tells where to");
      // keys move it by a pixel, or by ten
      await page.eval(() => document.getElementById("marks").focus());
      const key = async (k, modifiers = 0) => { for (const type of ["keyDown", "keyUp"]) await page.send("Input.dispatchKeyEvent", { type, key: k, code: k, modifiers }); };
      await key("ArrowRight"); await key("ArrowUp", 8);
      const [nudged] = await flat();
      near(nudged.at[0] - moved.at[0], 1, 0.01, "one"); near(nudged.at[1] - moved.at[1], -10, 0.01, "ten");
      // what comes later is before it, until it is put behind
      await page.click("#flatText" + "Btn");
      await page.set("#flatText", "Hello \"you\"");
      assert.match(await page.text("#flatCode"), /draw_text\("Hello \\"you\\""/);
      assert.strictEqual(await page.eval(() => document.getElementById("fa").disabled), true);
      await page.click("#backBtn");
      assert.deepStrictEqual((await flat()).map((t) => t.kind), ["text", "box"]);
      await page.click("#frontBtn");
      assert.deepStrictEqual((await flat()).map((t) => t.kind), ["box", "text"]);
      await key("x"); // (no key of it)
      await page.eval(() => document.getElementById("marks").focus());
      await key("Delete");
      assert.deepStrictEqual((await flat()).map((t) => t.kind), ["box"]);
      assert.strictEqual(await page.text("#flatTitle"), "Nothing picked");
    });
    await test("the view of it: what is below the pointer stays there", async () => {
      await page.click("#resetView");
      // in the middle, about which it is turned, so that it stays in the picture
      const id = (await flat())[0].id;
      await page.eval((n) => flatPick(n), id);
      await page.set("#fx", "160"); await page.set("#fy", "120");
      await page.eval(() => flatPick(-1));
      const first = await picture(), [before] = await flat();
      const place = async () => { const [t] = await flat(); return t.corners[0]; };
      assert.ok((await page.text("#flatCode")).includes("renderer.begin();"));
      const start = await place();
      await drag([0.2, 0.8], [0.3, 0.7]);
      const shifted = await place();
      near(shifted[0] - start[0], 32, 1, "to the right"); near(shifted[1] - start[1], -24, 1, "up");
      assert.deepStrictEqual((await flat())[0].at, before.at); // the thing itself is where it was
      await drag([0.2, 0.8], [0.35, 0.8], { modifiers: 8 });
      const turned = await flat();
      const angle = (t) => Math.atan2(t.corners[1][1] - t.corners[0][1], t.corners[1][0] - t.corners[0][0]);
      assert.ok(Math.abs(angle(turned[0]) - Math.PI / 2) > 0.3, "it is turned");
      // the wheel, at the thing's corner
      const [x, y] = await place(), [px, py] = await at(x / 320, y / 240);
      await page.send("Input.dispatchMouseEvent", { type: "mouseWheel", x: px, y: py, deltaX: 0, deltaY: -400 });
      await drawn();
      const [cx, cy] = await place();
      near(cx, x, 0.7, "where it was"); near(cy, y, 0.7, "where it was");
      assert.ok(await page.eval(() => views.flat.zoom) > 1.5);
      // dragged in that view it follows the pointer
      const middle = (t) => [(t.corners[0][0] + t.corners[2][0]) / 2, (t.corners[0][1] + t.corners[2][1]) / 2];
      const m = middle((await flat())[0]);
      assert.ok(m[0] > 5 && m[0] < 315 && m[1] > 5 && m[1] < 235, "it is in the picture: " + m);
      await drag([m[0] / 320, m[1] / 240], [0.4, 0.6]);
      const now = middle((await flat())[0]);
      near(now[0], 128, 1.5, "from the left"); near(now[1], 144, 1.5, "from the top");
      await page.set("#fx", "160"); await page.set("#fy", "120");
      await page.eval(() => flatPick(-1));
      assert.ok(!(await page.text("#flatCode")).includes("renderer.begin();"));
      await page.click("#resetView");
      assert.strictEqual((await picture()).sum, first.sum);
      assert.ok((await page.text("#flatCode")).includes("renderer.begin();"));
      // what is held is let go when another tab is picked meanwhile
      const held = await at(0.5, 0.5);
      await mouse("mousePressed", held);
      assert.strictEqual(await page.eval(() => M._sl_flat_drag(160, 120)), 1);
      await page.click("#tabModel");
      assert.strictEqual(await page.eval(() => M._sl_flat_drag(10, 10)), 0);
      await mouse("mouseReleased", held);
      await page.click("#tabFlat");
    });
    await test("an image is opened, with fewer colors and a header for it", async () => {
      await page.click("#clearBtn");
      const png = (w, h) => page.eval(async (a, b) => {
        const c = document.createElement("canvas"); c.width = a; c.height = b;
        const g = c.getContext("2d"), all = g.createLinearGradient(0, 0, a, b);
        all.addColorStop(0, "red"); all.addColorStop(0.5, "lime"); all.addColorStop(1, "blue");
        g.fillStyle = all; g.beginPath(); g.ellipse(a / 2, b / 2, a / 2, b / 2, 0, 0, 7); g.fill();
        const blob = await new Promise((r) => c.toBlob(r, "image/png"));
        await openImage(new File([blob], "My ball.png"));
        return blob.size;
      }, w, h);
      await png(400, 200); // larger than is of use on a small display
      assert.match(await page.text("#imageName"), /^My ball\.png · 128 × 64 · 16 KB in flash$/);
      const [one] = await flat();
      assert.deepStrictEqual([one.kind, one.name, one.size[0]], ["image", "kMyBall", 1]);
      assert.strictEqual(await page.eval(() => document.getElementById("imageSoft").disabled), true); // (without a palette)
      const many = await picture();
      near(many.seen, Math.PI * 64 * 32, 120, "pixels of it");
      await page.set("#imageColors", "16");
      assert.match(await page.text("#imageName"), /4\.1 KB in flash/);
      assert.notStrictEqual((await picture()).sum, many.sum);
      assert.strictEqual(await page.eval(() => document.getElementById("imageSoft").disabled), false);
      const hard = await picture();
      await page.set("#imageSoft", true);
      assert.notStrictEqual((await picture()).sum, hard.sum);
      const colors = () => page.eval(() => { const d = document.getElementById("view").getContext("2d").getImageData(0, 0, 320, 240).data, all = new Set(); for (let i = 0; i < d.length; i += 4) all.add(d[i] << 16 | d[i + 1] << 8 | d[i + 2]); return all.size; });
      await drawn();
      assert.ok(await colors() <= 17, "colors: " + await colors());
      await page.set("#imageWidth", "64");
      assert.match(await page.text("#imageName"), /64 × 32 · 1\.1 KB in flash/);
      // the header, as it would be saved
      const saved = await page.eval(async () => {
        const real = HTMLAnchorElement.prototype.click, got = {};
        HTMLAnchorElement.prototype.click = function () { got.name = this.download; got.url = this.href; };
        try { document.getElementById("saveImageBtn").click(); } finally { HTMLAnchorElement.prototype.click = real; }
        return { name: got.name, text: await (await fetch(got.url)).text() };
      });
      assert.strictEqual(saved.name, "my_ball.hpp");
      assert.match(saved.text, /inline constexpr espp::render2d::Image kMyBall\{\n    \.width = 64,\n    \.height = 32,/);
      // two of them are as many bytes as one
      const flash = () => page.eval(() => document.querySelector("#flatCosts tr td.num").textContent);
      await drawn();
      const alone = await flash();
      await page.click("#flatImage"); await drawn();
      assert.strictEqual(await flash(), alone);
      // what is no picture says so, and what was there stays
      await page.eval(() => openImage(new File(["something else"], "a.png")));
      assert.match(await page.text("#imageProblem"), /a\.png is no picture/);
      assert.strictEqual((await flat()).length, 2);
      // a picture is dropped, and then a model, which goes to where models are
      await page.click("#tableBtn");
      const drop = (name, text) => page.eval(async (called, base64) => {
        const transfer = new DataTransfer();
        transfer.items.add(new File([Uint8Array.from(atob(base64), (c) => c.charCodeAt(0))], called));
        dispatchEvent(new DragEvent("drop", { dataTransfer: transfer, bubbles: true, cancelable: true }));
      }, name, text);
      const dot = await page.eval(() => { const c = document.createElement("canvas"); c.width = c.height = 1; return c.toDataURL("image/png").split(",")[1]; });
      await drop("dot.png", dot);
      await page.waitFor(() => /^dot\.png · 1 × 1/.test(document.getElementById("imageName").textContent), 3000, "the picture");
      assert.strictEqual(await page.eval(() => document.body.dataset.flat), "own");
      await drop("some.glb", Buffer.from("something else, that is long enough").toString("base64"));
      await page.waitFor(() => /no glTF/.test(document.getElementById("problem").textContent), 3000, "the model");
      assert.strictEqual(await page.eval(() => document.body.dataset.tab), "model");
      await page.click("#sampleBtn");
    });
    await test("the tabs, by the keyboard", async () => {
      const key = (k) => page.eval((name) => document.activeElement.dispatchEvent(new KeyboardEvent("keydown", { key: name, bubbles: true })), k);
      await page.click("#tabModel"); await page.eval(() => document.getElementById("tabModel").focus());
      const seen = [];
      for (const k of ["ArrowRight", "ArrowRight", "ArrowRight", "ArrowLeft"]) { await key(k); seen.push(await page.eval(() => document.body.dataset.tab + " " + document.activeElement.id)); }
      assert.deepStrictEqual(seen, ["scene tabScene", "flat tabFlat", "model tabModel", "flat tabFlat"]);
      // panels of the others are not there
      const there = () => page.eval(() => [...document.querySelectorAll(".panel h2")].filter((h) => h.offsetParent).map((h) => h.textContent));
      await page.click("#ownBtn");
      await page.eval(() => flatPick(-1));
      assert.deepStrictEqual(await there(), ["What to see", "Image", "Put in", "Display", "Nothing picked", "What goes to the display", "On a microcontroller", "In C++"]);
      await page.click("#tableBtn");
      assert.deepStrictEqual(await there(), ["What to see", "Display", "What goes to the display"]);
      await page.click("#tabModel");
      assert.deepStrictEqual(await there(), ["Model", "Display", "On a microcontroller", "In C++", "Parts"]);
    });
    await test("it fits onto a phone, and into a dark theme", async () => {
      await page.send("Emulation.setDeviceMetricsOverride", { width: 390, height: 800, deviceScaleFactor: 2, mobile: true });
      await drawn();
      for (const tab of ["#tabModel", "#tabScene", "#tabFlat", "#ownBtn"]) {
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
    await test("two fingers come nearer, and throw nothing", async () => {
      await page.click("#tabScene");
      await page.click("#emptyBtn");
      await page.click("#resetView");
      const [x, y] = await at(0.5, 0.5), away = () => page.eval(() => views.scene.away);
      const before = await away();
      const fingers = (type, apart) => page.send("Input.dispatchTouchEvent", { type, touchPoints: apart ? [{ x: x - apart, y, id: 1 }, { x: x + apart, y, id: 2 }] : [] });
      await fingers("touchStart", 30); await fingers("touchMove", 45); await fingers("touchMove", 60); await fingers("touchEnd", 0);
      near(await away(), before / 2, 0.05, "twice as near");
      assert.strictEqual((await things()).length, 0);
      // and in 2D
      await page.click("#tabFlat"); await page.click("#ownBtn"); await page.click("#clearBtn");
      const [fx, fy] = await at(0.5, 0.5);
      const apart = (type, by) => page.send("Input.dispatchTouchEvent", { type, touchPoints: by ? [{ x: fx - by, y: fy, id: 1 }, { x: fx + by, y: fy, id: 2 }] : [] });
      await apart("touchStart", 30); await apart("touchMove", 45); await apart("touchMove", 60); await apart("touchEnd", 0);
      near(await page.eval(() => views.flat.zoom), 2, 0.1, "twice as large");
    });
    await test("what was chosen is there again", async () => {
      await page.set("#display", "240x135");
      await page.set("#texture", "32");
      await page.set("#bus", "320");
      await page.send("Page.reload");
      await new Promise((r) => setTimeout(r, 500));
      await page.waitFor(() => document.body && document.body.dataset.ready === "scene-lab", 20000, "the page again");
      const p = await picture();
      assert.deepStrictEqual([p.width, p.height], [240, 135]);
      assert.deepStrictEqual(await page.eval(() => ["texture", "bus"].map((id) => document.getElementById(id).value)), ["32", "320"]);
    });
    await test("no script errors", async () => assert.deepStrictEqual(page.errors, []));
  } finally {
    await page.close();
  }
  console.log(passed + " passed");
})().catch((e) => { console.log("FAIL " + (e && e.stack ? e.stack : e)); process.exitCode = 1; });
