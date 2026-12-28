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
