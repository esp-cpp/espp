#!/usr/bin/env node
// The Drive Lab's codec (the block of drive_lab.html between
// `// --- begin drive lab codec` and `// --- end drive lab codec ---`) against
// the C++ codec's golden vectors, components/control_loop/test/drive_vectors.txt,
// which drive_host_test writes from drive_protocol.hpp and checks still match
// it: every request value must encode to the C++ payload, every reply payload
// decode to the C++ value. Also the page's pure helpers (drive lab analysis):
// the keyboard / pad / gamepad sticks, the path trail, the map's view and grid.
//
//   node components/control_loop/web/test/drive_lab_codec_test.js
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");

const root = path.resolve(__dirname, "..", "..", "..", "..");
const html = fs.readFileSync(path.join(__dirname, "..", "drive_lab.html"), "utf8");
function block(name) {
  const begin = html.indexOf("    // --- begin " + name);
  const end = html.indexOf("    // --- end " + name + " ---");
  assert.ok(begin > 0 && end > begin, name + " block markers not found in drive_lab.html");
  const text = html.slice(begin, end);
  assert.ok(!/\b(document|window|els|navigator|location)\b/.test(text.replace(/\/\/.*$/gm, "")),
            "the " + name + " block must not touch the DOM / page state");
  return text;
}
const plantSpec = fs.readFileSync(path.join(root, "components", "dispatcher", "web", "shared", "plant_spec.js"), "utf8");
const C = new Function(block("drive lab codec") + block("drive lab analysis") + plantSpec + `
  return { T_GET_STATE, T_SET_TARGET, T_SET_PLANNER, T_SET_WHEEL_CONTROLLER, T_SET_WHEEL_PLANT, T_SET_GEOMETRY,
           T_SET_DISTURBANCE, T_SET_RUNNING, T_RESET, T_STATE, T_ERROR, DRIVE_CHANNELS, encodeRequest, encWheelPlant,
           decodeState, decodeError, controllerProblem, plannerProblem, geometryProblem, plantSpecToWire, plantToSpec,
           encSetStream, decodeSchema, decodeSamples, keyStick, padStick, gamepadStick, sameStick, isZeroStick,
           trailAppend, niceStep, fitView, toCanvas, samplesCsv, parsePlantSpec };`)();

let passed = 0;
function test(name, fn) {
  try { fn(); passed++; console.log("ok   " + name); }
  catch (e) { console.log("FAIL " + name + "\n     " + (e && e.stack ? e.stack : e)); process.exitCode = 1; }
}
const hex = (b) => Buffer.from(b).toString("hex");
const vectors = fs.readFileSync(path.join(root, "components/control_loop/test/drive_vectors.txt"), "utf8").split("\n")
  .filter((l) => l && !l.startsWith("#")).map((line) => {
    const f = line.split("\t");
    assert.strictEqual(f.length, 5, "malformed vector line: " + line);
    return { name: f[0], dir: f[1], type: Number.parseInt(f[2], 16),
             payload: Uint8Array.from(f[3].match(/../g) || [], (b) => Number.parseInt(b, 16)), value: JSON.parse(f[4]) };
  });

// A decoded value equals the C++ value: floats to float precision (the vectors
// print them with %.9g), null = an infinite plant input limit.
function same(actual, expected, where) {
  if (expected === null) {
    assert.ok(actual === Infinity || actual === -Infinity, where + ": expected +/-Infinity, got " + actual);
  } else if (typeof expected === "number") {
    assert.strictEqual(typeof actual, "number", where + ": not a number");
    assert.strictEqual(Math.fround(actual), Math.fround(expected), where + ": " + actual + " != " + expected);
  } else if (Array.isArray(expected)) {
    assert.ok(Array.isArray(actual) && actual.length === expected.length, where + ": array length");
    expected.forEach((v, i) => same(actual[i], v, where + "[" + i + "]"));
  } else if (expected && typeof expected === "object") {
    assert.deepStrictEqual(Object.keys(actual).sort(), Object.keys(expected).sort(), where + ": keys");
    for (const k of Object.keys(expected)) same(actual[k], expected[k], where + "." + k);
  } else {
    assert.strictEqual(actual, expected, where);
  }
}

test("the vectors file has every message", () => {
  const types = new Set(vectors.map((v) => v.type));
  for (const t of [C.T_GET_STATE, C.T_SET_TARGET, C.T_SET_PLANNER, C.T_SET_WHEEL_CONTROLLER, C.T_SET_WHEEL_PLANT,
                   C.T_SET_GEOMETRY, C.T_SET_DISTURBANCE, C.T_SET_RUNNING, C.T_RESET, C.T_STATE, C.T_ERROR])
    assert.ok(types.has(t), "no vector of type 0x" + t.toString(16));
});
for (const v of vectors) {
  test(v.dir + " " + v.name, () => {
    if (v.dir === "h2d") {
      assert.strictEqual(hex(C.encodeRequest(v.type, v.value)), hex(v.payload));
    } else if (v.type === C.T_STATE) {
      const s = C.decodeState(v.payload);
      assert.ok(s, "decodeState returned null");
      same(s, v.value, "state");
    } else if (v.type === C.T_ERROR) {
      assert.deepStrictEqual(C.decodeError(v.payload), v.value);
    } else {
      assert.fail("unexpected d2h type 0x" + v.type.toString(16));
    }
  });
}

test("STATE: truncated, trailing or out-of-range payloads are refused", () => {
  const st = vectors.find((v) => v.type === C.T_STATE).payload;
  assert.strictEqual(C.decodeState(st.subarray(0, st.length - 1)), null);
  assert.strictEqual(C.decodeState(Uint8Array.from([...st, 0])), null);
  // the planner's envelope flag: 1 (flags, period, time, telemetry, target x2, 11 planner f32s) bytes in
  const envelopeAt = 1 + 4 + 4 + 1 + 4 + 4 + 11 * 4;
  assert.strictEqual(st[envelopeAt], 1, "the vector's envelope flag");
  const bad = Uint8Array.from(st); bad[envelopeAt] = 2;
  assert.strictEqual(C.decodeState(bad), null);
  const badType = Uint8Array.from(st); badType[envelopeAt + 1 + 8] = 9; // the wheel controller's type byte
  assert.strictEqual(C.decodeState(badType), null);
  assert.strictEqual(C.decodeError(new Uint8Array(3)), null);
});

test("STATE flags: bit0 simulated, bit1 running, independently", () => {
  const st = Uint8Array.from(vectors.find((v) => v.type === C.T_STATE).payload);
  for (const [flags, sim, run] of [[0, false, false], [1, true, false], [2, false, true], [3, true, true]]) {
    st[0] = flags;
    const s = C.decodeState(st);
    assert.deepStrictEqual([s.simulated, s.running], [sim, run], "flags " + flags);
  }
});

test("the telemetry channels the page expects are the C++ ones", () => {
  const hpp = fs.readFileSync(path.join(root, "components/control_loop/include/drive_protocol.hpp"), "utf8");
  const body = hpp.slice(hpp.indexOf("telemetry_channels()"));
  const names = [...body.slice(0, body.indexOf("};")).matchAll(/"([^"]+)"/g)].map((m) => m[1]);
  assert.deepStrictEqual(C.DRIVE_CHANNELS, names);
});

test("a wheel motor spec maps to the SET_WHEEL_PLANT the C++ builds", () => {
  const v = vectors.find((x) => x.name === "set wheel plant");
  const parsed = C.parsePlantSpec({ format: "espp.plant/1", input: { name: "voltage", unit: "V" }, output: { name: "wheel speed", unit: "rad/s" },
    model: { type: "dc_motor", inertia: 0.002, damping: 0.001, motor_constant: 0.05, resistance: 1, inductance: 0.001 },
    effects: { input_limits: [-12, 12], noise: 0.05 } });
  const wire = C.plantSpecToWire(parsed);
  // the C++ builds from float parameters, the JS from doubles: a few ulps apart
  for (const k of ["a", "b", "c"]) wire[k].forEach((x, i) => assert.ok(Math.abs(x - v.value[k][i]) <= 1e-5 * Math.max(1, Math.abs(x)), k + "[" + i + "]"));
  assert.deepStrictEqual(wire.input, v.value.input);
  assert.deepStrictEqual(wire.output, v.value.output);
  assert.strictEqual(wire.input_min, -12); assert.strictEqual(wire.input_max, 12);
  // and the device's motor round-trips through the editor's state-space spec, byte for byte
  const s = C.decodeState(vectors.find((x) => x.type === C.T_STATE).payload);
  const spec = C.plantToSpec(s.wheel_plant, "", s.wheel_input, s.wheel_output);
  const back = C.plantSpecToWire(C.parsePlantSpec(JSON.parse(JSON.stringify(spec))));
  assert.strictEqual(hex(C.encWheelPlant(back)), hex(C.encWheelPlant({ ...s.wheel_plant, input: s.wheel_input, output: s.wheel_output })));
  assert.throws(() => C.encWheelPlant({ a: [1], b: [1, 2], c: [1, 2], d: 0 }), /do not agree/);
});

test("plannerProblem mirrors what the device refuses", () => {
  const p = C.decodeState(vectors.find((x) => x.type === C.T_STATE).payload).planner;
  assert.strictEqual(C.plannerProblem(p, 0.001), null);
  const bad = (edit) => { const q = JSON.parse(JSON.stringify(p)); edit(q); return C.plannerProblem(q, 0.001); };
  assert.match(bad((q) => { q.max_linear_velocity = -1; }), />= 0/);
  assert.match(bad((q) => { q.max_angular_velocity = 0; }), /velocities must be > 0/);
  assert.match(bad((q) => { q.stopping.max_linear_acceleration = 0; }), /accelerations must be > 0/);
  assert.match(bad((q) => { q.driving.max_linear_jerk = NaN; }), /must be a number/);
  assert.match(bad((q) => { q.planning_period = 0.0005; }), /at least the wheel loop period/);
  assert.strictEqual(bad((q) => { q.max_reverse_linear_velocity = 0; q.driving.max_linear_jerk = 0; q.max_centripetal_acceleration = 0; }), null, "0 = off / same");
  assert.strictEqual(C.geometryProblem({ wheel_radius: 0.05, track_width: 0.3 }), null);
  assert.ok(C.geometryProblem({ wheel_radius: 0, track_width: 0.3 }));
  assert.ok(C.geometryProblem({ wheel_radius: 0.05, track_width: NaN }));
  assert.match(C.controllerProblem({ type: 1, pid: { kp: 1, ki: 0, kd: 0, integrator_min: -1, integrator_max: 1, output_min: 1, output_max: 1 } }), /output min/);
});

test("keyStick: WASD / arrows, opposite keys cancel, Shift is full", () => {
  const k = (codes, shift) => C.keyStick(new Set(codes), shift);
  assert.deepStrictEqual(k([], false), { linear: 0, angular: 0 });
  assert.deepStrictEqual(k(["KeyW"], false), { linear: 0.6, angular: 0 });
  assert.deepStrictEqual(k(["ArrowUp", "ArrowLeft"], true), { linear: 1, angular: 1 });
  assert.deepStrictEqual(k(["KeyS", "KeyD"], false), { linear: -0.6, angular: -0.6 });
  assert.deepStrictEqual(k(["KeyW", "KeyS", "KeyA"], false), { linear: 0, angular: 0.6 });
  assert.deepStrictEqual(k(["KeyW", "ArrowUp"], false), { linear: 0.6, angular: 0 }, "the same direction twice is not doubled");
});

test("padStick: up drives forward, left turns left, clamped to the circle, a dead zone", () => {
  assert.deepStrictEqual(C.padStick(0, -50, 100), { linear: 0.5, angular: 0 });
  assert.deepStrictEqual(C.padStick(-100, 0, 100), { linear: 0, angular: 1 });
  const far = C.padStick(300, 400, 100);
  assert.ok(Math.abs(Math.hypot(far.linear, far.angular) - 1) < 1e-9);
  assert.ok(Math.abs(far.linear + 0.8) < 1e-9 && Math.abs(far.angular + 0.6) < 1e-9);
  assert.deepStrictEqual(C.padStick(3, 3, 100), { linear: 0, angular: 0 });
  assert.deepStrictEqual(C.padStick(10, 10, 0), { linear: 0, angular: 0 });
  assert.ok(Object.is(C.padStick(0, -50, 100).angular, 0), "no -0");
});

test("gamepadStick: a radial dead zone that still reaches full deflection", () => {
  assert.deepStrictEqual(C.gamepadStick(0.05, -0.05), { linear: 0, angular: 0 });
  const full = C.gamepadStick(0, -1);
  assert.ok(Math.abs(full.linear - 1) < 1e-9 && full.angular === 0);
  const half = C.gamepadStick(-0.56, 0);
  assert.ok(Math.abs(half.angular - 0.5) < 1e-9, "rescaled past the dead zone: " + half.angular);
  assert.ok(C.isZeroStick({ linear: 0, angular: 0 }) && !C.isZeroStick(half));
  assert.ok(C.sameStick({ linear: 0.5, angular: 0 }, { linear: 0.50001, angular: 0 }));
});

test("trailAppend: a point per minDist, the oldest dropped past maxPoints", () => {
  const t = [];
  C.trailAppend(t, 0, 0, 0.01, 3);
  C.trailAppend(t, 0.005, 0, 0.01, 3);
  assert.strictEqual(t.length, 1, "closer than minDist");
  C.trailAppend(t, 0.02, 0, 0.01, 3);
  C.trailAppend(t, 0.04, 0, 0.01, 3);
  C.trailAppend(t, 0.06, 0, 0.01, 3);
  assert.deepStrictEqual(t, [[0.02, 0], [0.04, 0], [0.06, 0]]);
});

test("niceStep / fitView / toCanvas: the map's grid and view", () => {
  assert.strictEqual(C.niceStep(8), 1);
  assert.strictEqual(C.niceStep(3), 0.5);
  assert.strictEqual(C.niceStep(12), 2);
  assert.strictEqual(C.niceStep(40), 5);
  assert.strictEqual(C.niceStep(0), 1);
  const v = C.fitView([[0, 0], [4, 2]], 460, 260, 30, 1);
  assert.deepStrictEqual([v.cx, v.cy], [2, 1]);
  assert.strictEqual(v.scale, 100); // min((460 - 60) / 4, (260 - 60) / 2)
  assert.deepStrictEqual(C.toCanvas(v, 460, 260, 2, 1), [230, 130]);
  assert.deepStrictEqual(C.toCanvas(v, 460, 260, 4, 2), [430, 30], "y up is canvas up");
  const one = C.fitView([[1, 1]], 200, 200, 0, 2);
  assert.strictEqual(one.scale, 100, "at least minSpan across");
  assert.strictEqual(C.fitView([], 200, 100, 0, 4).scale, 25);
});

test("telemetry: SET_STREAM, SCHEMA and SAMPLE", () => {
  assert.strictEqual(hex(C.encSetStream(true, 20)), "011400");
  const schema = Uint8Array.from([1, 0, 2, 0, 1, 0x78, 0, 1, 0x79]);
  assert.deepStrictEqual(C.decodeSchema(schema), { version: 1, flags: 0, channels: ["x", "y"] });
  assert.strictEqual(C.decodeSchema(Uint8Array.from([1, 0, 1, 1, 1, 0x78])), null, "a non-f32 channel");
  const buf = new DataView(new ArrayBuffer(24));
  buf.setUint32(0, 1000, true); buf.setFloat32(4, 1.5, true); buf.setFloat32(8, -2, true);
  buf.setUint32(12, 21000, true); buf.setFloat32(16, 0.25, true); buf.setFloat32(20, 0, true);
  assert.deepStrictEqual(C.decodeSamples(new Uint8Array(buf.buffer), 2), [{ t_us: 1000, values: [1.5, -2] }, { t_us: 21000, values: [0.25, 0] }]);
  assert.strictEqual(C.decodeSamples(new Uint8Array(10), 2), null);
  assert.strictEqual(C.samplesCsv(["x", "a,b"], [0.5], [[1], [2]]), 'time (s),x,"a,b"\n0.500000,1,2\n');
});

console.log(passed + " passed" + (process.exitCode ? ", FAILURES above" : ""));
