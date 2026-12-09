#!/usr/bin/env node
// The Control Lab's codec (the block of control_lab.html between
// `// --- begin control lab codec` and `// --- end control lab codec ---`)
// against the C++ codec's golden vectors, components/control_loop/test/control_loop_vectors.txt,
// which control_loop_host_test writes from control_loop_protocol.hpp and
// checks still match it: every request value must encode to the C++ payload,
// every reply payload decode to the C++ value. Also the page's pure analysis
// block (step detection, step-response metrics, resampling, CSV) and the
// plant spec -> SET_PLANT mapping.
//
//   node components/control_loop/web/test/control_lab_codec_test.js
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");

const root = path.resolve(__dirname, "..", "..", "..", "..");
const html = fs.readFileSync(path.join(__dirname, "..", "control_lab.html"), "utf8");
function block(name) {
  const begin = html.indexOf("    // --- begin " + name);
  const end = html.indexOf("    // --- end " + name + " ---");
  assert.ok(begin > 0 && end > begin, name + " block markers not found in control_lab.html");
  const text = html.slice(begin, end);
  assert.ok(!/\b(document|window|els|navigator|location)\b/.test(text.replace(/\/\/.*$/gm, "")),
            "the " + name + " block must not touch the DOM / page state");
  return text;
}
const plantSpec = fs.readFileSync(path.join(root, "components", "dispatcher", "web", "shared", "plant_spec.js"), "utf8");
const C = new Function(block("control lab codec") + block("control lab analysis") + plantSpec + `
  return { T_GET_STATE, T_SET_CONTROLLER, T_SET_REFERENCE, T_SET_PLANT, T_SET_DISTURBANCE, T_SET_RUNNING, T_RESET,
           T_STATE, T_ERROR, TM_SET_STREAM, encodeRequest, encPlant, decodeState, decodeError, controllerProblem,
           referenceProblem, plantSpecToWire, plantToSpec, encSetStream, decodeSchema, decodeSamples,
           findLastStep, findReportStep, stepMetrics, resample, samplesCsv, parsePlantSpec };`)();

let passed = 0;
function test(name, fn) {
  try { fn(); passed++; console.log("ok   " + name); }
  catch (e) { console.log("FAIL " + name + "\n     " + (e && e.stack ? e.stack : e)); process.exitCode = 1; }
}
const hex = (b) => Buffer.from(b).toString("hex");
const vectors = fs.readFileSync(path.join(root, "components/control_loop/test/control_loop_vectors.txt"), "utf8").split("\n")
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
  for (const t of [C.T_GET_STATE, C.T_SET_CONTROLLER, C.T_SET_REFERENCE, C.T_SET_PLANT, C.T_SET_DISTURBANCE,
                   C.T_SET_RUNNING, C.T_RESET, C.T_STATE, C.T_ERROR])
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
  const badType = Uint8Array.from(st); badType[14] = 9; // the controller type byte
  assert.strictEqual(C.decodeState(badType), null);
  assert.strictEqual(C.decodeError(new Uint8Array(3)), null);
});

test("STATE flags: bit0 simulated, bit1 running, independently", () => {
  // (both C++ vectors have simulated == running: flip them apart here)
  const st = Uint8Array.from(vectors.find((v) => v.name === "state simulated").payload);
  st[0] = 2;
  assert.deepStrictEqual([C.decodeState(st).simulated, C.decodeState(st).running], [false, true]);
  st[0] = 1;
  assert.deepStrictEqual([C.decodeState(st).simulated, C.decodeState(st).running], [true, false]);
});

test("a plant spec maps to the SET_PLANT the C++ builds for it", () => {
  // the vector "set plant dc motor": dc_motor(0.01, 0.1, 0.01, 1, 0.5) with effects
  const v = vectors.find((x) => x.name === "set plant dc motor");
  const parsed = C.parsePlantSpec({ format: "espp.plant/1",
    model: { type: "dc_motor", inertia: 0.01, damping: 0.1, motor_constant: 0.01, resistance: 1, inductance: 0.5 },
    effects: { input_limits: [-12, 12], input_rate_limit: 100, deadband: 0.2, delay: 0.002, noise: 0.01, quantization: 0.001, seed: 42 } });
  // the C++ builds the model from float parameters, the JS from doubles: the
  // float32 coefficients agree to a few ulps, not bit for bit
  const wire = C.plantSpecToWire(parsed);
  for (const k of ["a", "b", "c"]) wire[k].forEach((x, i) => assert.ok(Math.abs(x - v.value[k][i]) <= 1e-5 * Math.max(1, Math.abs(x)), k + "[" + i + "]"));
  for (const k of ["input_rate_limit", "deadband", "delay", "noise", "quantization"]) assert.strictEqual(Math.fround(wire[k]), Math.fround(v.value[k]), k);
  assert.strictEqual(wire.input_min, -12); assert.strictEqual(wire.input_max, 12); assert.strictEqual(wire.seed, 42);
  // and an unlimited spec encodes +/-Infinity limits, byte for byte the C++ "first order unlimited" vector
  const first = vectors.find((x) => x.name === "set plant first order unlimited");
  const w2 = C.plantSpecToWire(C.parsePlantSpec({ format: "espp.plant/1", model: { type: "first_order", gain: 2, time_constant: 0.5 } }));
  assert.strictEqual(hex(C.encPlant(w2)), hex(first.payload));
});

test("the device's plant round-trips through the editor's spec (state space)", () => {
  const s = C.decodeState(vectors.find((v) => v.name === "state simulated").payload);
  const spec = C.plantToSpec(s.plant, "motor", s.input, s.output);
  assert.strictEqual(spec.model.type, "ss");
  const wire = C.plantSpecToWire(C.parsePlantSpec(JSON.parse(JSON.stringify(spec))));
  // the spec carries the plant's signals too, so SET_PLANT keeps the device's names
  assert.strictEqual(hex(C.encPlant(wire)), hex(C.encPlant({ ...s.plant, input: s.input, output: s.output })));
  assert.deepStrictEqual(spec.output, { name: "speed", unit: "rad/s" });
  assert.deepStrictEqual(spec.effects.input_limits, [-12, 12]);
  // an unlimited plant has no input_limits entry
  const plain = C.plantToSpec({ a: [-2], b: [1], c: [4], d: 0, input_min: -Infinity, input_max: Infinity,
                                input_rate_limit: 0, deadband: 0, delay: 0, noise: 0, quantization: 0, seed: 1 });
  assert.strictEqual(plain.effects, undefined);
});

test("encPlant refuses matrices that do not agree", () => {
  assert.throws(() => C.encPlant({ a: [1, 2], b: [1], c: [1], d: 0, input_rate_limit: 0, deadband: 0, delay: 0, noise: 0, quantization: 0, seed: 1 }), /do not agree/);
});

test("controller and reference checks mirror the C++ is_valid()", () => {
  const ok = { type: 1, pid: { kp: 1, ki: 0, kd: 0, integrator_min: -1, integrator_max: 1, output_min: -1, output_max: 1 },
               adrc_first_order: { b0: 1, controller_bandwidth: 10, observer_bandwidth: 40, output_min: -1, output_max: 1 },
               adrc_second_order: { b0: 0, controller_bandwidth: 0, observer_bandwidth: 0, output_min: 1, output_max: 1 } };
  assert.strictEqual(C.controllerProblem(ok), null); // an unused type's parameters are not checked
  assert.match(C.controllerProblem({ ...ok, type: 3 }), /b0/);
  assert.match(C.controllerProblem({ ...ok, pid: { ...ok.pid, output_min: 1 } }), /output min/);
  assert.match(C.controllerProblem({ ...ok, pid: { ...ok.pid, kp: NaN } }), /number/);
  assert.strictEqual(C.controllerProblem({ ...ok, type: 0 }), null);
  assert.strictEqual(C.referenceProblem({ waveform: 1, offset: 0, amplitude: 1, period: 2, delay: 0 }), null);
  assert.match(C.referenceProblem({ waveform: 1, offset: 0, amplitude: 1, period: 0, delay: 0 }), /period/);
  assert.match(C.referenceProblem({ waveform: 1, offset: 0, amplitude: 1, period: 1, delay: -1 }), /delay/);
});

test("telemetry: SET_STREAM, SCHEMA and batched SAMPLE frames", () => {
  assert.strictEqual(hex(C.encSetStream(true, 10)), "010a00");
  assert.strictEqual(hex(C.encSetStream(false, 0)), "000000");
  // [version 1][flags 0][n 2] [type 0][len]["ab"] [type 0][len]["c"]
  const schema = C.decodeSchema(Uint8Array.from([1, 0, 2, 0, 2, 0x61, 0x62, 0, 1, 0x63]));
  assert.deepStrictEqual(schema, { version: 1, flags: 0, channels: ["ab", "c"] });
  assert.strictEqual(C.decodeSchema(Uint8Array.from([1, 0, 1, 1, 1, 0x61])), null, "a non-f32 channel");
  const buf = Buffer.alloc(24);
  buf.writeUInt32LE(1000, 0); buf.writeFloatLE(1.5, 4); buf.writeFloatLE(-2, 8);
  buf.writeUInt32LE(2000, 12); buf.writeFloatLE(0.25, 16); buf.writeFloatLE(3, 20);
  assert.deepStrictEqual(C.decodeSamples(new Uint8Array(buf), 2), [{ t_us: 1000, values: [1.5, -2] }, { t_us: 2000, values: [0.25, 3] }]);
  assert.strictEqual(C.decodeSamples(new Uint8Array(buf), 3), null, "the size does not fit 3 channels");
});

// ---- analysis ----------------------------------------------------------------

// a first-order response y = K (1 - exp(-t / tau)) to a unit step at t = 1 s, sampled every 10 ms
function firstOrder(K = 1, tau = 0.2, until = 3) {
  const t = [], r = [], y = [];
  for (let k = 0; k <= until * 100; k++) {
    const tk = k / 100;
    t.push(tk); r.push(tk >= 1 ? 1 : 0);
    y.push(tk >= 1 ? K * (1 - Math.exp(-(tk - 1) / tau)) : 0);
  }
  return { t, r, y };
}

test("findReportStep: the latest complete step, unless the one in progress has run as long", () => {
  const t = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9];
  //          a step at 2 (complete: the next one is at 7), then one at 7 in progress
  const r = [0, 0, 1, 1, 1, 1, 1, 0, 0, 0];
  assert.deepStrictEqual(C.findReportStep(t, r), { at: 2, end: 7 });
  // once the step in progress has lasted as long as the complete one, it is reported
  const r2 = [0, 0, 1, 1, 1, 0, 0, 0, 0, 0];
  assert.deepStrictEqual(C.findReportStep(t, r2), { at: 5, end: 10 });
  // a single step, or a step after a ramp: the step in progress
  assert.deepStrictEqual(C.findReportStep(t, [0, 0, 0, 1, 1, 1, 1, 1, 1, 1]), { at: 3, end: 10 });
  assert.deepStrictEqual(C.findReportStep(t, [0, 1, 2, 3, 4, 5, 5, 5, 5, 5]), { at: 5, end: 10 });
  assert.strictEqual(C.findReportStep(t, [0, 1, 2, 3, 4, 5, 6, 7, 8, 9]), null);
});

test("stepMetrics over a complete segment ignores what follows it", () => {
  const t = [], r = [], y = [];
  for (let k = 0; k < 400; k++) {
    const tk = k * 0.01;
    t.push(tk);
    r.push(k >= 100 && k < 300 ? 1 : 0); // up at 1 s, down at 3 s
    y.push(k < 100 ? 0 : k < 300 ? 1 - Math.exp(-(tk - 0.99) / 0.2) : Math.exp(-(tk - 2.99) / 0.2));
  }
  const seg = C.findReportStep(t, r);
  assert.deepStrictEqual(seg, { at: 100, end: 300 });
  const m = C.stepMetrics(t, r, y, seg.at, seg.end);
  assert.ok(Math.abs(m.riseTime - 0.2 * Math.log(9)) < 0.01, "rise " + m.riseTime);
  assert.ok(Math.abs(m.duration - 2.0) < 0.011, "duration " + m.duration);
  assert.ok(Math.abs(m.steadyStateError) < 1e-3, "sse " + m.steadyStateError);
});

test("findLastStep: the last change after which the reference stays put", () => {
  assert.strictEqual(C.findLastStep([0, 0, 1, 1, 1]), 2);
  assert.strictEqual(C.findLastStep([0, 1, 1, 0, 0, 0]), 3);
  assert.strictEqual(C.findLastStep([0, 0, 0]), null, "no change");
  assert.strictEqual(C.findLastStep([0, 1, 2, 3, 4]), null, "a ramp keeps changing");
  assert.strictEqual(C.findLastStep([0, 0, 1, 1]), null, "fewer than 3 samples since the step");
  assert.strictEqual(C.findLastStep([0, 0, 1, 1], 2), 2);
});

test("stepMetrics: a first-order response (no overshoot, rise 2.2 tau, settling 3.9 tau)", () => {
  const { t, r, y } = firstOrder(1, 0.2);
  const at = C.findLastStep(r);
  const m = C.stepMetrics(t, r, y, at);
  assert.strictEqual(m.from, 0); assert.strictEqual(m.to, 1);
  assert.ok(Math.abs(m.stepTime - 0.99) < 1e-9, "the step is timed from the last sample before it");
  assert.ok(Math.abs(m.riseTime - 0.2 * Math.log(9)) < 0.005, "rise " + m.riseTime);
  assert.strictEqual(m.overshoot, 0);
  assert.ok(Math.abs(m.settlingTime - (0.01 + 0.2 * Math.log(50))) < 0.012, "settling " + m.settlingTime);
  assert.ok(Math.abs(m.steadyStateError) < 1e-3, "sse " + m.steadyStateError);
});

test("stepMetrics: an underdamped response's overshoot; an unsettled or offset one", () => {
  const zeta = 0.3, wn = 5, t = [], r = [], y = [];
  const wd = wn * Math.sqrt(1 - zeta * zeta), phi = Math.acos(zeta);
  for (let k = 0; k <= 600; k++) {
    const tk = k / 100; t.push(tk); r.push(tk >= 1 ? 2 : 0);
    const s = tk - 1;
    y.push(tk >= 1 ? 2 * (1 - Math.exp(-zeta * wn * s) / Math.sqrt(1 - zeta * zeta) * Math.sin(wd * s + phi)) : 0);
  }
  const m = C.stepMetrics(t, r, y, C.findLastStep(r));
  const expected = 100 * Math.exp(-zeta * Math.PI / Math.sqrt(1 - zeta * zeta)); // 37.2 %
  assert.ok(Math.abs(m.overshoot - expected) < 0.5, "overshoot " + m.overshoot + " vs " + expected);
  // cut short: not settled yet
  const short = C.stepMetrics(t.slice(0, 130), r.slice(0, 130), y.slice(0, 130), C.findLastStep(r.slice(0, 130)));
  assert.strictEqual(short.settlingTime, null);
  // a loop that settles 10 % short of the reference: steady-state error 0.1 of a unit step
  const f = firstOrder(0.9, 0.1);
  const mo = C.stepMetrics(f.t, f.r, f.y, C.findLastStep(f.r));
  assert.ok(Math.abs(mo.steadyStateError - 0.1) < 1e-3, "sse " + mo.steadyStateError);
  assert.strictEqual(mo.settlingTime, null, "never within 2 % of the reference");
  // a downward step
  const down = { t: f.t, r: f.r.map((v) => 1 - v), y: f.y.map((v) => 1 - v / 0.9) };
  const md = C.stepMetrics(down.t, down.r, down.y, C.findLastStep(down.r));
  assert.strictEqual(md.to, 0); assert.ok(md.riseTime > 0); assert.strictEqual(md.overshoot, 0);
});

test("stepMetrics: the steady-state error averages the last 10 % (noise)", () => {
  const f = firstOrder(1, 0.05);
  const noisy = f.y.map((v, k) => v + (k % 2 ? 0.01 : -0.01));
  const m = C.stepMetrics(f.t, f.r, noisy, C.findLastStep(f.r));
  assert.ok(Math.abs(m.steadyStateError) < 1e-3, "sse " + m.steadyStateError + " (one sample alone is off by 0.01)");
});

test("stepMetrics: no step, no metrics", () => {
  assert.strictEqual(C.stepMetrics([0, 1, 2], [1, 1, 1], [0, 0, 0], 1), null);
  assert.strictEqual(C.stepMetrics([0, 1], [0, 1], [0, 0], 0), null);
});

test("resample: linear interpolation, null outside the data", () => {
  assert.deepStrictEqual(C.resample([0, 1, 2], [0, 10, 0], [-1, 0, 0.5, 1.5, 2, 3]), [null, 0, 5, 5, 0, null]);
});

test("samplesCsv: header + one row per sample, quoted names", () => {
  const csv = C.samplesCsv(["reference", "z1 (output, estimate)"], [0.01, 0.02], [[1, 1], [0.5, null]]);
  assert.strictEqual(csv, 'time (s),reference,"z1 (output, estimate)"\n0.010000,1,0.5\n0.020000,1,\n');
});

console.log(passed + " passed" + (process.exitCode ? ", FAILURES above" : ""));
