#!/usr/bin/env node
// Checks the web apps' plant spec parser (components/dispatcher/web/shared/plant_spec.js)
// against espp::Plant's model builders: every spec in
// components/plant/test/plant_spec_vectors.txt (written by plant_host_test)
// must parse to the same model and effects, or be refused when the C++ refuses
// it. From the repository root:
//
//   node components/plant/web/test/plant_spec_test.js
"use strict";
const assert = require("assert");
const fs = require("fs");
const path = require("path");

const root = path.resolve(__dirname, "..", "..", "..", "..");
const code = fs.readFileSync(path.join(root, "components", "dispatcher", "web", "shared", "plant_spec.js"), "utf8");
const P = new Function(code + `
  return { PLANT_SPEC_FORMAT, PLANT_MAX_ORDER, PLANT_MODEL_TYPES, parsePlantSpec,
           plantTransferFunction, plantZerosPolesGain, plantStateSpace };`)();

let passed = 0;
function test(name, fn) {
  try { fn(); passed++; console.log("ok   " + name); }
  catch (e) { console.log("FAIL " + name + "\n     " + (e && e.stack ? e.stack : e)); process.exitCode = 1; }
}

// the C++ computes in double and stores float: compare to float precision
function close(actual, expected, what) {
  if (expected === null) {
    assert.ok(!Number.isFinite(actual), what + ": expected unlimited, got " + actual);
    return;
  }
  const tol = 2e-6 * Math.max(1, Math.abs(expected));
  assert.ok(Math.abs(actual - expected) <= tol, what + ": " + actual + " != " + expected);
}
function closeArray(actual, expected, what) {
  assert.strictEqual(actual.length, expected.length, what + " length");
  expected.forEach((v, i) => close(actual[i], v, what + "[" + i + "]"));
}

const vectorsPath = path.join(root, "components", "plant", "test", "plant_spec_vectors.txt");
const vectors = fs.readFileSync(vectorsPath, "utf8").split("\n").filter((l) => l && !l.startsWith("#")).map((line) => {
  const f = line.split("\t");
  assert.strictEqual(f.length, 3, "malformed vector line: " + line);
  return { name: f[0], spec: f[1], expected: JSON.parse(f[2]) };
});

test("the vectors file has specs", () => assert.ok(vectors.length >= 20));

for (const v of vectors) {
  test("vector: " + v.name, () => {
    if (v.expected.error) {
      assert.throws(() => P.parsePlantSpec(v.spec), /plant spec: /);
      return;
    }
    const parsed = P.parsePlantSpec(v.spec);
    const m = v.expected.model, e = v.expected.effects;
    closeArray(parsed.model.a, m.a, "a");
    closeArray(parsed.model.b, m.b, "b");
    closeArray(parsed.model.c, m.c, "c");
    close(parsed.model.d, m.d, "d");
    assert.strictEqual(parsed.model.order, m.b.length, "order");
    for (const key of Object.keys(e)) close(parsed.effects[key], e[key], "effects." + key);
  });
}

test("the spec may be an object, and carries its names and units", () => {
  const parsed = P.parsePlantSpec({
    format: P.PLANT_SPEC_FORMAT, name: "Heater",
    input: { name: "power", unit: "W" }, output: { name: "temperature", unit: "C" },
    model: { type: "first_order", gain: 0.5, time_constant: 30 },
  });
  assert.strictEqual(parsed.name, "Heater");
  assert.deepStrictEqual(parsed.input, { name: "power", unit: "W" });
  assert.deepStrictEqual(parsed.output, { name: "temperature", unit: "C" });
  assert.deepStrictEqual(P.parsePlantSpec({ format: P.PLANT_SPEC_FORMAT, model: { type: "tf", num: [1], den: [1] } }).input,
    { name: "", unit: "" });
});

test("errors say what is wrong", () => {
  const f = P.PLANT_SPEC_FORMAT;
  assert.throws(() => P.parsePlantSpec("{"), /not JSON/);
  assert.throws(() => P.parsePlantSpec({ format: f, model: { type: "tf", num: [1], den: [1, "x"] } }), /den\[1\] must be a finite number/);
  assert.throws(() => P.parsePlantSpec({ format: f, model: { type: "first_order", gain: 1 } }), /time_constant must be a finite number/);
  assert.throws(() => P.parsePlantSpec({ format: f, model: { type: "tf", num: [1], den: [1, 1] }, effects: { input_limits: [2, 1] } }), /min > max/);
  assert.throws(() => P.parsePlantSpec({ format: f, model: { type: "tf", num: [1], den: [1, 1] }, effects: { lag: 1 } }), /unknown effect "lag"/);
  assert.throws(() => P.parsePlantSpec({ format: f, model: { type: "dc_motor", inertia: 1, damping: 1, motor_constant: 1, resistance: 1, inductance: 1, output: "torque" } }), /speed" or "position/);
  const big = new Array(P.PLANT_MAX_ORDER + 2).fill(1);
  assert.throws(() => P.parsePlantSpec({ format: f, model: { type: "tf", num: [1], den: big } }), /above 16/);
});

test("every model type parses from its listed fields", () => {
  const samples = {
    tf: { num: [1], den: [1, 1] },
    zpk: { zeros: [], poles: [-1], gain: 1 },
    ss: { A: [[-1]], B: [[1]], C: [[1]], D: [[0]] },
    first_order: { gain: 1, time_constant: 1 },
    second_order: { gain: 1, natural_frequency: 1, damping_ratio: 0.5 },
    dc_motor: { inertia: 0.01, damping: 0.1, motor_constant: 0.01, resistance: 1, inductance: 0.5, output: "speed" },
    mass_spring_damper: { mass: 1, damping: 1, stiffness: 1 },
  };
  for (const [type, fields] of Object.entries(P.PLANT_MODEL_TYPES)) {
    assert.deepStrictEqual(Object.keys(samples[type]), fields, type + " fields");
    assert.ok(P.parsePlantSpec({ format: P.PLANT_SPEC_FORMAT, model: { type, ...samples[type] } }).model.order >= 1, type);
  }
});

console.log(passed + " passed" + (process.exitCode ? ", FAILURES above" : ""));
