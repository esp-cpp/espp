// Plant specs (espp.plant/1): a simulated plant as JSON, in the forms control
// tools use (a transfer function, zeros / poles / gain, a state-space model, or
// a physical template), with the non-ideal effects around it; parsed into the
// state-space model and effects espp::Plant runs (components/plant). Mirrors
// espp::Plant::Model's builders (the same realization as scipy.signal.tf2ss),
// checked against the C++ by components/plant/web/test/plant_spec_test.js.
//
//   { "format": "espp.plant/1",
//     "name": "DC motor", "input": { "name": "voltage", "unit": "V" },
//     "output": { "name": "speed", "unit": "rad/s" },                    (all optional)
//     "model": { "type": "tf", "num": [0.01], "den": [0.005, 0.06, 0.1001] },
//     "effects": { "input_limits": [-12, 12], "delay": 0.01, "noise": 0.05 } }  (optional)
//
// parsePlantSpec(spec) takes the JSON text or object and returns
// { model: { a, b, c, d, order }, effects, name, input, output }, or throws an
// Error saying what is wrong.
const PLANT_SPEC_FORMAT = "espp.plant/1";
const PLANT_MAX_ORDER = 16; // espp::Plant::kMaxOrder
// The model types, with their fields (for an editor's templates and errors).
const PLANT_MODEL_TYPES = {
  tf: ["num", "den"],
  zpk: ["zeros", "poles", "gain"],
  ss: ["A", "B", "C", "D"],
  first_order: ["gain", "time_constant"],
  second_order: ["gain", "natural_frequency", "damping_ratio"],
  dc_motor: ["inertia", "damping", "motor_constant", "resistance", "inductance", "output"],
  mass_spring_damper: ["mass", "damping", "stiffness"],
};
function plantError(message) { return new Error("plant spec: " + message); }
function plantNumber(v, what) {
  if (typeof v !== "number" || !Number.isFinite(v)) throw plantError(what + " must be a finite number");
  return v;
}
function plantNumbers(v, what) {
  if (!Array.isArray(v)) throw plantError(what + " must be an array of numbers");
  return v.map((x, i) => plantNumber(x, what + "[" + i + "]"));
}
// num(s) / den(s), highest power first -> the controllable canonical form,
// as espp::Plant::Model::transfer_function / scipy.signal.tf2ss
function plantTransferFunction(num, den) {
  num = plantNumbers(num, "num"); den = plantNumbers(den, "den");
  const strip = (p) => { let i = 0; while (i < p.length && p[i] === 0) i++; return p.slice(i); };
  num = strip(num); den = strip(den);
  if (den.length === 0) throw plantError("the denominator is zero");
  if (num.length > den.length) throw plantError("the transfer function is improper (numerator order > denominator order)");
  const n = den.length - 1;
  if (n > PLANT_MAX_ORDER) throw plantError("the model order " + n + " is above " + PLANT_MAX_ORDER);
  const lead = den[0];
  den = den.map((v) => v / lead);
  const b = new Array(den.length).fill(0);
  for (let i = 0; i < num.length; i++) b[den.length - num.length + i] = num[i] / lead;
  const a = new Array(n * n).fill(0), bv = new Array(n).fill(0), c = new Array(n).fill(0);
  for (let j = 0; j < n; j++) {
    a[j] = 0 - den[j + 1];
    c[j] = b[j + 1] - b[0] * den[j + 1];
  }
  for (let i = 1; i < n; i++) a[i * n + (i - 1)] = 1;
  if (n > 0) bv[0] = 1;
  return plantCheckModel({ a, b: bv, c, d: b[0], order: n });
}
// a root: a number, or [re, im]
function plantRoot(r, what) {
  if (typeof r === "number") return [plantNumber(r, what), 0];
  if (Array.isArray(r) && r.length === 2) return [plantNumber(r[0], what + "[0]"), plantNumber(r[1], what + "[1]")];
  throw plantError(what + " must be a number or [re, im]");
}
function plantPolyFromRoots(roots, what) {
  // complex roots must come in conjugate pairs (as in MATLAB / python-control)
  const used = roots.map(() => false);
  roots.forEach(([re, im], i) => {
    if (used[i] || im === 0) return;
    const tol = 1e-6 * Math.max(1, Math.hypot(re, im));
    const j = roots.findIndex(([re2, im2], k) => k > i && !used[k] && Math.hypot(re2 - re, im2 + im) <= tol);
    if (j < 0) throw plantError("a complex " + what + " is missing its conjugate");
    used[i] = used[j] = true;
  });
  let p = [[1, 0]]; // complex coefficients, highest power first
  for (const [re, im] of roots) {
    const next = p.map(() => [0, 0]).concat([[0, 0]]);
    p.forEach(([pr, pi], i) => {
      next[i][0] += pr; next[i][1] += pi;
      next[i + 1][0] -= pr * re - pi * im; next[i + 1][1] -= pr * im + pi * re;
    });
    p = next;
  }
  return p.map(([pr]) => pr);
}
function plantZerosPolesGain(zeros, poles, gain) {
  if (!Array.isArray(zeros)) throw plantError("zeros must be an array");
  if (!Array.isArray(poles)) throw plantError("poles must be an array");
  const z = zeros.map((r, i) => plantRoot(r, "zeros[" + i + "]"));
  const p = poles.map((r, i) => plantRoot(r, "poles[" + i + "]"));
  const k = plantNumber(gain, "gain");
  return plantTransferFunction(plantPolyFromRoots(z, "zero").map((v) => v * k), plantPolyFromRoots(p, "pole"));
}
// a state-space matrix as rows; a flat array is a column (B) or a row (C, D)
function plantMatrix(m, what, flat) {
  if (typeof m === "number") return [[plantNumber(m, what)]];
  if (!Array.isArray(m)) throw plantError(what + " must be a matrix (an array of rows)");
  if (m.length > 0 && m.every((x) => typeof x === "number"))
    return flat === "column" ? m.map((x, i) => [plantNumber(x, what + "[" + i + "]")]) : [plantNumbers(m, what)];
  return m.map((row, i) => plantNumbers(row, what + "[" + i + "]"));
}
function plantStateSpace(A, B, C, D) {
  const a = plantMatrix(A === undefined ? [] : A, "A", "row");
  const n = a.length;
  if (n > PLANT_MAX_ORDER) throw plantError("the model order " + n + " is above " + PLANT_MAX_ORDER);
  if (a.some((row) => row.length !== n)) throw plantError("A must be square");
  const b = n ? plantMatrix(B, "B", "column") : [];
  if (b.length !== n || b.some((row) => row.length !== 1))
    throw plantError("B must be " + n + " x 1 (one input: SISO models only)");
  const c = n ? plantMatrix(C, "C", "row") : [];
  if (n && (c.length !== 1 || c[0].length !== n)) throw plantError("C must be 1 x " + n + " (one output: SISO models only)");
  const d = plantMatrix(D === undefined ? 0 : D, "D", "row");
  if (d.length !== 1 || d[0].length !== 1) throw plantError("D must be 1 x 1 (SISO models only)");
  return plantCheckModel({ a: a.flat(), b: b.map((r) => r[0]), c: n ? c[0] : [], d: d[0][0], order: n });
}
function plantCheckModel(m) {
  const all = m.a.concat(m.b, m.c, [m.d]);
  if (!all.every(Number.isFinite)) throw plantError("the model has a non-finite coefficient");
  return m;
}
function plantModel(spec) {
  if (!spec || typeof spec !== "object") throw plantError("model must be an object");
  const p = (name) => plantNumber(spec[name], name);
  switch (spec.type) {
    case "tf": return plantTransferFunction(spec.num, spec.den);
    case "zpk": return plantZerosPolesGain(spec.zeros, spec.poles, spec.gain);
    case "ss": return plantStateSpace(spec.A, spec.B, spec.C, spec.D);
    case "first_order": return plantTransferFunction([p("gain")], [p("time_constant"), 1]);
    case "second_order": {
      const wn = p("natural_frequency");
      return plantTransferFunction([p("gain") * wn * wn], [1, 2 * p("damping_ratio") * wn, wn * wn]);
    }
    case "dc_motor": {
      const J = p("inertia"), b = p("damping"), K = p("motor_constant"), R = p("resistance"), L = p("inductance");
      const out = spec.output === undefined ? "speed" : spec.output;
      if (out !== "speed" && out !== "position") throw plantError('dc_motor output must be "speed" or "position"');
      const den = [J * L, J * R + b * L, b * R + K * K];
      if (out === "position") den.push(0);
      return plantTransferFunction([K], den);
    }
    case "mass_spring_damper": return plantTransferFunction([1], [p("mass"), p("damping"), p("stiffness")]);
    default:
      throw plantError("unknown model type " + JSON.stringify(spec.type) + " (one of " + Object.keys(PLANT_MODEL_TYPES).join(", ") + ")");
  }
}
function plantEffects(spec) {
  const fx = { input_min: -Infinity, input_max: Infinity, input_rate_limit: 0, deadband: 0, delay: 0, noise: 0, quantization: 0, seed: 1 };
  if (spec === undefined) return fx;
  if (!spec || typeof spec !== "object" || Array.isArray(spec)) throw plantError("effects must be an object");
  const known = ["input_limits", "input_rate_limit", "deadband", "delay", "noise", "quantization", "seed"];
  for (const key of Object.keys(spec)) if (!known.includes(key)) throw plantError("unknown effect " + JSON.stringify(key));
  if (spec.input_limits !== undefined) {
    const l = spec.input_limits;
    if (!Array.isArray(l) || l.length !== 2) throw plantError("input_limits must be [min, max] (null = unlimited)");
    fx.input_min = l[0] === null ? -Infinity : plantNumber(l[0], "input_limits[0]");
    fx.input_max = l[1] === null ? Infinity : plantNumber(l[1], "input_limits[1]");
    if (fx.input_min > fx.input_max) throw plantError("input_limits: min > max");
  }
  for (const key of ["input_rate_limit", "deadband", "delay", "noise", "quantization"]) {
    if (spec[key] === undefined) continue;
    if (plantNumber(spec[key], key) < 0) throw plantError(key + " must be >= 0");
    fx[key] = spec[key];
  }
  if (spec.seed !== undefined) {
    if (!Number.isInteger(spec.seed) || spec.seed < 0 || spec.seed > 0xFFFFFFFF) throw plantError("seed must be an integer 0..4294967295");
    fx.seed = spec.seed;
  }
  return fx;
}
function plantSignal(v, what) {
  if (v === undefined) return { name: "", unit: "" };
  if (!v || typeof v !== "object") throw plantError(what + " must be an object { name, unit }");
  return { name: typeof v.name === "string" ? v.name : "", unit: typeof v.unit === "string" ? v.unit : "" };
}
function parsePlantSpec(spec) {
  if (typeof spec === "string") {
    try { spec = JSON.parse(spec); } catch (e) { throw plantError("not JSON (" + e.message + ")"); }
  }
  if (!spec || typeof spec !== "object" || Array.isArray(spec)) throw plantError("must be a JSON object");
  if (spec.format !== PLANT_SPEC_FORMAT) throw plantError('format must be "' + PLANT_SPEC_FORMAT + '"');
  if (spec.model === undefined) throw plantError("no model");
  return {
    model: plantModel(spec.model),
    effects: plantEffects(spec.effects),
    name: typeof spec.name === "string" ? spec.name : "",
    input: plantSignal(spec.input, "input"),
    output: plantSignal(spec.output, "output"),
  };
}
