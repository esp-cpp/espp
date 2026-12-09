# Plant (Simulated System) Component

[![Badge](https://components.espressif.com/components/espp/plant/badge.svg)](https://components.espressif.com/components/espp/plant)

`espp::Plant` is a simulated plant: the thing a controller controls (a motor,
a heater, a cart on a spring), as a single-input single-output, continuous-time
linear model with the non-ideal effects of real hardware around it. Run a
`Pid`, an ADRC controller or a `TrajectoryPlanner`'s wheel loops against it in a
host test, in a simulation, in a virtual device in the browser, or on an ESP32
with nothing attached.

- **Models** in the forms control tools use: a transfer function, zeros /
  poles / gain, a state-space model, or a physical template (first order,
  second order, brushed DC motor, mass-spring-damper). They are realized as
  `scipy.signal.tf2ss` realizes them, so a model built here and one built in
  Python agree.
- **Exact sampling**: each `step(input, dt)` holds the input for `dt` (as a
  digital controller's output is) and advances the state with the exact
  discrete model for that `dt` (zero-order hold, via the matrix exponential),
  so a step is exact for any `dt`, however stiff the plant.
- **Effects** of real hardware: actuator saturation, rate limit, deadband and
  transport delay; a disturbance input; measurement noise (seeded, so a run
  can be repeated) and quantization.

```cpp
#include "pid.hpp"
#include "plant.hpp"

espp::Plant motor({
    .model = espp::Plant::Model::dc_motor(/*J*/ 0.01f, /*b*/ 0.1f, /*K*/ 0.01f,
                                          /*R*/ 1.0f, /*L*/ 0.5f),
    .effects = {.input_min = -12.0f, .input_max = 12.0f, .noise = 0.01f},
});
espp::Pid pid({.kp = 50, .ki = 150, .kd = 0, .integrator_min = -12, .integrator_max = 12,
               .output_min = -12, .output_max = 12});
const float dt = 0.001f, setpoint = 0.5f; // rad/s
float speed = 0.0f;
for (int i = 0; i < 5000; i++) {
  const float volts = pid.update(setpoint - speed, dt);
  speed = motor.step(volts, dt);
}
```

## Plant specs (`espp.plant/1`)

A plant as data, to load into a web app, keep with a project or exchange with
other tools: a JSON object with the model and, optionally, its effects, names
and units.

```json
{
  "format": "espp.plant/1",
  "name": "Wheel motor",
  "input": { "name": "voltage", "unit": "V" },
  "output": { "name": "speed", "unit": "rad/s" },
  "model": { "type": "dc_motor", "inertia": 0.01, "damping": 0.1,
             "motor_constant": 0.01, "resistance": 1, "inductance": 0.5 },
  "effects": { "input_limits": [-12, 12], "delay": 0.002, "noise": 0.01 }
}
```

`format` is required (`"espp.plant/1"`); `name`, `input`, `output` and `effects`
are optional. The model types, after MATLAB's and python-control's `tf`, `zpk`
and `ss`:

| `type` | Fields | Model |
|---|---|---|
| `tf` | `num`, `den` | num(s) / den(s), coefficients highest power of s first |
| `zpk` | `zeros`, `poles`, `gain` | gain · ∏(s − z) / ∏(s − p); a root is a number or `[re, im]`, complex roots in conjugate pairs |
| `ss` | `A`, `B`, `C`, `D` | dx/dt = A x + B u, y = C x + D u; matrices as arrays of rows (a flat `B` is a column, a flat `C` a row, `D` may be a number) |
| `first_order` | `gain`, `time_constant` | gain / (time_constant · s + 1) |
| `second_order` | `gain`, `natural_frequency`, `damping_ratio` | gain · ωn² / (s² + 2ζωn s + ωn²) |
| `dc_motor` | `inertia`, `damping`, `motor_constant`, `resistance`, `inductance`, `output` (`"speed"`, the default, or `"position"`) | volts in, rad/s (or rad) out: K / ((J s + b)(L s + R) + K²) |
| `mass_spring_damper` | `mass`, `damping`, `stiffness` | newtons in, metres out: 1 / (m s² + c s + k) |

Models are single-input single-output, of order 16 at most. The effects, all
off by default:

| Effect | Meaning |
|---|---|
| `input_limits` | `[min, max]` actuator saturation (`null` = unlimited on that side) |
| `input_rate_limit` | maximum actuator slew, input units per second |
| `deadband` | actuator dead zone: 0 within ± deadband, shifted toward 0 outside it |
| `delay` | input transport delay, seconds |
| `noise` | measurement noise standard deviation (Gaussian) |
| `quantization` | measurement resolution (an encoder's counts, an ADC's LSB) |
| `seed` | noise generator seed (an integer; the same seed gives the same noise) |

The web apps parse specs with
`components/dispatcher/web/shared/plant_spec.js` (`parsePlantSpec`), which
`components/plant/web/test/plant_spec_test.js` checks against this component's
builders through `test/plant_spec_vectors.txt`.

### From Python

A state-space model from [python-control](https://python-control.readthedocs.io)
or SciPy, as a spec:

```python
import json
import control

sys = control.ss(control.tf([1], [0.5, 1, 0]))  # any LTI model, SISO
spec = {
    "format": "espp.plant/1",
    "model": {"type": "ss", "A": sys.A.tolist(), "B": sys.B.tolist(),
              "C": sys.C.tolist(), "D": sys.D.tolist()},
}
print(json.dumps(spec))
```

## Example

The [example](./example) closes a PI speed loop around a simulated DC motor,
prints its step response and its rejection of a load disturbance, then steps a
second-order plant built from a transfer function.
