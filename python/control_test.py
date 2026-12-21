"""Test of the control bindings: plant, adrc and control_loop.

Checks the C++ results against closed forms through python: a first-order
plant's exact zero-order-hold step response at any dt, the model builders
(transfer function, zeros / poles / gain and the physical templates agree;
bad input raises ValueError), the actuator and sensor effects, each ADRC
controller closing a loop on a simulated plant, ControlLoop (the reference
waveforms, PID and ADRC on a simulated plant, real-hardware callbacks in
python, an exception from a callback reaching the caller) and
DifferentialDrive (a straight run at the speed limit, a turn, the pose
matching the sample). Also keyword-only configs, copies and reprs.

Exit code 0 on full pass, 1 on any failure.
"""

import copy
import math
import sys

import espp

failures = 0


def check(cond, what):
    global failures
    if not cond:
        failures += 1
        print(f"FAIL: {what}")


def near(a, b, tol):
    return abs(a - b) <= tol


def raises(exception, call):
    """Whether call() raises the exception."""
    try:
        call()
    except exception:
        return True
    return False


Plant = espp.Plant
Model = Plant.Model

# --- plant models ---------------------------------------------------------------
fo = Model.first_order(2.0, 0.5)
check(fo.order() == 1 and fo.is_valid(), "first_order is one state")
tf = Model.transfer_function([2.0], [0.5, 1.0])
check(tf.a == fo.a and tf.b == fo.b and tf.c == fo.c and tf.d == fo.d,
      "transfer_function == first_order")
so = Model.second_order(1.0, 3.0, 0.2)
wn, zeta = 3.0, 0.2
p = complex(-zeta * wn, wn * math.sqrt(1 - zeta * zeta))
zpk = Model.zeros_poles_gain([], [p, p.conjugate()], wn * wn)
check(all(near(x, y, 1e-4) for x, y in zip(zpk.a + zpk.b + zpk.c, so.a + so.b + so.c)),
      f"zeros_poles_gain == second_order: {zpk!r} vs {so!r}")
for bad, what in (((lambda: Model.transfer_function([1, 0, 0], [1, 1])), "improper"),
                  ((lambda: Model.transfer_function([1], [0, 0])), "zero denominator"),
                  ((lambda: Model.zeros_poles_gain([], [complex(-1, 1)], 1.0)), "unpaired pole")):
    try:
        bad()
        check(False, f"{what} should raise ValueError")
    except ValueError as e:
        check(len(str(e)) > 0, f"{what}: ValueError has a reason")
check(Model.mass_spring_damper(2.0, 0.5, 8.0).order() == 2, "mass_spring_damper")
check(Model.dc_motor(0.01, 0.1, 0.01, 1.0, 0.5, position=True).order() == 3, "dc_motor position")
check(Model(a=[-1.0], b=[1.0], c=[1.0]).is_valid(), "Model from matrices")
check(not Model(a=[-1.0, 0.0], b=[1.0], c=[1.0]).is_valid(), "mismatched Model is invalid")
check(Plant.MAX_ORDER == 16, "Plant.MAX_ORDER")

# --- plant stepping: ZOH is exact for any dt -------------------------------------
for dt in (0.001, 0.05, 0.25):
    plant = Plant(Plant.Config(model=fo))
    t = 0.0
    while t < 1.0 - 1e-9:
        y = plant.step(1.0, dt)
        t += dt
    check(near(y, 2.0 * (1 - math.exp(-t / 0.5)), 1e-4), f"first-order step at dt={dt}: {y}")
    check(near(plant.time(), t, 1e-5), "time()")
plant.reset()
check(plant.time() == 0.0 and plant.output() == 0.0, "reset")
plant.set_state([1.5])
check(plant.state() == [1.5], "set_state / state")

# a DC motor settles at K V / (b R + K^2)
J, b, K, R, L = 0.002, 0.001, 0.05, 1.0, 0.001
motor = Plant(Plant.Config(model=Model.dc_motor(J, b, K, R, L)))
for _ in range(2000):
    w = motor.step(12.0, 0.005)
check(near(w, K * 12.0 / (b * R + K * K), 1e-2), f"dc motor steady speed: {w}")

# effects: saturation, quantization, reproducible noise
eff = Plant.Effects(input_min=-1.0, input_max=1.0, quantization=0.25)
check(eff.is_valid() and not Plant.Effects(noise=-1.0).is_valid(), "Effects.is_valid")
plant = Plant(Plant.Config(model=Model.first_order(1.0, 0.1), effects=eff))
for _ in range(100):
    y = plant.step(5.0, 0.01)
check(plant.applied_input() == 1.0, "input saturation")
check(near(y / 0.25, round(y / 0.25), 1e-6), f"quantized measurement: {y}")
noisy = []
for _ in range(2):
    plant = Plant(Plant.Config(model=Model.first_order(1.0, 0.1),
                               effects=Plant.Effects(noise=0.1, seed=7)))
    noisy.append([plant.step(0.0, 0.01) for _ in range(5)])
check(noisy[0] == noisy[1] and any(v != 0.0 for v in noisy[0]), "seeded noise is reproducible")
check(plant.output() == 0.0, "output() has no sensor noise")
cfg = plant.get_config()
check(near(cfg.effects.noise, 0.1, 1e-7) and cfg.effects.seed == 7, "get_config")
quiet = Plant(Plant.Config(model=fo, log_level=espp.Logger.Verbosity.none))
check(not quiet.set_config(Plant.Config(model=Model(a=[1.0, 2.0]))) and quiet.get_config().model.a == fo.a,
      "set_config refuses a bad model")
check(raises(TypeError, lambda: Plant.Config(Model())), "Plant.Config is keyword-only")


def run(controller, plant, reference, dt, seconds):
    y = 0.0
    for _ in range(int(round(seconds / dt))):
        u = controller(reference, y, dt)
        y = plant.step(u, dt)
    return y


# --- ADRC ------------------------------------------------------------------------
la1 = espp.LinearAdrcFirstOrder(espp.LinearAdrcFirstOrder.Config(
    b0=4.0, controller_bandwidth=10.0, observer_bandwidth=40.0, output_min=-10, output_max=10))
y = run(la1, Plant(Plant.Config(model=Model.first_order(2.0, 0.5))), 1.0, 0.001, 2.0)
check(near(y, 1.0, 1e-2), f"LinearAdrcFirstOrder tracks: {y}")
check(near(la1.get_state().z1, y, 2e-2), "first-order z1 estimates the output")
la1.clear(0.3)
check(near(la1.get_state().z1, 0.3, 1e-6), "clear(measurement)")
check(la1.get_config().b0 == 4.0, "get_config")

msd = Model.mass_spring_damper(1.0, 0.5, 2.0)
la2 = espp.LinearAdrcSecondOrder(espp.LinearAdrcSecondOrder.Config(
    b0=1.0, controller_bandwidth=5.0, observer_bandwidth=25.0, output_min=-50, output_max=50))
y = run(la2, Plant(Plant.Config(model=msd)), 0.5, 0.001, 4.0)
check(near(y, 0.5, 1e-2), f"LinearAdrcSecondOrder tracks: {y}")
u = la2.update(0.5, 0.0, y, 0.001)  # the reference-rate overload
check(math.isfinite(u), "update(reference, reference_rate, measurement, dt)")

ha1 = espp.HanAdrcFirstOrder(espp.HanAdrcFirstOrder.Config(
    b0=4.0, controller_gain=10.0, observer_bandwidth=40.0, output_min=-10, output_max=10))
check(ha1.get_config().tracking_config.tracking_bandwidth == 40.0, "Han default TD config")
y = run(ha1, Plant(Plant.Config(model=Model.first_order(2.0, 0.5))), 1.0, 0.001, 3.0)
check(near(y, 1.0, 5e-2), f"HanAdrcFirstOrder tracks: {y}")
check(near(ha1.get_tracking_state().position, 1.0, 1e-2), "Han TD reaches the reference")

ha2 = espp.HanAdrcSecondOrder(espp.HanAdrcSecondOrder.Config(
    b0=1.0, position_gain=20.0, rate_gain=8.0, observer_bandwidth=25.0,
    output_min=-50, output_max=50))
y = run(ha2, Plant(Plant.Config(model=msd)), 0.5, 0.001, 6.0)
check(near(y, 0.5, 5e-2), f"HanAdrcSecondOrder tracks: {y}")

td = espp.HanTrackingDifferentiator(espp.HanTrackingDifferentiator.Config(tracking_bandwidth=50))
for _ in range(2000):
    s = td.update(1.0, 0.001)
check(near(s.position, 1.0, 1e-3) and near(s.rate, 0.0, 1e-2), f"tracking differentiator: {s!r}")
check(raises(TypeError, lambda: espp.LinearAdrcFirstOrder.Config(b0=1.0)),
      "ADRC config fields without a default are required")

# --- ControlLoop -----------------------------------------------------------------
CL = espp.ControlLoop
W = CL.Waveform
ref = CL.Reference(waveform=W.square, offset=1.0, amplitude=2.0, period=1.0, delay=0.5)
check(ref.value_at(0.4) == 1.0 and ref.value_at(0.6) == 3.0 and ref.value_at(1.1) == 1.0,
      "square reference")
check(near(CL.Reference(waveform=W.sine, delay=0).value_at(0.5), 1.0, 1e-6), "sine reference")
check(near(CL.Reference(waveform=W.triangle, delay=0).value_at(0.5), 0.5, 1e-6),
      "triangle reference")
check(not CL.Reference(period=0.0).is_valid(), "period 0 is invalid")

pid = CL.ControllerConfig(type=CL.ControllerType.pid,
                          pid=CL.PidParams(kp=2.0, ki=10.0, integrator_min=-5, integrator_max=5,
                                           output_min=-5, output_max=5))
loop = CL(CL.Config(period=0.001, controller=pid,
                    reference=CL.Reference(waveform=W.step, amplitude=1.0, delay=0.0),
                    plant=Plant.Config(model=Model.first_order(2.0, 0.5)),
                    output=CL.Signal("speed", "rad/s")))
check(loop.simulated() and near(loop.period(), 0.001, 1e-9), "simulated loop")
for _ in range(3000):
    s = loop.step()
check(near(s.measurement, 1.0, 1e-2) and near(s.time, 3.0, 1e-9), f"PID loop: {s!r}")
check(near(s.terms[0], 2.0 * s.error, 1e-5), "PID p term")
check(loop.output_signal() == CL.Signal("speed", "rad/s"), "output_signal")
check(loop.controller() == pid, "controller()")
bad = copy.deepcopy(pid)
bad.pid.output_min = 10
check(not loop.set_controller(bad) and loop.controller() == pid, "invalid controller refused")
check(loop.set_controller(CL.ControllerConfig(type=CL.ControllerType.adrc_first_order,
                                              adrc_first_order=CL.AdrcParams(b0=4.0))),
      "switch to ADRC")
check(loop.set_disturbance(0.5) and loop.disturbance() == 0.5, "disturbance")
for _ in range(3000):
    s = loop.step()
check(near(s.measurement, 1.0, 2e-2) and s.disturbance == 0.5, f"ADRC rejects a disturbance: {s!r}")
loop.set_running(False)
check(loop.step().time == s.time, "a stopped loop does not advance")
loop.reset()
check(loop.time() == 0.0 and loop.plant() is not None, "reset")

# real hardware: the plant lives in python, behind the callbacks
hw = Plant(Plant.Config(model=Model.first_order(1.0, 0.2)))
applied = []
state = {"y": 0.0}


def measure():
    return state["y"]


def actuate(u):
    applied.append(u)
    state["y"] = hw.step(u, 0.001)


real = CL(CL.Config(controller=pid, measure=measure, actuate=actuate,
                    reference=CL.Reference(waveform=W.constant, offset=0.5)))
check(not real.simulated() and real.plant() is None, "real-hardware loop")
for _ in range(3000):
    s = real.step()
check(near(s.measurement, 0.5, 1e-2) and s.output == applied[-1], f"callbacks close the loop: {s!r}")
check(not real.set_disturbance(1.0), "no disturbance on real hardware")
real.set_running(False)
check(applied[-1] == 0.0, "stopping real hardware applies 0")


def broken():
    raise RuntimeError("sensor gone")


failing = CL(CL.Config(measure=broken, actuate=lambda u: None))
try:
    failing.step()
    check(False, "a callback's exception reaches the caller")
except RuntimeError as e:
    check("sensor gone" in str(e), "callback exception message")

# --- DifferentialDrive -----------------------------------------------------------
DD = espp.DifferentialDrive
drive = DD(DD.Config(geometry=DD.Geometry(wheel_radius=0.05, track_width=0.3)))
check(drive.simulated() and drive.geometry() == DD.Geometry(wheel_radius=0.05, track_width=0.3),
      "drive geometry")
check(drive.kinematics().config().track_width == drive.geometry().track_width, "kinematics()")
drive.set_target(1.0, 0.0)
for _ in range(4000):
    s = drive.step()
v_max = drive.planner().max_linear_velocity
check(near(s.linear, v_max, 2e-2) and near(s.angular, 0.0, 1e-3), f"straight at the limit: {s!r}")
check(s.x > 2.0 and near(s.y, 0.0, 1e-3) and near(s.heading, 0.0, 1e-3), "straight pose")
pose = drive.pose()
check(near(pose.x, s.x, 1e-5) and near(pose.y, s.y, 1e-5), "pose() matches the sample")
check(near(s.left.reference, v_max / 0.05, 1e-2), "wheel reference = v / r")
drive.set_target(0.0, 0.5)
for _ in range(4000):
    s = drive.step()
check(s.angular > 1.0 and near(s.linear, 0.0, 1e-2), f"turning in place: {s!r}")
check(drive.target() == (0.0, 0.5), "target()")
check(not drive.set_target(math.nan, 0.0), "a NaN target is refused")
check(not drive.set_geometry(DD.Geometry(wheel_radius=0.0)), "invalid geometry refused")
check(drive.set_disturbance(0.25, -0.5) and drive.disturbance() == (0.25, -0.5),
      "drive disturbance")
check(drive.wheel_plant() is not None and drive.wheel_controller().is_valid(), "wheel accessors")
drive.reset()
check(drive.time() == 0.0 and drive.pose() == espp.Pose2d(), "drive reset")

# --- copies and reprs ------------------------------------------------------------
c = copy.copy(pid)
c.type = CL.ControllerType.open_loop
check(pid.type == CL.ControllerType.pid, "copy.copy(ControllerConfig) is a copy")
check(repr(CL.Signal("a", "b")) == "ControlLoop.Signal(name='a', unit='b')", "Signal repr")
check(repr(Model.first_order(1, 1)).startswith("Plant.Model(a=["), "Model repr")
check(copy.deepcopy(DD.Config()).geometry == DD.Geometry(), "deepcopy(DifferentialDrive.Config)")

if failures:
    print(f"{failures} failure(s)")
    sys.exit(1)
print("control_test: all checks passed")
