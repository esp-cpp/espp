# Linkage Component

[![Badge](https://components.espressif.com/components/espp/linkage/badge.svg)](https://components.espressif.com/components/espp/linkage)

The `linkage` component holds the kinematics of closed-loop planar linkages,
so one implementation serves a robot's firmware, a simulation of it and the
tools around it (it is part of espp's host library). It is plain,
header-only math, templated on the floating point type: float on a
microcontroller, double on a PC. Solving and checking do not allocate (making a
`Workspace`, with its list of limits, does).

Conventions: each linkage works in its own plane (u, v), angles
counter-clockwise from +u, in SI units (m, rad, N, N m); convert a CAD
drawing's mm and degrees at the edges.

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [Linkage Component](#linkage-component)
  - [FiveBar](#fivebar)
  - [FourBar](#fourbar)
  - [JointMap](#jointmap)
  - [Workspace](#workspace)
  - [Golden poses](#golden-poses)
  - [Python](#python)
  - [espp.linkage/1 files](#espplinkage1-files)
  - [Linkage Console](#linkage-console)
  - [Example](#example)

<!-- markdown-toc end -->

## FiveBar

`espp::FiveBar<T>` is a planar five-bar: two driven arms (a proximal link from
a fixed pivot to a knee, then a distal link) whose distal links meet at one
shared joint, with the tool anywhere on arm A's distal link (on the joint, or
past it, as on a seat lift). It gives:

- `forward(q)`: the pose (knees, joint, tool) at the joint angles q = (q_a, q_b);
- `inverse(p)`: the joint angles that put the tool at p, and `inverse_all(p)`:
  every assembly that does (up to four), labelled;
- `jacobian(q)` (analytic), `joint_torques(q, force)` (J^T F: what the motors
  must hold for a force at the tool) and `singularity(q)` (how close a pose is
  to a serial or a parallel singularity, and the Jacobian's condition number);
- `inverse_jacobian(q)`: the joint speeds for a tool velocity (a velocity
  feed-forward), and its transpose the tool force that joint torques make.

Each of these takes joint angles or a `Pose`. `forward()` is most of the work,
so in a control loop solve once and ask about that pose
(`five.jacobian(*pose)`). A `FiveBar` never changes after construction, so
tasks can share one, and `Config::cast<float>()` turns a geometry kept in
double into the microcontroller's.

A five-bar reaches one tool position in up to four assemblies (each knee can
bend either way), and one pair of joint angles closes in two (the joint on
either side of the knee-to-knee line). A machine is built in one and stays
there, so the assembly is configuration: `Config` names which way each knee
bends and on which side the joint closes, and `forward()` and `inverse()`
apply the same checks. Nothing is chosen by closeness to a previous pose, so
neither solver can wander into another assembly, and `forward(inverse(p))` is
`p` (but for a hair's breadth at the very edge of the reach, where the angles `inverse()`
gives, rounded in float, may have no pose). Optional knee ranges model passive knee stops: `inverse()` refuses a pose
outside them, `forward()` still returns it (a reading pressed past a stop is
still where the linkage is) and `within_knee_ranges()` tells. A pose exactly on
a stop is inside it; for a measured one, pass the settling error allowed there
as a margin.

`FiveBar` treats the links as lines, not parts: it does not check that the
links, their pins or anything mounted on them miss each other. An assembly can
carry on through poses where one part would pass through another (a crank's
pin through the other crank, say), so a machine still needs its travel limits
on top of its assembly.

A target past the reach by no more than the solver's rounding tolerance (a
few hundred epsilon of the linkage's size: tens of micrometres for a
half-metre arm in float) solves to the nearest pose in reach, and the returned
pose's `tool` says where that is.

## FourBar

`espp::FourBar<T>` is a planar four-bar: a driven crank, a coupler and a
rocker, with the tool on the rocker (a wheel on a swing arm) or on the coupler.
Give it the joints as drawn in one pose; the lengths and the assembly follow:

```cpp
auto config = espp::FourBar<float>::Config::from_points({
    .pivot_a = ..., .pivot_b = ..., .crank_pin = ..., .joint = ..., .tool_pin = ...});
config.travel = {.min = ..., .max = ...}; // the crank's stops, rad
```

It gives:

- `forward(q)`: the pose (crank pin, joint, tool, link angles) at a crank angle;
- `inverse(axis, value)`: the crank angle for the tool's position along an axis,
  such as a wheel's height with axis (0, 1), in closed form for a tool on the
  rocker and by a search for one on the coupler. If the tool passes that value
  more than once in the travel there is no one answer and it gives none;
  `inverse_all()` lists them;
- `jacobian(q)`, `joint_torque(q, force)` and `singularity(q)`: the tool's
  velocity per crank speed, the crank torque that holds a load, and how close
  the pose is to a dead point (the end of the crank's travel) or a toggle.

As with `FiveBar`, the assembly is configuration (`closure`: the side of the
line from the crank's pin to the rocker's pivot the joint is on), queries take a
pose as well as an angle, and links are lines, not parts: give the machine's
stops in `travel`. A tool on a part that a parallel link keeps at a fixed angle
(a fork that holds its wheel upright) is `parallel_offset` from its pin; pass it
to `from_points()` as `tool`, with the pin as `tool_pin`.

A parallelogram (`Config::parallelogram(pivot_a, pivot_b, arm)`) keeps its
coupler parallel to the line between its pivots, as on a leg that keeps its wheel
upright. It stays a parallelogram all the way round, also where the crank passes
the line through the pivots and all four links line up. There the crank alone
does not hold the rocker, and `singularity()` says so: a machine that goes past it
needs something else to, such as a second crank.

## JointMap

`espp::JointMap<T>` maps a motor's angle (multiturn, at its shaft) to a joint's
angle in the linkage's plane and back: an offset (the calibration), a gear
ratio, an inversion, and the joint's travel. Before a joint angle becomes a
motor angle it is unwrapped to within half a turn of `wrap_center`, the
travel's middle, so a joint whose travel crosses +-180 degrees cannot read a
turn away near one end. It converts speeds and torques as well (the gearbox
taken as lossless), so `to_motor_torque()` turns `joint_torques()` into what the
motors must give.

## Workspace

`FiveBar` and `FourBar` answer what the linkage can reach. A machine built on
one may use far less of it: pins its links cannot pass, parts that hit each
other or the frame, stops, loads its drives cannot hold everywhere, and a
calibration that is a degree or two out. The STEM seat lift, whose limits came from
a bench study and a collision sweep of its CAD, may use 11 % of the area its
linkage reaches.

`espp::Workspace<Linkage>` is the linkage with those as a list of named limits. A
pose is in it when it is inside every one:

| Limit (`espp::linkage::`) | Keeps | Margin |
|---|---|---|
| `JointRange` | one joint in its travel | rad |
| `JointRegion` | both of a five-bar's joints in an outline, for stops that depend on each other | rad |
| `PointRegion` | the tool, or another point, in an outline or out of one | length |
| `PointSide` | a point on its side of a link that a pin keeps it from passing | length |
| `Clearance` | two parts apart: links, pins, wheels, the frame | length |
| `Conditioning` | away from the singular poses | a sine |
| `HoldingTorque` | where the drives can hold a load | torque |
| `Workspace::Custom` | whatever your function of the pose measures: how far inside it is, >= 0 where it is allowed and < 0 where not (a number, not a `bool`) | yours |

A linkage's own stops (`knee_a`, `knee_b`, `travel`) always count. `keep` on any
limit is how far inside to stay: the gap to leave between two parts.

```cpp
using V = espp::Vector2d<float>;
using Seat = espp::Workspace<espp::FiveBar<float>>;
Seat seat(lift, {.limits = {{.name = "clearance region",
                             .rule = espp::linkage::PointRegion<float>{.outline = region},
                             .keep = 0.022f}, // see "How much to keep" and "Calibration" below
                            {.name = "bar to bracket",
                             .rule = espp::linkage::Clearance<float>{.a = bar, .b = bracket},
                             .keep = 0.025f}},
                 .joint_error = V(0.01f, 0.01f), // rad
                 // the way the motors turn: each JointMap::Config::wrap_center
                 .center = V(center_a, center_b)});
if (!seat.is_valid())
  logger.error("not usable: {}", seat.problem());
if (auto check = seat.check(pose); !check.ok())
  logger.warn("refused: {}, by {}", seat.describe(check), check.margin);
```

- **Define it.** Outlines are lists of corners, convex or not, so a region that a
  collision sweep found goes in as it is. A `Part` is a pin (one point), a bar
  (two) or an outline (three or more) on a link, on the ground, or on the tool
  without turning with it; `Part::from_drawing()` takes one as drawn in a CAD
  pose, with the link's place in that pose from the `frame()` of a workspace that
  has no limits yet. In float, keep the origin of the plane within about 100 times
  the linkage's size. Compare only parts that share a layer: links pass each other
  in different planes.
- **Check that it limits.** A limit that cannot limit anything (no rule set,
  angles in degrees, an outline that crosses itself, points on one link, a pin without
  a radius against a bar without one and nothing to keep) makes the whole workspace
  not valid, which refuses everything: `is_valid()`, and `problem()` names it. One that
  is only wrong, with a corner misplaced or a part on the wrong link, cannot be told
  from a right one, so find a pose each limit should refuse, and see that it does.
- **It refuses, and says why.** `check()` names the first limit a pose is outside
  and by how much, and `margin()` measures any one of them. Nothing is clamped,
  and whatever cannot be worked out is refused.
- **Moves.** Two allowed poses may have a refused one between them. `check_move()`
  checks the way with the joints moving together and `check_line()` with the tool on a
  straight line, every `max_step` of joint travel (0.25 degrees; it is set in rad),
  and they say how far the move may go. Between two poses that are checked the tool
  and the joint go up to one step: `max_step` times the links' lengths, the tool's
  distance from the joint and for a four-bar the distance between the pivots, added
  up, so 4.4 mm for 1 m.
- **How much to keep: one and a half steps** of every limit on places, thick or thin,
  and more for a part that reaches further out than the links. A move that is allowed
  can be that far outside a limit on its way, though mostly it is half a step at the
  most. Draw nothing thinner either: give a post a radius of one and a half steps
  besides what there is to keep, or a machine that starts closer to it than that may
  be let past it. What is thick enough it is not let past, but from that near it can
  touch a corner on the way, by about half a step.
- **Beside a singular pose,** where the joint can go out and back within a step, the
  steps are shorter and the check takes longer, and a move is refused where no step is
  short enough to follow the joint, or where the check would take more than 16384
  poses plus 128 for each step of its length. A `Conditioning` limit keeps a machine
  from there.
- **Set `center`** to each `JointMap::wrap_center`. It is what says which way
  round a joint turns between two angles. Without it that is taken from a limit on
  the joint, or else guessed as the shorter way, and the way that was checked may
  not be the way the motor goes.
- **Getting back in.** A machine found outside (pushed there, or a limit was
  tightened) may move as long as it never gets further out of the limits it is
  outside; the others hold as usual, and once inside it stays in. With a
  `joint_error` that goes for every pose the machine may really be in, by itself. A
  move that ends still outside is allowed as `Reason::Returning`. Two things to know
  when drawing limits:
  - Out is the *nearest* way out, because a pose does not tell which side the
    machine came from. More than halfway through a thin wall, that is its far side.
    Draw what must not be passed at least twice as deep as the machine can be
    pushed into it: a `keep_out` zone over everything behind the wall.
  - When one of two parts that overlap is not convex, by its `radius` or without, there
    is no telling how far in it is, so every move is refused, out as well. Give such a
    part as a few convex pieces, each in a limit of its own.
- **When it cannot get back in.** It can be that no move is allowed: with a
  `joint_error`, one of the poses it stands for may get further out whichever way it
  goes. Plan for it. A second `Workspace` without the `joint_error` has more ways, for
  someone to use slowly and with their eyes on it: with the STEM's limits and 1 degree,
  7 of 600 poses found within 20 mm of an allowed one had no way back, and without
  the error none.
- **Calibration.** With `joint_error` a pose has to be allowed with either or both
  joints off by that much either way. Those are the poses it looks at (nine for a
  five-bar, three for a four-bar), and one between them can be nearer to something
  small, or to a corner: by half of how far the error of each joint moves what the
  limit is about, added up. That is the tool, or the point or part that the limit is
  of, which can be a lot further. Leave that as `keep` too, besides the one and a half
  steps.
- **The unit of length.** Any will do, if everything is in it. In float the linkage's
  links have to add up to between 1e-5 and 1e6 of it, or the workspace is not valid.

For a four-bar, `inverse(axis, value)` of the workspace gives the crank angle that
is allowed when the linkage alone has two.

It is geometry and statics in the linkage's plane. It does not know how far a
moving mass takes to stop, how parts bend, or about people and cables unless a
limit says so, and it runs on the controller it protects: it does not replace
mechanical stops or a separate safety monitor. Two linkages that can hit each
other need a check of their own (`linkage::gap()` takes parts of both, and is minus
infinity when nothing can be told, so that no distance is taken to be kept). It needs a
compiler that knows of infinity: with `-ffast-math`, `-Ofast` or `-ffinite-math-only` it
does not compile, unless `-fno-finite-math-only` comes after them. It cannot see clang's
`-fno-honor-nans` and `-fno-honor-infinities`, which do as much harm: leave them out.

Measured in float on an ESP32-S3 at 240 MHz, built with `-O2` and with 32 KB of
instruction cache:

| | exact | with a `joint_error` |
|---|---|---|
| `check()` against the STEM's four limits | 18 µs | 43 µs |
| `check()` against those and a `Clearance` | 20 µs | 57 µs |
| `check_line()` over 210 mm of its travel (180 poses) | 5 ms | 12 ms |
| the same line, and a `Clearance` | | 14 ms |
| `check()` of a four-bar against a `Clearance` | 9 µs | 15 µs |

Solving a five-bar's pose takes 8 µs, a four-bar's 6 µs. No pose in the STEM's reach
takes longer than 0.12 ms to check with a joint error and a clearance: the slowest are
outside a limit, where it works out by how much. So a 1 kHz loop that solves and checks
one takes 7 % of a core, and 9 % while both cores check moves as well, which can wait
their turn in a task of low priority. What makes a difference:

- **The instruction cache.** Set `CONFIG_ESP32S3_INSTRUCTION_CACHE_32KB`. With the S3's
  default 16 KB it depends on where the linker happens to put the code: two builds of
  all but the same code took as long as above, and up to 2.5 times that, and the busy
  loop 13 and 23 % of a core.
- **The build.** With ESP-IDF's defaults (160 MHz, `-Og`) everything takes two to
  five times as long.
- **The limits.** An outline costs by its corners, so list those with many last.
- **Parts with many corners.** Mostly one look tells that two parts are still apart, in
  1 to 5 µs. When it does not, the [`collision`](../collision) component measures those
  with 48 pairs of corners or more (8 on one and 6 on the other). With two limits on
  parts of 20 corners each and a joint error a `check()` takes 0.2 ms on average and 0.9
  ms at the most, and with 40 corners each 0.3 and 1.3 ms. Every pair of edges is looked at
  only where one that is not convex may be touched, or in float where a part is a few
  times as large as the linkage, or both are drawn that far from their bodies' origins:
  0.3 ms for 20 corners each and 1.2 ms for 40, for each limit and in each of the nine
  poses. So give convex pieces, and no wider a floor than there is need for.

The task that checks moves needs about 4.5 kB of stack for it in float, and 6.5 kB with
parts of that many corners. Checking does not allocate, and tasks on both cores can share a
workspace, if a `Custom` function in it can be called from each.

## Golden poses

`test/golden_poses.json` holds poses of real machines (the geometry, the
joint angles and where they put every point), in SI units, for every
implementation of these solvers to check against: the C++ host test generates
it from its catalogue and checks the committed file is current.

## Python

The `espp` python package binds `FiveBar`, `FourBar` and `JointMap` in double
(`espp.FiveBar`, `espp.FourBar`, `espp.JointMap`) and in float
(`espp.FiveBarf`, `espp.FourBarf`, `espp.JointMapf`, the arithmetic a
microcontroller runs); the assembly labels and angle ranges are in
`espp.linkage`. The workspaces are `espp.FiveBarWorkspace` and
`espp.FourBarWorkspace` (and the same with an `f`), with their limits and parts in
`espp.linkage` too; a limit's rule may be a Python function of the pose that
returns how far inside it is. Limits, rules and parts cannot be changed once
made: assign `config.limits` a new list. Points are `(x, y)` tuples and every config takes keyword arguments only:

```python
import espp

stem = espp.FiveBar(espp.FiveBar.Config(
    pivot_a=(0.0, 0.0), pivot_b=(0.17, 0.0),
    proximal_a=0.31, distal_a=0.17, proximal_b=0.27, distal_b=0.27,
    tool=(0.1, 0.0),
    bend_a=espp.linkage.Bend.Ccw, bend_b=espp.linkage.Bend.Cw,
    closure=espp.linkage.Side.Right))
pose = stem.inverse((0.066, 0.2085))          # None when out of reach
tau = stem.joint_torques(pose.q, (0.0, 9.81 * 20))  # hold 20 kg
```

`python/linkage_test.py` checks the golden poses through these bindings, and
`python/workspace_test.py` the workspaces.

## espp.linkage/1 files

A geometry is saved as JSON in SI units (m, rad), the same fields as
`FiveBar::Config` or `FourBar::Config`. The Linkage Console reads and writes it; the format is
meant to carry a linkage tuned there unchanged into firmware, a simulation or
Python, as their readers land:

```json
{
  "format": "espp.linkage/1",
  "name": "STEM seat lift",
  "type": "five_bar",
  "pivot_a": [0, 0],
  "pivot_b": [0.17, 0],
  "proximal_a": 0.31,
  "distal_a": 0.17,
  "proximal_b": 0.27,
  "distal_b": 0.27,
  "tool": [0.1, 0],
  "bend_a": "ccw",
  "bend_b": "cw",
  "closure": "right",
  "knee_a": [-1.2, 2.5]
}
```

`tool` (default `[0, 0]`: the tool on the joint), `bend_a` (default `"ccw"`), `bend_b`
(`"cw"`), `closure` (`"right"`), and `knee_a` and `knee_b` (`[min, max]`, no stop when
absent) are optional.

A four-bar's `type` is `four_bar`:

```json
{
  "format": "espp.linkage/1",
  "name": "Lift-drive base corner leg",
  "type": "four_bar",
  "pivot_a": [-0.325, 0.1607],
  "pivot_b": [-0.235, 0.1107],
  "crank": 0.0900394,
  "coupler": 0.0999405,
  "rocker": 0.1700081,
  "closure": "left",
  "tool_link": "rocker",
  "tool": [-0.1010416, 0.1498783],
  "parallel_offset": [-0.0899, -0.0504],
  "travel": [1.041, 4.607]
}
```

`closure` (default `"left"`), `tool_link` (`"rocker"`, the default, or `"coupler"`),
`tool` and `parallel_offset` (default `[0, 0]`) and `travel` (`[min, max]`, the whole
turn when absent) are optional.

With opposite links equal (to about a millionth of the linkage's size, so write
them with all their digits) `closure` is the form: `"left"` the parallelogram,
`"right"` the crossed one.

Either may have a `workspace` beside its geometry, the limits of a [`Workspace`](#workspace)
on it with the same names as in C++:

```json
{
  "format": "espp.linkage/1",
  "name": "Seat lift with a bracket",
  "type": "five_bar",
  "pivot_a": [0, 0],
  "pivot_b": [0.17, 0],
  "proximal_a": 0.31,
  "distal_a": 0.17,
  "proximal_b": 0.27,
  "distal_b": 0.27,
  "tool": [0.1, 0],
  "workspace": {
    "limits": [
      { "name": "pin on crank A", "type": "point_side", "keep": 0.012,
        "start": "pivot_a", "end": "knee_a", "point": "knee_b", "side": "left" },
      { "name": "bar to bracket", "type": "clearance", "keep": 0.025,
        "a": { "body": "distal_a", "outline": [[0, 0], [0.27, 0]], "radius": 0.015 },
        "b": { "body": "ground",
               "outline": [[0.02, 0.1], [0.1, 0.1], [0.1, 0.14], [0.02, 0.14]] } },
      { "name": "too heavy to hold here", "type": "holding_torque",
        "force": [0, 1000], "max": [330, 330] }
    ],
    "joint_error": [0.0087, 0.0087]
  }
}
```

| `type` | Its fields |
|---|---|
| `joint_range` | `joint` (0 for q_a or the crank, 1 for q_b), `range` (`[min, max]`) |
| `joint_region` | `outline` (corners `[q_a, q_b]`) |
| `point_region` | `outline`; `point` (default `"tool"`), `keep_out` (default `false`) |
| `point_side` | `start`, `end`, `point`, `side` (`"left"` or `"right"`) |
| `clearance` | `a` and `b`, each a `body`, an `outline` in that body's frame (below) and a `radius` added all round (default 0) |
| `conditioning` | `holding`, `moving` (default 0) |
| `holding_torque` | `force` (`[x, y]`), `max` (one number for each joint) |

Every limit may have a `name` and a `keep` (default 0): how far inside to stay, in the
limit's own unit, so in rad for a joint limit and in m for a clearance. Points are `tool`,
`joint`, `pivot_a` and `pivot_b`, on a five-bar `knee_a` and `knee_b` as well, and on a
four-bar `crank_pin`. An outline has its corners in order, either way round; of a `clearance`,
one corner is a pin or a wheel and two a bar, whose `radius` is half its width.

The corners of a part are in the frame of the body it is on, so that it moves with it. On a
link, x is along the link from its first joint towards the next, and y across it, to the left:

| `body` | On a | Its origin | Its x axis |
|---|---|---|---|
| `ground` | both | the plane's | the plane's |
| `tool` | both | the tool | the plane's (it does not turn) |
| `proximal_a`, `proximal_b` | five-bar | pivot A, pivot B | towards its knee |
| `distal_a`, `distal_b` | five-bar | knee A, knee B | towards the joint |
| `crank` | four-bar | pivot A | towards its pin |
| `coupler` | four-bar | the crank's pin | towards the joint |
| `rocker` | four-bar | pivot B | towards the joint |

`joint_error` (rad, default 0) and `center` (rad, default none) are lists with one number for
each joint, so of one for a four-bar. `max_step` is a number, in rad: from 1e-5 to 0.09, by
default 0.25 degrees. A function (`Workspace::Custom`) cannot be saved.

A reader keeps the keys it does not know (later versions add the joint maps beside
these), but not inside `workspace`: a limit that is only half understood could allow
what it was written to refuse, so a reader that meets a type or a key it does not know
there refuses the file. It refuses one that gives a key twice as well. Most JSON readers
keep the last of the two and say nothing, and with the other a limit can be lost.

## Linkage Console

`web/linkage_console.html` designs and checks a five-bar or a four-bar with this
component's solvers compiled to WebAssembly (`console/build_wasm.sh` builds
`web/linkage_solver.js`; the published copy is on the
[apps page](https://esp-cpp.github.io/espp/apps/linkage_console.html)): drag the
tool for inverse kinematics (every assembly, the configured one highlighted;
pick one to configure it), move the joints for forward kinematics, see the
reach shaded by the Jacobian's condition number, the singularity measures,
the Jacobian and the joint torques for a load, and open and save
`espp.linkage/1` files. It starts from the golden machines' geometries.

For a four-bar it draws the tool's path, shaded by the transmission angle, with
the part past the crank's stops greyed: drag the tool along it, or turn the
crank. Solving for the tool's x or y lists every crank angle that puts it there,
and says when `FourBar::inverse()` would give none because there is more than
one.

Give either the limits of the machine built on it, and it shows the workspace they
leave (`console/workspace_console.hpp` runs `Workspace` itself):

- **What is left.** The reach is outlined where every limit allows it and faded where
  one does not, in the plane and, for a five-bar, in joint angles. Pick a limit to see
  what it refuses by itself; switch some off to look at the others. The STEM seat lift comes
  with its firmware's limits (not its tilt limits), and "Symmetric five-bar with limits" has one of most of the
  other kinds.
- **What refuses a pose.** For the pose shown it lists how far inside each limit it is and
  names the first that refuses it, so you can see for each limit that it refuses
  the poses it should.
- **Editing.** Add, change and remove limits. Type or paste corners, one a line, or drag them
  in the drawing. A part drawn in the CAD's pose can be entered on the frame and then
  put on its link, where it stays in place. It does not grow with the link: change a
  length, and the parts on that link with it. Undo takes back any change, another preset or
  file as well.
- **Moves.** Start from one pose and go to another: whether the machine may go there in a
  straight line and with its joints moving together, what stops it where, and which way
  round the motors turn (it says when that is a guess, because nothing gives the middle of
  their travel).

What it draws is a grid of poses, so a limit thinner than a cell (under a hundredth of the
reach) can be missed between two of them. Zoom in on a five-bar's for a finer one. The answers for the pose
shown and for moves are `Workspace`'s own.

The solver runs in double (as on a PC) or float (as on a microcontroller): the two
differ near the reach and near singularities, so pick float to see a
microcontroller's answers. It works offline; connecting to a device comes with
the linkage controller.

## Example

The [example](./example) solves a seat lift's five-bar both ways, the torques
that hold a load on it, and every assembly that reaches a point; finds the crank
angle that puts a four-bar's wheel at a height; then maps a geared crank's motor
angle to its joint angle across 180 degrees; and checks the lift's moves against
its workspace.
