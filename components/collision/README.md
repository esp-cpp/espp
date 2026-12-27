# Collision Component

[![Badge](https://components.espressif.com/components/espp/collision/badge.svg)](https://components.espressif.com/components/espp/collision)

The `collision` component tells how far apart two convex shapes are, in the
plane or in space, whether they keep a distance, and how deep they are in each
other when they overlap: a robot's links and what is round them, a keep-out, the
things in a game. It is header-only, templated on the floating point type (float on
a microcontroller, double on a PC) and does not allocate.

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [Collision Component](#collision-component)
  - [Shapes](#shapes)
  - [How far apart](#how-far-apart)
  - [How deep in each other](#how-deep-in-each-other)
  - [Where they touch](#where-they-touch)
  - [Checking a limit](#checking-a-limit)
  - [Moving things](#moving-things)
  - [How exact it is](#how-exact-it-is)
  - [What it costs](#what-it-costs)
  - [Python](#python)
  - [Example](#example)

<!-- markdown-toc end -->

## Shapes

A shape is given in the frame of the body it is a part of, so it stays as it is
while that moves. Each has a `radius` that is added all round (a tube's, or a
rounded edge); it costs nothing. Give lines and flat things one: with no thickness
at all, two that lie in each other only touch. A little of it helps any shape that
may nearly touch another: see [How exact it is](#how-exact-it-is).

| Shape | In the plane | In space |
|---|---|---|
| `Ball` | circle, or a point | sphere, or a point |
| `Capsule` | bar with round ends | the same |
| `Box` | rectangle | box |
| `Hull` | convex polygon, its corners in any order | convex polyhedron |
| `HullView` | the same, of points that are kept elsewhere, such as in flash | the same |

They are templated on the vector: `Box<Vector3d<float>>`, or `Box3<float>` for
short. Something that is not convex is given as several shapes that are.

Anything else that is convex is a shape too if it can say which of its points is
the furthest one in a direction: see the wheel in the [example](./example).

A `Frame` says where a body is, made from a `Pose2d`, or from a position and a
`Quaternion`. `frame.compose(inner)` is a body that is fixed to another one. Make
frames from poses again now and then: in float one that was composed, or seen from
others, dozens of times on end may not quite be a turn any more, and nothing is said
of what is there.

## How far apart

```cpp
using namespace espp::collision;
using V = espp::Vector3f;
const Box3<float> seat{.half = V(0.20f, 0.20f, 0.02f), .radius = 0.01f};
const Capsule3<float> post{.from = V(0.28f, 0, -0.5f), .to = V(0.28f, 0, 0.5f), .radius = 0.015f};

const auto found = distance(seat, seat_frame, post, post_frame);
// found.distance, found.normal (from the seat to the post), found.on_a, found.on_b
```

It uses the algorithm of Gilbert, Johnson and Keerthi (GJK). `found.distance` is
always how far apart the two are along one direction, so it is **never more than
it really is**, but for rounding: a limit does not pass because something was not
measured well enough. `found.known` says what it is worth:

| `Known` | |
|---|---|
| `Exactly` | they are that far apart, but for rounding (and now and then a bit further, where a shape is as thin as a sliver). Less than 0: they overlap by that much, which `distance()` only tells of their radii |
| `AtLeast` | that far or further: it was as far as had been asked for, or rounding or the steps did not let it find out more |
| `Overlap` | they overlap by more than their radii, and `distance()` does not look how deep: it is minus infinity. `signed_distance()` does, and never says this |
| `Nothing` | a shape without points or a size, anything in it or its frame that is not finite, or a frame that does more than turn: the distance is minus infinity |

Compare the distance, and not `known` alone. `distance < keep` is true as well when they
overlap and when nothing is known, so it can stop a machine. `known == Known::Overlap` is
not enough for that: two round bars that are into each other by less than their radii are
`Exactly` that far, with a distance below 0.

With `Options::tolerance` it stops sooner, and the distance may be too small by that
much. That is for round shapes of your own, which have no last step.

## How deep in each other

`signed_distance()` is the same as `distance()` for shapes that are apart. When they
overlap it goes on (with the expanding polytope algorithm, EPA) and finds the shortest
move that takes them apart:

```cpp
const auto found = signed_distance(ground, ground_frame, crate, crate_frame);
if (found.distance < 0)
  crate_frame.origin -= found.normal * found.distance; // out of the ground, the shortest way
```

The normal is from the first shape to the second as before, so that moves the second one.
In a game or a simulation, `found.on_a` and `found.on_b` are where to push: the points of
the two that are furthest in each other. It is one point. For things that lie on each other
see [Where they touch](#where-they-touch).

The distance is still **never more than it really is**, so they may be told to be deeper in
each other than they are, but not less deep, and the move always takes them apart. The shapes
of this component nearly always come out `Known::Exactly`, to a few millionths of their size
in float. What is `Known::AtLeast` is mostly less than 1 % of their size too deep, and 2 or 3 %
at the worst that was found:

- Shapes of your own whose cores are round, which have no last step. Two of them are the
  worst, so give a shape its roundness as a `radius` where you can. `Options::tolerance` ends
  them sooner.
- Now and then hulls of many corners: 1 of 2000 pairs with 40 points each, 1 of 30 with 200.
  It keeps no more than 32 corners of what it looks at.
- Hardly ever others, such as boxes that are nearly parallel, when it did not find the point
  that they are in each other at.

On a ground that is a lot larger than what stands on it, that is told to be too deep by up to
2 millionths of the ground's size: 0.02 mm on 20 m, 0.3 mm on 200 m and 4 mm on 2 km.

It needs more stack than a `Task` has when it is not told, which is 4 KB: see
[What it costs](#what-it-costs).

## Where they touch

A crate that lies on the ground touches it along a whole side. Held up only where it is the
deepest in the ground it tips over to the next corner, and a tower of crates falls down.
`contacts()`, in `collision_contacts.hpp`, gives all the places that a simulation has to push at:

```cpp
#include "collision_contacts.hpp"
for (const auto &contact : contacts(ground, ground_frame, crate, crate_frame, 0.005f, hint))
  push(contact.position, contact.distance); // less than 0: that deep in each other there
```

- **Up to four** places in space, and two in the plane: the corners of what the two have in
  common, seen along the normal, the deepest one first. Where there are more it takes those that
  are the furthest from each other, which can be others in the next pose. An edge on a side has
  two, and a corner or a ball one.
- **For any shape** that `signed_distance()` takes, also your own: it tilts the normal by 2
  degrees to each side and looks for what each has there. So things that are turned against each
  other by more touch at an edge or a corner.
- **`within`** is how far apart they may still be to touch. A few millimeters keep things that lie
  still from touching by turns.

This is for pushing things, and not for a limit: on a surface that is not flat a place can be off by
2 % of the shape's size. For a limit ask `are_apart()`.

## Checking a limit

```cpp
Hint<espp::Vector3f> hint; // one for each pair of shapes
if (!are_apart(seat, seat_frame, post, post_frame, 0.010f, hint))
  stop();
```

`are_apart()` stops as soon as it is certain either way. The hint is the direction
in which the two were apart the last time. While they have not gone far since it
mostly still tells, in one step without a root or a division. An old hint does no
harm.

It is false for all that cannot be shown, also for a shape or a frame that is not
finite.

That needs a compiler that knows of infinity: with `-ffast-math`, `-Ofast` or
`-ffinite-math-only` the component does not compile. Add `-fno-finite-math-only` after
those to use the rest of them. It cannot see clang's `-fno-honor-nans` and
`-fno-honor-infinities`, which do as much harm: leave them out.

## Moving things

All of this is about one pose. Two that are apart in one pose and in the next may
have met on the way, so look in steps that are short enough: nothing can have
touched as long as what both moved by, added up, is less than the distance they had.
What a body moves by is the way of its point that goes furthest, along its path: one
that turns by an angle about a point moves by the angle, in rad, times how far it
reaches from there, also when its origin stays where it is. That also says how long
a pair need not be looked at, and `distance()` with `Options::enough` tells how far
they are apart without measuring more than that.

For one planar linkage, `espp::Workspace` in the [linkage component](../linkage)
does all of that.

## How exact it is

The distance rounds by about a millionth of the shapes' size, of how far they reach from
their bodies' origins and of how far they are apart, in float (in double by about 1e-15 of
that). That is all it can be too large by.

**Give the larger shape first** where one is a lot larger, such as a floor or a wall, with
its large sides along the axes of its body and that body not tilted. Its size does not make
a distance too large then:

| Up to how deep a crate in a floor may be told to be apart from it, in float | 20 m by 20 m | 2 km by 2 km |
|---|---|---|
| the floor first, a level `Box` or `Hull` | 0.0004 mm | 0.0004 mm |
| first, its body tilted | 0.004 mm | 0.3 mm |
| first, a ramp whose points slope | 0.02 mm | 1.4 mm |
| the floor second | 0.02 mm | 1.7 mm |

**Do not make one endless.** As the second shape an endless floor lets through what
is deep in it. As the first one it does not, but refuses nearly everything over it.
Too small a distance can be by more than one that is too large. In float two boxes
that are 1/10000 of their size apart are told to be nearer in about 1 of 3000 poses,
and hardly ever at 1/1000. The radii are not a part of this, so to make shapes
smaller by a radius of that much and give them that radius avoids it.

## What it costs

Two shapes take 3 to 6 steps mostly. Round ones, and ones with many corners that are
nearly parallel, take more, and 32 at the most. A step looks at every point of a
`Hull` once, so leave out those that do not matter. Measured in float on an ESP32-S3 at
240 MHz, built with `-O2` and with 32 KB of instruction cache:

| Two of each | `distance()`, the first time | `are_apart()`, with a hint |
|---|---|---|
| rectangles | 10 µs | 1.9 µs |
| polygons of 20 corners | 21 µs | 4.6 µs |
| capsules in space | 13 µs | 3.5 µs |
| boxes in space | 23 µs | 3.8 µs |
| hulls of 8 points | 24 µs | 5.0 µs |
| hulls of 40 points | 53 µs | 10 µs |

Each two types of shapes that are checked against each other take about 4 KB of flash,
and the first ones in space 7 KB. A `HullView` for all of them takes that once. It
needs up to 1.7 KB of stack.

`signed_distance()` takes as long as `distance()` for shapes that are apart, and longer when
they overlap: the more the deeper they are in each other. Measured in the same way, for shapes
that are 0.1 to 0.6 m in size:

| Two of each | up to 5 cm in each other | deeper |
|---|---|---|
| rectangles | 33 µs | 36 µs |
| polygons of 20 corners | 65 µs | 81 µs |
| boxes in space | 95 µs | 145 µs |
| hulls of 8 points | 110 µs | 148 µs |
| hulls of 40 points | 194 µs | 406 µs |

`contacts()` for two that touch, with a hint, where `signed_distance()` takes as long as given:

| Two of each | `contacts()` | places | `signed_distance()` |
|---|---|---|---|
| boxes that lie on each other | 89 µs | 4 | 26 µs |
| boxes, any way round | 69 µs | 1 | 33 µs |
| hulls of 8 points | 75 µs | 1 | 35 µs |
| capsules in space | 36 µs | 1 | 12 µs |

Two shapes of your own with round cores can take 25 times as long as `distance()`.
`signed_distance()` takes 4 to 7 KB more flash for each two types of shapes, and none where it
is not called. It needs up to 4.6 KB of stack in space, and 2.4 KB in the plane, and
`contacts()` up to 5.7 KB and 2.9 KB.

A circle or a sphere round each shape, checked first, is cheaper still when there are
many pairs.

## Python

The `espp` package has all of it in `espp.collision`, with `2d` and `3d` after the
names for double, and `2f` and `3f` for the arithmetic of a microcontroller:

```python
from espp import collision

seat = collision.Box3d((0.20, 0.20, 0.02), radius=0.01)
post = collision.Capsule3d((0.28, 0, -0.5), (0.28, 0, 0.5), radius=0.015)
found = collision.distance(seat, collision.Frame3d(), post, collision.Frame3d())
print(found.distance, found.known)
print(collision.signed_distance(seat, collision.Frame3d(), seat, collision.Frame3d()).distance)
```

## Example

The [example](./example) shows how to use the component: a bracket kept in flash
with an arm that turns toward it, a seat that swivels on a tilted base beside a
post, a wheel as a shape of one's own, and a crate that is pushed out of the ground.
