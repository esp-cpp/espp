# Collision Component

[![Badge](https://components.espressif.com/components/espp/collision/badge.svg)](https://components.espressif.com/components/espp/collision)

The `collision` component tells how far apart two convex shapes are, in the
plane or in space, and whether they keep a distance: a robot's links and what is
round them, a keep-out, things on a screen. It is header-only, templated on the
floating point type (float on a microcontroller, double on a PC) and does not
allocate.

<!-- markdown-toc start - Don't edit this section. Run M-x markdown-toc-refresh-toc -->
**Table of Contents**

- [Collision Component](#collision-component)
  - [Shapes](#shapes)
  - [How far apart](#how-far-apart)
  - [Checking a limit](#checking-a-limit)
  - [Moving things](#moving-things)
  - [What it costs](#what-it-costs)
  - [Python](#python)
  - [Example](#example)

<!-- markdown-toc end -->

## Shapes

A shape is given in the frame of the body it is a part of, so it stays as it is
while that moves. Each has a `radius` that is added all round (a tube's, or a
rounded edge); it costs nothing. Give lines and flat things one: with no thickness
at all, two that lie in each other only touch.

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
`Quaternion`. `frame.compose(inner)` is a body that is fixed to another one.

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
| `Exactly` | they are that far apart, but for rounding. Less than 0: only their radii overlap, by that much |
| `AtLeast` | that far or further: it was as far as had been asked for |
| `Overlap` | they overlap by more than their radii, how deep is not known: the distance is minus infinity |
| `Nothing` | a shape without points, or something that is not finite: it is not a number |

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

## Moving things

All of this is about one pose. Two that are apart in one pose and in the next may
have met on the way, so look in steps that are short enough: nothing can have
touched as long as what both moved by, added up, is less than the distance they
had. That also says how long a pair need not be looked at, and
`distance()` with `Options::enough` tells how far they are apart without measuring
more than that.

For one planar linkage, `espp::Workspace` in the [linkage component](../linkage)
does all of that.

## What it costs

Two shapes take about 4 steps, and with corners hardly ever more than 12. A step looks at
every point of a `Hull` once, so leave out those that do not matter. In float on an
ESP32-S3, in instructions as an emulator counts them (on a board allow for about two
cycles each):

| Two of each | `distance()`, the first time | `are_apart()`, with a hint |
|---|---|---|
| rectangles | 1900 | 360 |
| polygons of 20 corners | 3100 | 630 |
| capsules in space | 2300 | 580 |
| boxes in space | 4300 | 630 |
| hulls of 8 points | 4100 | 750 |
| hulls of 40 points | 7800 | 1300 |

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
```

## Example

The [example](./example) shows how to use the component: a bracket kept in flash
with an arm that turns toward it, a seat that swivels on a tilted base beside a
post, and a wheel as a shape of one's own.
