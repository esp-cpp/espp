Collision APIs
**************

Collision
---------

The `collision` component tells how far apart two convex shapes are, in the
plane or in space: a robot's links and what is round them, a keep-out, or things
on a screen. It is header-only and templated on the floating point type, does not
allocate, and uses the algorithm of Gilbert, Johnson and Keerthi (GJK).

* `distance()`: how far apart two shapes are, the nearest point of each and the
  direction between them.
* `are_apart()`: whether they keep a distance. It stops as soon as that is
  certain, which is mostly in one step.
* `Ball`, `Capsule`, `Box`, `Hull` and `HullView` (whose points can stay in
  flash) are the shapes, each with a radius added all round. Anything else that
  can say which of its points is the furthest in a direction is one too.
* `Frame` is where a shape's body is, made from a `Pose2d` or from a position and a
  `Quaternion`.

The distance is never more than it really is, but for rounding, so that a limit
cannot pass because something was not measured well enough. How deep shapes overlap
is only told as far as their radii do.

It says how things are in one pose. What happens on the way from one pose to the
next is for the caller to look at, in steps short enough for how far things move in
them.

From Python (the `espp` package) all of this is in `espp.collision`, with `2d` and
`3d` after the names (`Box3d`), or `2f` and `3f` for float.

.. toctree::

   collision_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/collision.inc
.. include-build-file:: inc/collision_shapes.inc
.. include-build-file:: inc/collision_types.inc
