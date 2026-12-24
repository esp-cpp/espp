Linkage APIs
************

Linkage
-------

The `linkage` component holds the kinematics of closed-loop planar linkages,
in each linkage's own plane and in SI units, header-only and templated on the
floating point type, so the same solver runs in a robot's firmware, in a
simulation of it and in host tools:

* `FiveBar`: a planar five-bar (two driven arms meeting at a shared joint,
  the tool anywhere on one arm's distal link): forward and inverse
  kinematics, every assembly reaching a point, the analytic Jacobian, the
  joint torques for a force at the tool, and how close a pose is to a
  singularity. The assembly the machine is built in is configuration (which
  way each knee bends, which side the joint closes on), checked the same way
  by both solvers, so neither can drift into another assembly. The inverse
  Jacobian gives the joint speeds for a tool velocity. Every query takes a pose
  as well as joint angles, so a control loop solves the linkage once per tick.
* `FourBar`: a planar four-bar (a driven crank, a coupler and a rocker) with the
  tool on the rocker or the coupler, configured from its joints in one drawn
  pose: forward kinematics, the crank angle for the tool's height (or its
  position along any axis; in closed form for a tool on the rocker), the
  Jacobian, the crank torque for a load, and how close a pose is to a dead
  point.
* `JointMap`: a motor's angle to a joint's and back (offset, gear ratio,
  inversion), unwrapped about the middle of the joint's travel so a travel
  across +-180 degrees cannot read a turn away. It converts speeds and torques
  too.
* `Workspace`: the poses a machine built on one of them may take, which are
  usually far fewer than the linkage can reach. A list of named limits: joint
  travels, regions for the joints or the tool, links a pin keeps from passing,
  clearances between parts, singular poses, the torque to hold a load, or a
  function that measures how far inside a limit of your own a pose is. It checks
  poses and whole moves, says which limit refuses and by how much, allows for
  calibration error, and lets a machine that is found outside come back in, by the
  nearest way out, but never go further out. What it needs to know to do that
  safely (how deep to draw a zone, which way round the motors turn) is in the
  component's README.

Its host test checks the solver against golden poses of real machines, which
it also writes to `components/linkage/test/golden_poses.json` for other
implementations to check against. A geometry is saved as an `espp.linkage/1`
JSON file (SI units, the same fields as `FiveBar::Config` or
`FourBar::Config`), with the limits of its workspace; see the component's README.

The **Linkage Console** web app (`linkage_console.html`, see
:doc:`../web_apps`) runs this solver, compiled to WebAssembly, in the browser:
drag the tool for inverse kinematics (every assembly, the configured one
highlighted), move the joints for forward kinematics, see the reach shaded
by how well-conditioned it is, the singularities and the joint torques for a
load. For a four-bar it
draws the tool's path, shaded by the transmission angle, and lists every crank
angle that puts the tool at a height. With the limits of a machine it shows the
`Workspace` they leave: draw and edit them, see how far inside each the pose
is and which refuses it, and check moves from one pose to another. It opens and
saves `espp.linkage/1` files. The solver runs in
double or in float, as a microcontroller runs it.

From Python (the `espp` package) they are `espp.FiveBar`, `espp.FourBar` and
`espp.JointMap` in double, with `espp.FiveBarf`, `espp.FourBarf` and
`espp.JointMapf` running the float arithmetic a microcontroller does; the
assembly labels and angle ranges are in `espp.linkage` (`Bend`, `Side`, `Link`,
`AngleRange`). The workspaces are `espp.FiveBarWorkspace` and
`espp.FourBarWorkspace`. Points are `(x, y)` tuples,
and every config takes keyword arguments only.

.. toctree::

   linkage_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/five_bar.inc
.. include-build-file:: inc/four_bar.inc
.. include-build-file:: inc/joint_map.inc
.. include-build-file:: inc/linkage_types.inc
.. include-build-file:: inc/workspace.inc
.. include-build-file:: inc/workspace_limits.inc
.. include-build-file:: inc/linkage_parts.inc
