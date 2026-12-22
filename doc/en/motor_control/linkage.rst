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
* `JointMap`: a motor's angle to a joint's and back (offset, gear ratio,
  inversion), unwrapped about the middle of the joint's travel so a travel
  across +-180 degrees cannot read a turn away. It converts speeds and torques
  too.

Its host test checks the solver against golden poses of real machines, which
it also writes to `components/linkage/test/golden_poses.json` for other
implementations to check against. A geometry is saved as an `espp.linkage/1`
JSON file (SI units, the same fields as `FiveBar::Config`; see the component's
README).

The **Linkage Console** web app (`linkage_console.html`, see
:doc:`../web_apps`) runs this solver, compiled to WebAssembly, in the browser:
drag the tool for inverse kinematics (every assembly, the configured one
highlighted), move the joints for forward kinematics, see the workspace shaded
by how well-conditioned it is, the singularities and the joint torques for a
load, and edit, open and save `espp.linkage/1` geometries. The solver runs in
double or in float, as a microcontroller runs it.

From Python (the `espp` package) they are `espp.FiveBar` and `espp.JointMap`
in double, with `espp.FiveBarf` and `espp.JointMapf` running the float
arithmetic a microcontroller does; the assembly labels and angle ranges are
in `espp.linkage` (`Bend`, `Side`, `AngleRange`). Points are `(x, y)` tuples,
and every config takes keyword arguments only.

.. toctree::

   linkage_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/five_bar.inc
.. include-build-file:: inc/joint_map.inc
.. include-build-file:: inc/linkage_types.inc
