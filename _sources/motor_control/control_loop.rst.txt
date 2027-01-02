Control Loop (Control Lab) APIs
*******************************

Control Loop
------------

The `control_loop` component provides `espp::ControlLoop`, one single-input
single-output control loop -- a reference generator (constant, step, square,
sine, triangle), a controller (:doc:`pid`, first- or second-order linear
:doc:`adrc`, or open loop) and the plant it controls: a simulated
:doc:`plant` (with a disturbance on its input) or the real hardware through
`measure` / `actuate` callbacks. Each step returns every signal of the loop.

`espp::ControlLoopService` serves a loop to the **Control Lab** web app
(`control_lab.html`, see :doc:`../web_apps`) over the
:doc:`dispatcher <../dispatcher/dispatcher>` (module 12, `espp.control_loop`),
with the loop's signals streaming on an :doc:`espp::Telemetry
<../telemetry/telemetry>` module: switch controllers, tune them, change the
reference and the plant, push a disturbance, and watch the response live. The
Control Lab also runs the example's device side in the page as a virtual
device (WebAssembly), so it works without hardware.

Differential Drive
------------------

`espp::DifferentialDrive` builds a differential-drive base from the same
pieces: a joystick-style target through a :doc:`trajectory_planner` (velocity,
acceleration and jerk limits), a `ControlLoop` speed loop per wheel (each with
its own simulated DC motor, or the real wheel through callbacks), and the
measured wheel speeds back to the base's linear / angular velocity and pose.
The conversions are :doc:`drive_kinematics`' `DiffDriveKinematics` (planned
velocity to wheel speeds, measured wheel speeds to velocity), and the pose is a
`PlanarOdometry` (each step integrated exactly as an arc); `pose()` and
`kinematics()` expose them.
`espp::DriveService` serves it to the **Drive Lab** web app (`drive_lab.html`,
module 13, `espp.drive`): drive it with an on-screen joystick, the keyboard or
a gamepad, watch it move top-down, and tune the planner, the wheel loops, the
wheel motors and the geometry -- also against its virtual device.

From Python (the `espp` package), both are available as `espp.ControlLoop`
(with its `ControllerType`, `Waveform`, `PidParams`, `AdrcParams`,
`ControllerConfig`, `Reference`, `Signal`, `Sample` and `Config`) and
`espp.DifferentialDrive`; `measure` / `actuate` are python callables, so a loop
can close around hardware python talks to, or around a plant simulated in
python.

.. ------------------------------- Example -------------------------------------

.. toctree::

   control_loop_example
   drive_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/control_loop.inc
.. include-build-file:: inc/control_loop_service.inc
.. include-build-file:: inc/control_loop_types.inc
.. include-build-file:: inc/differential_drive.inc
.. include-build-file:: inc/drive_service.inc
