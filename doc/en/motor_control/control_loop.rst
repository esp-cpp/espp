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

.. ------------------------------- Example -------------------------------------

.. toctree::

   control_loop_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/control_loop.inc
.. include-build-file:: inc/control_loop_service.inc
.. include-build-file:: inc/control_loop_types.inc
