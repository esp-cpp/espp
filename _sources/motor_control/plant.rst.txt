Plant (Simulated System) APIs
*****************************

Plant
-----

The `plant` component provides `espp::Plant`, a simulated plant: a
single-input single-output, continuous-time linear model (a transfer function,
zeros / poles / gain, a state-space model, or a physical template such as a DC
motor) with the non-ideal effects of real hardware around it (actuator
saturation, rate limit, deadband and delay; a disturbance input; measurement
noise and quantization). Each step holds the input for `dt` and advances the
model exactly (zero-order hold), so a controller (:doc:`pid`, :doc:`adrc`, the
:doc:`trajectory_planner`'s wheel loops) can be run and tuned against it in a
test, a simulation or a virtual device.

Plants can also be described as data, in the `espp.plant/1` JSON spec, which
the component's README documents.

From Python (the `espp` package) it is `espp.Plant`, with the builders on
`espp.Plant.Model` (`transfer_function` and `zeros_poles_gain` raise
`ValueError` with the reason for a model they cannot build), so a controller
can be tuned against the same plant on the host.

.. ------------------------------- Example -------------------------------------

.. toctree::

   plant_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/plant.inc
