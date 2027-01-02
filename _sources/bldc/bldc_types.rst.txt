BLDC Types & Concepts
*********************

The `bldc_types` component holds the shared building blocks used across the BLDC
motor components (`bldc_motor`, `bldc_haptics`, and `bldc_current_sense`):

- the FOC value types (``DqCurrent``, ``DqVoltage``, ``PhaseCurrent``) and the
  FOC math helpers / constants in ``foc_utils.hpp``,
- the control enumerations (``MotionControlType``, ``TorqueControlType``,
  ``FocType``) in ``bldc_types.hpp`` and the ``SensorDirection`` enum,
- the interface concepts in ``bldc_concepts.hpp`` (``DriverConcept``,
  ``SensorConcept``, ``CurrentSensorConcept``, and ``MotorConcept``) plus the
  ``DummyCurrentSense`` default.

Keeping these in a small, dependency-light component lets the other BLDC
components share the same interface contracts without depending on each other
(for example, ``bldc_current_sense`` implements ``CurrentSensorConcept`` without
pulling in ``bldc_motor``).

What you can do with it:

- check your own driver, sensor, current sensor or motor class against the
  interface with a ``static_assert``, such as
  ``static_assert(espp::DriverConcept<MyDriver>)``,
- use ``DummyCurrentSense``, which always reads 0, for hardware without a
  current sensor; of the torque control types, only ``VOLTAGE`` works without
  one,
- convert angles and speeds with ``normalize_angle()``,
  ``calc_electrical_angle()``, ``RPM_TO_RADS`` and ``RADS_TO_RPM``,
- print the enumerations with ``fmt``.

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/bldc_types.inc
.. include-build-file:: inc/foc_utils.inc
.. include-build-file:: inc/bldc_concepts.inc
.. include-build-file:: inc/sensor_direction.inc
