Touch Interface
***************

The `touch` component provides the shared `TouchPoint`, `TouchState`,
`TouchpadData`, and `ITouchDevice` types used by ESPP touch controller drivers
and BSPs. The drivers for the chips, such as `Gt911` or `Cst816`, are components
of their own.

- ``espp::TouchState`` — up to five touch points and the state of an optional
  button, as cached by a driver. ``primary_point()`` returns the first point.
- ``espp::TouchpadData`` — the view with one point, for code which needs a
  single pointer. ``TouchState::touchpad_data()`` converts to it.
- ``espp::ITouchDevice`` — base class for a driver, which implements
  ``update()`` (reads the hardware) and ``touch_state()`` (returns the cached
  state).

It also provides the type-erasure helpers used to store any touch driver behind
a single runtime handle:

- ``espp::TouchDriverConcept`` — C++23 concept satisfied by any touch driver
  exposing ``update()``, ``get_touch_point()``, and ``get_home_button_state()``.
- ``espp::ITouchDriver`` — abstract type-erased interface backed by the concept.
  Its ``touch_state()`` returns all the points if the driver has them, and the
  primary one otherwise.
- ``espp::TouchDriverAdapter<T>`` — concept-constrained adapter wrapping any
  concrete driver (e.g. ``Gt911`` or ``St7123Touch``) behind ``ITouchDriver``.
- ``espp::make_touch_driver(driver)`` — convenience factory returning a
  ``std::shared_ptr<ITouchDriver>``.

.. ------------------------------- Example -------------------------------------

.. toctree::

   touch_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/touch.inc
