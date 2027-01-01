PID APIs
********

PID
---

The `PID` component provides a simple class representing a PID controller. It
measures the time between the calls of its `update()` method, which one task has
to make, and can have its gains changed dynamically, also from other tasks.

- `update()` takes the error and returns the output. It measures the time since
  its previous call, or uses the time you give it.
- The output and the integrator are clamped to limits of their own, and the
  integrator does not grow while the output is at a limit (no windup).
- `change_gains()` changes gains and limits while the controller runs, and keeps
  or clears its state.
- `clear()` resets the state, `get_error()` and `get_integrator()` read it.

Code examples for the PID API are provided in the `pid` example folder.

.. ------------------------------- Example -------------------------------------

.. toctree::

   pid_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/pid.inc
