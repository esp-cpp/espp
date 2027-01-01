Button APIs
***********

The `Button` class provides a simple way to read the state of a button which is
connected to a GPIO. There are two ways to configure the functionality of the
button.

The first uses `Button::Config` to configure the button to call a function when
the button is pressed or released and uses the `Interrupt` class' task and ISR
(interrupt service routine) for signaling. At any time, a user may also call the
`is_pressed` method to read the current state of the button's input pin.

The second uses `Button::SimpleConfig` to only configure the button as an
input with configurable pull-up or pull-down resistors and a configurable active
state (high or low). In this configuration, the input is read manually any time
the user calls the `is_pressed` method.

Features:

* `is_pressed()` reads the pin and compares it with the active level, with both
  configurations.
* With `Button::Config`, a callback gets an `Event` with the GPIO number and
  whether the button is active (pressed).
* `interrupt_type` selects when the callback is called: on any edge, on the
  rising or falling edge, or on a level.
* `filter_type` enables a glitch filter for the pin, on the chips which have
  one.
* `task_config` sets the name, stack size, priority and core of the task which
  calls the callback.
* `Button::SimpleConfig` needs no task, no interrupt and no callback.

.. ------------------------------- Example -------------------------------------

.. toctree::

   button_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/button.inc
