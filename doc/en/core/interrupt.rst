Interrupt APIs
**************

The `Interrupt` class provides APIs to register interrupt handlers for GPIO and
configure the interrupts. Interrupts can be configured to trigger on rising
edge, falling edge, high level, low level, or any change in the input signal. A
single interrupt object can manage multiple GPIO pins with separate callbacks
for each GPIO, or separate `Interrupt` objects can be created (though that uses
more memory and CPU, as each `Interrupt` has its own queue and task).

Finally, the `Interrupt` class is also designed to be subclassed if desired to
provide additional functionality, or it can of course be included as a member
within another class. The Button class provides a very simple implementation of
a subclass of `Interrupt`.

* The callbacks run in the task of the `Interrupt`, not in the interrupt service
  routine (ISR), and get an `Event` with the GPIO number and whether the pin is
  active
* `add_interrupt()`, `remove_interrupt()`, `disable_interrupt()` and
  `enable_interrupt()` change the pins at run time
* `is_active()` and `get_active_states()` read the level of the pins
* A level-triggered pin is turned off in the ISR, and on again after its
  callback, so that the callback can clear the cause first
* Glitch filters, on chips which have them
* `set_task_priority()` and `set_task_core_id()` change the task, and
  `get_min_queue_size()` tells whether the queue is large enough

.. ------------------------------- Example -------------------------------------

.. toctree::

   interrupt_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/interrupt.inc
