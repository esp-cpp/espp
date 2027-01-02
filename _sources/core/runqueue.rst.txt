RunQueue APIs
*************

RunQueue
--------

The `RunQueue` component provides an implementation of a task runqueue which can
be used to run functions asynchronously and with optional relative priorities.
The runqueue itself is implemented as a priority queue of functions that is
handled within its own task. This task is just a standard `espp::Task`, so it
can be configured with custom task priority and core id (as well as stack size
and other parameters).

* `add_function()` queues a function with a priority and returns an id for it;
  the function with the highest priority runs next
* `remove_function()` and `clear_queue()` take functions out of the queue again
* `is_function_queued()`, `queue_size()`, `get_queued_ids()` and
  `get_running_id()` tell what is waiting and what is running
* The task starts with the object, or with `start()` if `auto_start` is false
* Several queues can exist, for example one on each core

All the functions of a queue run one after the other in the same task, so a long
one holds up the others, and every function has to return.

Code examples for the runqueue API are provided in the `runqueue` example
folder.

.. ------------------------------- Example -------------------------------------

.. toctree::

   runqueue_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/runqueue.inc
