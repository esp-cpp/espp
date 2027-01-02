Logging APIs
************

Format
------

Format is a simple component which exposes `libfmt` for use within esp-idf as a
single include.

Logger
------

The logger provides a cross-platform wrapper around `libfmt` for providing
configurable log output with different levels that can be turned on / off at
runtime. Every `Logger` has its own tag and its own level, so one part of a
program can log more than the others. Levels that are never needed can also be
compiled out, which saves code size.

* `debug()`, `info()`, `warn()` and `error()` take a `libfmt` format string and
  its arguments, and print in gray, green, yellow and red
* `set_verbosity()` changes the level at run time
* `info_rate_limited()` and the same for the other levels print at most once per
  `rate_limit`
* Each line starts with the tag and, unless it is turned off, the time since
  boot in seconds
* `move_up()`, `clear_line()`, `clear_screen()` and a few more move the cursor
  of the terminal, for example to rewrite a line in place
* The highest level that is compiled in, the cursor functions, and whether
  `set_tag()` may change the tag are options in menuconfig

Code examples for the logging API are provided in the `logger` example folder.

.. ------------------------------- Example -------------------------------------

.. toctree::

   logger_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/logger.inc

Binary Log
----------

The binary log component provides a wrapper around
https://github.com/p-ranav/binary_log for enabling compact binary logging of
basic integer, floating point, and string data types.

Code examples for the binary logging API are provided in the `binary_log`
example folder.

.. ------------------------------- Example -------------------------------------

.. toctree::

   binary_log_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/binary-log.inc
