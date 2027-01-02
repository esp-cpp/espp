Base Component
**************

The `espp::BaseComponent` provides a simple base class for the components in the
ESP-CPP package. It gives a class a logger with a tag and a level, and the
functions to change its log output from outside, which are then the same for
every component.

It is not required to use the `BaseComponent` class, but it is recommended to
use as it provides a standardized API for logging and log management.

* A protected `logger_` for the class that derives from it, and protected
  constructors that take its tag and level, or a whole `Logger::Config`
* `set_log_level()` and `get_log_level()` at run time
* `set_log_rate_limit()` for the rate limited functions of the logger
* `get_name()` returns the tag; `set_log_tag()` changes it, if that is turned on
  for the logger in menuconfig

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/base_component.inc
