Ping
****

The `Ping` component provides a C++ wrapper around `esp_ping`, including a
simple CLI menu for running ping tests. It sends echo requests to a host, given
by its name or its IPv4 address.

- `run()` blocks until the session is done, `run_async()` starts it and returns.
- Callbacks for the start of a session, each reply, each timeout, and the end.
- `get_stats()` returns the packets sent and received, the loss, and the
  round-trip times.
- The number of requests, the interval, the timeout, the data size, the time to
  live and the type of service are configurable.
- `Ping::Menu` is the submenu for the `cli` component.

.. ------------------------------- Example -------------------------------------

.. toctree::

   ping_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/ping.inc
