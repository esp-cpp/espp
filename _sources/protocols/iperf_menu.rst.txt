Iperf Menu
**********

The Iperf menu provides access to the Iperf tool, which is used for network
performance measurement and tuning. It allows users to test the bandwidth
between two hosts over a network. It uses the `Cli` to provide a command line
interface (CLI) to start an iperf client/server or abort the existing execution,
if any.

- `client` and `server` start a test, `abort` stops it.
- `tcp`, `udp` and `ipv6` select the protocol. `ipv6` is only there if the
  `iperf` component was built with it.
- `interval`, `time`, `length` and `format` set the reporting interval, the
  duration, the buffer length and the unit of the output.
- `IperfMenu::get()` returns the menu, to insert it into the menu of an
  application.

.. ------------------------------- Example -------------------------------------

.. toctree::

   iperf_menu_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/iperf_menu.inc
