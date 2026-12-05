Xbox Controller Host
********************

Overview
--------

``espp::XboxHost`` reads **wired Xbox controllers** plugged into an ESP32-S2 /
-S3 / -P4 USB host port: Xbox 360 controllers and the third-party controllers
that speak their protocol (X-Input, as most controllers' "X-input" mode does),
and Xbox One / Xbox Series controllers (GIP). It decodes their input into
gamepad_map's ``espp::GamepadState`` and drives their rumble (``espp::RumbleState``)
and, for X-Input, the player LED.

Neither family is a USB HID device: both present a vendor-specific interface
(X-Input: class ``0xFF`` / subclass ``0x5D`` / protocol ``0x01``; GIP: ``0xFF`` /
``0x47`` / ``0xD0``) with an interrupt IN and an interrupt OUT endpoint, so a HID
host driver such as ``espp::UsbHost``'s never sees them. ``XboxHost`` is a second
client of the ESP-IDF USB Host Library that claims those interfaces: it starts
each controller (a GIP controller stays silent until the host powers it on, and
asks for its Xbox button presses to be acknowledged), decodes its packets and
sends it rumble.

``XboxHost`` does not install the USB Host Library: ``espp::UsbHost`` (or your
own ``usb_host_install()``) does, and ``XboxHost`` registers its client alongside,
so HID devices and Xbox controllers share the port. Controllers already attached
when ``XboxHost`` initializes are picked up too.

The wire formats are header-only and host-tested: ``xinput.hpp`` (the ``xinput``
component, shared with ``espp::UsbDevice``'s X-Input function), ``gip.hpp`` and
``xbox_gamepad_state.hpp`` (the conversions to and from ``GamepadState`` /
``RumbleState``).

.. ------------------------------- Example -------------------------------------

.. toctree::

   xbox_host_example.md

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/xbox_host.inc
.. include-build-file:: inc/gip.inc
.. include-build-file:: inc/xbox_gamepad_state.inc
