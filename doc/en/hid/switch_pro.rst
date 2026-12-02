Switch Pro Controller (NS1)
***************************

The `switch_pro` component provides ``espp::SwitchPro``, a **Nintendo Switch Pro
controller (NS1) USB emulation protocol engine**: it implements the Switch Pro
controller's USB HID handshake and input-report protocol so an ESP32-S3 (or other
native-USB ESP) can present itself to a Nintendo Switch as a Pro Controller.

It is transport-light — the class owns the controller state and the
request/response state machine but performs no USB I/O. Drive it from a USB HID
interface (the espp ``usb_device`` HID function is the intended pairing): feed
host OUTPUT reports (the handshake) to ``on_hid_report()`` and send the replies
(and the periodic standard input report) back as HID INPUT reports. The HID report
descriptor and report packing come from the ``hid-rp`` component.

.. warning::

   **Emulation only.** A real Switch only binds a device advertising Nintendo's
   Pro Controller USB VID/PID (``0x057E`` / ``0x2009``) and identity strings
   (exposed as ``espp::SwitchPro`` constants). Use these to emulate / test against
   a Switch you own; do not ship a product impersonating Nintendo hardware.

USB identity constants
----------------------

``espp::SwitchPro`` carries everything the USB device descriptor needs to look
like a real Pro Controller, so an emulator has one source of truth: ``vid``,
``pid``, ``bcd_usb``, ``manufacturer_name``, ``product_name``, plus the details a
Switch compares against the original -- ``bcd_device`` (device release 2.10),
``max_power_ma`` (500 mA bus power) and ``remote_wakeup``. Feed them to
``espp::UsbDevice::Config`` (``vid`` / ``pid`` / ``manufacturer`` / ``product`` /
``bcd_device`` / ``max_power_ma`` / ``remote_wakeup``), as the example does.

Host side: ``espp::SwitchProHost``
----------------------------------

The other end of the cable: ``espp::SwitchProHost`` reads a real Pro controller
plugged into a USB host port. Over USB the Pro controller is a HID device, but a
generic HID gamepad decoder cannot read it: it reports nothing useful until a host
runs its handshake, and its full input report (``0x30``) is vendor-defined.
``SwitchProHost`` runs that handshake (the ``0x80`` init commands, then the full
input report mode, the stick calibration from the controller's SPI flash,
vibration and the player lights) and decodes every input report into
gamepad_map's ``espp::GamepadState``; it also drives the rumble
(``espp::RumbleState``) and the player lights.

Like ``SwitchPro`` it is transport-light: give it a function that sends an OUTPUT
report (``espp::UsbHost::HidDevice::send_output_report()`` matches it), feed it
the controller's INPUT reports, and call ``update()`` every 10..50 ms while it
starts (it resends a step whose reply is late, and skips one that is never
answered). A calibration that covers the whole 12-bit range, as some third-party
controllers that present themselves as a Pro controller store, is replaced by
typical values so their sticks still reach full deflection.

.. ------------------------------- Example -------------------------------------

.. toctree::

   switch_pro_example
   switch_pro_host_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/switch_pro.inc
.. include-build-file:: inc/switch_pro_host.inc
