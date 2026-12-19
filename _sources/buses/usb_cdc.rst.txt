USB Device Component
====================

Overview
--------

``espp::UsbDevice`` is an idiomatic wrapper around ESP-IDF's ``esp_tinyusb``
managed component that assembles a **native USB device** from a *set of
selectable functions* on the ESP32-S3 / -S2 / -P4 USB-OTG peripheral, with a
**configurable VID/PID** and manufacturer / product / serial strings.

Today it can enable, in any combination (subject to the endpoint budget):

- A **CDC-ACM** function (virtual serial port).
- A **vendor-specific** function (``bInterfaceClass`` 0xFF, one bulk IN + one bulk
  OUT) that carries a raw byte stream and optionally advertises **WebUSB** + **MS
  OS 2.0** descriptors so a browser can talk to it driverlessly (and Windows binds
  WinUSB with no driver).
- A **HID** function (one interrupt IN, optionally one interrupt OUT) carrying an
  application-supplied report descriptor (for example a gamepad built with the
  espp ``hid-rp`` component), with input reports sent via ``write_hid_report()``.
- An **X-Input** function that presents the device as a wired **Xbox 360
  controller** (a custom TinyUSB application class driver built into this
  component — no ``CFG_TUD_*`` count needed). Gamepad state is sent with
  ``update_xinput_state()`` (see ``xinput.hpp``) and rumble/LED reports arrive via an
  ``on_rumble`` callback. Because the host's XUSB driver only binds a recognized
  Xbox 360 VID/PID and the built-in vendor class also claims interface class 0xFF,
  **use X-Input as the only enabled function** (Microsoft's IDs, for emulation /
  testing of your own device only).
- An **MSC** (mass storage) function exposing an SD card and/or a FAT partition in
  flash as USB drives, shared with the application through an ownership hand-over.

Interface numbers, endpoint addresses and string indices are allocated
*sequentially* as functions are enabled, and the result is checked against the
USB-OTG endpoint budget (an error is reported via ``std::error_code`` if it is
exceeded).

Because it uses the native USB-OTG peripheral rather than the built-in
USB-Serial-JTAG that carries the ESP console, a device can advertise its own USB
identifiers (for example ODrive-like ones) on a link that is fully separate from
the logging console.

``espp::UsbCdc`` is retained as a thin **CDC-only preset** over
``espp::UsbDevice`` for back-compatibility.

Features
--------

- Composable: enable a CDC function and/or a vendor/WebUSB function and/or a HID
  function (composite)
- Vendor-specific interface (class 0xFF) with a bulk IN + bulk OUT raw byte stream
- HID interface with an application-supplied report descriptor (built with
  ``hid-rp`` in the example) and ``write_hid_report()``
- X-Input interface (wired Xbox 360 controller) via a custom application class
  driver, with ``update_xinput_state()`` and an ``on_rumble`` callback
- Mass storage (MSC): an SD card and/or a wear-levelled FAT flash partition as USB
  drives, handed between the application (VFS file access) and the host
- Console over CDC: optionally route the ESP console (stdout) to the CDC interface
  (``CdcFunction::route_console`` or ``route_console_to_cdc()``) so one native USB
  cable carries the logs alongside a vendor / HID / XInput interface; non-blocking,
  and teed to the primary UART console by default
- WebUSB: BOS descriptor + WebUSB URL descriptor + MS OS 2.0 descriptor for
  driverless browser access, with a configurable landing-page URL
- Sequential interface / endpoint / string allocation with an endpoint-budget check
- Configurable VID, PID, and manufacturer / product / serial / interface strings,
  plus the descriptor details some hosts check: ``bcd_device`` (device release),
  ``max_power_ma`` (bMaxPower, clamped to 500 mA and rounded up to the next 2 mA
  unit) and ``remote_wakeup``
- No exceptions; ``initialize()`` reports failures via ``std::error_code``
- Safely marshals the TinyUSB RX callbacks (TinyUSB task context) into per-function
  user callbacks

Basic Usage
-----------

Composite CDC + vendor/WebUSB device, both interfaces carrying the same raw byte
stream:

.. code-block:: cpp

  espp::UsbDevice::Config cfg;
  cfg.vid = 0x1209; // pid.codes VID (ODrive uses this)
  cfg.pid = 0x0d32; // ODrive-like PID
  // optional descriptor details (defaults: 0x0100, 100 mA, remote wakeup on);
  // e.g. a Nintendo Switch expects a Pro Controller to report 0x0210 and 500 mA
  cfg.bcd_device = 0x0100;
  cfg.max_power_ma = 100;   // clamped to 500, rounded up to a 2 mA unit
  cfg.remote_wakeup = true;

  espp::UsbDevice::CdcFunction cdc;
  cdc.on_receive = [&](std::span<const uint8_t> data) { /* handle serial rx */ };
  cfg.cdc = cdc;

  espp::UsbDevice::VendorFunction vendor;
  vendor.webusb = true; // advertise WebUSB / MS OS 2.0 descriptors
  // landing_page_url defaults to the espp docs-hosted ODrive WebUSB console
  vendor.on_receive = [&](std::span<const uint8_t> data) { /* handle vendor rx */ };
  cfg.vendor = vendor;

  espp::UsbDevice usb(cfg);
  std::error_code ec;
  if (!usb.initialize(ec)) { /* handle ec (e.g. endpoint budget exceeded) */ }

  uint8_t hello[] = {'h', 'i', '\n'};
  usb.write_cdc(hello);
  usb.write_vendor(hello);

CDC-only preset (unchanged API):

.. code-block:: cpp

  espp::UsbCdc::Config cfg;
  cfg.vid = 0x1209;
  cfg.pid = 0x0d32;
  cfg.on_receive = [](std::span<const uint8_t> data) { /* handle rx */ };
  espp::UsbCdc usb(cfg);
  std::error_code ec;
  if (!usb.initialize(ec)) { /* handle ec */ }

Enabling the vendor / WebUSB class
----------------------------------

The vendor class is gated in ``esp_tinyusb`` behind a Kconfig option. To use the
vendor function you must set, in your project's ``sdkconfig.defaults`` (in
addition to the CDC options if you also enable CDC)::

  CONFIG_TINYUSB_CDC_ENABLED=y
  CONFIG_TINYUSB_CDC_COUNT=1
  CONFIG_TINYUSB_VENDOR_COUNT=1   # THE key enablement: compiles in the vendor class

Setting ``CONFIG_TINYUSB_VENDOR_COUNT`` greater than 0 makes ``esp_tinyusb``
define ``CFG_TUD_VENDOR`` and compile the TinyUSB vendor class driver. If the
vendor function is requested but ``CFG_TUD_VENDOR == 0``, ``initialize()`` fails
with ``std::errc::function_not_supported``. No custom ``tusb_config`` is required;
the BOS descriptor and the WebUSB / MS-OS-2.0 vendor control requests are provided
by ``espp::UsbDevice`` via the standard TinyUSB weak-callback overrides.

Enabling the HID class
----------------------

Like the vendor class, the HID class is gated in ``esp_tinyusb`` behind a Kconfig
option. To use the HID function you must set, in your project's
``sdkconfig.defaults``::

  CONFIG_TINYUSB_HID_COUNT=1   # compiles in the TinyUSB HID class driver (CFG_TUD_HID)

``espp::UsbDevice`` provides the required TinyUSB HID weak-callback overrides:
``tud_hid_descriptor_report_cb`` returns the stored report descriptor and
``tud_hid_get_report_cb`` returns 0. Supply the report-descriptor bytes yourself
(the example builds them with the espp ``hid-rp`` component), assign them to
``HidFunction::report_descriptor``, and send input reports with
``write_hid_report(report_id, report)``.

To **receive** host→device OUTPUT / SET_REPORT reports (for request/response HID
protocols such as the Nintendo Switch Pro controller handshake), set
``HidFunction::on_receive`` (or ``set_hid_receive_callback()``) and set
``HidFunction::has_out_endpoint`` for interrupt-OUT reports. The callback is
invoked from the TinyUSB task with the report id as byte 0 of its span; reply by
sending an INPUT report with ``write_hid_report()``. If the HID function is
requested but ``CFG_TUD_HID == 0``, ``initialize()`` fails with
``std::errc::function_not_supported``.

Enabling X-Input (Xbox 360)
---------------------------

X-Input needs **no** ``CFG_TUD_*`` count — it is served by a custom TinyUSB
application class driver built into this component (registered via the weak
``usbd_app_driver_get_cb``, forced into the link with ``-u``). An X-Input-only
project therefore enables no built-in USB class; the ``xinput_example`` disables
them all (``CONFIG_TINYUSB_CDC_ENABLED=n``). Keep ``CFG_TUD_VENDOR`` at 0 so the
built-in bulk vendor driver does not claim the X-Input 0xFF interface, and use
X-Input as the **only** enabled function (it then advertises the Xbox 360 identity
+ ``0xFF/0xFF/0xFF`` device class so the host's XUSB driver binds it). Send gamepad
state with ``update_xinput_state()`` and receive rumble/LED via ``on_rumble``. The
interface uses one interrupt-IN (0x81) + one interrupt-OUT endpoint with separate
endpoint numbers, and the report DMA buffers are word-aligned as the ESP32-S3 DWC2
requires.

Enabling mass storage (MSC)
---------------------------

The MSC function exposes up to **two media** as USB drives: an SD card and/or a
FAT data partition in flash (accessed through wear levelling). It is built on
esp_tinyusb's MSC storage backend, which provides the SCSI handling, so it needs
``CONFIG_TINYUSB_MSC_ENABLED=y``; flash media additionally need
``CONFIG_TINYUSB_MSC_BUFSIZE >= CONFIG_WL_SECTOR_SIZE``. Prefer 4096-byte
wear-levelling sectors with a 4096-byte MSC buffer (the ``msc_example`` does): NOR
flash erases in 4 KiB blocks and esp_tinyusb erases before writing, so a host write
is then one erase and one write. 512-byte sectors need a read-modify-erase of the
block per sector (4 erases in Safety mode; Performance mode loses the whole block
on a reset mid-erase), making small host edits take seconds. 4 KiB sectors cost
4 KiB of RAM per volume / open file and at least 4 KiB of space per file, and the
host sees 4 KiB logical sectors. SD cards avoid the trade-off entirely: the card's
controller manages erase blocks, so sectors are written directly with no ESP-side
wear levelling.

A medium belongs to one side at a time, so the firmware and a PC never write the
same FAT volume at once. While the **application** owns it, the volume is mounted
at the medium's ``base_path`` and ordinary file APIs work (``fopen``,
``std::fstream``, ``std::filesystem``); a connected host sees "no medium". While the
**host** owns it, ``base_path`` is unmounted and the PC sees the volume. With
``MscFunction::auto_handover`` (the default) the host takes the media when it
mounts the device and the application gets them back when the host ejects the
drive or the device is detached (for all media at once: esp_tinyusb ignores
which drive was ejected). Set ``Config::connect_on_initialize = false`` and call
``connect()`` to finish application I/O before any host can take a medium; turn it off to decide with ``set_msc_owner()``. Taking a
medium from an attached host is refused (``device_or_resource_busy``), since host
writes already queued could land under the application's volume; eject the drive
on the host first. ``msc_owner()``, ``msc_capacity()`` and
``MscFunction::on_event`` report the state (the event callback runs in the
TinyUSB task for host-driven hand-overs).

.. code-block:: cpp

  espp::UsbDevice::MscMedium card;
  card.type = espp::UsbDevice::MscMedium::Type::SdCard;
  card.sd_card = sd_card;     // an initialized sdmmc_card_t* (SDMMC or SDSPI host)
  card.base_path = "/sdcard"; // do not also mount the card with esp_vfs_fat_*_mount()

  espp::UsbDevice::MscMedium flash;
  flash.type = espp::UsbDevice::MscMedium::Type::FlashPartition;
  flash.partition_label = "storage"; // a `data, fat` partition
  flash.base_path = "/data";
  flash.volume_label = "MY DATA";   // drive name on the host; needs CONFIG_FATFS_USE_LABEL=y

  espp::UsbDevice::MscFunction msc;
  msc.media = {card, flash}; // LUN 0 and LUN 1
  cfg.msc = msc;

Limits, all from esp_tinyusb's backend: at most one SD card and one flash
partition; SD card media need a target with an SDMMC host peripheral (ESP32-S3 /
-P4), even for an SPI-wired card; the SCSI inquiry strings are fixed. Formatting
(``format_if_unformatted`` / ``format_msc_medium()``) runs on FatFs drive 0 rather
than the medium's own drive, so only use it when no other FAT volume is mounted. A
host can only read FAT, so LittleFS or SPIFFS partitions cannot be exposed as a
drive. Destroying the ``UsbDevice`` releases the media: an application-owned
medium's ``base_path`` is unmounted (an SD card stays initialized, but must be
mounted again if the application still needs it).

Routing the console over CDC
----------------------------

When the native USB port is given to TinyUSB for a vendor / HID / XInput interface,
the ESP console can no longer live on USB-Serial-JTAG (on the ESP32-S3 it shares
the USB-OTG PHY, so it contends and reboot-loops the device). Add a CDC function
and route the console to it, and one native USB cable carries both the logs and the
other interface:

.. code-block:: cpp

   espp::UsbDevice::CdcFunction cdc;
   cdc.route_console = true;   // redirect stdout -> CDC at the end of initialize()
   // cdc.tee_console = true;  // (default) also keep the primary UART console
   usb_cfg.cdc = cdc;
   usb_cfg.vendor = my_vendor; // CDC is just the log channel
   espp::UsbDevice usb(usb_cfg);
   usb.initialize(ec);         // console now on CDC (teed to UART)

Or call ``usb.route_console_to_cdc()`` yourself after a successful ``initialize()``.
``printf`` / ``ESP_LOG`` / ``espp::Logger`` all write to ``stdout``, which is
``freopen``ed onto a tiny write-only VFS device; its writes forward to
``write_cdc()`` only when the whole chunk fits the TX FIFO (never blocking on an
absent reader, and not gated on DTR) and, with ``tee_console`` (default), are also
written to the primary UART console so ``idf.py monitor`` keeps working. Recommended
console config: UART0 primary (``CONFIG_ESP_CONSOLE_UART_DEFAULT``) with
USB-Serial-JTAG as the secondary console for early-boot logs. The ``ota`` example
uses this.

Endpoint budget
---------------

``initialize()`` checks the endpoints against the USB-OTG core behind the port
the device will use (``Config::port``, or esp_tinyusb's default for the target),
with the limits TinyUSB's DWC2 driver enforces:

.. list-table::
   :header-rows: 1

   * - Core
     - Where
     - Data IN endpoints
     - Endpoint numbers
   * - Full-speed
     - ESP32-S2, ESP32-S3, ESP32-P4 port 0
     - 4 (5 IN, EP0 IN included)
     - 1 to 6
   * - High-speed
     - ESP32-P4 port 1 (its default)
     - 7 (8 IN, EP0 IN included)
     - 1 to 15

TinyUSB also gives IN endpoint *n* the core's TX FIFO *n*, so a data IN endpoint
must be *numbered* within the data IN count as well (1 to 4 on the full-speed
core). Past the count, an IN endpoint fails to open when the host configures the
device, which then stays unconfigured (`hathach/tinyusb#4450
<https://github.com/hathach/tinyusb/issues/4450>`_); past the FIFOs, it opens
but never transmits (`hathach/tinyusb#4007
<https://github.com/hathach/tinyusb/issues/4007>`_). ``initialize()`` numbers
the IN endpoints contiguously from 1, with X-Input's separate OUT number after
them, so a combination within the count also fits the numbering. The FIFO RAM is
not a limit for any combination of these functions. Each function consumes:

.. list-table::
   :header-rows: 1

   * - Function
     - IN endpoints
     - OUT endpoints
   * - CDC-ACM
     - 2 (1 interrupt-IN notification + 1 bulk-IN)
     - 1 (bulk-OUT)
   * - Vendor / WebUSB
     - 1 (bulk-IN)
     - 1 (bulk-OUT)
   * - HID
     - 1 (interrupt-IN)
     - 0 or 1 (optional interrupt-OUT)
   * - X-Input (Xbox 360)
     - 1 (interrupt-IN)
     - 1 (interrupt-OUT)
   * - MSC
     - 1 (bulk-IN)
     - 1 (bulk-OUT)

On the full-speed core this is why the device is **selectable** ("not all at
once"). Combinations that fit there:

- CDC + Vendor: 3 IN / 2 OUT (used by the example)
- CDC + Vendor + HID: 4 IN / 2-3 OUT, the limit
- CDC + Vendor + MSC: 4 IN / 3 OUT, the limit
- CDC + Vendor + X-Input: 4 IN / 3 OUT, the limit
- Vendor + HID + X-Input + MSC: 4 IN / 3-4 OUT

CDC + Vendor + HID + MSC needs 5 data IN endpoints: it does not fit the
full-speed core, and ``espp::UsbDevice`` returns ``std::errc::value_too_large``
for it there, logging which limit was exceeded. Every combination fits the
high-speed core. To offer files next to CDC + Vendor + HID on the full-speed
core, carry them over the vendor interface (a file-transfer protocol on the
vendor / WebUSB link) instead of MSC.

Notes
-----

- USB-OTG is only available on the ESP32-S2, ESP32-S3 and ESP32-P4 targets.
- Only one ``espp::UsbDevice`` / ``espp::UsbCdc`` instance may exist at a time
  (the TinyUSB stack and the BOS / vendor control callbacks are global).
- The receive callbacks run in the TinyUSB device task; keep them short and
  non-blocking. It is safe to call the matching ``write_*()`` from within them.
- That task's stack size, priority and core come from ``Config::task_config``
  (an ``espp::Task::BaseConfig``), by default esp_tinyusb's: 4 KB, priority 5,
  core 1 on dual-core targets. Raise the priority when other tasks on its core
  can stay busy for long: a host resets or drops a device whose requests go
  unanswered (a mass storage host polls the medium). esp_tinyusb creates the
  task itself, so its name is always ``TinyUSB``, ``core_id`` -1 means its
  default core, and ``stack_alloc_caps`` must be 0.
- The TinyUSB device lifecycle callbacks (``tud_mount_cb`` / ``tud_umount_cb`` /
  ``tud_suspend_cb`` / ``tud_resume_cb``) are owned by ``esp_tinyusb``. Register
  mount / unmount handlers via ``set_mount_callback()`` / ``set_unmount_callback()``
  rather than defining those callbacks yourself (which would be a duplicate
  symbol). On unmount the component clears the vendor + CDC TX FIFOs — so a
  departed host's queued backlog is not delivered to the next host that mounts —
  before invoking your callback; both handlers run in the TinyUSB device task.
- The WebUSB landing-page URL is configured *without* a scheme; the scheme is
  encoded separately via ``VendorFunction::url_scheme`` (0 = http, 1 = https).

.. ------------------------------- Example -------------------------------------

.. toctree::

   usb_cdc_example.md
   xinput_example.md
   msc_example.md

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/usb_device.inc
.. include-build-file:: inc/usb_cdc.inc
.. include-build-file:: inc/xinput.inc
