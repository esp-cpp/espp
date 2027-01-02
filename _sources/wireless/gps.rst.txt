GPS / GNSS
**********

The `Gps` component provides a driver for UART-attached GNSS receivers which
output standard NMEA-0183 sentences (e.g. the ATGM336H on the M5Stack
Cardputer LoRa+GPS Cap, or the u-blox MIA-M10Q on the LilyGo T-Deck Plus). It
reads and parses the NMEA stream in a background task and provides the latest
fix (position, altitude, speed, course, satellites, UTC time) thread-safely or
via callback.

The `NmeaParser` class provides the underlying platform-independent NMEA parsing
and can be used on its own. It knows the RMC and GGA sentences and checks their
checksums.

- `Gps::fix()` returns the latest fix, `Gps::has_fix()` tells if it is valid.
- The `on_fix` callback gets the fix once per update of the receiver, the
  `on_sentence` callback gets each valid sentence.
- `Gps::write()` sends raw configuration commands to the receiver.
- `GpsFix::unix_timestamp()` and `GpsFix::speed_mps()` convert the time and the
  speed.

.. toctree::

   gps_example

API Reference
-------------

.. include-build-file:: inc/gps.inc
.. include-build-file:: inc/nmea_parser.inc
.. include-build-file:: inc/gps_fix.inc
