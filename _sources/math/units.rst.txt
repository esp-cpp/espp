Units
*****

Literals for writing a value in the unit it is known in, metric or English
(`310_mm`, `12.2_in`, `95_deg`, `450_lbf`, `3000_rpm`, `20_MHz`), which become the
plain number in SI units that espp takes. They know what they measure, so a length
and an angle do not add up, and a force times a length is a torque.

A field or a function that is not in SI units wants a number of its unit: divide by it,
as in `5.8_GHz / 1_MHz`. Its name (`frequency_mhz`, `voltage_mv`) or its comment says
which that is, so look at both.

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/units.inc
