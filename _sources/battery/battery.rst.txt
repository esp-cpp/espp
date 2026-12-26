Battery State of Charge
***********************

The `Battery` component estimates a rechargeable pack's state of charge (SoC)
from its voltage and, where the board measures it, its current, with no fuel
gauge IC. Feed it each reading (from an ADC, an INA226 / INA219, ...) and it
keeps the estimate.

A pack's voltage only tells its charge at rest: charging lifts it (the charge
current through the pack's resistance, plus a polarization that takes minutes
to relax), and a charger's constant-voltage stage holds it at the full voltage.
`espp::Battery` therefore combines the rest-voltage curve, corrected by I x R
with the pack's resistance learned from current steps, with counting the
charge in or out while current flows. The count is pulled slowly toward the
voltage's estimate, less at high current, and bounded by it. A charge ends at
100 % when the charger reports it done or the current has tapered at the full
voltage.

The curves are `espp::piecewise_linear` points (cell volts -> SoC), so any cell
can be described; the chemistry presets supply typical ones:

- `espp::BatteryLipo` (`battery_lipo.hpp`): lithium polymer (pouch) cells.
- `espp::BatteryLion` (`battery_lion.hpp`): lithium-ion (cylindrical NMC:
  18650, 21700, camera packs such as the NP-F series).

.. ------------------------------- Example -------------------------------------

.. toctree::

   battery_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/battery.inc
.. include-build-file:: inc/battery_lipo.inc
.. include-build-file:: inc/battery_lion.inc
