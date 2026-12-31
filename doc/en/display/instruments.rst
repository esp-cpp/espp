Instruments APIs
****************

Instruments
-----------

Draw a radar sweep, compass, artificial horizon, signal trace, spectrum or heat map
on a :doc:`render2d` raster. Choose colors with the theme from :doc:`widgets`.
Each call draws the current readings. The application supplies samples and time.

The radar sweeps clockwise from the right and takes contacts in absolute pixels.
Compass heading increases clockwise from north. Angles are in radians.
The scope and spectrum take normalized samples. The heat map takes row-major
cell colors.

.. toctree::

   instruments_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/instruments.inc

.. doxygenstruct:: espp::instruments::Radar
   :members:

.. doxygenvariable:: espp::instruments::tau

Functions
^^^^^^^^^

.. doxygenfunction:: espp::instruments::vector

.. doxygenfunction:: espp::instruments::target

.. doxygenfunction:: espp::instruments::compass

.. doxygenfunction:: espp::instruments::horizon

.. doxygenfunction:: espp::instruments::scope

.. doxygenfunction:: espp::instruments::spectrum

.. doxygenfunction:: espp::instruments::heatmap
