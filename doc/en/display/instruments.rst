Widgets and instruments
***********************

The C++ components use :doc:`render2d`. Raster draws into an application-provided
pixel callback. Use absolute coordinates and clip to the visible strip. Choose
native RGB565 values or palette indices to match the callback.

Widgets
-------

Labels and numeric readouts use the renderer's text queue. Panels, indicators,
progress rings, segmented bars and sparklines draw immediately. For a text overlay,
set the renderer background to std::nullopt, queue text once per frame, then
render each strip after its graphics and before :doc:`dirty_regions`.

Instruments
-----------

Radar and compass angles are in radians. Radar sweeps clockwise from the right
and takes contacts in absolute screen coordinates. Compass heading increases
clockwise from north. The highlighted ray shows north relative to the sensor.
Scope and spectrum take normalized samples. Heatmap takes row-major cell colors.

.. image:: ../../../components/instruments/example/dashboard.gif
   :alt: Radar, signal trace, spectrum and depth instruments

API Reference
-------------

.. include-build-file:: inc/widgets.inc
.. include-build-file:: inc/instruments.inc
