Widgets APIs
************

Widgets
-------

Queue labels and numeric readouts once per picture with a :doc:`render2d` renderer.
Draw panels, indicators, meters and sparklines directly on a raster clipped to each
strip. For a text overlay, set the renderer background to ``std::nullopt`` and render
the text after the graphics. Pass the completed strip to :doc:`dirty_regions`.

Use RGB565 colors for a display buffer. For an indexed raster, pass palette indices
to the drawing functions and translate them in the pixel callback. The
:doc:`instruments` component uses the same theme.

.. toctree::

   widgets_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/widgets.inc

.. doxygenstruct:: espp::widgets::Theme
   :members:

Functions
^^^^^^^^^

.. doxygenfunction:: espp::widgets::label

.. doxygenfunction:: espp::widgets::readout

.. doxygenfunction:: espp::widgets::panel

.. doxygenfunction:: espp::widgets::pill

.. doxygenfunction:: espp::widgets::indicator

.. doxygenfunction:: espp::widgets::segments

.. doxygenfunction:: espp::widgets::ring

.. doxygenfunction:: espp::widgets::crosshair

.. doxygenfunction:: espp::widgets::sparkline
