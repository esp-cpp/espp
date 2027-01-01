LCARS
=====

Use ``espp::lcars::Display`` to give an instrument panel its own page order, colors,
status and buttons. Choose typed IDs and actions, then pass the display a table of
pages. The table and labels must outlive it. Check ``is_valid()`` before using
``current()``. The smallest supported size is 192 × 128. The left column shows the selected
page and, when space permits, the page count. Short labels use the condensed
``kPanelFont``. For custom content, get the usable rectangle from ``layout().body``
instead of assuming that the plot is centered on the panel.

Set the display's ``Config::font`` to a :doc:`render2d` font to change the titles,
badges, status and controls without moving touch targets. For example, include
``render2d_fonts.hpp`` and set ``.font = espp::render2d::kFont16`` to use
proportional UTF-8 labels. Keep the underlying data alive through rendering.
A 16-pixel face fits every band. Taller faces fall back to the default
lettering, then the small ASCII font. For a long proportional label the frame
prefers a complete ASCII line in a smaller face to a shortened reading.
Only the first line determines the font. The page numbers always use the small font. To create a
proportional font from render2d strokes, run this from the repository root.

.. code-block:: console

   python components/render2d/python/make_font.py --height 16 --weight 1.5 --name kBridge --output bridge.hpp

Include ``bridge.hpp`` and set ``.font = kBridge``. Keep the glyph arrays
alive until the final strip is drawn. Python also accepts your own bitmap
as ``font=render2d.Font(8, 16, rows, first=" ")``. Supply 16 bytes per
character, in order from space, with the leftmost pixel in the high bit
of each byte. Use the same font separately for labels inside your content.

With a :doc:`render2d` Raster, call ``draw()`` once per strip with a fixed snapshot.
The callback receives the selected ID, a clipped canvas, the body bounds in absolute
coordinates and the theme. With a RendererCanvas, draw once after ``begin()`` and
check ``counts().left_out`` before rendering strips. To overlay controls on a camera
or :doc:`render3d` picture, call ``draw_frame()`` after composing the body.

Call ``press()`` for logical keys and ``tap()`` for touch. Supply the displayed
status to both. Only an enabled action returns a request. The application decides
how to handle it. To use physical navigation only, set ``navigation`` to false.

On a computer, link ``espp::espp`` or use the Python bindings. The Python display
copies the labels and uses strings for page IDs and actions. The frame is drawn
with the same renderer as the page content.

.. literalinclude:: ../../../python/lcars_example.py
   :language: python
   :start-at: from espp import

.. toctree::
   :maxdepth: 1

   lcars_example
   lcars_console_example
   lcars_box_example

API Reference
-------------

.. include-build-file:: inc/lcars.inc

.. cpp:var:: inline constexpr espp::render2d::Font espp::lcars::kPanelFont

   Condensed 8 × 16 ASCII lettering for instrument labels, derived from the render2d small font.

.. doxygenenum:: espp::lcars::Key

.. doxygenenum:: espp::lcars::Visibility

.. doxygenstruct:: espp::lcars::Theme
   :members:

.. doxygenstruct:: espp::lcars::Status
   :members:

.. doxygenstruct:: espp::lcars::Layout
   :members:
