Render2D APIs
*************

Render2D
--------

The `render2d` component draws 2D scenes for games and moving pictures, on any display:
images that turn and grow, tile maps, shapes with smooth edges, and text. It needs no
frame buffer and no external memory. The picture is made in strips of a few lines that
fit into a microcontroller's internal memory.

* `Renderer`: `begin()` a picture with a `Camera`, `draw()` the things in it, and
  `render()` one strip after another. Two tasks, one on each core, can share the strips.
* `Renderer::has_changed()` tells whether anything in a strip is not as it was, so that
  it needs neither be drawn nor sent. In a strip that has changed
  :doc:`dirty_regions <dirty_regions>` finds the part to send.
* `Renderer::clip()` leaves out what is not in a part of the picture.
* `Arc` is a ring or a part of one, and `Paint::outline` draws only a line along the edge of a
  shape. `draw_polyline()` draws lines through many points as one thing.
* `Image`, `TileMap` and `Font` are what is drawn. They can stay in flash. An `Image` with a
  `Palette` takes a half or a quarter of the memory, and each of its colors can be more or
  less transparent.
* ``render2d_fonts.hpp`` has larger fonts with smooth edges, and ``python/make_font.py`` makes
  one of any size, with smooth or with hard edges. The small font needs neither.
* `Frame` is where a thing is. It is the one that :doc:`collision <../math/collision>`
  uses, and its shapes are drawn as they are, so what is seen is what collides.

It can also draw over a picture of :doc:`render3d <render3d>`, for a score or buttons.

The **Scene Lab** web app (`scene_lab.html`, see :doc:`web_apps <../web_apps>`) draws with it in
the browser: play on the table of the pinball example, or put a scene together and take the C++ for
it along. It also makes images with a `Palette` out of pictures, as a header file.

From Python (the `espp` package) all of this is in `espp.render2d`, and `picture()` gives
all of the picture at once.

Drawing directly into a strip
-----------------------------

In C++, ``render2d_raster.hpp`` supplies a Raster that writes horizontal runs of pixels
to a callback. Clip it to the current strip and draw text and shapes in call order.
Every callback receives the absolute column, row, run length and color. Compare
the finished strip with :doc:`dirty_regions` because direct writes bypass
``Renderer::has_changed()``.

The widgets and instruments in ``render2d_widgets.hpp`` and ``render2d_instruments.hpp``
take a Canvas. Labels use bitmap fonts and can be aligned relative to an anchor.
Use the same theme for a meter, its value and the grid of an instrument.

Widgets with smooth edges
-------------------------

``render2d_canvas.hpp`` has a RendererCanvas, which is a Canvas that draws with a Renderer.
Draw the same widgets and instruments with it once for a picture, between ``begin()`` and
``render()``. Their edges are smooth then, they lie over and below other things in the picture, and
``has_changed()`` knows of them.

.. toctree::

   render2d_example
   render2d_pinball_example
   render2d_widgets_example
   render2d_instruments_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/render2d.inc
.. include-build-file:: inc/render2d_types.inc
.. include-build-file:: inc/render2d_font.inc

.. doxygenstruct:: espp::render2d::Image
   :members:

.. doxygenstruct:: espp::render2d::Palette
   :members:

.. doxygenstruct:: espp::render2d::Sprite
   :members:

.. doxygenstruct:: espp::render2d::TileMap
   :members:

.. doxygenstruct:: espp::render2d::Layer
   :members:

.. doxygenstruct:: espp::render2d::Arc
   :members:

.. doxygenstruct:: espp::render2d::Paint
   :members:

.. doxygenstruct:: espp::render2d::Font
   :members:

.. doxygenstruct:: espp::render2d::Glyph
   :members:

.. doxygenstruct:: espp::render2d::Camera
   :members:

.. doxygenvariable:: espp::render2d::kSmallFont

.. doxygenvariable:: espp::render2d::kFont16

.. doxygenvariable:: espp::render2d::kFont24

.. doxygenvariable:: espp::render2d::kFont32

.. doxygenvariable:: espp::render2d::kDigits48

.. doxygenfunction:: espp::render2d::frame_at

.. doxygenfunction:: espp::render2d::rgb565

.. doxygenfunction:: espp::render2d::mix

.. doxygenfunction:: espp::render2d::intersection

.. include-build-file:: inc/render2d_canvas.inc

.. include-build-file:: inc/render2d_raster.inc

.. doxygenstruct:: espp::render2d::PixelPoint
   :members:

.. doxygenstruct:: espp::render2d::Rect
   :members:

.. doxygenstruct:: espp::render2d::Radii
   :members:

.. doxygenconcept:: espp::render2d::Canvas

.. doxygenvariable:: espp::render2d::kTau

.. include-build-file:: inc/render2d_widgets.inc

.. doxygenenum:: espp::render2d::widgets::Align

.. doxygenstruct:: espp::render2d::widgets::Theme
   :members:

.. doxygenstruct:: espp::render2d::widgets::Label
   :members:

.. doxygenstruct:: espp::render2d::widgets::Panel
   :members:

.. doxygenstruct:: espp::render2d::widgets::Segments
   :members:

.. doxygenstruct:: espp::render2d::widgets::Ring
   :members:

.. doxygenfunction:: espp::render2d::widgets::pill

.. doxygenfunction:: espp::render2d::widgets::indicator

.. doxygenfunction:: espp::render2d::widgets::crosshair

.. doxygenfunction:: espp::render2d::widgets::sparkline


.. include-build-file:: inc/render2d_instruments.inc

.. doxygenstruct:: espp::render2d::instruments::Needle
   :members:

.. doxygenstruct:: espp::render2d::instruments::Radar
   :members:

.. doxygenstruct:: espp::render2d::instruments::Target
   :members:

.. doxygenstruct:: espp::render2d::instruments::Compass
   :members:

.. doxygenstruct:: espp::render2d::instruments::Horizon
   :members:

.. doxygenstruct:: espp::render2d::instruments::Heatmap
   :members:

.. doxygenfunction:: espp::render2d::instruments::scope

.. doxygenfunction:: espp::render2d::instruments::spectrum
