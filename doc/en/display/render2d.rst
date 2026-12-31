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
* `Image`, `TileMap` and `Font` are what is drawn. They can stay in flash. An `Image` with a
  `Palette` takes a half or a quarter of the memory, and each of its colors can be more or
  less transparent.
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

In C++, ``render2d_raster.hpp`` supplies a Raster that sends individual pixels to a
callback. Clip to a strip or part of a panel and keep positions in absolute pixels.
These writes bypass the renderer's scene tracking. Compare the completed pixels
with :doc:`dirty_regions` when combining the two drawing paths. See :doc:`widgets`
and :doc:`instruments` for examples.

.. toctree::

   render2d_example
   render2d_pinball_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/render2d.inc
.. include-build-file:: inc/render2d_types.inc
.. include-build-file:: inc/render2d_font.inc

.. include-build-file:: inc/render2d_raster.inc

.. doxygenstruct:: espp::render2d::PixelPoint
   :members:

.. doxygenstruct:: espp::render2d::Rect
   :members:

.. doxygenstruct:: espp::render2d::Radii
   :members:
