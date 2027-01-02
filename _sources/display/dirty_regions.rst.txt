Dirty Regions APIs
******************

Dirty Regions
-------------

The `dirty_regions` component finds which parts of a picture have changed since the last
one, so that only those are sent to the display. It takes the picture in strips, whatever
draws them, and needs no copy of the one before.

* `DirtyRegions::take()` compares a strip with what was there the last time, and gives a
  few rectangles, each ready to be sent.
* `DirtyRegions::find()` does the same and leaves the pixels alone, for a picture in a
  frame buffer.
* `DirtyRegions::forget()` takes the next picture as new, or a part of it.
* `swap_bytes()` turns the two bytes of pixels round, for a display that wants the high one
  first. (`take()` can do that as well.)

:doc:`render3d <render3d>` makes pictures in such strips, and its crates example sends
them this way.

.. toctree::

   dirty_regions_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/dirty_regions.inc
.. include-build-file:: inc/swap_bytes.inc
