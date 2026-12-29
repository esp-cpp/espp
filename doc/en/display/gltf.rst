glTF APIs
*********

glTF
----

The `gltf` component reads 3D models from glTF 2.0 files (.glb and .gltf), which most
programs for 3D models write, and makes of them what the :doc:`render3d <render3d>`
component draws.

* `Model`: `load()` a file that is in memory or in flash, or `load_file()` one from a file
  system, and `draw()` it. Its `Part` are the pieces that look the same all over.
* Textures are made as small as you like, and to be of a power of two pixels each way. PNG
  pictures are read by the :doc:`png <png>` component, and others by a function of yours.
  They can have a palette each, which takes a half or a quarter of the memory.
* It keeps the places that the file gives things, so a model of many pieces comes out as one.

From Python (the `espp` package) this is `espp.gltf`. `python/render_model.py` draws a model
into a file with the code that runs on a microcontroller, and tells what it takes. The **Scene Lab**
web app (`scene_lab.html`, see :doc:`web_apps <../web_apps>`) does the same in the browser.

.. toctree::

   gltf_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/gltf.inc
