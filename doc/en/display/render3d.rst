Render3D APIs
*************

Render3D
--------

The `render3d` component is a small 3D renderer: things with textures, colors and
light, on any display. It needs no frame buffer and no external memory. The picture is
made in strips of a few lines that fit into a microcontroller's internal memory, and
each can go to the display as soon as it is done.

* `Renderer`: `begin()` a picture with a `Camera` and a `Light`, `draw()` the things in
  it, and `render()` one strip after another. Two tasks, one on each core, can share
  the strips.
* `Renderer::has_changed()` tells whether anything in a strip is not as it was, so that
  it needs neither be made nor sent. In a strip that has changed
  :doc:`dirty_regions <dirty_regions>` finds the part to send.
* `Mesh`, `Vertex`, `Material` and `Texture` are what a thing is: triangles, which can
  stay in flash, with a texture, one color, or a color for each vertex.
  A `Texture` with a `Palette` takes a half or a quarter of the memory.
* `Light` comes from far away and from all round, and any number of `Lamp` shine at a place,
  each with a color.
* `Blend`: whether a thing can be seen through, as glass or smoke, or is added to what is
  behind it, as fire or a glow.
* `Sprite`: a picture that faces the camera, for sparks, smoke or trees: any number of them with
  `draw_sprites()`.
* `Shadow`: what `draw_shadow()` puts on a floor or a wall.
* `Fog`: things fade into it the further away they are.
* `Shape`: a box, a ball, a bar with round ends or a floor, and what a shape of the
  :doc:`collision <../math/collision>` component looks like.
* `Frame` is where a thing is. It is the one that `collision` uses, so what is drawn at
  one collides there as well.

The **Scene Lab** web app (`scene_lab.html`, see :doc:`web_apps <../web_apps>`) draws with it in
the browser: a model as a display shows it, and a room with things that fall and touch, by day,
in the dark or in fog.

From Python (the `espp` package) all of this is in `espp.render3d`, and `picture()` gives
all of the picture at once.

.. toctree::

   render3d_example
   render3d_crates_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/render3d.inc
.. include-build-file:: inc/render3d_shapes.inc
.. include-build-file:: inc/render3d_types.inc

.. doxygenstruct:: espp::render3d::Mesh
   :members:

.. doxygenstruct:: espp::render3d::Vertex
   :members:

.. doxygenstruct:: espp::render3d::Material
   :members:

.. doxygenstruct:: espp::render3d::Texture
   :members:

.. doxygenstruct:: espp::render3d::Palette
   :members:

.. doxygenstruct:: espp::render3d::Light
   :members:

.. doxygenstruct:: espp::render3d::Lamp
   :members:

.. doxygenstruct:: espp::render3d::Fog
   :members:

.. doxygenstruct:: espp::render3d::Sprite
   :members:

.. doxygenstruct:: espp::render3d::Shadow
   :members:

.. doxygenstruct:: espp::render3d::Camera
   :members:

.. doxygenstruct:: espp::render3d::Shape
   :members:

.. doxygenenum:: espp::render3d::Blend

.. doxygenfunction:: espp::render3d::make_box

.. doxygenfunction:: espp::render3d::make_ball

.. doxygenfunction:: espp::render3d::make_capsule

.. doxygenfunction:: espp::render3d::make_floor

.. doxygenfunction:: espp::render3d::make_shape(const collision::Box3<float>&, float)

.. doxygenfunction:: espp::render3d::make_shape(const collision::Ball3<float>&, int)

.. doxygenfunction:: espp::render3d::make_shape(const collision::Capsule3<float>&, int)

.. doxygenfunction:: espp::render3d::rgb565
