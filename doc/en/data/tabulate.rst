Tabulate APIs
*************

The `tabulate` component provides a nice and easy way to perform pretty-printing
of tabular data to the console or file.

The `tabulate.hpp` header provides a convenience include / wrapper around
`p-ranav/tabulate <https://github.com/p-ranav/tabulate>`_. It also exposes
`tabulate`'s include folder, so including `tabulate.hpp` is equivalent to
including `tabulate/table.hpp`. Please see the documentation for tabulate if you
have any questions about usage beyond the examples provided here.

* `tabulate::Table` is filled with `add_row()`, and printed to a stream or
  turned into text with `str()`
* `format()` of a table, a row, a column or a cell sets colors, font styles,
  alignment, width, padding, borders and corners
* Long text is wrapped at the width of its column, and a cell can be another
  table
* `tabulate/markdown_exporter.hpp` has an exporter that turns a table into
  Markdown

.. ------------------------------- Example -------------------------------------

.. toctree::

   tabulate_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/tabulate.inc
