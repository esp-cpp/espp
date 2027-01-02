CSV APIs
********

The `csv.hpp` header provides a convenience include / wrapper around
`p-ranav/csv2 <https://github.com/p-ranav/csv2>`_, a library that reads and
writes comma-separated values (CSV), such as tables from a spreadsheet. It also
exposes `csv2`'s include folder, so including `csv.hpp` is completely equivalent
to including both `csv2/reader.hpp` and `csv2/writer.hpp`. Please see the
documentation for csv2 if you have any questions about usage beyond the examples
provided here.

* `csv2::Reader` parses CSV text in a `std::string`, and finds the rows and
  cells while you loop over them
* Template parameters set the delimiter, the quote character, whether the first
  row is a header, and whether cells are trimmed
* `csv2::Writer` writes rows to any output stream

The reader does not copy the text, so the string has to exist for as long as the
reader is used.

.. ------------------------------- Example -------------------------------------

.. toctree::

   csv_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/csv.inc
