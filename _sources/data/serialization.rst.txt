Serialization APIs
******************

.. _alpaca-section:

Alpaca
------

The serialization library is a light wrapper around the third-party `alpaca
<https://github.com/p-ranav/alpaca>`_ serialization library. It turns a `struct`
into bytes, to store or send it, and back, without a list of its members or any
code for each type.

Serialization
-------------

The `Serialization` component provides a simple wrapper with reasonable default
options around the :ref:`alpaca-section` library. The default
serialization/deserialization options are configured such that messages / types
can be distinguished from each other.

* `serialize()` writes an object into a C array, a `std::array` or a
  `std::vector`, and returns the number of bytes
* `deserialize()` returns the object, and sets a `std::error_code` if the bytes
  do not fit the type
* By default a hash of the type is put before the data, and checked when it is
  read
* Other `alpaca::options`, such as `big_endian` or `with_checksum`, can be given
  as a template parameter

The members need types with a fixed size, such as `uint8_t` or `int32_t`, not
`int` or `size_t`.

Code examples for the serialization API are provided in the `serialization`
example folder.

.. ------------------------------- Example -------------------------------------

.. toctree::

   serialization_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/serialization.inc
