NVS APIs
********

The `nvs` component stores values in the non-volatile storage (NVS) of the chip,
where they persist between power cycles and power loss. NVS keeps values under a
key, and keys in a namespace. Both names can have up to 15 characters.

* Values can be integers, `bool`, `float`, `std::string`, or a
  `std::vector<uint8_t>` for any other data
* Reading a value can store a default, if the key does not exist
* Keys, namespaces and the whole partition can be erased
* Errors are returned in a `std::error_code`

NVS
---

The `Nvs` class represents an NVS controller. It initializes and erases the NVS
partition, and reads or writes single values with `get_var()`, `set_var()` and
`get_or_set_var()`, where each call gives the namespace and the key. Each write
is committed at once.

NvsHandle
---------

The `NvsHandle` class manages individual NVS storage handles, allowing for
scoped control over specific NVS namespaces. It simplifies operations like
reading, writing, and committing key-value pairs within these namespaces.
Changes made with `set()` or `erase()` need a `commit()`.

Code examples for the Nvs and NvsHandle API are provided in the `nvs` example
folder.

.. ------------------------------- Example -------------------------------------

.. toctree::

   nvs_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/nvs.inc
.. include-build-file:: inc/nvs_handle_espp.inc
