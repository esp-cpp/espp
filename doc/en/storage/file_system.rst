File System APIs
****************

The `FileSystem` class provides a simple interface for interacting with the
filesystem. It provides a singleton class which manages the filesystem and also
includes the relevant POSIX, newlib, and C++ standard library headers providing
access to the filesystem. It is a wrapper around the `LittleFS` library and can
be configured using menuconfig to use a custom partition label.

It also provides some utility functions for interacting with the filesystem and
performing operations such as getting the total, used, and free space on the
filesystem, and listing files in a directory.

* `FileSystem::get()` mounts the partition when it is called for the first time,
  and formats it if it cannot be mounted
* `get_mount_point()` and `get_root_path()` return where the files are
* `get_total_space()`, `get_used_space()` and `get_free_space()`, and
  `human_readable()` to print a size
* `get_files_in_path()` returns the files in a directory, `list_directory()` a
  listing as text, both also with subdirectories
* `remove()` removes a file or a directory with everything in it,
  `remove_contents()` only what is in a directory
* `set_mount_as_read_only()` and `set_grow_on_mount()` have to be called before
  the first `get()`

.. ------------------------------- Example -------------------------------------

.. toctree::

   file_system_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/file_system.inc
