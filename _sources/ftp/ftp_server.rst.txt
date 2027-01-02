FTP Server
**********

The `FtpServer` class implements a simple FTP server. It accepts new connections
and spawns a new `FtpClientSession` for each one. Each session is handled in its
own thread.

The `FtpClientSession` class implements the FTP protocol. It is responsible for
handling the commands and sending the responses.

Note that the FTP server does not implement any authentication mechanism. It
accepts any username and password. The connection is not encrypted, and clients
can change to directories outside of the root directory.

- Upload, download, delete and rename files, and get their size.
- List, create, change and remove directories.
- Active (`PORT`) and passive (`PASV`) data connections.
- Several clients at the same time.

There is no FTP client yet: the functions of the `FtpClient` class in
`ftp_client.hpp` are only declared, not implemented.

.. ------------------------------- Example -------------------------------------

.. toctree::

   ftp_server_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/ftp_server.inc
.. include-build-file:: inc/ftp_client_session.inc
