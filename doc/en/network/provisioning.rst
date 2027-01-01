Provisioning
************

The `Provisioning` component provides WiFi provisioning via a web interface
hosted on a temporary access point. Users can scan for networks, select or
manually enter credentials, test the connection, and save multiple network
configurations for easy switching.

- `start()` creates the access point and the web server, `stop()` removes them.
  With `auto_shutdown_ap`, this happens by itself when the user has finished the
  setup.
- Credentials are saved to NVS only after a successful connection.
- The `on_provisioned` callback gets the SSID and the password.
- `is_provisioned()` and `is_completed()` tell how far the user has got.
- `get_ap_ssid()` and `get_ip_address()` are what the user needs to connect.

.. ------------------------------- Example -------------------------------------

.. toctree::

   provisioning_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/provisioning.inc
