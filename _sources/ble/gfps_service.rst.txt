Google Fast Pair Service (GFPS) Service
***************************************

The `GfpsService` implements the Google Fast Pair Service, allowing first-party
fast-pair experience on Android devices using the google nearby framework. This
also supports app matching / launching, as well as Google's `Find My Device`
service. Finally, GFPS supports sharing device pairing info across that
account's google devices and personalizing the name of the device.

It is designed to be used with a NimBLE host stack.

- `init()` creates the service with its characteristics on a server and
  initializes the nearby framework. It can take callbacks of the application,
  for example for a new account key.
- `start()` sets the advertisement mode of the framework.
- `uuid()` and `get_service_data()` return what has to be advertised as service
  data.
- The model id and the anti-spoofing private key of your registered device are
  set in the menuconfig.

.. ------------------------------- Example -------------------------------------

.. toctree::

   gfps_service_example

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/gfps_service.inc
.. include-build-file:: inc/gfps_characteristic_callbacks.inc
.. include-build-file:: inc/gfps.inc
