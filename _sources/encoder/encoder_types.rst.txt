Encoder Types
*************

Type definitions for the different kinds of encoders supported. Used as template
specialization parameters when constructing encoders, such as the `AbiEncoder`.

* `EncoderType::ROTATIONAL`: the encoder gives its count, and also revolutions,
  radians and degrees
* `EncoderType::LINEAR`: the encoder gives only its count

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/encoder_types.inc
