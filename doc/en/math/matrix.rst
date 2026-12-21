Matrix
******

The `Matrix` is a small fixed-size matrix (sizes are template parameters, so
nothing allocates) with the linear algebra that kinematics needs: products,
transpose, determinant, inverse, LU solves, a symmetric solve for normal
equations that also detects rank loss, and damped least squares for inverse
kinematics near a singularity. 2x2 and 3x3 matrices multiply `Vector2d` and
`Vector3d` directly.

.. ---------------------------- API Reference ----------------------------------

API Reference
-------------

.. include-build-file:: inc/matrix.inc
