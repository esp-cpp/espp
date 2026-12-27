// The renderer once more, under another name and without what is written in assembly. It is
// optimized like the component, as GCC joins a product and a sum only then, which is more exact.
#pragma GCC optimize("O2")
#define ESPP_RENDER3D_XTENSA 0
#define render3d render3d_in_cpp
#include "../src/render3d.cpp"

#include "scenes.hpp"

Drawn draw_in_cpp(uint32_t scene) { return draw_scene(scene); }
