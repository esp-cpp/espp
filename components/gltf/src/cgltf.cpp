/* The parser itself is one header, https://github.com/jkuhlmann/cgltf (MIT license), with a fix for
   when there is no memory left: https://github.com/esp-cpp/cgltf, branch espp. */
#if defined(_MSC_VER)
#ifndef _CRT_SECURE_NO_WARNINGS
#define _CRT_SECURE_NO_WARNINGS
#endif
#pragma warning(push, 0)
#endif
#define CGLTF_IMPLEMENTATION
#include "cgltf.h"
#if defined(_MSC_VER)
#pragma warning(pop)
#endif
