idf_component_register(
  INCLUDE_DIRS "include"
  SRC_DIRS "src"
  REQUIRES math collision
  PRIV_REQUIRES dirty_regions)
# What it does for each pixel is worth optimizing also where the rest of a program is not. (With -O3
# GCC adds jumps to the loops over the pixels.)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)
