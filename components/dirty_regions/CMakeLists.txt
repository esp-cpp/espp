idf_component_register(
  INCLUDE_DIRS "include"
  SRC_DIRS "src")
# What it does for each pixel is worth optimizing also where the rest of a program is not.
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)
