idf_component_register(
  INCLUDE_DIRS "include"
  PRIV_INCLUDE_DIRS "detail/cgltf"
  SRC_DIRS "src"
  REQUIRES render3d
  PRIV_REQUIRES png)
# The parser reads a little text once, so it is worth more to have it small.
set_source_files_properties(src/cgltf.cpp PROPERTIES COMPILE_OPTIONS -Os)
