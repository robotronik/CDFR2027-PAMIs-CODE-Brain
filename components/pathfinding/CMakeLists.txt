idf_component_register(SRCS "src/path.cpp" "src/pathfinding.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES pami)
# The project builds with -Og: A* is 1.5x faster with -O2
set_source_files_properties(src/path.cpp PROPERTIES COMPILE_OPTIONS "-O2")
