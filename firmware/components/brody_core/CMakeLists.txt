# The library core/ of the repository, compiled where it is: no copy of the sources.
idf_component_register(SRC_DIRS "../../../core/src"
                       INCLUDE_DIRS "../../../core/include"
                       )
include(${CMAKE_CURRENT_LIST_DIR}/../brody_warnings.cmake)
brody_warnings(${COMPONENT_LIB})
