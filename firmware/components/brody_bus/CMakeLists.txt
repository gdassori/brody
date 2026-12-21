# The library bus/ of the repository, compiled where it is: no copy of the sources.
idf_component_register(SRC_DIRS "../../../bus/src"
                       INCLUDE_DIRS "../../../bus/include"
                       )
include(${CMAKE_CURRENT_LIST_DIR}/../brody_warnings.cmake)
brody_warnings(${COMPONENT_LIB})
