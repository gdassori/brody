# The library body/ of the repository, compiled where it is: no copy of the sources.
idf_component_register(SRC_DIRS "../../../body/src"
                       INCLUDE_DIRS "../../../body/include"
                       REQUIRES brody_core brody_bus)
include(${CMAKE_CURRENT_LIST_DIR}/../brody_warnings.cmake)
brody_warnings(${COMPONENT_LIB})
