# One source of the repository for each T(...) line of ../tests.def, compiled in place with its main renamed
# to brody_test_<library>_<file>, which runner.c calls.
set(test_srcs "")
set(test_defs "")
# A change of the list configures the build again: without this a build folder made with another list keeps its sources.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/../tests.def")
file(STRINGS "${CMAKE_CURRENT_LIST_DIR}/../tests.def" lines REGEX "^T\\(")
foreach(line IN LISTS lines)
    string(REGEX MATCH "^T\\(([a-z]+), *([a-z_]+), *([a-z_]+)\\)" _ "${line}")
    list(APPEND test_srcs "${CMAKE_CURRENT_LIST_DIR}/../../../${CMAKE_MATCH_1}/test/${CMAKE_MATCH_2}.c")
    list(APPEND test_defs "main=brody_test_${CMAKE_MATCH_1}_${CMAKE_MATCH_2}")
endforeach()

idf_component_register(SRCS "runner.c" ${test_srcs}
                       LDFRAGMENTS "linker.lf"
                       INCLUDE_DIRS "."
                       REQUIRES brody_body esp_psram)
include(${CMAKE_CURRENT_LIST_DIR}/../../components/brody_warnings.cmake)
brody_warnings_sdk(${COMPONENT_LIB})
brody_warnings_sources(${test_srcs})
foreach(src def IN ZIP_LISTS test_srcs test_defs)
    set_source_files_properties("${src}" PROPERTIES COMPILE_DEFINITIONS "${def}")
endforeach()
