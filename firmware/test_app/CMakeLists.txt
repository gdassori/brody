# The tests of core/, bus/ and body/ on the chip (task 5.1): the same files as on the PC, built here. See ../README.md.
cmake_minimum_required(VERSION 3.16)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../components")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Only the components that main (and the brody components) require are built: no Wi-Fi, no radio calibration at start
# (part b of task 5.1 adds what it needs through REQUIRES).
idf_build_set_property(MINIMAL_BUILD ON)
project(brody_tests)
