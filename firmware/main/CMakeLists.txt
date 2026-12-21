idf_component_register(SRCS "main.c" "bus_port.c"
                       INCLUDE_DIRS "."
                       REQUIRES brody_body esp_timer esp_driver_gpio)
include(${CMAKE_CURRENT_LIST_DIR}/../components/brody_warnings.cmake)
brody_warnings_sdk(${COMPONENT_LIB})
