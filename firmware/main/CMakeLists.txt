set(srcs "main.c" "bus_port.c" "server.c")
if(CONFIG_BRODY_NET_OPENETH)
    list(APPEND srcs "net_eth.c")
else()
    list(APPEND srcs "net_wifi.c")
endif()
idf_component_register(SRCS ${srcs}
                       INCLUDE_DIRS "."
                       REQUIRES brody_body esp_timer esp_driver_gpio esp_netif esp_eth esp_event lwip esp_http_server)
include(${CMAKE_CURRENT_LIST_DIR}/../components/brody_warnings.cmake)
brody_warnings_sdk(${COMPONENT_LIB})
