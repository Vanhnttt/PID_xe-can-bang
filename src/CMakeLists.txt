idf_component_register(SRCS "main.c" "board.c" "control.c" "web.c"
    INCLUDE_DIRS "." REQUIRES driver esp_timer esp_wifi esp_event esp_netif esp_http_server nvs_flash)

# Sinh một chuỗi C từ trang web. Cả PlatformIO và idf.py dùng cùng trang này.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/panel.html")
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/panel.html" page)
string(REPLACE "\\" "\\\\" page "${page}")
string(REPLACE "\"" "\\\"" page "${page}")
string(REPLACE "\r" "" page "${page}")
string(REPLACE "\n" "\\n\"\n\"" page "${page}")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/panel.h" "static const char panel[] = \"${page}\";\n")
target_include_directories(${COMPONENT_LIB} PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
