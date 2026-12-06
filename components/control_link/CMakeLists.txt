idf_component_register(SRCS "src/protocol.cpp" "src/ota_push.cpp" "src/ControlLink.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_driver_spi esp_driver_gpio esp_partition esp_timer pami)
