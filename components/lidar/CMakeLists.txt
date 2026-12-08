idf_component_register(SRCS "src/lidar.cpp" "src/lidarTask.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_driver_gpio esp_driver_uart pami)
