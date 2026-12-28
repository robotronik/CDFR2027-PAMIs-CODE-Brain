idf_component_register(SRCS "src/ota.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES nvs_flash esp_http_client esp_https_ota app_update
                                esp_partition esp_timer controlLink wifi)
