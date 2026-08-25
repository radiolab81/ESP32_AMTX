idf_component_register(SRCS "ESP32_AMTX.c"
                       PRIV_REQUIRES spi_flash nvs_flash esp_driver_gpio esp_wifi esp_timer
                       INCLUDE_DIRS "")
