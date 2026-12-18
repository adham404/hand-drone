idf_component_register(SRCS "main.c" "mav.c"
                       INCLUDE_DIRS "."
                       REQUIRES common radio mavlink esp_driver_uart esp_driver_gpio esp_timer nvs_flash)
