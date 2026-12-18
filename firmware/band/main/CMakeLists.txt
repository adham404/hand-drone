idf_component_register(SRCS "main.c" "sensors.c" "haptics.c" "power.c"
                       INCLUDE_DIRS "."
                       REQUIRES common radio esp_driver_i2c esp_driver_gpio esp_driver_usb_serial_jtag esp_adc
                                esp_timer nvs_flash)
