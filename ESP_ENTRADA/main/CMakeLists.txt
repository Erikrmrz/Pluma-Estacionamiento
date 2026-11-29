idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES pn532 servo hcsr04 whitelist pluma_link
                                esp_driver_gpio esp_timer nvs_flash mbedtls)
