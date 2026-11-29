idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES hcsr04 dht11 pluma_link
                                esp_driver_gpio esp_driver_tsens esp_timer nvs_flash)
