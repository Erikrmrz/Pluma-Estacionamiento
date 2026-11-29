idf_component_register(SRCS "pluma_link.c"
                       INCLUDE_DIRS "include"
                       REQUIRES esp-zigbee-lib
                       PRIV_REQUIRES nvs_flash esp_timer)
