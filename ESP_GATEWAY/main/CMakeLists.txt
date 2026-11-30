idf_component_register(SRCS "main.c" "gw_cfg.c" "wifi_mgr.c" "mqtt_mgr.c" "ble_gw.c" "gateway.c"
                       INCLUDE_DIRS "."
                       REQUIRES pluma_link mqtt bt esp_wifi esp_netif esp_event nvs_flash
                                esp_driver_gpio esp_timer mbedtls esp-tls esp_coex)
