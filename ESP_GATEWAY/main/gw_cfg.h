#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

/* Configuracion editable en campo (por BLE) y guardada en NVS. Si no hay valor en NVS
 * se usan los valores de menuconfig (Kconfig). */
typedef struct {
    char     ssid[33];
    char     pass[65];
    char     mqtt_uri[129];
    char     mqtt_user[65];
    char     mqtt_pass[65];
    char     root[48];
    uint16_t capacity;
} gw_cfg_t;

extern gw_cfg_t g_cfg;

void      gw_cfg_load(void);
esp_err_t gw_cfg_save(void);
void      gw_cfg_factory_reset(void);          /* borra Wi-Fi/MQTT guardados */
