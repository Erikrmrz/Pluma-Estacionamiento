#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define WL_MAX       32
#define WL_CRED_LEN  8          /* seudonimo = SHA-256(clave || UID) truncado a 8 bytes */

/* Requiere nvs_flash_init() previo. Seguro entre tareas (usa mutex). */
esp_err_t wl_init(void);
bool      wl_contains(const uint8_t cred[WL_CRED_LEN]);
esp_err_t wl_add(const uint8_t cred[WL_CRED_LEN]);      /* ESP_ERR_NO_MEM si esta llena */
esp_err_t wl_remove(const uint8_t cred[WL_CRED_LEN]);   /* ESP_ERR_NOT_FOUND si no existe */
int       wl_count(void);
bool      wl_get(int idx, uint8_t cred[WL_CRED_LEN]);   /* copia la entrada idx */
