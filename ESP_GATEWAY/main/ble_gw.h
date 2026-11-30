#pragma once
#include <stddef.h>
#include <stdint.h>

/* Comando de texto recibido por BLE; escribe la respuesta (ASCII) en reply */
typedef void (*ble_cmd_cb_t)(const char *cmd, char *reply, size_t reply_sz);
/* Texto de estado (ASCII) */
typedef void (*ble_status_cb_t)(char *out, size_t out_sz);

void ble_gw_start(const char *name, uint32_t passkey, ble_cmd_cb_t cmd_cb, ble_status_cb_t st_cb);
void ble_gw_notify_status(void);     /* empuja el estado a quien este suscrito */
