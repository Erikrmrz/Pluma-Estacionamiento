#pragma once
#include <stdbool.h>
#include <stddef.h>
#include "pluma_proto.h"

void gw_init(void);
void gw_on_zb(uint16_t src, const pluma_msg_t *m);       /* mensajes Zigbee de N2/N3 */
void gw_on_zb_state(bool up);
void gw_on_wifi(bool got_ip);                            /* Wi-Fi arriba/abajo */
void gw_on_cloud(bool connected);                        /* MQTT conectado/desconectado */
void gw_cloud_cmd(const char *data, int len);            /* orden JSON desde la nube */
void gw_ble_cmd(const char *cmd, char *reply, size_t n); /* orden de texto desde BLE */
void gw_status_text(char *out, size_t n);
