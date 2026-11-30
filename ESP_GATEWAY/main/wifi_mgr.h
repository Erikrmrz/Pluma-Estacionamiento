#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef void (*wifi_ip_cb_t)(bool got_ip);

void    wifi_mgr_init(wifi_ip_cb_t cb);
void    wifi_mgr_connect(const char *ssid, const char *pass);   /* (re)conecta con nuevas credenciales */
bool    wifi_mgr_connected(void);
int     wifi_mgr_rssi(void);                                     /* dBm, 0 si no hay enlace */
int64_t wifi_mgr_epoch(void);                                    /* segundos UNIX; 0 si SNTP no sincroniza */
