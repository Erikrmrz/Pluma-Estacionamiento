#pragma once
#include <stdbool.h>
#include "gw_cfg.h"

typedef void (*mqtt_cmd_cb_t)(const char *data, int len);
typedef void (*mqtt_state_cb_t)(bool connected);

void mqtt_mgr_start(const gw_cfg_t *cfg, mqtt_cmd_cb_t cmd_cb, mqtt_state_cb_t st_cb);
void mqtt_mgr_stop(void);
bool mqtt_mgr_connected(void);
/* suffix se agrega a la raiz: <raiz>/<suffix>. store=true guarda el mensaje QoS1 si no hay conexion */
void mqtt_mgr_pub(const char *suffix, const char *payload, int qos, bool retain, bool store);
