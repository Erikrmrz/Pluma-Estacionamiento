#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "pluma_proto.h"

typedef enum { PLUMA_ROLE_COORDINATOR, PLUMA_ROLE_ROUTER, PLUMA_ROLE_END_DEVICE } pluma_role_t;

/* Se llama en la tarea del enlace (NO en la del stack Zigbee): se puede bloquear un poco. */
typedef void (*pluma_rx_cb_t)(uint16_t src_short, const pluma_msg_t *msg);
typedef void (*pluma_state_cb_t)(bool network_up);

/* Requiere nvs_flash_init() previo. El rol debe coincidir con CONFIG_ZB_ZCZR / CONFIG_ZB_ZED. */
esp_err_t pluma_link_start(pluma_role_t role, uint8_t my_node, pluma_rx_cb_t rx_cb, pluma_state_cb_t state_cb);

bool pluma_link_is_up(void);

/* Encola un mensaje. reliable = true: ACK + reintentos. Devuelve ESP_ERR_NO_MEM si la cola esta llena. */
esp_err_t pluma_link_send(uint16_t dst_short, uint8_t kind, const uint8_t cred[8],
                          int16_t v1, int16_t v2, bool reliable);

/* Solo coordinador: abre la red a nuevos dispositivos durante 'secs' segundos */
bool pluma_link_permit_join(uint8_t secs);   /* false si la red aun no esta formada */

/* Mensajes que se descartaron por agotar reintentos o cola llena */
uint32_t pluma_link_dropped(void);
