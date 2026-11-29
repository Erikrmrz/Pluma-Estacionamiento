#pragma once

#include <stdint.h>

/* ---- Red Zigbee ---- */
#define PLUMA_ZB_CHANNEL        25        /* 11..26. El 25 no se traslapa con Wi-Fi 1..11 */
#define PLUMA_EP                1
#define PLUMA_CLUSTER_ID        0xFF11    /* cluster personalizado (> minimo de clusters custom) */
#define PLUMA_DEVICE_ID         0xFF10
#define PLUMA_CMD_MSG           0x01
#define PLUMA_CMD_ACK           0x02
#define PLUMA_COORD_SHORT       0x0000    /* el coordinador (N1) siempre es 0x0000 */
#define PLUMA_PERMIT_JOIN_S     180

/* ---- Identificadores de nodo ---- */
#define PLUMA_NODE_GW           1         /* N1 */
#define PLUMA_NODE_ACCESS       2         /* N2 */
#define PLUMA_NODE_EXIT         3         /* N3 */

/* ---- Tipos de mensaje ---- */
typedef enum {
    /* eventos (0..31) */
    PK_BOOT              = 1,   /* v1 = credenciales en lista blanca */
    PK_HEARTBEAT         = 2,   /* v1 = estado pluma / bandera, v2 = n. credenciales */
    PK_ACCESS_OK         = 3,   /* cred */
    PK_ACCESS_DENIED     = 4,   /* cred */
    PK_VEHICLE_ENTERED   = 5,   /* el vehiculo termino de cruzar la entrada */
    PK_NO_VEHICLE_TMO    = 6,   /* pluma abierta y nadie paso */
    PK_TAG_ENROLLED      = 7,   /* cred, v1 = 0 local / 1 nube */
    PK_TAG_REMOVED       = 8,   /* cred, v1 = 0 local / 1 nube */
    PK_WL_ENTRY          = 9,   /* cred (volcado de lista blanca) */
    PK_GATE_STATE        = 10,  /* v1 = estado de la pluma (0 cerrada,1 abriendo,2 abierta,3 cerrando) */
    PK_GATE_MANUAL       = 11,  /* v1 = 1 abrir / 2 cerrar (orden remota ejecutada) */
    PK_EXIT_VEHICLE      = 12,  /* N3: salio un vehiculo */
    PK_TELEMETRY         = 13,  /* N3: v1 = temp*10 (C), v2 = hum*10 (%) (-1 si no hay) */
    /* alertas (32..63) */
    PA_DENIED_REPEATED   = 32,
    PA_GATE_FORCED       = 33,
    PA_OBSTACLE_CLOSING  = 34,
    PA_OPEN_TOO_LONG     = 35,
    PA_EXIT_TAMPER       = 36,
    /* ordenes N1 -> N2 (64..) */
    PC_GATE_OPEN         = 64,
    PC_GATE_CLOSE        = 65,
    PC_WL_ADD            = 66,  /* cred */
    PC_WL_DEL            = 67,  /* cred */
    PC_WL_DUMP           = 68,  /* pide que N2 envie PK_WL_ENTRY por cada credencial */
} pluma_kind_t;

/* Estados de la pluma (v1 de PK_GATE_STATE / PK_HEARTBEAT) */
typedef enum { GS_CLOSED = 0, GS_OPENING = 1, GS_OPEN = 2, GS_CLOSING = 3 } pluma_gate_state_t;

typedef struct __attribute__((packed)) {
    uint8_t  node;       /* nodo que origino el mensaje */
    uint16_t seq;        /* 0 = sin ACK */
    uint8_t  kind;       /* pluma_kind_t */
    uint8_t  cred[8];    /* seudonimo de la credencial (SHA-256 truncado); ceros si no aplica */
    int16_t  v1;
    int16_t  v2;
} pluma_msg_t;           /* 16 bytes */

typedef struct __attribute__((packed)) {
    uint8_t  node;       /* nodo que origino el mensaje que se confirma */
    uint16_t seq;
} pluma_ack_t;

/* Nombre legible del tipo (para JSON y logs) */
const char *pluma_kind_name(uint8_t kind);
/* 8 bytes -> 16 caracteres hex (+ '\0') */
void pluma_cred_to_hex(const uint8_t cred[8], char out[17]);
/* 16 caracteres hex -> 8 bytes. Devuelve false si el texto no es valido */
int  pluma_cred_from_hex(const char *hex, uint8_t cred[8]);
