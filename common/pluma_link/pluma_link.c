#include "pluma_link.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_zigbee.h"

static const char *TAG = "pluma_link";

#define PEND_MAX          64
#define RXQ_LEN           24
#define DEDUP_N           32
#define PLUMA_MAX_TRIES   12
#if CONFIG_ZB_ZED
#define PLUMA_RETRY_MS    3000      /* el ACK llega al sondear al padre */
#define ZED_POLL_MS       500
#else
#define PLUMA_RETRY_MS    2500
#endif
#define SENDS_PER_TICK    3
#define MANUF_NAME        "\x09" "ESPRESSIF"
#define MODEL_NAME        "\x0a" "PlumaNodo"

/* --------------------------- cola de envio --------------------------- */
typedef struct {
    bool        used;
    bool        reliable;
    uint8_t     tries;
    uint16_t    dst;
    int64_t     next_ms;
    pluma_msg_t msg;
} pend_t;

typedef struct {
    uint16_t src_short;
    uint8_t  cmd_id;
    uint8_t  len;
    uint8_t  data[sizeof(pluma_msg_t)];
} rx_item_t;

static pend_t            s_pend[PEND_MAX];
static SemaphoreHandle_t s_mtx;
static QueueHandle_t     s_rxq;
static uint16_t          s_seq;
static uint8_t           s_node;
static pluma_role_t      s_role;
static pluma_rx_cb_t     s_rx_cb;
static pluma_state_cb_t  s_state_cb;
static volatile bool     s_up;
static volatile uint32_t s_dropped;
static struct { uint8_t node; uint16_t seq; } s_dedup[DEDUP_N];
static int               s_dedup_i;

static inline int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

/* --------------------------- utilidades publicas --------------------------- */
const char *pluma_kind_name(uint8_t kind)
{
    switch (kind) {
    case PK_BOOT:            return "NODO_INICIADO";
    case PK_HEARTBEAT:       return "LATIDO";
    case PK_ACCESS_OK:       return "ACCESO_CONCEDIDO";
    case PK_ACCESS_DENIED:   return "ACCESO_DENEGADO";
    case PK_VEHICLE_ENTERED: return "VEHICULO_ENTRO";
    case PK_NO_VEHICLE_TMO:  return "TIMEOUT_SIN_VEHICULO";
    case PK_TAG_ENROLLED:    return "TAG_REGISTRADO";
    case PK_TAG_REMOVED:     return "TAG_ELIMINADO";
    case PK_WL_ENTRY:        return "LISTA_BLANCA_ENTRADA";
    case PK_GATE_STATE:      return "ESTADO_PLUMA";
    case PK_GATE_MANUAL:     return "PLUMA_MANUAL";
    case PK_EXIT_VEHICLE:    return "VEHICULO_SALIO";
    case PK_TELEMETRY:       return "TELEMETRIA";
    case PA_DENIED_REPEATED: return "INTENTOS_DENEGADOS_REPETIDOS";
    case PA_GATE_FORCED:     return "PLUMA_FORZADA";
    case PA_OBSTACLE_CLOSING:return "OBSTACULO_DURANTE_CIERRE";
    case PA_OPEN_TOO_LONG:   return "PLUMA_ABIERTA_DEMASIADO_TIEMPO";
    case PA_EXIT_TAMPER:     return "SALIDA_FORZADA";
    case PC_GATE_OPEN:       return "ORDEN_ABRIR";
    case PC_GATE_CLOSE:      return "ORDEN_CERRAR";
    case PC_WL_ADD:          return "ORDEN_AGREGAR_TAG";
    case PC_WL_DEL:          return "ORDEN_QUITAR_TAG";
    case PC_WL_DUMP:         return "ORDEN_VOLCAR_LISTA";
    default:                 return "DESCONOCIDO";
    }
}

void pluma_cred_to_hex(const uint8_t cred[8], char out[17])
{
    static const char *h = "0123456789abcdef";
    for (int i = 0; i < 8; i++) {
        out[2 * i]     = h[cred[i] >> 4];
        out[2 * i + 1] = h[cred[i] & 0x0F];
    }
    out[16] = '\0';
}

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    c = (char)tolower((unsigned char)c);
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

int pluma_cred_from_hex(const char *hex, uint8_t cred[8])
{
    if (!hex || strlen(hex) < 16) return 0;
    for (int i = 0; i < 8; i++) {
        int a = hexval(hex[2 * i]), b = hexval(hex[2 * i + 1]);
        if (a < 0 || b < 0) return 0;
        cred[i] = (uint8_t)((a << 4) | b);
    }
    return 1;
}

bool pluma_link_is_up(void) { return s_up; }
uint32_t pluma_link_dropped(void) { return s_dropped; }

static void set_up(bool up)
{
    if (s_up == up) return;
    s_up = up;
    ESP_LOGI(TAG, "Red Zigbee: %s", up ? "ARRIBA" : "CAIDA");
    if (s_state_cb) s_state_cb(up);
}

/* --------------------------- envio al stack --------------------------- */
static ezb_err_t zb_send(uint16_t dst, uint8_t cmd_id, const void *data, uint16_t len)
{
    ezb_zcl_custom_cluster_cmd_t cmd = {
        .cmd_ctrl = {
            .dst_addr   = EZB_ADDRESS_SHORT(dst),
            .dst_ep     = PLUMA_EP,
            .src_ep     = PLUMA_EP,
            .cluster_id = PLUMA_CLUSTER_ID,
            .manuf_code = EZB_ZCL_STD_MANUF_CODE,
            .fc = { .manuf_specific = 0,
                    .direction = EZB_ZCL_CMD_DIRECTION_TO_SRV,
                    .dis_default_rsp = true },
        },
        .cmd_id      = cmd_id,
        .data_length = len,
        .data        = (uint8_t *)data,
    };
    esp_zigbee_lock_acquire(portMAX_DELAY);
    ezb_err_t e = ezb_zcl_custom_cluster_cmd_req(&cmd);
    esp_zigbee_lock_release();
    return e;
}

esp_err_t pluma_link_send(uint16_t dst_short, uint8_t kind, const uint8_t cred[8],
                          int16_t v1, int16_t v2, bool reliable)
{
    if (!s_mtx) return ESP_ERR_INVALID_STATE;
    esp_err_t ret = ESP_ERR_NO_MEM;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    for (int i = 0; i < PEND_MAX; i++) {
        if (s_pend[i].used) continue;
        pend_t *p = &s_pend[i];
        memset(p, 0, sizeof *p);
        p->used = true;
        p->reliable = reliable;
        p->dst = dst_short;
        p->next_ms = 0;
        p->msg.node = s_node;
        if (reliable) {
            if (++s_seq == 0) s_seq = 1;
            p->msg.seq = s_seq;
        }
        p->msg.kind = kind;
        if (cred) memcpy(p->msg.cred, cred, 8);
        p->msg.v1 = v1;
        p->msg.v2 = v2;
        ret = ESP_OK;
        break;
    }
    xSemaphoreGive(s_mtx);
    if (ret != ESP_OK) s_dropped++;
    return ret;
}

bool pluma_link_permit_join(uint8_t secs)
{
    if (s_role != PLUMA_ROLE_COORDINATOR) return false;
    if (!s_up) {                                            /* sin red formada no hay nada que abrir */
        ESP_LOGW(TAG, "No se puede abrir la red: Zigbee aun no esta formada");
        return false;
    }
    esp_zigbee_lock_acquire(portMAX_DELAY);
    ezb_err_t e = ezb_bdb_open_network(secs);
    esp_zigbee_lock_release();
    if (e != EZB_ERR_NONE) { ESP_LOGW(TAG, "open_network fallo 0x%x", (unsigned)e); return false; }
    ESP_LOGI(TAG, "Red abierta %u s (canal %d, PAN 0x%04x)", secs, ezb_nwk_get_current_channel(), ezb_nwk_get_panid());
    return true;
}

/* --------------------------- recepcion --------------------------- */
static ezb_zcl_status_t cluster_cmd_handler(const ezb_zcl_cmd_hdr_t *header,
                                            const uint8_t *payload, uint16_t payload_length)
{
    if (!header || header->cluster_id != PLUMA_CLUSTER_ID) return EZB_ZCL_STATUS_UNSUPPORTED_CLUSTER;
    if (header->src_addr.addr_mode != EZB_ADDR_MODE_SHORT) return EZB_ZCL_STATUS_SUCCESS;
    if (payload_length == 0 || payload_length > sizeof(pluma_msg_t) || !payload) return EZB_ZCL_STATUS_INVALID_VALUE;

    rx_item_t it = { .src_short = header->src_addr.u.short_addr, .cmd_id = header->cmd_id, .len = (uint8_t)payload_length };
    memcpy(it.data, payload, payload_length);
    xQueueSend(s_rxq, &it, 0);                 /* se procesa en la tarea del enlace */
    return EZB_ZCL_STATUS_SUCCESS;
}

static uint8_t cluster_disc_cmd(bool is_recv, uint8_t **list)
{
    static uint8_t cmds[] = { PLUMA_CMD_MSG, PLUMA_CMD_ACK };
    *list = cmds;
    (void)is_recv;
    return sizeof cmds;
}

static void cluster_server_init(uint8_t ep_id)
{
    (void)ep_id;
    ezb_zcl_custom_cluster_handlers_t h = {
        .cluster_id = PLUMA_CLUSTER_ID, .cluster_role = EZB_ZCL_CLUSTER_SERVER,
        .process_cmd_cb = cluster_cmd_handler, .cmd_disc_cb = cluster_disc_cmd,
    };
    ezb_zcl_custom_cluster_handlers_register(&h);
}

static void cluster_client_init(uint8_t ep_id)
{
    (void)ep_id;
    ezb_zcl_custom_cluster_handlers_t h = {
        .cluster_id = PLUMA_CLUSTER_ID, .cluster_role = EZB_ZCL_CLUSTER_CLIENT,
        .process_cmd_cb = cluster_cmd_handler, .cmd_disc_cb = cluster_disc_cmd,
    };
    ezb_zcl_custom_cluster_handlers_register(&h);
}

static void cluster_deinit(uint8_t ep_id) { (void)ep_id; }

static bool seen_before(uint8_t node, uint16_t seq)
{
    for (int i = 0; i < DEDUP_N; i++) {
        if (s_dedup[i].seq == seq && s_dedup[i].node == node) return true;
    }
    s_dedup[s_dedup_i].node = node;
    s_dedup[s_dedup_i].seq = seq;
    s_dedup_i = (s_dedup_i + 1) % DEDUP_N;
    return false;
}

static void handle_rx(const rx_item_t *it)
{
    if (it->cmd_id == PLUMA_CMD_ACK && it->len >= sizeof(pluma_ack_t)) {
        pluma_ack_t a;
        memcpy(&a, it->data, sizeof a);
        xSemaphoreTake(s_mtx, portMAX_DELAY);
        for (int i = 0; i < PEND_MAX; i++) {
            if (s_pend[i].used && s_pend[i].reliable && s_pend[i].msg.seq == a.seq && a.node == s_node) {
                s_pend[i].used = false;
                break;
            }
        }
        xSemaphoreGive(s_mtx);
        return;
    }
    if (it->cmd_id == PLUMA_CMD_MSG && it->len == sizeof(pluma_msg_t)) {
        pluma_msg_t m;
        memcpy(&m, it->data, sizeof m);
        if (m.seq != 0) {
            pluma_ack_t a = { .node = m.node, .seq = m.seq };
            zb_send(it->src_short, PLUMA_CMD_ACK, &a, sizeof a);
            if (seen_before(m.node, m.seq)) return;      /* reintento duplicado: ya se proceso */
        }
        if (s_rx_cb) s_rx_cb(it->src_short, &m);
    }
}

static void link_task(void *arg)
{
    (void)arg;
    for (;;) {
        rx_item_t it;
        if (xQueueReceive(s_rxq, &it, pdMS_TO_TICKS(50)) == pdTRUE) {
            handle_rx(&it);
            continue;                                   /* vacia la cola antes de enviar */
        }
        if (!s_up) continue;

        int sent = 0;
        int64_t t = now_ms();
        for (int i = 0; i < PEND_MAX && sent < SENDS_PER_TICK; i++) {
            pend_t snap;
            xSemaphoreTake(s_mtx, portMAX_DELAY);
            if (!s_pend[i].used || s_pend[i].next_ms > t) { xSemaphoreGive(s_mtx); continue; }
            snap = s_pend[i];
            if (!snap.reliable) {
                s_pend[i].used = false;
            } else if (++s_pend[i].tries > PLUMA_MAX_TRIES) {
                s_pend[i].used = false;
                s_dropped++;
                ESP_LOGW(TAG, "Descartado %s (sin ACK)", pluma_kind_name(snap.msg.kind));
                xSemaphoreGive(s_mtx);
                continue;
            } else {
                s_pend[i].next_ms = t + PLUMA_RETRY_MS;
            }
            xSemaphoreGive(s_mtx);

            ezb_err_t e = zb_send(snap.dst, PLUMA_CMD_MSG, &snap.msg, sizeof snap.msg);
            if (e != EZB_ERR_NONE) ESP_LOGD(TAG, "tx %s fallo 0x%x", pluma_kind_name(snap.msg.kind), (unsigned)e);
            sent++;
        }
    }
}

/* --------------------------- puesta en red (BDB) --------------------------- */
typedef struct { uint8_t mode; esp_timer_handle_t timer; } bdb_alarm_t;

static void bdb_alarm_cb(void *arg)
{
    bdb_alarm_t *a = (bdb_alarm_t *)arg;
    uint8_t mode = a->mode;
    esp_timer_delete(a->timer);
    free(a);
    esp_zigbee_lock_acquire(portMAX_DELAY);
    ezb_bdb_start_top_level_commissioning(mode);
    esp_zigbee_lock_release();
}

static void bdb_schedule(uint8_t mode, uint32_t ms)
{
    bdb_alarm_t *a = malloc(sizeof *a);
    if (!a) return;
    a->mode = mode;
    esp_timer_create_args_t args = { .callback = bdb_alarm_cb, .arg = a, .dispatch_method = ESP_TIMER_TASK, .name = "bdb" };
    if (esp_timer_create(&args, &a->timer) != ESP_OK) { free(a); return; }
    esp_timer_start_once(a->timer, (uint64_t)ms * 1000);
}

static bool app_signal_handler(const ezb_app_signal_t *sig)
{
    ezb_app_signal_type_t type = ezb_app_signal_get_type(sig);

    switch (type) {
    case EZB_ZDO_SIGNAL_SKIP_STARTUP:
        ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_INITIALIZATION);
        break;

    case EZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case EZB_BDB_SIGNAL_DEVICE_REBOOT: {
        ezb_bdb_comm_status_t st = *((ezb_bdb_comm_status_t *)ezb_app_signal_get_params(sig));
        if (st != EZB_BDB_STATUS_SUCCESS) {
            ESP_LOGW(TAG, "Inicio Zigbee fallo (0x%02x), reintento", st);
            bdb_schedule(EZB_BDB_MODE_INITIALIZATION, 1000);
            break;
        }
        if (ezb_bdb_is_factory_new()) {
            ESP_LOGI(TAG, "Dispositivo nuevo: %s", s_role == PLUMA_ROLE_COORDINATOR ? "formando red" : "buscando red");
            ezb_bdb_start_top_level_commissioning(s_role == PLUMA_ROLE_COORDINATOR
                                                  ? EZB_BDB_MODE_NETWORK_FORMATION
                                                  : EZB_BDB_MODE_NETWORK_STEERING);
        } else {
            ESP_LOGI(TAG, "Red restaurada desde NVS (canal %d, PAN 0x%04x)",
                     ezb_nwk_get_current_channel(), ezb_nwk_get_panid());
            if (s_role == PLUMA_ROLE_COORDINATOR) ezb_bdb_open_network(PLUMA_PERMIT_JOIN_S);
            set_up(true);
        }
    } break;

    case EZB_BDB_SIGNAL_FORMATION: {
        ezb_bdb_comm_status_t st = *((ezb_bdb_comm_status_t *)ezb_app_signal_get_params(sig));
        if (st == EZB_BDB_STATUS_SUCCESS) {
            ESP_LOGI(TAG, "Red formada: PAN 0x%04x canal %d", ezb_nwk_get_panid(), ezb_nwk_get_current_channel());
            set_up(true);
            ezb_bdb_start_top_level_commissioning(EZB_BDB_MODE_NETWORK_STEERING);   /* abre la red */
        } else {
            ESP_LOGW(TAG, "Formacion fallo (0x%02x), reintento", st);
            bdb_schedule(EZB_BDB_MODE_NETWORK_FORMATION, 2000);
        }
    } break;

    case EZB_BDB_SIGNAL_STEERING: {
        ezb_bdb_comm_status_t st = *((ezb_bdb_comm_status_t *)ezb_app_signal_get_params(sig));
        if (s_role == PLUMA_ROLE_COORDINATOR) {
            if (st == EZB_BDB_STATUS_SUCCESS) ESP_LOGI(TAG, "Red abierta para nuevos nodos");
            break;
        }
        if (st == EZB_BDB_STATUS_SUCCESS) {
            ESP_LOGI(TAG, "Unido a la red: PAN 0x%04x canal %d dir 0x%04x",
                     ezb_nwk_get_panid(), ezb_nwk_get_current_channel(), ezb_nwk_get_short_address());
            set_up(true);
        } else {
            ESP_LOGW(TAG, "No se encontro la red (0x%02x). Reintento en 3 s", st);
            bdb_schedule(EZB_BDB_MODE_NETWORK_STEERING, 3000);
        }
    } break;

    case EZB_ZDO_SIGNAL_DEVICE_ANNCE: {
        const ezb_zdo_signal_device_annce_params_t *p = ezb_app_signal_get_params(sig);
        ESP_LOGI(TAG, "Nodo unido/reconectado (dir 0x%04x)", p->short_addr);
    } break;

    case EZB_ZDO_SIGNAL_LEAVE_INDICATION: {
        const ezb_zdo_signal_leave_indication_params_t *p = ezb_app_signal_get_params(sig);
        ESP_LOGW(TAG, "Nodo 0x%04x salio de la red", p->short_addr);
    } break;

    default:
        ESP_LOGI(TAG, "Senal Zigbee: %s", ezb_app_signal_to_string(type));
        break;
    }
    return true;
}

/* --------------------------- arranque del stack --------------------------- */
static esp_err_t create_device(void)
{
    ezb_af_device_desc_t   dev   = ezb_af_create_device_desc();
    ezb_af_ep_desc_t       ep    = NULL;

    ezb_zcl_basic_cluster_server_config_t basic_cfg = {
        .zcl_version  = EZB_ZCL_BASIC_ZCL_VERSION_DEFAULT_VALUE,
        .power_source = EZB_ZCL_BASIC_POWER_SOURCE_DEFAULT_VALUE,
    };
    ezb_zcl_cluster_desc_t basic = ezb_zcl_basic_create_cluster_desc(&basic_cfg, EZB_ZCL_CLUSTER_SERVER);
    ezb_zcl_basic_cluster_desc_add_attr(basic, EZB_ZCL_ATTR_BASIC_MANUFACTURER_NAME_ID, (void *)MANUF_NAME);
    ezb_zcl_basic_cluster_desc_add_attr(basic, EZB_ZCL_ATTR_BASIC_MODEL_IDENTIFIER_ID, (void *)MODEL_NAME);

    ezb_zcl_identify_cluster_server_config_t id_cfg = { .identify_time = EZB_ZCL_IDENTIFY_IDENTIFY_TIME_DEFAULT_VALUE };
    ezb_zcl_cluster_desc_t identify = ezb_zcl_identify_create_cluster_desc(&id_cfg, EZB_ZCL_CLUSTER_SERVER);

    ezb_zcl_custom_cluster_config_t srv_cfg = { .cluster_id = PLUMA_CLUSTER_ID, .init_func = cluster_server_init, .deinit_func = cluster_deinit };
    ezb_zcl_custom_cluster_config_t cli_cfg = { .cluster_id = PLUMA_CLUSTER_ID, .init_func = cluster_client_init, .deinit_func = cluster_deinit };
    ezb_zcl_cluster_desc_t c_srv = ezb_zcl_custom_create_cluster_desc(&srv_cfg, EZB_ZCL_CLUSTER_SERVER);
    ezb_zcl_cluster_desc_t c_cli = ezb_zcl_custom_create_cluster_desc(&cli_cfg, EZB_ZCL_CLUSTER_CLIENT);

    ezb_af_ep_config_t ep_cfg = {
        .ep_id = PLUMA_EP, .app_profile_id = EZB_AF_HA_PROFILE_ID,
        .app_device_id = PLUMA_DEVICE_ID, .app_device_version = 0,
    };
    ep = ezb_af_create_endpoint_desc(&ep_cfg);

    ESP_ERROR_CHECK(ezb_af_endpoint_add_cluster_desc(ep, basic));
    ESP_ERROR_CHECK(ezb_af_endpoint_add_cluster_desc(ep, identify));
    ESP_ERROR_CHECK(ezb_af_endpoint_add_cluster_desc(ep, c_srv));
    ESP_ERROR_CHECK(ezb_af_endpoint_add_cluster_desc(ep, c_cli));
    ESP_ERROR_CHECK(ezb_af_device_add_endpoint_desc(dev, ep));
    ESP_ERROR_CHECK(ezb_af_device_desc_register(dev));
    return ESP_OK;
}

static void zigbee_main_task(void *arg)
{
    (void)arg;
    esp_zigbee_config_t cfg = { 0 };
#if CONFIG_ZB_ZED
    cfg.device_config.device_type = EZB_NWK_DEVICE_TYPE_END_DEVICE;
    cfg.device_config.zed_config.ed_timeout = EZB_NWK_ED_TIMEOUT_64MIN;
    cfg.device_config.zed_config.keep_alive = ZED_POLL_MS;
#else
    cfg.device_config.device_type = (s_role == PLUMA_ROLE_COORDINATOR) ? EZB_NWK_DEVICE_TYPE_COORDINATOR
                                                                       : EZB_NWK_DEVICE_TYPE_ROUTER;
    cfg.device_config.zczr_config.max_children = 10;
#endif
    cfg.device_config.install_code_policy = false;
    cfg.platform_config.storage_partition_name = "nvs";   /* esp-zigbee-lib 2.x guarda su estado via NVS, NO en una particion FAT */
    cfg.platform_config.radio_config.radio_mode = ESP_ZIGBEE_RADIO_MODE_NATIVE;

    ESP_ERROR_CHECK(esp_zigbee_init(&cfg));
    ezb_aps_secur_enable_distributed_security(false);    /* red centralizada en los 3 roles (como los ejemplos del SDK) */
    ESP_ERROR_CHECK(ezb_bdb_set_primary_channel_set(1U << PLUMA_ZB_CHANNEL));
    ESP_ERROR_CHECK(ezb_bdb_set_secondary_channel_set(1U << PLUMA_ZB_CHANNEL));
    ESP_ERROR_CHECK(ezb_app_signal_add_handler(app_signal_handler));
    create_device();
    ESP_ERROR_CHECK(esp_zigbee_start(false));
    esp_zigbee_launch_mainloop();

    esp_zigbee_deinit();
    vTaskDelete(NULL);
}

esp_err_t pluma_link_start(pluma_role_t role, uint8_t my_node, pluma_rx_cb_t rx_cb, pluma_state_cb_t state_cb)
{
#if CONFIG_ZB_ZED
    if (role != PLUMA_ROLE_END_DEVICE) return ESP_ERR_INVALID_ARG;
#else
    if (role == PLUMA_ROLE_END_DEVICE) return ESP_ERR_INVALID_ARG;
#endif
    s_role = role;
    s_node = my_node;
    s_rx_cb = rx_cb;
    s_state_cb = state_cb;
    s_mtx = xSemaphoreCreateMutex();
    s_rxq = xQueueCreate(RXQ_LEN, sizeof(rx_item_t));
    if (!s_mtx || !s_rxq) return ESP_ERR_NO_MEM;

    xTaskCreate(link_task, "pluma_link", 4096, NULL, 6, NULL);
    xTaskCreate(zigbee_main_task, "zigbee", 6144, NULL, 5, NULL);
    return ESP_OK;
}
