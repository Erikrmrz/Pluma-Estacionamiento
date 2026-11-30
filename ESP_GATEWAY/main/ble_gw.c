/*
 * Servidor GATT (NimBLE) del gateway: aprovisionamiento Wi-Fi/MQTT y control manual de la pluma.
 * Se usa con la app "nRF Connect" (Android / iOS).
 *
 *  Servicio   7e3a0001-7d4c-4c63-9b58-5d0f2a7e1000
 *   - CMD     ...0002  (escritura de texto, requiere emparejamiento con passkey)
 *   - STATUS  ...0003  (lectura + notificacion, requiere emparejamiento)
 *   - REPLY   ...0004  (lectura + notificacion con la respuesta al ultimo comando)
 */
#include "ble_gw.h"
#include <string.h>
#include <stdio.h>
#include "esp_log.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "store/config/ble_store_config.h"

void ble_store_config_init(void);

static const char *TAG = "ble";

#define UUID_BASE(n) BLE_UUID128_INIT(0x00, 0x10, 0x7e, 0x2a, 0x0f, 0x5d, 0x58, 0x9b, \
                                      0x63, 0x4c, 0x4c, 0x7d, (n), 0x00, 0x3a, 0x7e)
static const ble_uuid128_t UUID_SVC    = UUID_BASE(0x01);
static const ble_uuid128_t UUID_CMD    = UUID_BASE(0x02);
static const ble_uuid128_t UUID_STATUS = UUID_BASE(0x03);
static const ble_uuid128_t UUID_REPLY  = UUID_BASE(0x04);

static ble_cmd_cb_t    s_cmd_cb;
static ble_status_cb_t s_st_cb;
static uint32_t        s_passkey;
static char            s_name[24];
static char            s_reply[200] = "listo";
static uint16_t        s_h_status, s_h_reply;
static uint8_t         s_own_addr_type;
static volatile uint16_t s_conn = BLE_HS_CONN_HANDLE_NONE;

static void advertise(void);

static int chr_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    const ble_uuid_t *u = ctxt->chr->uuid;

    if (ble_uuid_cmp(u, &UUID_CMD.u) == 0 && ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        char buf[130];
        uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
        if (len == 0 || len >= sizeof buf) return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        os_mbuf_copydata(ctxt->om, 0, len, buf);
        buf[len] = '\0';
        while (len && (buf[len - 1] == '\n' || buf[len - 1] == '\r' || buf[len - 1] == ' ')) buf[--len] = '\0';
        ESP_LOGI(TAG, "CMD: %s", strncasecmp(buf, "PASS=", 5) == 0 ? "PASS=****" : buf);
        s_reply[0] = '\0';
        if (s_cmd_cb) s_cmd_cb(buf, s_reply, sizeof s_reply);
        if (!s_reply[0]) strcpy(s_reply, "OK");
        ble_gatts_chr_updated(s_h_reply);
        return 0;
    }
    if (ble_uuid_cmp(u, &UUID_STATUS.u) == 0 && ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        char t[200];
        t[0] = '\0';
        if (s_st_cb) s_st_cb(t, sizeof t);
        return os_mbuf_append(ctxt->om, t, strlen(t)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    if (ble_uuid_cmp(u, &UUID_REPLY.u) == 0 && ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        return os_mbuf_append(ctxt->om, s_reply, strlen(s_reply)) == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_svc_def GATT_SVCS[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &UUID_SVC.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            { .uuid = &UUID_CMD.u, .access_cb = chr_access,
              .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN },
            { .uuid = &UUID_STATUS.u, .access_cb = chr_access, .val_handle = &s_h_status,
              .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_READ_AUTHEN | BLE_GATT_CHR_F_NOTIFY },
            { .uuid = &UUID_REPLY.u, .access_cb = chr_access, .val_handle = &s_h_reply,
              .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_READ_AUTHEN | BLE_GATT_CHR_F_NOTIFY },
            { 0 },
        },
    },
    { 0 },
};

static int gap_event(struct ble_gap_event *ev, void *arg)
{
    switch (ev->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (ev->connect.status == 0) {
            s_conn = ev->connect.conn_handle;
            ESP_LOGI(TAG, "Conectado (handle %d). Solicitando emparejamiento", s_conn);
            ble_gap_security_initiate(s_conn);
        } else {
            advertise();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "Desconectado (motivo 0x%x)", ev->disconnect.reason);
        s_conn = BLE_HS_CONN_HANDLE_NONE;
        advertise();
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        advertise();
        break;
    case BLE_GAP_EVENT_PASSKEY_ACTION:
        if (ev->passkey.params.action == BLE_SM_IOACT_DISP) {
            struct ble_sm_io pk = { 0 };
            pk.action = BLE_SM_IOACT_DISP;
            pk.passkey = s_passkey;                 /* el telefono pide este numero al emparejar */
            ble_sm_inject_io(ev->passkey.conn_handle, &pk);
        }
        break;
    case BLE_GAP_EVENT_ENC_CHANGE:
        ESP_LOGI(TAG, "Enlace %s (estado %d)", ev->enc_change.status == 0 ? "CIFRADO/AUTENTICADO" : "SIN CIFRAR",
                 ev->enc_change.status);
        break;
    case BLE_GAP_EVENT_REPEAT_PAIRING: {
        /* El telefono perdio su clave: se borra el bond viejo y se permite emparejar de nuevo */
        struct ble_gap_conn_desc d;
        if (ble_gap_conn_find(ev->repeat_pairing.conn_handle, &d) == 0) ble_store_util_delete_peer(&d.peer_id_addr);
        return BLE_GAP_REPEAT_PAIRING_RETRY;
    }
    default:
        break;
    }
    return 0;
}

static void advertise(void)
{
    struct ble_hs_adv_fields f = { 0 };
    f.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    f.name = (uint8_t *)s_name;
    f.name_len = strlen(s_name);
    f.name_is_complete = 1;
    if (ble_gap_adv_set_fields(&f) != 0) { ESP_LOGE(TAG, "adv fields"); return; }

    struct ble_hs_adv_fields rsp = { 0 };
    rsp.uuids128 = (ble_uuid128_t *)&UUID_SVC;
    rsp.num_uuids128 = 1;
    rsp.uuids128_is_complete = 1;
    ble_gap_adv_rsp_set_fields(&rsp);

    struct ble_gap_adv_params p = { 0 };
    p.conn_mode = BLE_GAP_CONN_MODE_UND;
    p.disc_mode = BLE_GAP_DISC_MODE_GEN;
    p.itvl_min = BLE_GAP_ADV_ITVL_MS(200);          /* intervalo largo: menos choque con Zigbee/Wi-Fi */
    p.itvl_max = BLE_GAP_ADV_ITVL_MS(300);
    int rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER, &p, gap_event, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY) ESP_LOGE(TAG, "adv start rc=%d", rc);
}

static void on_sync(void)
{
    ble_hs_util_ensure_addr(0);
    ble_hs_id_infer_auto(0, &s_own_addr_type);
    ESP_LOGI(TAG, "BLE listo. Anunciando como '%s' (passkey %06" PRIu32 ")", s_name, s_passkey);
    advertise();
}

static void on_reset(int reason) { ESP_LOGW(TAG, "BLE reset, motivo %d", reason); }

static void host_task(void *p)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void ble_gw_notify_status(void)
{
    if (s_conn != BLE_HS_CONN_HANDLE_NONE) ble_gatts_chr_updated(s_h_status);
}

void ble_gw_start(const char *name, uint32_t passkey, ble_cmd_cb_t cmd_cb, ble_status_cb_t st_cb)
{
    s_cmd_cb = cmd_cb;
    s_st_cb = st_cb;
    s_passkey = passkey;
    strncpy(s_name, name, sizeof s_name - 1);

    ESP_ERROR_CHECK(nimble_port_init());
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_DISPLAY_ONLY;      /* el passkey es fijo; el telefono lo teclea */
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;

    ble_svc_gap_init();
    ble_svc_gatt_init();
    ESP_ERROR_CHECK(ble_gatts_count_cfg(GATT_SVCS));
    ESP_ERROR_CHECK(ble_gatts_add_svcs(GATT_SVCS));
    ble_svc_gap_device_name_set(s_name);
    ble_store_config_init();
    nimble_port_freertos_init(host_task);
}
