/*
 * Logica del gateway N1: ocupacion, alertas, supervision de nodos, espejo de la lista blanca
 * y puente Zigbee <-> MQTT/BLE.
 *
 * Topics (raiz = g_cfg.root, por defecto "pluma/itsur"):
 *   <raiz>/events     QoS1  eventos de acceso/salida/estado
 *   <raiz>/alerts     QoS1  alertas (van a Discord desde la nube)
 *   <raiz>/telemetry  QoS0  ocupacion, estado de pluma, temperatura, salud (cada 10 s)
 *   <raiz>/whitelist  retenido: credenciales (hash) registradas
 *   <raiz>/status     retenido: online/offline (con Last Will)
 *   <raiz>/cmd        (suscrito) ordenes desde el dashboard
 *   <raiz>/cmd/ack    resultado de cada orden
 */
#include "gateway.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "driver/gpio.h"
#include "nvs.h"

#include "pluma_link.h"
#include "gw_cfg.h"
#include "wifi_mgr.h"
#include "mqtt_mgr.h"
#include "ble_gw.h"

static const char *TAG = "gateway";

/* ---------------- pines del gateway (ESP32-C6-DevKitC-1) ---------------- */
#define PIN_LED_GREEN   GPIO_NUM_21     /* nube: fijo = MQTT ok, parpadeo = solo Wi-Fi, apagado = sin Wi-Fi */
#define PIN_LED_YELLOW  GPIO_NUM_3      /* Zigbee: fijo = N2 y N3 en linea, parpadeo = falta alguno */
#define PIN_LED_RED     GPIO_NUM_22     /* alerta activa (10 s) */
#define PIN_BUZZER      GPIO_NUM_23
#define PIN_BTN_JOIN    GPIO_NUM_0      /* pulsar = abre la red Zigbee 180 s */

/* ---------------- parametros ---------------- */
#define NODE_TIMEOUT_MS     35000
#define TELEMETRY_MS        10000
#define ALERT_HIGH_PCT      90
#define ALERT_HIGH_RESET    80
#define TEMP_ALERT_X10      550         /* 55.0 C (N3 sin DHT11 reporta la temperatura del CHIP) */
#define TEMP_ALERT_RESET    500
#define ALERT_RATE_MS       15000       /* mismo codigo de alerta: minimo 15 s entre envios */
#define LOCAL_ALERT_MS      10000
#define MIRROR_MAX          32

typedef struct {
    bool     seen;
    bool     online;
    uint16_t short_addr;
    int64_t  last_ms;
} node_t;

static SemaphoreHandle_t s_mtx;
static node_t  s_n[2];                  /* 0 = N2 (acceso), 1 = N3 (salida) */
static int     s_occ, s_entries, s_exits;
static int     s_gate = GS_CLOSED;
static int16_t s_temp_x10 = INT16_MIN, s_hum_x10 = -1;
static bool    s_zb_up, s_wifi_up, s_cloud_up;
static bool    s_occ_dirty;
static int64_t s_last_save_ms;
static bool    s_high_alerted, s_full_alerted, s_temp_alerted;
static bool    s_n2_synced;

static uint8_t s_mirror[MIRROR_MAX][8];
static int     s_mirror_n;
static bool    s_mirror_dirty;
static int64_t s_mirror_ms;

static int64_t s_last_alert[40];        /* indice = codigo de alerta (kind-32) o 16+ para alertas propias */
static int64_t s_alert_start_ms = -100000;

enum { AL_FULL = 16, AL_HIGH, AL_NODE2, AL_NODE3, AL_TEMP };

/* ---- Estadisticas del dia (analitica de ocupacion por hora) ---- */
#define TZ_OFFSET_S   (-6 * 3600)      /* Ciudad de Mexico: UTC-6 (sin horario de verano). Cambialo si hace falta */
typedef struct {
    int32_t  day;                      /* dia local (epoch/86400) al que pertenecen los contadores */
    uint16_t in[24], out[24];          /* entradas / salidas por hora local */
    uint16_t peak;                     /* ocupacion maxima del dia */
    int8_t   peak_h;                   /* hora en que ocurrio */
} stats_t;
static stats_t s_st;
static bool    s_st_dirty, s_st_pub;
static int64_t s_st_save_ms, s_st_pub_ms;

static inline int64_t now_ms(void) { return esp_timer_get_time() / 1000; }
#define LOCK()   xSemaphoreTake(s_mtx, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(s_mtx)

static const char *GATE_NAME[] = { "CERRADA", "ABRIENDO", "ABIERTA", "CERRANDO" };

/* ======================= mini-JSON (solo lo que necesitan las ordenes) ======================= */
static bool js_str(const char *js, const char *key, char *out, size_t n)
{
    char pat[32];
    snprintf(pat, sizeof pat, "\"%s\"", key);
    const char *p = strstr(js, pat);
    if (!p) return false;
    p = strchr(p + strlen(pat), ':');
    if (!p) return false;
    p++;
    while (*p == ' ') p++;
    if (*p == '"') {
        p++;
        size_t i = 0;
        while (*p && *p != '"' && i < n - 1) out[i++] = *p++;
        out[i] = '\0';
        return true;
    }
    size_t i = 0;                                   /* numero o literal sin comillas */
    while (*p && *p != ',' && *p != '}' && *p != ' ' && i < n - 1) out[i++] = *p++;
    out[i] = '\0';
    return i > 0;
}

/* ======================= publicacion ======================= */
static void pub_event(const char *node, const char *type, const uint8_t *cred, int v1, int v2)
{
    char hex[17] = "";
    if (cred) pluma_cred_to_hex(cred, hex);
    char js[320];
    snprintf(js, sizeof js,
             "{\"ts\":%" PRId64 ",\"node\":\"%s\",\"type\":\"%s\",\"cred\":\"%s\",\"v1\":%d,\"v2\":%d,\"occ\":%d,\"cap\":%u}",
             wifi_mgr_epoch(), node, type, hex, v1, v2, s_occ, g_cfg.capacity);
    printf("CLOUD events %s\n", js);
    mqtt_mgr_pub("events", js, 1, false, true);
}

static void local_alert(void) { s_alert_start_ms = now_ms(); }

static void raise_alert(int rate_idx, const char *code, const char *node, const char *detail, const uint8_t *cred)
{
    int64_t t = now_ms();
    if (rate_idx >= 0 && rate_idx < 40) {
        if (t - s_last_alert[rate_idx] < ALERT_RATE_MS && s_last_alert[rate_idx] != 0) return;
        s_last_alert[rate_idx] = t;
    }
    char hex[17] = "";
    if (cred) pluma_cred_to_hex(cred, hex);
    char js[360];
    snprintf(js, sizeof js,
             "{\"ts\":%" PRId64 ",\"node\":\"%s\",\"code\":\"%s\",\"sev\":\"critica\",\"detail\":\"%s\",\"cred\":\"%s\",\"occ\":%d,\"cap\":%u}",
             wifi_mgr_epoch(), node, code, detail ? detail : "", hex, s_occ, g_cfg.capacity);
    ESP_LOGW(TAG, "ALERTA %s (%s) %s", code, node, detail ? detail : "");
    mqtt_mgr_pub("alerts", js, 1, false, true);
    local_alert();
}

static void pub_telemetry(void)
{
    char temp[16] = "null", hum[16] = "null";
    if (s_temp_x10 != INT16_MIN) snprintf(temp, sizeof temp, "%.1f", s_temp_x10 / 10.0);
    if (s_hum_x10 >= 0) snprintf(hum, sizeof hum, "%.1f", s_hum_x10 / 10.0);
    int pct = g_cfg.capacity ? (s_occ * 100) / g_cfg.capacity : 0;
    char js[420];
    snprintf(js, sizeof js,
             "{\"ts\":%" PRId64 ",\"occ\":%d,\"cap\":%u,\"pct\":%d,\"gate\":\"%s\",\"gate_n\":%d,\"temp\":%s,\"hum\":%s,"
             "\"n2\":%d,\"n3\":%d,\"zb\":%d,\"rssi\":%d,\"entries\":%d,\"exits\":%d,\"zb_drop\":%" PRIu32 ",\"heap\":%" PRIu32 ",\"up\":%" PRId64 "}",
             wifi_mgr_epoch(), s_occ, g_cfg.capacity, pct, GATE_NAME[s_gate], s_gate, temp, hum,
             s_n[0].online, s_n[1].online, s_zb_up, wifi_mgr_rssi(), s_entries, s_exits,
             pluma_link_dropped(), esp_get_free_heap_size(), now_ms() / 1000);
    mqtt_mgr_pub("telemetry", js, 0, false, false);
}

static void pub_stats(void)
{
    char js[420];
    int n = snprintf(js, sizeof js, "{\"ts\":%" PRId64 ",\"day\":%" PRId32 ",\"peak\":%u,\"peak_h\":%d,\"in\":[",
                     wifi_mgr_epoch(), s_st.day, s_st.peak, s_st.peak_h);
    for (int i = 0; i < 24; i++) n += snprintf(js + n, sizeof js - n, "%s%u", i ? "," : "", s_st.in[i]);
    n += snprintf(js + n, sizeof js - n, "],\"out\":[");
    for (int i = 0; i < 24; i++) n += snprintf(js + n, sizeof js - n, "%s%u", i ? "," : "", s_st.out[i]);
    snprintf(js + n, sizeof js - n, "]}");
    mqtt_mgr_pub("stats", js, 1, true, false);
}

/* Suma una entrada/salida en la hora local actual y actualiza el pico del dia */
static void stats_count(bool entered, bool left)
{
    int64_t e = wifi_mgr_epoch();
    if (!e) return;                                    /* sin hora (SNTP) no se puede clasificar */
    int64_t l = e + TZ_OFFSET_S;
    int32_t day = (int32_t)(l / 86400);
    int hour = (int)((l % 86400) / 3600);
    if (day != s_st.day) { memset(&s_st, 0, sizeof s_st); s_st.day = day; }
    if (entered && s_st.in[hour] < 65535) s_st.in[hour]++;
    if (left && s_st.out[hour] < 65535) s_st.out[hour]++;
    if (s_occ > s_st.peak) { s_st.peak = (uint16_t)s_occ; s_st.peak_h = (int8_t)hour; }
    s_st_dirty = true;
    s_st_pub = true;
}

static void stats_load(void)
{
    nvs_handle_t h;
    size_t sz = sizeof s_st;
    if (nvs_open("gwst", NVS_READONLY, &h) != ESP_OK) return;
    if (nvs_get_blob(h, "stats", &s_st, &sz) != ESP_OK || sz != sizeof s_st) memset(&s_st, 0, sizeof s_st);
    nvs_close(h);
}

static void stats_save(void)
{
    nvs_handle_t h;
    if (nvs_open("gwst", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_blob(h, "stats", &s_st, sizeof s_st);
    nvs_commit(h);
    nvs_close(h);
}

static void pub_whitelist(void)
{
    char js[MIRROR_MAX * 20 + 80];
    int n = snprintf(js, sizeof js, "{\"ts\":%" PRId64 ",\"count\":%d,\"ids\":[", wifi_mgr_epoch(), s_mirror_n);
    for (int i = 0; i < s_mirror_n; i++) {
        char hex[17];
        pluma_cred_to_hex(s_mirror[i], hex);
        n += snprintf(js + n, sizeof js - n, "%s\"%s\"", i ? "," : "", hex);
    }
    snprintf(js + n, sizeof js - n, "]}");
    mqtt_mgr_pub("whitelist", js, 1, true, false);
}

/* ======================= persistencia de ocupacion ======================= */
static void occ_load(void)
{
    nvs_handle_t h;
    if (nvs_open("gwst", NVS_READONLY, &h) != ESP_OK) return;
    uint16_t o = 0;
    uint32_t en = 0, ex = 0;
    nvs_get_u16(h, "occ", &o);
    nvs_get_u32(h, "ent", &en);
    nvs_get_u32(h, "ext", &ex);
    nvs_close(h);
    s_occ = o; s_entries = (int)en; s_exits = (int)ex;
}

static void occ_save(void)
{
    nvs_handle_t h;
    if (nvs_open("gwst", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u16(h, "occ", (uint16_t)s_occ);
    nvs_set_u32(h, "ent", (uint32_t)s_entries);
    nvs_set_u32(h, "ext", (uint32_t)s_exits);
    nvs_commit(h);
    nvs_close(h);
}

/* ======================= espejo de la lista blanca (la verdad vive en N2) ======================= */
static int mirror_find(const uint8_t *c)
{
    for (int i = 0; i < s_mirror_n; i++) if (memcmp(s_mirror[i], c, 8) == 0) return i;
    return -1;
}

static void mirror_add(const uint8_t *c)
{
    if (mirror_find(c) >= 0 || s_mirror_n >= MIRROR_MAX) return;
    memcpy(s_mirror[s_mirror_n++], c, 8);
    s_mirror_dirty = true; s_mirror_ms = now_ms();
}

static void mirror_del(const uint8_t *c)
{
    int i = mirror_find(c);
    if (i < 0) return;
    memcpy(s_mirror[i], s_mirror[s_mirror_n - 1], 8);
    s_mirror_n--;
    s_mirror_dirty = true; s_mirror_ms = now_ms();
}

/* ======================= ocupacion y umbrales ======================= */
static void occ_changed(void)
{
    s_occ_dirty = true;
    int cap = g_cfg.capacity ? g_cfg.capacity : 1;
    int pct = (s_occ * 100) / cap;
    if (s_occ >= cap) {
        if (!s_full_alerted) { s_full_alerted = true; raise_alert(AL_FULL, "ESTACIONAMIENTO_LLENO", "N1", "sin cajones disponibles", NULL); }
    } else {
        s_full_alerted = false;
    }
    if (pct >= ALERT_HIGH_PCT) {
        if (!s_high_alerted && s_occ < cap) { s_high_alerted = true; raise_alert(AL_HIGH, "OCUPACION_ALTA", "N1", "ocupacion >= 90%", NULL); }
    } else if (pct < ALERT_HIGH_RESET) {
        s_high_alerted = false;
    }
    pub_telemetry();
}

/* ======================= envio de ordenes a N2 ======================= */
static bool send_to_n2(uint8_t kind, const uint8_t *cred)
{
    if (!s_n[0].seen) return false;
    return pluma_link_send(s_n[0].short_addr, kind, cred, 0, 0, true) == ESP_OK;
}

/* ======================= mensajes Zigbee ======================= */
static void node_seen(int idx, uint16_t src)
{
    node_t *n = &s_n[idx];
    n->short_addr = src;
    n->last_ms = now_ms();
    n->seen = true;
    if (!n->online) {
        n->online = true;
        pub_event(idx == 0 ? "N2" : "N3", "NODO_CONECTADO", NULL, 0, 0);
        ESP_LOGI(TAG, "%s en linea (0x%04x)", idx == 0 ? "N2" : "N3", src);
    }
}

void gw_on_zb(uint16_t src, const pluma_msg_t *m)
{
    int idx = (m->node == PLUMA_NODE_ACCESS) ? 0 : (m->node == PLUMA_NODE_EXIT) ? 1 : -1;
    if (idx < 0) return;
    const char *nn = idx == 0 ? "N2" : "N3";
    const uint8_t *cred = NULL;
    static const uint8_t zero[8] = {0};
    if (memcmp(m->cred, zero, 8) != 0) cred = m->cred;

    LOCK();
    node_seen(idx, src);

    /* Primer contacto con N2 desde que arranco N1 (o N2 reinicio): se pide su lista blanca */
    if (idx == 0 && (!s_n2_synced || m->kind == PK_BOOT)) {
        s_n2_synced = true;
        s_mirror_n = 0;
        s_mirror_dirty = true; s_mirror_ms = now_ms();
        send_to_n2(PC_WL_DUMP, NULL);
    }

    switch (m->kind) {
    case PK_BOOT:
        pub_event(nn, "NODO_INICIADO", NULL, m->v1, m->v2);
        break;
    case PK_HEARTBEAT:
        if (idx == 0) s_gate = m->v1 >= 0 && m->v1 <= 3 ? m->v1 : s_gate;
        break;
    case PK_GATE_STATE:
        if (m->v1 >= 0 && m->v1 <= 3) s_gate = m->v1;
        pub_event(nn, "ESTADO_PLUMA", NULL, m->v1, 0);
        pub_telemetry();
        break;
    case PK_ACCESS_OK:
    case PK_ACCESS_DENIED:
    case PK_NO_VEHICLE_TMO:
    case PK_GATE_MANUAL:
        pub_event(nn, pluma_kind_name(m->kind), cred, m->v1, m->v2);
        break;
    case PK_VEHICLE_ENTERED:
        s_occ++; s_entries++;
        stats_count(true, false);
        pub_event(nn, "VEHICULO_ENTRO", NULL, 0, 0);
        occ_changed();
        break;
    case PK_EXIT_VEHICLE:
        if (s_occ > 0) s_occ--;
        s_exits++;
        stats_count(false, true);
        pub_event(nn, "VEHICULO_SALIO", NULL, m->v1, 0);
        occ_changed();
        break;
    case PK_TAG_ENROLLED:
        if (cred) mirror_add(cred);
        pub_event(nn, "TAG_REGISTRADO", cred, m->v1, m->v2);
        break;
    case PK_TAG_REMOVED:
        if (cred) mirror_del(cred);
        pub_event(nn, "TAG_ELIMINADO", cred, m->v1, m->v2);
        break;
    case PK_WL_ENTRY:
        if (cred) mirror_add(cred);
        break;
    case PK_TELEMETRY:
        s_temp_x10 = m->v1; s_hum_x10 = m->v2;
        if (s_temp_x10 >= TEMP_ALERT_X10 && !s_temp_alerted) {
            s_temp_alerted = true;
            char d[40]; snprintf(d, sizeof d, "temperatura %.1f C", s_temp_x10 / 10.0);
            raise_alert(AL_TEMP, "TEMPERATURA_ALTA", "N3", d, NULL);
        } else if (s_temp_x10 < TEMP_ALERT_RESET) {
            s_temp_alerted = false;
        }
        pub_telemetry();
        break;
    case PA_DENIED_REPEATED:
    case PA_GATE_FORCED:
    case PA_OBSTACLE_CLOSING:
    case PA_OPEN_TOO_LONG:
    case PA_EXIT_TAMPER: {
        char d[40];
        if (m->kind == PA_DENIED_REPEATED) snprintf(d, sizeof d, "%d intentos denegados en 60 s", m->v1);
        else                               snprintf(d, sizeof d, "distancia al sensor: %d cm", m->v1);
        raise_alert(m->kind - 32, pluma_kind_name(m->kind), nn, d, cred);
        break;
    }
    default:
        break;
    }
    UNLOCK();
}

void gw_on_zb_state(bool up) { s_zb_up = up; }
void gw_on_wifi(bool up) { s_wifi_up = up; }

void gw_on_cloud(bool connected)
{
    s_cloud_up = connected;
    if (connected) {
        LOCK();
        pub_whitelist();
        pub_telemetry();
        pub_stats();
        UNLOCK();
    }
}

/* ======================= ordenes (nube y BLE comparten estas funciones) ======================= */
static bool op_gate(bool open, char *msg, size_t n)
{
    if (!send_to_n2(open ? PC_GATE_OPEN : PC_GATE_CLOSE, NULL)) {
        snprintf(msg, n, "N2 aun no ha contactado al gateway");
        return false;
    }
    snprintf(msg, n, open ? "orden ABRIR enviada" : "orden CERRAR enviada");
    return true;
}

static bool op_cred(bool add, const char *hex, char *msg, size_t n)
{
    uint8_t c[8];
    if (!pluma_cred_from_hex(hex, c)) { snprintf(msg, n, "id invalido (16 hex)"); return false; }
    if (!send_to_n2(add ? PC_WL_ADD : PC_WL_DEL, c)) { snprintf(msg, n, "N2 aun no ha contactado al gateway"); return false; }
    snprintf(msg, n, add ? "alta enviada a N2" : "baja enviada a N2");
    return true;
}

static void op_set_occ(int v) { s_occ = v < 0 ? 0 : v; occ_changed(); }

static void cloud_ack(const char *op, bool ok, const char *msg)
{
    char js[200];
    snprintf(js, sizeof js, "{\"ts\":%" PRId64 ",\"op\":\"%s\",\"ok\":%s,\"msg\":\"%s\"}", wifi_mgr_epoch(), op, ok ? "true" : "false", msg);
    mqtt_mgr_pub("cmd/ack", js, 1, false, false);
}

void gw_cloud_cmd(const char *data, int len)
{
    char buf[200], op[20] = "", v[24] = "", id[24] = "", msg[80] = "";
    if (len <= 0 || len >= (int)sizeof buf) return;
    memcpy(buf, data, len);
    buf[len] = '\0';
    ESP_LOGI(TAG, "Orden de la nube: %s", buf);
    if (!js_str(buf, "op", op, sizeof op)) return;
    js_str(buf, "v", v, sizeof v);
    js_str(buf, "id", id, sizeof id);

    bool ok = true;
    LOCK();
    if (!strcmp(op, "gate"))          ok = op_gate(!strcmp(v, "open"), msg, sizeof msg);
    else if (!strcmp(op, "wl_add"))   ok = op_cred(true, id, msg, sizeof msg);
    else if (!strcmp(op, "wl_del"))   ok = op_cred(false, id, msg, sizeof msg);
    else if (!strcmp(op, "wl_dump"))  { ok = send_to_n2(PC_WL_DUMP, NULL); s_mirror_n = 0; snprintf(msg, sizeof msg, "volcado solicitado"); }
    else if (!strcmp(op, "occ_set"))  { op_set_occ(atoi(v)); snprintf(msg, sizeof msg, "ocupacion=%d", s_occ); }
    else if (!strcmp(op, "cap_set"))  { int c = atoi(v); if (c > 0 && c < 10000) { g_cfg.capacity = c; gw_cfg_save(); occ_changed(); snprintf(msg, sizeof msg, "capacidad=%d", c); } else { ok = false; snprintf(msg, sizeof msg, "valor invalido"); } }
    else if (!strcmp(op, "permit_join")) { ok = pluma_link_permit_join(PLUMA_PERMIT_JOIN_S); snprintf(msg, sizeof msg, ok ? "red Zigbee abierta %d s" : "Zigbee aun no forma la red (%d)", PLUMA_PERMIT_JOIN_S); }
    else { ok = false; snprintf(msg, sizeof msg, "orden desconocida"); }
    UNLOCK();
    cloud_ack(op, ok, msg);
}

void gw_status_text(char *out, size_t n)
{
    snprintf(out, n, "occ=%d/%u gate=%s wifi=%d mqtt=%d zb=%d n2=%d n3=%d rssi=%d wl=%d heap=%" PRIu32,
             s_occ, g_cfg.capacity, GATE_NAME[s_gate], s_wifi_up, s_cloud_up, s_zb_up,
             s_n[0].online, s_n[1].online, wifi_mgr_rssi(), s_mirror_n, esp_get_free_heap_size());
}

/* Comandos BLE: "OPEN", "CLOSE", "SSID=x", "PASS=x", "WIFI_APPLY", "MQTT_URI=...", "MQTT_USER=", "MQTT_PASS=",
 * "MQTT_APPLY", "CAP=n", "OCC=n", "JOIN", "WL_DUMP", "WL_ADD=hex", "WL_DEL=hex", "STATUS", "FACTORY", "REBOOT" */
static char s_new_ssid[33], s_new_pass[65];
static bool s_have_new_ssid;

extern void gw_apply_wifi(void);
extern void gw_apply_mqtt(void);

void gw_ble_cmd(const char *cmd, char *reply, size_t n)
{
    char key[16] = "";
    const char *val = "";
    const char *eq = strchr(cmd, '=');
    size_t kl = eq ? (size_t)(eq - cmd) : strlen(cmd);
    if (kl >= sizeof key) kl = sizeof key - 1;
    for (size_t i = 0; i < kl; i++) key[i] = (char)toupper((unsigned char)cmd[i]);
    key[kl] = '\0';
    if (eq) val = eq + 1;

    LOCK();
    if (!strcmp(key, "OPEN"))        op_gate(true, reply, n);
    else if (!strcmp(key, "CLOSE"))  op_gate(false, reply, n);
    else if (!strcmp(key, "STATUS")) gw_status_text(reply, n);
    else if (!strcmp(key, "JOIN"))   { if (pluma_link_permit_join(PLUMA_PERMIT_JOIN_S)) snprintf(reply, n, "red Zigbee abierta %d s", PLUMA_PERMIT_JOIN_S); else snprintf(reply, n, "Zigbee aun no forma la red"); }
    else if (!strcmp(key, "SSID"))   { strncpy(s_new_ssid, val, sizeof s_new_ssid - 1); s_have_new_ssid = true; snprintf(reply, n, "SSID guardado (falta PASS y WIFI_APPLY)"); }
    else if (!strcmp(key, "PASS"))   { strncpy(s_new_pass, val, sizeof s_new_pass - 1); snprintf(reply, n, "PASS recibido"); }
    else if (!strcmp(key, "WIFI_APPLY")) {
        if (!s_have_new_ssid) snprintf(reply, n, "primero SSID=...");
        else {
            strncpy(g_cfg.ssid, s_new_ssid, sizeof g_cfg.ssid - 1);
            strncpy(g_cfg.pass, s_new_pass, sizeof g_cfg.pass - 1);
            gw_cfg_save();
            gw_apply_wifi();
            snprintf(reply, n, "conectando a %s...", g_cfg.ssid);
        }
    }
    else if (!strcmp(key, "MQTT_URI"))  { strncpy(g_cfg.mqtt_uri, val, sizeof g_cfg.mqtt_uri - 1); snprintf(reply, n, "URI guardada"); }
    else if (!strcmp(key, "MQTT_USER")) { strncpy(g_cfg.mqtt_user, val, sizeof g_cfg.mqtt_user - 1); snprintf(reply, n, "usuario guardado"); }
    else if (!strcmp(key, "MQTT_PASS")) { strncpy(g_cfg.mqtt_pass, val, sizeof g_cfg.mqtt_pass - 1); snprintf(reply, n, "contrasena guardada"); }
    else if (!strcmp(key, "MQTT_APPLY")) { gw_cfg_save(); gw_apply_mqtt(); snprintf(reply, n, "reconectando MQTT..."); }
    else if (!strcmp(key, "CAP"))    { int c = atoi(val); if (c > 0 && c < 10000) { g_cfg.capacity = c; gw_cfg_save(); occ_changed(); snprintf(reply, n, "capacidad=%d", c); } else snprintf(reply, n, "valor invalido"); }
    else if (!strcmp(key, "OCC"))    { op_set_occ(atoi(val)); snprintf(reply, n, "ocupacion=%d", s_occ); }
    else if (!strcmp(key, "STATS_RESET")) { memset(&s_st, 0, sizeof s_st); s_st_dirty = s_st_pub = true; snprintf(reply, n, "estadisticas del dia en cero"); }
    else if (!strcmp(key, "WL_DUMP")) { s_mirror_n = 0; snprintf(reply, n, send_to_n2(PC_WL_DUMP, NULL) ? "volcado solicitado" : "N2 sin contacto"); }
    else if (!strcmp(key, "WL_ADD")) op_cred(true, val, reply, n);
    else if (!strcmp(key, "WL_DEL")) op_cred(false, val, reply, n);
    else if (!strcmp(key, "FACTORY")) { gw_cfg_factory_reset(); snprintf(reply, n, "config borrada, reiniciando"); UNLOCK(); vTaskDelay(pdMS_TO_TICKS(800)); esp_restart(); }
    else if (!strcmp(key, "REBOOT")) { snprintf(reply, n, "reiniciando"); UNLOCK(); vTaskDelay(pdMS_TO_TICKS(800)); esp_restart(); }
    else snprintf(reply, n, "?: OPEN CLOSE STATUS JOIN SSID= PASS= WIFI_APPLY MQTT_URI= MQTT_USER= MQTT_PASS= MQTT_APPLY CAP= OCC= WL_DUMP WL_ADD= WL_DEL= REBOOT FACTORY");
    UNLOCK();
}

/* ======================= tarea periodica (1 s para supervision, 100 ms para LEDs) ======================= */
static void gw_task(void *arg)
{
    int64_t last_tel = 0, last_ble = 0, last_blink = 0;
    int btn_prev = 1;
    bool blink = false;

    for (;;) {
        int64_t t = now_ms();

        /* boton: abrir red Zigbee */
        int btn = gpio_get_level(PIN_BTN_JOIN);
        if (btn_prev == 1 && btn == 0) {
            if (pluma_link_permit_join(PLUMA_PERMIT_JOIN_S)) ESP_LOGI(TAG, "Red Zigbee abierta %d s (boton)", PLUMA_PERMIT_JOIN_S);
            else ESP_LOGW(TAG, "Boton: la red Zigbee NO esta formada todavia");
        }
        btn_prev = btn;

        if (t - last_blink >= 400) { blink = !blink; last_blink = t; }

        LOCK();
        /* supervision de nodos */
        for (int i = 0; i < 2; i++) {
            if (s_n[i].online && (t - s_n[i].last_ms) > NODE_TIMEOUT_MS) {
                s_n[i].online = false;
                pub_event(i == 0 ? "N2" : "N3", "NODO_DESCONECTADO", NULL, 0, 0);
                raise_alert(i == 0 ? AL_NODE2 : AL_NODE3, "NODO_DESCONECTADO", i == 0 ? "N2" : "N3", "sin latidos > 35 s", NULL);
            }
        }
        if (t - last_tel >= TELEMETRY_MS) { pub_telemetry(); last_tel = t; }
        if (s_occ_dirty && t - s_last_save_ms > 5000) { occ_save(); s_occ_dirty = false; s_last_save_ms = t; }
        if (s_mirror_dirty && t - s_mirror_ms > 2000) { pub_whitelist(); s_mirror_dirty = false; }
        if (s_st_pub && t - s_st_pub_ms > 5000) { pub_stats(); s_st_pub = false; s_st_pub_ms = t; }
        if (s_st_dirty && t - s_st_save_ms > 60000) { stats_save(); s_st_dirty = false; s_st_save_ms = t; }
        bool n_ok = s_n[0].online && s_n[1].online;
        UNLOCK();

        if (t - last_ble >= 5000) { ble_gw_notify_status(); last_ble = t; }

        /* indicadores locales */
        gpio_set_level(PIN_LED_GREEN, s_cloud_up ? 1 : (s_wifi_up ? blink : 0));
        gpio_set_level(PIN_LED_YELLOW, !s_zb_up ? ((t / 100) % 10 == 0) : (n_ok ? 1 : blink));   /* destello corto = Zigbee aun no formo la red */
        int64_t since = t - s_alert_start_ms;
        bool alert_on = since >= 0 && since < LOCAL_ALERT_MS;
        gpio_set_level(PIN_LED_RED, alert_on ? blink : 0);
        gpio_set_level(PIN_BUZZER, (since >= 0 && since < 1200 && ((since / 150) % 2) == 0) ? 1 : 0);

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void gw_init(void)
{
    s_mtx = xSemaphoreCreateMutex();
    gpio_config_t out = {
        .pin_bit_mask = (1ULL << PIN_LED_GREEN) | (1ULL << PIN_LED_YELLOW) | (1ULL << PIN_LED_RED) | (1ULL << PIN_BUZZER),
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&out);
    gpio_config_t in = { .pin_bit_mask = 1ULL << PIN_BTN_JOIN, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&in);
    /* Autoprueba: los 3 LEDs y el buzzer encienden 600 ms para confirmar que el gateway arranco */
    gpio_set_level(PIN_LED_GREEN, 1); gpio_set_level(PIN_LED_YELLOW, 1); gpio_set_level(PIN_LED_RED, 1);
    gpio_set_level(PIN_BUZZER, 1);
    vTaskDelay(pdMS_TO_TICKS(150));
    gpio_set_level(PIN_BUZZER, 0);
    vTaskDelay(pdMS_TO_TICKS(450));
    gpio_set_level(PIN_LED_GREEN, 0); gpio_set_level(PIN_LED_YELLOW, 0); gpio_set_level(PIN_LED_RED, 0);
    occ_load();
    stats_load();
    ESP_LOGI(TAG, "Ocupacion restaurada: %d (entradas %d, salidas %d)", s_occ, s_entries, s_exits);
    xTaskCreate(gw_task, "gw", 4096, NULL, 4, NULL);
}
