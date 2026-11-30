#include "mqtt_mgr.h"
#include <stdio.h>
#include <string.h>
#include "mqtt_client.h"
#include "esp_crt_bundle.h"
#include "esp_log.h"
#include "esp_mac.h"

static const char *TAG = "mqtt";
static esp_mqtt_client_handle_t s_cli;
static volatile bool s_conn;
static mqtt_cmd_cb_t s_cmd_cb;
static mqtt_state_cb_t s_st_cb;
static char s_root[48];
static char s_topic_status[96], s_topic_cmd[96], s_client_id[32];
static char s_uri[129], s_user[65], s_pass[65];

static void on_mqtt(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    esp_mqtt_event_handle_t ev = data;
    switch ((esp_mqtt_event_id_t)id) {
    case MQTT_EVENT_CONNECTED:
        ESP_LOGI(TAG, "Conectado al broker");
        s_conn = true;
        esp_mqtt_client_publish(s_cli, s_topic_status, "online", 0, 1, 1);
        esp_mqtt_client_subscribe(s_cli, s_topic_cmd, 1);
        if (s_st_cb) s_st_cb(true);
        break;
    case MQTT_EVENT_DISCONNECTED:
        if (s_conn) ESP_LOGW(TAG, "Desconectado del broker");
        s_conn = false;
        if (s_st_cb) s_st_cb(false);
        break;
    case MQTT_EVENT_DATA:
        /* las ordenes son JSON cortos: se aceptan solo si llegan en un fragmento */
        if (ev->current_data_offset == 0 && ev->data_len == ev->total_data_len && s_cmd_cb) {
            s_cmd_cb(ev->data, ev->data_len);
        }
        break;
    case MQTT_EVENT_ERROR:
        if (ev->error_handle && ev->error_handle->error_type == MQTT_ERROR_TYPE_CONNECTION_REFUSED) {
            ESP_LOGE(TAG, "Broker rechazo la conexion (usuario/contrasena?) codigo=%d",
                     ev->error_handle->connect_return_code);
        } else {
            ESP_LOGW(TAG, "Error MQTT/TLS (revisa URI, hora y red)");
        }
        break;
    default:
        break;
    }
}

void mqtt_mgr_start(const gw_cfg_t *cfg, mqtt_cmd_cb_t cmd_cb, mqtt_state_cb_t st_cb)
{
    if (s_cli) mqtt_mgr_stop();
    if (!cfg->mqtt_uri[0] || strstr(cfg->mqtt_uri, "CAMBIAR")) {
        ESP_LOGW(TAG, "Broker MQTT sin configurar (MQTT_URI=... por BLE o menuconfig)");
        return;
    }
    s_cmd_cb = cmd_cb;
    s_st_cb = st_cb;
    strncpy(s_root, cfg->root, sizeof s_root - 1);
    strncpy(s_uri, cfg->mqtt_uri, sizeof s_uri - 1);
    strncpy(s_user, cfg->mqtt_user, sizeof s_user - 1);
    strncpy(s_pass, cfg->mqtt_pass, sizeof s_pass - 1);
    snprintf(s_topic_status, sizeof s_topic_status, "%s/status", s_root);
    snprintf(s_topic_cmd, sizeof s_topic_cmd, "%s/cmd", s_root);

    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(s_client_id, sizeof s_client_id, "pluma-gw-%02x%02x%02x", mac[3], mac[4], mac[5]);

    esp_mqtt_client_config_t mc = {
        .broker.address.uri = s_uri,
        .broker.verification.crt_bundle_attach = esp_crt_bundle_attach,
        .credentials.username = s_user[0] ? s_user : NULL,
        .credentials.client_id = s_client_id,
        .credentials.authentication.password = s_pass[0] ? s_pass : NULL,
        .session.keepalive = 30,
        .session.last_will = { .topic = s_topic_status, .msg = "offline", .qos = 1, .retain = 1 },
        .network.reconnect_timeout_ms = 5000,
        .buffer.size = 1536,
        .buffer.out_size = 1536,
    };
    s_cli = esp_mqtt_client_init(&mc);
    esp_mqtt_client_register_event(s_cli, ESP_EVENT_ANY_ID, on_mqtt, NULL);
    esp_mqtt_client_start(s_cli);
    ESP_LOGI(TAG, "Conectando a %s como %s", s_uri, s_client_id);
}

void mqtt_mgr_stop(void)
{
    if (!s_cli) return;
    esp_mqtt_client_stop(s_cli);
    esp_mqtt_client_destroy(s_cli);
    s_cli = NULL;
    s_conn = false;
}

bool mqtt_mgr_connected(void) { return s_conn; }

void mqtt_mgr_pub(const char *suffix, const char *payload, int qos, bool retain, bool store)
{
    if (!s_cli) return;
    char topic[96];
    snprintf(topic, sizeof topic, "%s/%s", s_root, suffix);
    if (store && qos > 0) {
        esp_mqtt_client_enqueue(s_cli, topic, payload, 0, qos, retain, true);   /* sobrevive a desconexiones */
    } else if (s_conn) {
        esp_mqtt_client_publish(s_cli, topic, payload, 0, qos, retain);
    }
}
