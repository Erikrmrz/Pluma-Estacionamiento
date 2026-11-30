#include "gw_cfg.h"
#include <string.h>
#include "nvs.h"
#include "esp_log.h"
#include "sdkconfig.h"

#define NS "gwcfg"
gw_cfg_t g_cfg;
static const char *TAG = "gw_cfg";

static void get_str(nvs_handle_t h, const char *k, char *dst, size_t n, const char *def)
{
    size_t len = n;
    if (!h || nvs_get_str(h, k, dst, &len) != ESP_OK) {
        strncpy(dst, def, n - 1);
        dst[n - 1] = '\0';
    }
}

void gw_cfg_load(void)
{
    nvs_handle_t h = 0;
    if (nvs_open(NS, NVS_READONLY, &h) != ESP_OK) h = 0;
    get_str(h, "ssid",  g_cfg.ssid,      sizeof g_cfg.ssid,      CONFIG_PLUMA_WIFI_SSID);
    get_str(h, "pass",  g_cfg.pass,      sizeof g_cfg.pass,      CONFIG_PLUMA_WIFI_PASS);
    get_str(h, "uri",   g_cfg.mqtt_uri,  sizeof g_cfg.mqtt_uri,  CONFIG_PLUMA_MQTT_URI);
    get_str(h, "muser", g_cfg.mqtt_user, sizeof g_cfg.mqtt_user, CONFIG_PLUMA_MQTT_USER);
    get_str(h, "mpass", g_cfg.mqtt_pass, sizeof g_cfg.mqtt_pass, CONFIG_PLUMA_MQTT_PASS);
    get_str(h, "root",  g_cfg.root,      sizeof g_cfg.root,      CONFIG_PLUMA_TOPIC_ROOT);
    uint16_t cap = CONFIG_PLUMA_CAPACITY;
    if (h) nvs_get_u16(h, "cap", &cap);
    g_cfg.capacity = cap ? cap : CONFIG_PLUMA_CAPACITY;
    if (h) nvs_close(h);
    ESP_LOGI(TAG, "Wi-Fi SSID='%s'  MQTT=%s  raiz=%s  capacidad=%u",
             g_cfg.ssid, g_cfg.mqtt_uri, g_cfg.root, g_cfg.capacity);
}

esp_err_t gw_cfg_save(void)
{
    nvs_handle_t h;
    esp_err_t e = nvs_open(NS, NVS_READWRITE, &h);
    if (e != ESP_OK) return e;
    nvs_set_str(h, "ssid", g_cfg.ssid);
    nvs_set_str(h, "pass", g_cfg.pass);
    nvs_set_str(h, "uri", g_cfg.mqtt_uri);
    nvs_set_str(h, "muser", g_cfg.mqtt_user);
    nvs_set_str(h, "mpass", g_cfg.mqtt_pass);
    nvs_set_str(h, "root", g_cfg.root);
    nvs_set_u16(h, "cap", g_cfg.capacity);
    e = nvs_commit(h);
    nvs_close(h);
    return e;
}

void gw_cfg_factory_reset(void)
{
    nvs_handle_t h;
    if (nvs_open(NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_all(h);
        nvs_commit(h);
        nvs_close(h);
    }
}
