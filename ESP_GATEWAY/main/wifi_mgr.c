#include "wifi_mgr.h"
#include <string.h>
#include <time.h>
#include "esp_wifi.h"
#include "sdkconfig.h"
#if CONFIG_ESP_COEX_SW_COEXIST_ENABLE
#include "esp_coexist.h"
#endif
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/timers.h"

static const char *TAG = "wifi";
static wifi_ip_cb_t s_cb;
static volatile bool s_connected;
static bool s_have_creds;
static int s_backoff_s = 1;
static TimerHandle_t s_retry;
static bool s_sntp_started;

static void retry_cb(TimerHandle_t t)
{
    (void)t;
    if (s_have_creds) esp_wifi_connect();
}

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        if (s_have_creds) esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *d = data;
        ESP_LOGW(TAG, "Desconectado (motivo %d). Reintento en %d s", d->reason, s_backoff_s);
        if (s_connected) { s_connected = false; if (s_cb) s_cb(false); }
        if (s_have_creds) {
            xTimerChangePeriod(s_retry, pdMS_TO_TICKS(s_backoff_s * 1000), 0);
            if (s_backoff_s < 30) s_backoff_s *= 2;
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = data;
        ESP_LOGI(TAG, "IP obtenida: " IPSTR, IP2STR(&e->ip_info.ip));
        s_backoff_s = 1;
        s_connected = true;
        if (!s_sntp_started) {
            esp_sntp_config_t sc = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
            if (esp_netif_sntp_init(&sc) == ESP_OK) s_sntp_started = true;
        }
        if (s_cb) s_cb(true);
    }
}

void wifi_mgr_init(wifi_ip_cb_t cb)
{
    s_cb = cb;
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));      /* las credenciales las guarda gw_cfg */
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_MIN_MODEM));          /* obligatorio para convivir con Zigbee/BLE */
#if CONFIG_ESP_COEX_SW_COEXIST_ENABLE
    /* SIN esto la radio se queda con Wi-Fi y el coordinador Zigbee no responde a N2/N3
     * (igual que examples/zigbee_gateway de esp-zigbee-sdk) */
    esp_coex_wifi_i154_enable();
#endif
    s_retry = xTimerCreate("wifi_retry", pdMS_TO_TICKS(1000), pdFALSE, NULL, retry_cb);
    ESP_ERROR_CHECK(esp_wifi_start());
}

void wifi_mgr_connect(const char *ssid, const char *pass)
{
    if (!ssid || !ssid[0]) {
        s_have_creds = false;
        ESP_LOGW(TAG, "Sin SSID: configura por BLE (SSID=..., PASS=..., WIFI_APPLY)");
        return;
    }
    wifi_config_t wc = { 0 };
    strncpy((char *)wc.sta.ssid, ssid, sizeof wc.sta.ssid - 1);
    if (pass) strncpy((char *)wc.sta.password, pass, sizeof wc.sta.password - 1);
    wc.sta.threshold.authmode = (pass && pass[0]) ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    wc.sta.pmf_cfg.capable = true;
    wc.sta.pmf_cfg.required = false;
    s_have_creds = true;
    s_backoff_s = 1;
    esp_wifi_disconnect();
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    ESP_LOGI(TAG, "Conectando a '%s'...", ssid);
    esp_wifi_connect();
}

bool wifi_mgr_connected(void) { return s_connected; }

int wifi_mgr_rssi(void)
{
    wifi_ap_record_t ap;
    return (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) ? ap.rssi : 0;
}

int64_t wifi_mgr_epoch(void)
{
    time_t now = 0;
    time(&now);
    return (now > 1700000000) ? (int64_t)now : 0;      /* antes de sincronizar el reloj marca 1970 */
}
