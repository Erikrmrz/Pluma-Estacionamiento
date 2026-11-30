/*
 * PLUMA DE ESTACIONAMIENTO - GATEWAY (N1)  |  ESP32-C6 + ESP-IDF 6.1
 * Zigbee COORDINADOR + Wi-Fi (MQTT/TLS, SNTP) + BLE GATT (aprovisionamiento y control)
 *
 * Aviso: Wi-Fi STA + Zigbee coordinador comparten UNA radio en el ESP32-C6. Espressif lo
 * documenta como "soportado, rendimiento inestable"; por eso toda la mensajeria Zigbee
 * de este proyecto lleva ACK de aplicacion + reintentos (pluma_link).
 */
#include <stdio.h>
#include "esp_log.h"
#include "nvs_flash.h"
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "gw_cfg.h"
#include "wifi_mgr.h"
#include "mqtt_mgr.h"
#include "ble_gw.h"
#include "pluma_link.h"
#include "gateway.h"

static const char *TAG = "pluma-n1";

void gw_apply_wifi(void) { wifi_mgr_connect(g_cfg.ssid, g_cfg.pass); }
void gw_apply_mqtt(void) { mqtt_mgr_start(&g_cfg, gw_cloud_cmd, gw_on_cloud); }

static void on_ip(bool got_ip)
{
    gw_on_wifi(got_ip);
    if (got_ip) gw_apply_mqtt();
}

void app_main(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);

    gw_cfg_load();
    gw_init();
    wifi_mgr_init(on_ip);
    ESP_ERROR_CHECK(pluma_link_start(PLUMA_ROLE_COORDINATOR, PLUMA_NODE_GW, gw_on_zb, gw_on_zb_state));
    /* Deja que Zigbee forme/restaure la red ANTES de ocupar la radio con Wi-Fi y BLE (max 30 s) */
    for (int i = 0; i < 300 && !pluma_link_is_up(); i++) vTaskDelay(pdMS_TO_TICKS(100));
    ESP_LOGI(TAG, "Zigbee %s; arrancando BLE y Wi-Fi", pluma_link_is_up() ? "listo" : "SIN RED (sigue reintentando)");
    ble_gw_start(CONFIG_PLUMA_BLE_NAME, CONFIG_PLUMA_BLE_PASSKEY, gw_ble_cmd, gw_status_text);
    gw_apply_wifi();

    ESP_LOGI(TAG, "=== Gateway N1 iniciado ===");
}
