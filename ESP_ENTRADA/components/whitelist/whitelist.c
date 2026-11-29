#include "whitelist.h"
#include <string.h>
#include "nvs.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#define NS        "pluma"
#define KEY_LIST  "wl2"          /* v2: credenciales de 8 bytes (hash). La v1 guardaba UID en crudo */
#define KEY_CNT   "wl2_cnt"

static const char *TAG = "whitelist";
static uint8_t s_list[WL_MAX][WL_CRED_LEN];
static uint8_t s_count;
static SemaphoreHandle_t s_mtx;

static esp_err_t save(void)
{
    nvs_handle_t h;
    esp_err_t e = nvs_open(NS, NVS_READWRITE, &h);
    if (e != ESP_OK) return e;
    e = nvs_set_blob(h, KEY_LIST, s_list, sizeof s_list);
    if (e == ESP_OK) e = nvs_set_u8(h, KEY_CNT, s_count);
    if (e == ESP_OK) e = nvs_commit(h);
    nvs_close(h);
    return e;
}

esp_err_t wl_init(void)
{
    s_mtx = xSemaphoreCreateMutex();
    if (!s_mtx) return ESP_ERR_NO_MEM;
    memset(s_list, 0, sizeof s_list);
    s_count = 0;

    nvs_handle_t h;
    esp_err_t e = nvs_open(NS, NVS_READWRITE, &h);
    if (e != ESP_OK) return e;

    size_t size = sizeof s_list;
    uint8_t cnt = 0;
    if (nvs_get_u8(h, KEY_CNT, &cnt) == ESP_OK &&
        nvs_get_blob(h, KEY_LIST, s_list, &size) == ESP_OK &&
        size == sizeof s_list && cnt <= WL_MAX) {
        s_count = cnt;
    } else {
        memset(s_list, 0, sizeof s_list);
        s_count = 0;
        ESP_LOGW(TAG, "Lista blanca vacia (primer arranque)");
    }
    nvs_close(h);
    ESP_LOGI(TAG, "%u credenciales registradas", s_count);
    return ESP_OK;
}

static int find(const uint8_t cred[WL_CRED_LEN])
{
    for (int i = 0; i < s_count; i++) {
        if (memcmp(s_list[i], cred, WL_CRED_LEN) == 0) return i;
    }
    return -1;
}

bool wl_contains(const uint8_t cred[WL_CRED_LEN])
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    bool r = find(cred) >= 0;
    xSemaphoreGive(s_mtx);
    return r;
}

esp_err_t wl_add(const uint8_t cred[WL_CRED_LEN])
{
    esp_err_t e = ESP_OK;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (find(cred) >= 0) { xSemaphoreGive(s_mtx); return ESP_OK; }
    if (s_count >= WL_MAX) { xSemaphoreGive(s_mtx); return ESP_ERR_NO_MEM; }
    memcpy(s_list[s_count++], cred, WL_CRED_LEN);
    e = save();
    xSemaphoreGive(s_mtx);
    return e;
}

esp_err_t wl_remove(const uint8_t cred[WL_CRED_LEN])
{
    esp_err_t e;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    int i = find(cred);
    if (i < 0) { xSemaphoreGive(s_mtx); return ESP_ERR_NOT_FOUND; }
    memcpy(s_list[i], s_list[s_count - 1], WL_CRED_LEN);
    memset(s_list[s_count - 1], 0, WL_CRED_LEN);
    s_count--;
    e = save();
    xSemaphoreGive(s_mtx);
    return e;
}

int wl_count(void) { return s_count; }

bool wl_get(int idx, uint8_t cred[WL_CRED_LEN])
{
    bool ok = false;
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (idx >= 0 && idx < s_count) { memcpy(cred, s_list[idx], WL_CRED_LEN); ok = true; }
    xSemaphoreGive(s_mtx);
    return ok;
}
