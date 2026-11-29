#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "driver/temperature_sensor.h"

#include "config.h"
#include "hcsr04.h"
#include "dht11.h"
#include "pluma_link.h"

static const char *TAG = "pluma-n3";

static volatile bool s_link_up;
static volatile bool s_tamper;
static volatile int  s_dist_cm = 999;
static temperature_sensor_handle_t s_tsens;

static inline int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

static void leds(bool r, bool y, bool g)
{
    gpio_set_level(PIN_LED_RED, r);
    gpio_set_level(PIN_LED_YELLOW, y);
    gpio_set_level(PIN_LED_GREEN, g);
}

static void emit(uint8_t kind, int16_t v1, int16_t v2, bool reliable)
{
    printf("EVT {\"t_ms\":%" PRId64 ",\"kind\":\"%s\",\"v1\":%d,\"v2\":%d,\"readPoint\":\"" READ_POINT "\",\"node\":\"N3\"}\n",
           now_ms(), pluma_kind_name(kind), v1, v2);
    if (pluma_link_send(PLUMA_COORD_SHORT, kind, NULL, v1, v2, reliable) != ESP_OK) {
        ESP_LOGW(TAG, "Cola Zigbee llena, evento %s perdido", pluma_kind_name(kind));
    }
}

static void on_link_state(bool up) { s_link_up = up; }

/* N3 no recibe ordenes: solo ACKs, que maneja pluma_link */
static void on_link_rx(uint16_t src, const pluma_msg_t *m)
{
    (void)src;
    ESP_LOGW(TAG, "Mensaje inesperado kind=%u", m->kind);
}

/* ======================= Sensores ======================= */
static int median3(int a, int b, int c)
{
    if (a > b) { int t = a; a = b; b = t; }
    if (b > c) { int t = b; b = c; c = t; }
    if (a > b) { int t = a; a = b; b = t; }
    return b;
}

static int read_distance_cm(void)
{
    int d[3];
    for (int i = 0; i < 3; i++) {
        int v = hcsr04_read_cm();
        d[i] = (v < 0) ? 999 : v;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return median3(d[0], d[1], d[2]);
}

static void flash_green(void)
{
    leds(0, 0, 1);
    vTaskDelay(pdMS_TO_TICKS(250));
    leds(0, 0, 0);
}


static void sensor_task(void *arg)
{
    int near_cnt = 0, far_cnt = 0, tilt_cnt = 0;
    bool present = false;
    int64_t present_since = 0, clear_since = 0, last_exit = -100000, last_tamper = -100000;
    int btn_prev = 1;
    int64_t last_btn = 0;

    vTaskDelay(pdMS_TO_TICKS(500));
    int rest_level = gpio_get_level(PIN_TILT);
    ESP_LOGI(TAG, "Tilt switch: nivel de reposo = %d", rest_level);

    for (;;) {
        int dist = read_distance_cm();
        s_dist_cm = dist;
        int64_t now = now_ms();

        if (dist < PRESENCE_CM) { near_cnt++; far_cnt = 0; }
        else                    { far_cnt++;  near_cnt = 0; }

        if (!present && near_cnt >= PRESENCE_DEBOUNCE) {
            present = true;
            present_since = now;
            clear_since = 0;
        } else if (present && far_cnt >= PRESENCE_DEBOUNCE) {
            if (clear_since == 0) clear_since = now;
            if (now - clear_since >= EXIT_CLEAR_MS) {
                if ((clear_since - present_since) >= EXIT_MIN_PRESENT_MS && (now - last_exit) >= EXIT_REFRACTORY_MS) {
                    emit(PK_EXIT_VEHICLE, (int16_t)dist, 0, true);
                    last_exit = now;
                    flash_green();
                }
                present = false;
            }
        } else if (present && near_cnt >= PRESENCE_DEBOUNCE) {
            clear_since = 0;                    /* volvio a haber objeto: sigue cruzando */
        }

        /* Boton de respaldo / demo */
        int btn = gpio_get_level(PIN_BTN_EXIT);
        if (btn_prev == 1 && btn == 0 && (now - last_btn) > BTN_DEBOUNCE_MS) {
            last_btn = now;
            emit(PK_EXIT_VEHICLE, -1, 0, true);
            flash_green();
        }
        btn_prev = btn;

        /* Forzamiento (tilt) */
        if (gpio_get_level(PIN_TILT) != rest_level) { if (tilt_cnt < 10) tilt_cnt++; }
        else                                         { tilt_cnt = 0; }
        s_tamper = (tilt_cnt >= 3);
        if (s_tamper) {
            leds(1, 0, 0);
            if ((now - last_tamper) > TAMPER_REPEAT_MS) {
                emit(PA_EXIT_TAMPER, (int16_t)dist, 0, true);
                last_tamper = now;
            }
        } else if (!present) {
            leds(0, 0, 0);
        }

        vTaskDelay(pdMS_TO_TICKS(SENSOR_PERIOD_MS));
    }
}

static void read_environment(int16_t *t_x10, int16_t *h_x10)
{
    *t_x10 = INT16_MIN;
    *h_x10 = -1;
#if USE_DHT11
    int t, h;
    if (dht11_read(PIN_DHT11, &t, &h) == ESP_OK) {
        *t_x10 = (int16_t)t;
        *h_x10 = (int16_t)h;
        return;
    }
    ESP_LOGW(TAG, "DHT11 sin lectura; uso temperatura del chip");
#endif
    float c = 0;
    if (s_tsens && temperature_sensor_get_celsius(s_tsens, &c) == ESP_OK) {
        *t_x10 = (int16_t)(c * 10.0f);       /* temperatura del chip, no ambiente */
    }
}

static void telemetry_task(void *arg)
{
    bool boot_sent = false;
    int64_t last_hb = 0, last_tel = -TELEMETRY_MS;
    for (;;) {
        if (!s_link_up) {
            boot_sent = false;
        } else {
            int64_t now = now_ms();
            if (!boot_sent) {
                emit(PK_BOOT, 0, 0, true);
                boot_sent = true;
                last_hb = now;
            } else if (now - last_hb >= HEARTBEAT_MS) {
                emit(PK_HEARTBEAT, s_tamper ? 1 : 0, 0, false);
                last_hb = now;
            }
            if (now - last_tel >= TELEMETRY_MS) {
                int16_t t, h;
                read_environment(&t, &h);
                if (t != INT16_MIN) emit(PK_TELEMETRY, t, h, false);
                last_tel = now;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void app_main(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);

    gpio_config_t out = {
        .pin_bit_mask = (1ULL << PIN_LED_RED) | (1ULL << PIN_LED_GREEN) | (1ULL << PIN_LED_YELLOW),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&out));
    gpio_config_t in = {
        .pin_bit_mask = (1ULL << PIN_TILT) | (1ULL << PIN_BTN_EXIT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&in));
    leds(0, 1, 0);                              /* amarillo = buscando red */

    ESP_ERROR_CHECK(hcsr04_init(PIN_HCSR04_TRIG, PIN_HCSR04_ECHO));

    temperature_sensor_config_t tc = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
    if (temperature_sensor_install(&tc, &s_tsens) == ESP_OK) {
        temperature_sensor_enable(s_tsens);
    } else {
        s_tsens = NULL;
        ESP_LOGW(TAG, "Sensor de temperatura del chip no disponible");
    }

    /* Zigbee (nodo final): se une a la red que forma el gateway N1 */
    ESP_ERROR_CHECK(pluma_link_start(PLUMA_ROLE_END_DEVICE, PLUMA_NODE_EXIT, on_link_rx, on_link_state));

    ESP_LOGI(TAG, "=== Nodo de Salida listo ===");
    xTaskCreate(sensor_task,    "sensor", 4096, NULL, 4, NULL);
    xTaskCreate(telemetry_task, "telem",  4096, NULL, 3, NULL);
}
