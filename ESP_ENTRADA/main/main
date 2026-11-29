/*
 * PLUMA DE ESTACIONAMIENTO - NODO DE ACCESO (N2)  |  ESP32-C6 + ESP-IDF 6.1
 * Rol Zigbee: ROUTER (alimentado de forma permanente)
 *
 * Tareas:
 *   rfid_task      : sondea el PN532 y envia los UID leidos a una cola
 *   sensor_task    : HC-SR04 (presencia de vehiculo) + tilt switch (forzamiento)
 *   gate_task      : maquina de estados de la pluma, lista blanca, alertas y UI
 *   heartbeat_task : latido periodico y aviso de arranque al gateway
 *   (link)         : pluma_link -> Zigbee, ACK y reintentos hacia N1
 *
 * Seguridad: el UID real nunca sale del nodo. Hacia el gateway/nube solo viaja
 * cred = SHA-256(CRED_KEY || UID) truncado a 8 bytes (16 caracteres hex).
 */
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "psa/crypto.h"

#include "config.h"
#include "pn532.h"
#include "servo.h"
#include "hcsr04.h"
#include "whitelist.h"
#include "pluma_link.h"

static const char *TAG = "pluma-n2";

typedef enum { ST_CERRADA, ST_ABRIENDO, ST_ABIERTA, ST_CERRANDO } gate_state_t;
static const char *ST_NAME[] = { "CERRADA", "ABRIENDO", "ABIERTA", "CERRANDO" };

static QueueHandle_t q_tag;                  /* UID leidos por el PN532 */
static QueueHandle_t q_cmd;                  /* ordenes remotas para la pluma */
static volatile bool s_vehicle;              /* hay objeto/vehiculo frente al sensor */
static volatile bool s_tamper;               /* tilt switch activado */
static volatile int  s_dist_cm = 999;
static volatile int  s_gate_state = ST_CERRADA;
static volatile bool s_link_up;
static float s_angle = SERVO_CLOSED_DEG;

static inline int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

/* ======================= Interfaz de usuario ======================= */
static void leds(bool r, bool y, bool g)
{
    gpio_set_level(PIN_LED_RED, r);
    gpio_set_level(PIN_LED_YELLOW, y);
    gpio_set_level(PIN_LED_GREEN, g);
}

static void beep(int ms)
{
    gpio_set_level(PIN_BUZZER, 1);
    vTaskDelay(pdMS_TO_TICKS(ms));
    gpio_set_level(PIN_BUZZER, 0);
}

static void beep_n(int n, int on_ms, int off_ms)
{
    for (int i = 0; i < n; i++) {
        beep(on_ms);
        if (i < n - 1) vTaskDelay(pdMS_TO_TICKS(off_ms));
    }
}

/* ======================= Trazabilidad ======================= */
/* Seudonimo del UID: SHA-256(CRED_KEY || UID) truncado a 8 bytes */
static bool cred_hash(const pn532_uid_t *u, uint8_t out[8])
{
    uint8_t buf[sizeof(CRED_KEY) - 1 + 7];
    size_t kl = sizeof(CRED_KEY) - 1;
    memcpy(buf, CRED_KEY, kl);
    memcpy(buf + kl, u->bytes, u->len);

    uint8_t h[32] = {0};
    size_t hl = 0;
    if (psa_crypto_init() != PSA_SUCCESS ||
        psa_hash_compute(PSA_ALG_SHA_256, buf, kl + u->len, h, sizeof h, &hl) != PSA_SUCCESS) {
        memset(out, 0, 8);
        return false;
    }
    memcpy(out, h, 8);
    return true;
}

/* Imprime el evento por consola y lo envia por Zigbee al gateway */
static void emit(uint8_t kind, const uint8_t *cred, int16_t v1, int16_t v2, bool reliable)
{
    char hex[17] = "----------------";
    if (cred) pluma_cred_to_hex(cred, hex);
    printf("EVT {\"t_ms\":%" PRId64 ",\"kind\":\"%s\",\"cred\":\"%s\",\"v1\":%d,\"v2\":%d,"
           "\"readPoint\":\"" READ_POINT "\",\"node\":\"N2\"}\n",
           now_ms(), pluma_kind_name(kind), hex, v1, v2);
    esp_err_t e = pluma_link_send(PLUMA_COORD_SHORT, kind, cred, v1, v2, reliable);
    if (e != ESP_OK) ESP_LOGW(TAG, "Cola Zigbee llena, evento %s perdido", pluma_kind_name(kind));
}

static void set_state(gate_state_t st)
{
    s_gate_state = st;
    ESP_LOGI(TAG, "Estado: %s", ST_NAME[st]);
    emit(PK_GATE_STATE, NULL, (int16_t)st, 0, false);
}

/* ======================= Movimiento de la pluma ======================= */
static void open_gate(void)
{
    while (s_angle < SERVO_OPEN_DEG) {
        s_angle += SERVO_STEP_DEG;
        if (s_angle > SERVO_OPEN_DEG) s_angle = SERVO_OPEN_DEG;
        servo_write_angle(s_angle);
        vTaskDelay(pdMS_TO_TICKS(SERVO_STEP_MS));
    }
}

/* Devuelve false si hay un obstaculo y hay que reabrir */
static bool close_gate_safe(void)
{
    while (s_angle > SERVO_CLOSED_DEG) {
        if (s_vehicle) return false;
        s_angle -= SERVO_STEP_DEG;
        if (s_angle < SERVO_CLOSED_DEG) s_angle = SERVO_CLOSED_DEG;
        servo_write_angle(s_angle);
        vTaskDelay(pdMS_TO_TICKS(SERVO_STEP_MS));
    }
    return true;
}

/* ======================= Enlace Zigbee ======================= */
static void on_link_state(bool up)
{
    s_link_up = up;
}

/* Se ejecuta en la tarea del enlace. Las ordenes de pluma pasan a gate_task;
 * las de lista blanca se atienden aqui (whitelist es segura entre tareas). */
static void on_link_rx(uint16_t src, const pluma_msg_t *m)
{
    (void)src;
    char hex[17];
    pluma_cred_to_hex(m->cred, hex);

    switch (m->kind) {
    case PC_GATE_OPEN:
    case PC_GATE_CLOSE:
        xQueueSend(q_cmd, &m->kind, 0);
        break;

    case PC_WL_ADD:
        if (wl_add(m->cred) == ESP_OK) {
            ESP_LOGI(TAG, "Nube: tag %s agregado (%d)", hex, wl_count());
            emit(PK_TAG_ENROLLED, m->cred, 1, wl_count(), true);
        } else {
            ESP_LOGE(TAG, "Nube: no se pudo agregar %s (lista llena?)", hex);
        }
        break;

    case PC_WL_DEL:
        if (wl_remove(m->cred) == ESP_OK) {
            ESP_LOGI(TAG, "Nube: tag %s eliminado (%d)", hex, wl_count());
            emit(PK_TAG_REMOVED, m->cred, 1, wl_count(), true);
        }
        break;

    case PC_WL_DUMP: {
        uint8_t c[8];
        ESP_LOGI(TAG, "Volcando lista blanca (%d)", wl_count());
        for (int i = 0; wl_get(i, c); i++) emit(PK_WL_ENTRY, c, i, wl_count(), true);
        if (wl_count() == 0) emit(PK_WL_ENTRY, NULL, -1, 0, true);   /* lista vacia */
    } break;

    default:
        ESP_LOGW(TAG, "Mensaje no esperado: kind=%u", m->kind);
        break;
    }
}

static void heartbeat_task(void *arg)
{
    bool boot_sent = false;
    int64_t last_hb = 0;
    for (;;) {
        if (!s_link_up) {
            boot_sent = false;                    /* al reconectar se vuelve a anunciar */
        } else {
            if (!boot_sent) {
                emit(PK_BOOT, NULL, (int16_t)wl_count(), 0, true);
                emit(PK_GATE_STATE, NULL, (int16_t)s_gate_state, 0, false);
                boot_sent = true;
                last_hb = now_ms();
            } else if (now_ms() - last_hb >= HEARTBEAT_MS) {
                emit(PK_HEARTBEAT, NULL, (int16_t)s_gate_state, (int16_t)wl_count(), false);
                last_hb = now_ms();
            }
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

/* ======================= Tareas ======================= */
static void rfid_task(void *arg)
{
    pn532_uid_t last = { .len = 0 };
    int64_t last_t = -100000;

    for (;;) {
        pn532_uid_t uid;
        if (pn532_read_uid(&uid) == ESP_OK) {
            /* El PN532 vuelve a detectar la tarjeta en cada sondeo mientras siga sobre el lector.
             * Mientras sea la misma y siga presente, se refresca el tiempo y NO se reenvia. */
            int64_t t = now_ms();
            bool same = (uid.len == last.len) && memcmp(uid.bytes, last.bytes, uid.len) == 0;
            bool still_there = same && (t - last_t) < TAG_DEBOUNCE_MS;
            if (!still_there) xQueueSend(q_tag, &uid, 0);
            last = uid;
            last_t = t;
        }
        vTaskDelay(pdMS_TO_TICKS(RFID_POLL_MS));
    }
}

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
        d[i] = (v < 0) ? 999 : v;            /* sin eco = nada cerca */
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return median3(d[0], d[1], d[2]);
}

static void sensor_task(void *arg)
{
    int near_cnt = 0, far_cnt = 0, tilt_cnt = 0;

    /* El tilt switch se calibra solo: la posicion en que arranca = reposo.
     * Si luego cambia (golpe/inclinacion) varias lecturas seguidas, hay alerta. */
    vTaskDelay(pdMS_TO_TICKS(500));
    int rest_level = gpio_get_level(PIN_TILT);
    ESP_LOGI(TAG, "Tilt switch: nivel de reposo = %d", rest_level);

    for (;;) {
        int dist = read_distance_cm();
        s_dist_cm = dist;

        if (dist < PRESENCE_CM) { near_cnt++; far_cnt = 0; }
        else                    { far_cnt++;  near_cnt = 0; }
        if (near_cnt >= PRESENCE_DEBOUNCE) s_vehicle = true;
        if (far_cnt  >= PRESENCE_DEBOUNCE) s_vehicle = false;

        if (gpio_get_level(PIN_TILT) != rest_level) { if (tilt_cnt < 10) tilt_cnt++; }
        else                                         { tilt_cnt = 0; }
        s_tamper = (tilt_cnt >= 3);

        vTaskDelay(pdMS_TO_TICKS(SENSOR_PERIOD_MS));
    }
}

static void gate_task(void *arg)
{
    gate_state_t st = ST_CERRADA;
    int64_t t_state = now_ms();
    int64_t clear_since = 0;
    bool vehicle_seen = false, open_alerted = false;
    bool manual_hold = false;                 /* apertura manual: no se cierra sola hasta orden o 5 min */
    int denied = 0;
    int64_t denied_t0 = 0;
    int64_t enroll_until = 0;
    int64_t last_tamper = -100000;
    int btn_prev = 1;

    servo_write_angle(s_angle);
    leds(1, 0, 0);
    ESP_LOGI(TAG, "Estado: %s", ST_NAME[st]);

    for (;;) {
        pn532_uid_t uid;
        bool got = (xQueueReceive(q_tag, &uid, pdMS_TO_TICKS(40)) == pdTRUE);
        int64_t now = now_ms();

        int btn = gpio_get_level(PIN_BTN_ENROLL);
        bool btn_press = (btn_prev == 1 && btn == 0);
        btn_prev = btn;

        /* ---- ordenes remotas (guardia por BLE o dashboard) ---- */
        uint8_t cmd = 0;
        if (xQueueReceive(q_cmd, &cmd, 0) == pdTRUE) {
            if (cmd == PC_GATE_OPEN) {
                manual_hold = true;
                emit(PK_GATE_MANUAL, NULL, 1, 0, true);
                if (st == ST_CERRADA) {
                    st = ST_ABRIENDO;
                    set_state(st);
                } else if (st == ST_ABIERTA) {
                    t_state = now;                       /* reinicia el limite de 5 min */
                    vehicle_seen = false;
                    clear_since = 0;
                }
            } else if (cmd == PC_GATE_CLOSE) {
                manual_hold = false;
                emit(PK_GATE_MANUAL, NULL, 2, 0, true);
                if (st == ST_ABIERTA) {
                    st = ST_CERRANDO;
                    set_state(st);
                }
            }
        }

        switch (st) {

        case ST_CERRADA:
            if (btn_press && !enroll_until) {
                enroll_until = now + ENROLL_WINDOW_MS;
                ESP_LOGI(TAG, "MODO REGISTRO %d s: acerca un tag (nuevo = agrega, existente = elimina)",
                         ENROLL_WINDOW_MS / 1000);
                beep(60);
            }

            if (enroll_until) {
                if (got) {
                    uint8_t cred[8];
                    cred_hash(&uid, cred);
                    if (wl_contains(cred)) {
                        wl_remove(cred);
                        emit(PK_TAG_REMOVED, cred, 0, wl_count(), true);
                        beep(300);
                    } else if (wl_add(cred) == ESP_OK) {
                        emit(PK_TAG_ENROLLED, cred, 0, wl_count(), true);
                        beep_n(2, 80, 80);
                    } else {
                        ESP_LOGE(TAG, "No se pudo registrar (lista llena o error NVS)");
                        beep_n(3, 150, 80);
                    }
                    ESP_LOGI(TAG, "Credenciales registradas: %d", wl_count());
                    enroll_until = 0;
                    leds(1, 0, 0);
                } else if (now > enroll_until) {
                    ESP_LOGI(TAG, "Modo registro expirado");
                    enroll_until = 0;
                    leds(1, 0, 0);
                } else {
                    leds(0, (now / 250) % 2, 0);          /* amarillo parpadeando */
                }
                break;
            }

            leds(1, 0, 0);

            if (got) {
                uint8_t cred[8];
                cred_hash(&uid, cred);
                if (wl_contains(cred)) {
                    emit(PK_ACCESS_OK, cred, 0, 0, true);
                    denied = 0;
                    beep(80);
                    manual_hold = false;
                    st = ST_ABRIENDO;
                    set_state(st);
                } else {
                    emit(PK_ACCESS_DENIED, cred, 0, 0, true);
                    if (now - denied_t0 > 60000) { denied = 0; denied_t0 = now; }
                    denied++;
                    beep_n(3, 80, 80);
                    if (denied >= 3) {
                        emit(PA_DENIED_REPEATED, cred, (int16_t)denied, 0, true);
                        denied = 0;
                    }
                }
            }

            if (s_tamper && (now - last_tamper) > 10000) {
                emit(PA_GATE_FORCED, NULL, (int16_t)s_dist_cm, 0, true);
                last_tamper = now;
            }
            break;

        case ST_ABRIENDO:
            leds(0, 1, 0);
            open_gate();
            st = ST_ABIERTA;
            t_state = now_ms();
            vehicle_seen = false;
            open_alerted = false;
            clear_since = 0;
            leds(0, 0, 1);
            set_state(st);
            break;

        case ST_ABIERTA:
            if (s_vehicle) {
                vehicle_seen = true;
                clear_since = 0;
            } else if (vehicle_seen) {
                if (clear_since == 0) clear_since = now;
                if (now - clear_since >= CLEAR_HOLD_MS) {
                    emit(PK_VEHICLE_ENTERED, NULL, 0, 0, true);
                    if (manual_hold) {                   /* sigue abierta: cuenta el siguiente vehiculo */
                        vehicle_seen = false;
                        clear_since = 0;
                    } else {
                        st = ST_CERRANDO;
                    }
                }
            }
            if (!manual_hold && !vehicle_seen && (now - t_state) > OPEN_NO_VEHICLE_MS) {
                emit(PK_NO_VEHICLE_TMO, NULL, 0, 0, true);
                st = ST_CERRANDO;
            }
            if (!manual_hold && !open_alerted && (now - t_state) > OPEN_MAX_MS) {
                emit(PA_OPEN_TOO_LONG, NULL, (int16_t)s_dist_cm, 0, true);
                open_alerted = true;
            }
            if (manual_hold && (now - t_state) > MANUAL_OPEN_MAX_MS) {
                ESP_LOGW(TAG, "Apertura manual de %d s agotada: cerrando", MANUAL_OPEN_MAX_MS / 1000);
                manual_hold = false;
                st = ST_CERRANDO;
            }
            if (st == ST_CERRANDO) set_state(st);
            break;

        case ST_CERRANDO:
            leds(0, 1, 0);
            if (close_gate_safe()) {
                st = ST_CERRADA;
                leds(1, 0, 0);
            } else {
                emit(PA_OBSTACLE_CLOSING, NULL, (int16_t)s_dist_cm, 0, true);
                st = ST_ABRIENDO;                     /* reabre por seguridad */
            }
            set_state(st);
            break;
        }
    }
}

/* ======================= Arranque ======================= */
static void gpio_setup(void)
{
    gpio_config_t out = {
        .pin_bit_mask = (1ULL << PIN_LED_RED) | (1ULL << PIN_LED_GREEN) |
                        (1ULL << PIN_LED_YELLOW) | (1ULL << PIN_BUZZER),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&out));

    gpio_config_t in = {
        .pin_bit_mask = (1ULL << PIN_BTN_ENROLL) | (1ULL << PIN_TILT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&in));
    leds(0, 0, 0);
    gpio_set_level(PIN_BUZZER, 0);
}

void app_main(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);

    gpio_setup();
    ESP_ERROR_CHECK(wl_init());

    servo_config_t sc = { .gpio = PIN_SERVO, .min_us = SERVO_MIN_US, .max_us = SERVO_MAX_US };
    ESP_ERROR_CHECK(servo_init(&sc));
    servo_write_angle(SERVO_CLOSED_DEG);

    ESP_ERROR_CHECK(hcsr04_init(PIN_HCSR04_TRIG, PIN_HCSR04_ECHO));

    pn532_config_t rc = {
        .host = SPI2_HOST,
        .sck = PIN_PN532_SCK, .mosi = PIN_PN532_MOSI, .miso = PIN_PN532_MISO,
        .cs = PIN_PN532_CS, .rst = PIN_PN532_RST,
        .clock_hz = 0,
    };
    if (pn532_init(&rc) != ESP_OK) {
        ESP_LOGE(TAG, "Fallo el PN532. Parpadeo rojo = revisa cableado.");
        for (;;) {
            gpio_set_level(PIN_LED_RED, 1); vTaskDelay(pdMS_TO_TICKS(200));
            gpio_set_level(PIN_LED_RED, 0); vTaskDelay(pdMS_TO_TICKS(200));
        }
    }

    q_tag = xQueueCreate(4, sizeof(pn532_uid_t));
    q_cmd = xQueueCreate(4, sizeof(uint8_t));
    configASSERT(q_tag && q_cmd);

    /* Zigbee (router): se une a la red que forma el gateway N1 */
    ESP_ERROR_CHECK(pluma_link_start(PLUMA_ROLE_ROUTER, PLUMA_NODE_ACCESS, on_link_rx, on_link_state));

    ESP_LOGI(TAG, "=== Nodo de Acceso listo (%d credenciales) ===", wl_count());
    if (wl_count() == 0) {
        ESP_LOGW(TAG, "Lista vacia: pulsa el boton de registro (GPIO0) y acerca tu tarjeta/llavero");
    }
    beep_n(2, 60, 60);

    xTaskCreate(rfid_task,      "rfid",   4096, NULL, 4, NULL);
    xTaskCreate(sensor_task,    "sensor", 3072, NULL, 4, NULL);
    xTaskCreate(gate_task,      "gate",   5120, NULL, 5, NULL);
    xTaskCreate(heartbeat_task, "hb",     3072, NULL, 3, NULL);
}
