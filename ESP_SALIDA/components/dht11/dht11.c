#include "dht11.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Espera a que el pin llegue a 'level'; devuelve los us transcurridos o -1 si expira */
static int wait_level(gpio_num_t pin, int level, int timeout_us)
{
    int64_t t0 = esp_timer_get_time();
    while (gpio_get_level(pin) != level) {
        if (esp_timer_get_time() - t0 > timeout_us) return -1;
    }
    return (int)(esp_timer_get_time() - t0);
}

esp_err_t dht11_read(gpio_num_t pin, int *temp_x10, int *hum_x10)
{
    uint8_t d[5] = {0};
    static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    esp_err_t ret = ESP_OK;

    gpio_config_t io = { .pin_bit_mask = 1ULL << pin, .mode = GPIO_MODE_INPUT_OUTPUT_OD, .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&io);

    /* Senal de inicio: >18 ms en bajo */
    gpio_set_level(pin, 0);
    vTaskDelay(pdMS_TO_TICKS(20));

    portENTER_CRITICAL(&mux);                     /* ~4 ms con temporizacion critica */
    gpio_set_level(pin, 1);
    esp_rom_delay_us(30);
    if (wait_level(pin, 0, 100) < 0 || wait_level(pin, 1, 120) < 0 || wait_level(pin, 0, 120) < 0) {
        ret = ESP_ERR_TIMEOUT;
    } else {
        for (int i = 0; i < 40 && ret == ESP_OK; i++) {
            if (wait_level(pin, 1, 80) < 0) { ret = ESP_ERR_TIMEOUT; break; }
            int high = wait_level(pin, 0, 120);          /* duracion del nivel alto: ~27 us = 0, ~70 us = 1 */
            if (high < 0) { ret = ESP_ERR_TIMEOUT; break; }
            d[i / 8] <<= 1;
            if (high > 45) d[i / 8] |= 1;
        }
    }
    portEXIT_CRITICAL(&mux);
    if (ret != ESP_OK) return ret;

    if ((uint8_t)(d[0] + d[1] + d[2] + d[3]) != d[4]) return ESP_ERR_INVALID_CRC;
    *hum_x10  = d[0] * 10 + d[1];
    *temp_x10 = d[2] * 10 + d[3];
    return ESP_OK;
}
