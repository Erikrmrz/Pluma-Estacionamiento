#pragma once
#include "esp_err.h"
#include "driver/gpio.h"

/* Lee un DHT11. temp_x10 en decimas de grado C, hum_x10 en decimas de %HR.
 * ESP_OK, ESP_ERR_TIMEOUT (sin respuesta) o ESP_ERR_INVALID_CRC. El sensor admite 1 lectura por segundo. */
esp_err_t dht11_read(gpio_num_t pin, int *temp_x10, int *hum_x10);
