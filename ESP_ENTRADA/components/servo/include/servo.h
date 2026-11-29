#pragma once
#include "esp_err.h"
#include "driver/gpio.h"

typedef struct {
    gpio_num_t gpio;
    int min_us;     /* pulso a 0 grados   */
    int max_us;     /* pulso a 180 grados */
} servo_config_t;

esp_err_t servo_init(const servo_config_t *cfg);
void servo_write_angle(float deg);   /* 0..180 */
