#pragma once
#include "esp_err.h"
#include "driver/gpio.h"

esp_err_t hcsr04_init(gpio_num_t trig, gpio_num_t echo);

/* Distancia en cm (aprox. 2..400). Devuelve -1 si no hay eco (nada al alcance o falla). */
int hcsr04_read_cm(void);
