#pragma once
#include "driver/gpio.h"

#define PIN_HCSR04_TRIG   GPIO_NUM_19
#define PIN_HCSR04_ECHO   GPIO_NUM_20   

#define PIN_TILT          GPIO_NUM_1    /* tilt switch a GND, pull-up interno */
#define PIN_BTN_EXIT      GPIO_NUM_0    /* boton a GND: simula "salio un vehiculo" (demo/respaldo) */

#define PIN_LED_RED       GPIO_NUM_22
#define PIN_LED_GREEN     GPIO_NUM_21
#define PIN_LED_YELLOW    GPIO_NUM_3

#define USE_DHT11         0             /
#define PIN_DHT11         GPIO_NUM_10   /* DATA con pull-up de 10k a 3.3V (los modulos ya la traen) */

#define PRESENCE_CM        30           /* objeto a menos de esto = vehiculo frente al sensor */
#define PRESENCE_DEBOUNCE  2            /* lecturas consecutivas para cambiar de estado */
#define SENSOR_PERIOD_MS   30
#define EXIT_MIN_PRESENT_MS 300         /* el vehiculo debe estar al menos esto frente al sensor */
#define EXIT_CLEAR_MS       800         /* y la zona debe quedar libre esto para contar la salida */
#define EXIT_REFRACTORY_MS  1500        /* tiempo muerto entre dos salidas */
#define BTN_DEBOUNCE_MS     300

#define HEARTBEAT_MS       10000
#define TELEMETRY_MS       30000
#define TAMPER_REPEAT_MS   10000
#define READ_POINT        "urn:itsur:loc:estac-norte:salida-01"
