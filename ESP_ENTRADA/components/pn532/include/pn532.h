#pragma once
#include <stdint.h>
#include "esp_err.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"

#ifdef __cplusplus
extern "C" {
#endif

/* UID de 4 o 7 bytes (Mifare Classic = 4, Ultralight/NTAG = 7) */
typedef struct {
    uint8_t bytes[7];
    uint8_t len;
} pn532_uid_t;

typedef struct {
    spi_host_device_t host;   /* SPI2_HOST */
    gpio_num_t sck, mosi, miso, cs, rst;
    int clock_hz;             /* 0 = 1 MHz por defecto (maximo del PN532: 5 MHz) */
} pn532_config_t;

/* Reset, despierta el chip, verifica firmware (IC = 0x32) y lo deja listo para leer tags tipo A.
 * Devuelve ESP_ERR_NOT_FOUND si no responde (revisa interruptores SET0/SET1 y cableado). */
esp_err_t pn532_init(const pn532_config_t *cfg);

/* Version de firmware: 0xIIVVRRSS (IC, Version, Revision, Support) */
uint32_t pn532_firmware(void);

/* Busca una tarjeta tipo A (ISO14443-A) y lee su UID.
 *   ESP_OK            -> UID leido
 *   ESP_ERR_NOT_FOUND -> no hay tarjeta
 *   otro              -> error de comunicacion */
esp_err_t pn532_read_uid(pn532_uid_t *uid);

#ifdef __cplusplus
}
#endif
