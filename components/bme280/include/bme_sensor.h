#pragma once

#include <stdint.h>
#include "esp_err.h"

#define BME_ADDR_LOW    0x76            // SDO -> GND (за замовчуванням)
#define BME_ADDR_HIGH   0x77            // SDO -> VDD

// Показання з калібрувальною компенсацією, цілі числа з фіксованою комою
typedef struct {
    int32_t  temp_x100;                 // 2315   = 23,15 °C
    uint32_t hum_x100;                  // 4560   = 45,60 %
    uint32_t press_pa;                  // 101325 = 1013,25 гПа
} bme_data_t;

// Ініціалізація (0x76, якщо не відповідає — 0x77). i2c_bus_init має бути викликано раніше.
esp_err_t bme_init(void);

// Зчитування T/H/P
esp_err_t bme_read(bme_data_t *out);
