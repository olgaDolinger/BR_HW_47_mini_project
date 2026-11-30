#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

// Створення шини I2C (одна спільна шина для всіх пристроїв)
esp_err_t i2c_bus_init(int sda_gpio, int scl_gpio, uint32_t freq_hz);

// Дескриптор шини (NULL, якщо i2c_bus_init ще не викликано)
i2c_master_bus_handle_t i2c_bus_handle(void);

// Реєстрація пристрою на шині. speed_hz = 0 -> частота шини з i2c_bus_init
esp_err_t i2c_bus_add_device(uint8_t addr, uint32_t speed_hz, i2c_master_dev_handle_t *out);

// Перевірка, чи відповідає пристрій (ACK) за адресою addr
bool i2c_bus_probe(uint8_t addr);

// Сканування шини з виводом знайдених адрес у лог
void i2c_bus_scan(void);
