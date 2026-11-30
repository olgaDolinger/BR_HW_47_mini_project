#pragma once

#include <stdint.h>
#include <time.h>
#include "esp_err.h"

#define DS1307_ADDR         0x68
#define DS1307_I2C_FREQ_HZ  100000      // DS1307 за даташитом підтримує лише 100 кГц

// Реєстрація DS1307 на шині I2C (i2c_bus_init має бути викликано раніше)
esp_err_t ds1307_init(void);

// Зчитування часу.
// ESP_ERR_INVALID_STATE — годинник зупинений (біт CH=1), час недійсний.
esp_err_t ds1307_read(struct tm *t);

// Запис часу (24-годинний режим, роки 2000..2099). Запускає годинник (CH=0).
esp_err_t ds1307_write(const struct tm *t);

// Перетворення struct tm <-> Unix-час (секунди від 1970-01-01 00:00:00, без часового поясу)
uint32_t ds1307_tm_to_unix(const struct tm *t);
void     ds1307_unix_to_tm(uint32_t ts, struct tm *t);
