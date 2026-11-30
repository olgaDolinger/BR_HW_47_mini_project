#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"

// ---------------- Піни та параметри енкодера ----------------
#define ENCODER_GPIO_A              4   // CLK (сигнал A)
#define ENCODER_GPIO_B              5   // DT  (сигнал B)
#define ENCODER_GPIO_SW             6   // SW  (кнопка, активний рівень — 0)
#define ENCODER_COUNTS_PER_DETENT   4   // Режим X4: одне клацання = 4 відліки PCNT
#define ENCODER_DEBOUNCE_MS         30  // Антидребезг кнопки

typedef enum {
    ENC_CW,         // Поворот за годинниковою стрілкою (одне клацання)
    ENC_CCW,        // Поворот проти годинникової стрілки
    ENC_PRESS,      // Натискання кнопки
} enc_event_t;

// Налаштування PCNT, кнопки та запуск задачі опитування
esp_err_t encoder_init(void);

// Отримати подію з черги. timeout = 0 -> не чекати. true, якщо подію отримано.
bool encoder_get_event(enc_event_t *ev, TickType_t timeout);
