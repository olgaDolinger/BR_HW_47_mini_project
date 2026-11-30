#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#define SSD1306_ADDR    0x3C            // 7-бітна I2C-адреса дисплея
#define SSD1306_W       128             // Ширина в пікселях
#define SSD1306_H       64              // Висота в пікселях
#define SSD1306_PAGES   (SSD1306_H / 8) // 8 сторінок по 8 рядків пікселів
#define SSD1306_CHAR_W  6               // Крок символу: 5 px гліф + 1 px пробіл
#define SSD1306_COLS    (SSD1306_W / SSD1306_CHAR_W)   // 21 символ у рядку

// Реєстрація на шині I2C (i2c_bus_init має бути викликано раніше) та ініціалізація контролера
esp_err_t ssd1306_init(void);

// ---- робота з кадровим буфером у RAM (на екран потрапляє після ssd1306_flush) ----
void ssd1306_clear(void);
void ssd1306_pixel(int x, int y, bool on);
void ssd1306_hline(int x, int y, int w);
void ssd1306_rect(int x0, int y0, int x1, int y1);

// Текст шрифтом 5x7. y — у пікселях; повертає x після останнього символу
int  ssd1306_text(int x, int y, const char *s);
// Текст у сторінці page (0..7): зліва / по центру
void ssd1306_text_line(int page, const char *s);
void ssd1306_text_centered(int page, const char *s);
// Інвертувати всю сторінку (виділення рядка)
void ssd1306_invert_page(int page);

// Відправка кадрового буфера на дисплей
esp_err_t ssd1306_flush(void);
