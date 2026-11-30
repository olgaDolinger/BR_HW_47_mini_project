#pragma once

#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

#define HISTORY_DEFAULT_CAPACITY  1000      // 1000 записів x 10 байт = 10 КБ

// Один запис історії: цілі числа з фіксованою комою, без float
typedef struct __attribute__((packed)) {
    uint32_t timestamp;     // Unix-час, 0 = час невідомий
    int16_t  temp_x100;     // 2315  = 23,15 °C
    uint16_t hum_x100;      // 4560  = 45,60 %
    uint16_t press_x10;     // 10132 = 1013,2 гПа
} record_t;

_Static_assert(sizeof(record_t) == 10, "record_t має займати 10 байт");

// Виділення кільцевого буфера в RAM (capacity = 0 -> HISTORY_DEFAULT_CAPACITY)
esp_err_t history_init(size_t capacity);

// Додати запис. Якщо буфер повний — перезаписується найстаріший.
void history_add(const record_t *r);

size_t history_count(void);
size_t history_capacity(void);

// Отримати запис: idx = 0 — найновіший, count-1 — найстаріший
esp_err_t history_get_newest(size_t idx, record_t *out);
// Отримати запис: idx = 0 — найстаріший (для вивантаження в хронологічному порядку)
esp_err_t history_get_oldest(size_t idx, record_t *out);

void history_clear(void);

// Функції не потокобезпечні: викликати з однієї задачі (головний цикл).
