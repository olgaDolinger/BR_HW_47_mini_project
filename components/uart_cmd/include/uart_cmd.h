#pragma once

#include <time.h>
#include "esp_err.h"

#define UART_CMD_BAUD     115200
#define UART_CMD_LINE_MAX 64

// Обробники команд — їх реалізує застосунок (main.c)
typedef struct {
    void      (*on_get)(void);                    // GET   — вивести поточні покази
    esp_err_t (*on_set_time)(const struct tm *t); // SET   — встановити час (вже перевірений)
    void      (*on_dump)(void);                   // DUMP  — вивантажити історію в CSV
    void      (*on_clear)(void);                  // CLEAR — очистити історію
} uart_cmd_handlers_t;

// Встановлення драйвера UART0 (консоль) на 115200
esp_err_t uart_cmd_init(const uart_cmd_handlers_t *handlers);

// Неблокуюче читання UART: збирає рядок і виконує команду після Enter.
// Викликати з головного циклу.
void uart_cmd_poll(void);
