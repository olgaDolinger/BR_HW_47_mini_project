// Розбір команд UART: HELP, GET, SET YYYY-MM-DD HH:MM:SS, DUMP, CLEAR
#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include "esp_check.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "driver/uart_vfs.h"

#include "uart_cmd.h"

static const char *TAG = "UART_CMD";

#define UART_PORT   UART_NUM_0
#define RX_BUF_SIZE 256

static uart_cmd_handlers_t s_h;
static char   s_line[UART_CMD_LINE_MAX];
static size_t s_len;

esp_err_t uart_cmd_init(const uart_cmd_handlers_t *handlers)
{
    s_h = *handlers;

    uart_config_t cfg = {
        .baud_rate = UART_CMD_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_RETURN_ON_ERROR(uart_driver_install(UART_PORT, RX_BUF_SIZE, 0, 0, NULL, 0), TAG, "install");
    ESP_RETURN_ON_ERROR(uart_param_config(UART_PORT, &cfg), TAG, "config");
    uart_vfs_dev_use_driver(UART_PORT);          // printf теж іде через драйвер

    ESP_LOGI(TAG, "UART0 %d бод. Введіть HELP", UART_CMD_BAUD);
    return ESP_OK;
}

static bool is_leap(int y) { return (y % 4 == 0 && y % 100 != 0) || y % 400 == 0; }

static int days_in_month(int y, int m)   // m = 1..12
{
    static const uint8_t d[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    return (m == 2 && is_leap(y)) ? 29 : d[m - 1];
}

static void cmd_help(void)
{
    printf("Команди:\n"
           "  HELP                     — цей список\n"
           "  GET                      — поточні покази\n"
           "  SET YYYY-MM-DD HH:MM:SS  — встановити час\n"
           "  DUMP                     — історія в CSV\n"
           "  CLEAR                    — очистити історію\n");
}

static void cmd_set(const char *args)
{
    int y, mo, d, h, mi, s;
    char extra;
    if (sscanf(args, "%d-%d-%d %d:%d:%d %c", &y, &mo, &d, &h, &mi, &s, &extra) != 6) {
        printf("ERROR: формат SET YYYY-MM-DD HH:MM:SS\n");
        return;
    }
    if (y < 2000 || y > 2099 || mo < 1 || mo > 12 || d < 1 || d > days_in_month(y, mo) ||
        h < 0 || h > 23 || mi < 0 || mi > 59 || s < 0 || s > 59) {
        printf("ERROR: некоректна дата/час (рік 2000..2099)\n");
        return;
    }
    struct tm t = {
        .tm_year = y - 1900, .tm_mon = mo - 1, .tm_mday = d,
        .tm_hour = h, .tm_min = mi, .tm_sec = s,
    };
    esp_err_t err = s_h.on_set_time ? s_h.on_set_time(&t) : ESP_ERR_NOT_SUPPORTED;
    if (err == ESP_OK) printf("OK\n");
    else               printf("ERROR: %s\n", esp_err_to_name(err));
}

static void execute(char *line)
{
    // Пропускаємо пробіли на початку, відокремлюємо команду від аргументів
    while (isspace((unsigned char)*line)) line++;
    if (*line == '\0') return;

    char *args = line;
    while (*args && !isspace((unsigned char)*args)) {
        *args = toupper((unsigned char)*args);
        args++;
    }
    if (*args) *args++ = '\0';
    while (isspace((unsigned char)*args)) args++;

    if      (strcmp(line, "HELP") == 0)  cmd_help();
    else if (strcmp(line, "GET") == 0)   { if (s_h.on_get)   s_h.on_get(); }
    else if (strcmp(line, "SET") == 0)   cmd_set(args);
    else if (strcmp(line, "DUMP") == 0)  { if (s_h.on_dump)  s_h.on_dump(); }
    else if (strcmp(line, "CLEAR") == 0) { if (s_h.on_clear) s_h.on_clear(); printf("OK\n"); }
    else printf("ERROR: невідома команда '%s'. Введіть HELP\n", line);
}

void uart_cmd_poll(void)
{
    uint8_t buf[32];
    int n;
    while ((n = uart_read_bytes(UART_PORT, buf, sizeof(buf), 0)) > 0) {
        for (int i = 0; i < n; i++) {
            char c = (char)buf[i];
            if (c == '\r' || c == '\n') {
                if (s_len > 0) {
                    printf("\n");
                    s_line[s_len] = '\0';
                    execute(s_line);
                    s_len = 0;
                }
            } else if ((c == '\b' || c == 0x7F) && s_len > 0) {
                s_len--;
                printf("\b \b");                 // Backspace у терміналі
            } else if (isprint((unsigned char)c) && s_len < sizeof(s_line) - 1) {
                s_line[s_len++] = c;
                putchar(c);                      // Ехо введеного символу
            }
        }
        fflush(stdout);
    }
}
