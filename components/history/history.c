// Кільцевий буфер історії вимірювань у RAM
#include <stdlib.h>
#include "esp_log.h"
#include "history.h"

static const char *TAG = "HISTORY";

static record_t *s_buf;
static size_t    s_cap;
static size_t    s_head;     // Індекс, куди піде наступний запис
static size_t    s_count;    // Кількість збережених записів (<= s_cap)

esp_err_t history_init(size_t capacity)
{
    if (capacity == 0) capacity = HISTORY_DEFAULT_CAPACITY;
    free(s_buf);
    s_buf = calloc(capacity, sizeof(record_t));
    if (!s_buf) {
        s_cap = 0;
        return ESP_ERR_NO_MEM;
    }
    s_cap = capacity;
    s_head = 0;
    s_count = 0;
    ESP_LOGI(TAG, "Буфер: %u записів (%u байт)",
             (unsigned)capacity, (unsigned)(capacity * sizeof(record_t)));
    return ESP_OK;
}

void history_add(const record_t *r)
{
    if (!s_buf) return;
    s_buf[s_head] = *r;
    s_head = (s_head + 1) % s_cap;
    if (s_count < s_cap) s_count++;
}

size_t history_count(void)    { return s_count; }
size_t history_capacity(void) { return s_cap; }

esp_err_t history_get_newest(size_t idx, record_t *out)
{
    if (idx >= s_count) return ESP_ERR_INVALID_ARG;
    *out = s_buf[(s_head + s_cap - 1 - idx) % s_cap];
    return ESP_OK;
}

esp_err_t history_get_oldest(size_t idx, record_t *out)
{
    if (idx >= s_count) return ESP_ERR_INVALID_ARG;
    return history_get_newest(s_count - 1 - idx, out);
}

void history_clear(void)
{
    s_head = 0;
    s_count = 0;
}
