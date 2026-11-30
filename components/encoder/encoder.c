// Енкодер: квадратурний сигнал рахує апаратний PCNT (режим X4),
// окрема задача перетворює відліки та кнопку на події ENC_CW / ENC_CCW / ENC_PRESS.
#include <stdlib.h>
#include "freertos/FreeRTOS.h"          // Має йти перед будь-якими іншими заголовками FreeRTOS
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_check.h"
#include "esp_log.h"
#include "driver/pulse_cnt.h"
#include "driver/gpio.h"

#include "encoder.h"

static const char *TAG = "ENCODER";

#define POLL_MS         10      // Не менше 1 тіку FreeRTOS (CONFIG_FREERTOS_HZ=100 -> 10 мс)
#define QUEUE_LEN       16
#define PCNT_LIMIT      32767
#define PCNT_RESET_AT   16000   // Скидаємо лічильник задовго до переповнення

static pcnt_unit_handle_t s_unit;
static QueueHandle_t      s_queue;

static esp_err_t setup_pcnt(void)
{
    pcnt_unit_config_t unit_cfg = {
        .high_limit = PCNT_LIMIT,
        .low_limit  = -PCNT_LIMIT,
    };
    ESP_RETURN_ON_ERROR(pcnt_new_unit(&unit_cfg, &s_unit), TAG, "unit");

    // Апаратний фільтр: імпульси коротші за 10 мкс ігноруються
    pcnt_glitch_filter_config_t filter_cfg = { .max_glitch_ns = 10000 };
    ESP_RETURN_ON_ERROR(pcnt_unit_set_glitch_filter(s_unit, &filter_cfg), TAG, "filter");

    // Режим X4: рахуємо обидва фронти обох сигналів.
    // Дребезг дає пари +1/-1, які взаємно гасяться.

    // Канал A: фронти A, напрямок за рівнем B
    pcnt_channel_handle_t chan_a = NULL;
    pcnt_chan_config_t chan_a_cfg = {
        .edge_gpio_num  = ENCODER_GPIO_A,
        .level_gpio_num = ENCODER_GPIO_B,
    };
    ESP_RETURN_ON_ERROR(pcnt_new_channel(s_unit, &chan_a_cfg, &chan_a), TAG, "chan a");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(chan_a,
        PCNT_CHANNEL_EDGE_ACTION_INCREASE,       // передній фронт A: +1
        PCNT_CHANNEL_EDGE_ACTION_DECREASE), TAG, "a edge");     // задній фронт A: -1
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(chan_a,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP,          // B = 1: напрямок як є
        PCNT_CHANNEL_LEVEL_ACTION_INVERSE), TAG, "a level");    // B = 0: інверсія

    // Канал B: фронти B, напрямок за рівнем A
    pcnt_channel_handle_t chan_b = NULL;
    pcnt_chan_config_t chan_b_cfg = {
        .edge_gpio_num  = ENCODER_GPIO_B,
        .level_gpio_num = ENCODER_GPIO_A,
    };
    ESP_RETURN_ON_ERROR(pcnt_new_channel(s_unit, &chan_b_cfg, &chan_b), TAG, "chan b");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(chan_b,
        PCNT_CHANNEL_EDGE_ACTION_DECREASE,       // передній фронт B: -1
        PCNT_CHANNEL_EDGE_ACTION_INCREASE), TAG, "b edge");     // задній фронт B: +1
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(chan_b,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP,
        PCNT_CHANNEL_LEVEL_ACTION_INVERSE), TAG, "b level");

    // Внутрішня підтяжка на A і B (на випадок, якщо на модулі немає резисторів)
    gpio_pullup_en(ENCODER_GPIO_A);
    gpio_pullup_en(ENCODER_GPIO_B);

    ESP_RETURN_ON_ERROR(pcnt_unit_enable(s_unit), TAG, "enable");
    ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(s_unit), TAG, "clear");
    return pcnt_unit_start(s_unit);
}

static esp_err_t setup_button(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << ENCODER_GPIO_SW,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,      // на KY-040 резистор для SW часто не впаяний
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,       // опитуємо в задачі
    };
    return gpio_config(&cfg);
}

static void send(enc_event_t ev)
{
    xQueueSend(s_queue, &ev, 0);                 // Черга повна -> подію втрачаємо
}

// Задача опитування: відліки PCNT -> клацання, кнопка -> натискання з антидребезгом
static void encoder_task(void *arg)
{
    (void)arg;
    int last = 0;
    int btn_stable = 1, btn_prev_raw = 1, btn_same_ms = 0;

    while (1) {
        // ---- обертання ----
        int count = 0;
        pcnt_unit_get_count(s_unit, &count);
        while (count - last >= ENCODER_COUNTS_PER_DETENT) {
            last += ENCODER_COUNTS_PER_DETENT;
            send(ENC_CW);
        }
        while (count - last <= -ENCODER_COUNTS_PER_DETENT) {
            last -= ENCODER_COUNTS_PER_DETENT;
            send(ENC_CCW);
        }
        if (abs(last) > PCNT_RESET_AT && count == last) {
            pcnt_unit_clear_count(s_unit);
            last = 0;
        }

        // ---- кнопка ----
        int raw = gpio_get_level(ENCODER_GPIO_SW);
        if (raw == btn_prev_raw) {
            if (btn_same_ms < ENCODER_DEBOUNCE_MS) btn_same_ms += POLL_MS;
        } else {
            btn_same_ms = 0;
            btn_prev_raw = raw;
        }
        if (btn_same_ms >= ENCODER_DEBOUNCE_MS && raw != btn_stable) {
            btn_stable = raw;
            if (btn_stable == 0) send(ENC_PRESS);    // подія на натискання (спад 1 -> 0)
        }

        // pdMS_TO_TICKS може дати 0 при малому POLL_MS — тоді задача не віддасть CPU і спрацює watchdog
        TickType_t ticks = pdMS_TO_TICKS(POLL_MS);
        vTaskDelay(ticks ? ticks : 1);
    }
}

esp_err_t encoder_init(void)
{
    s_queue = xQueueCreate(QUEUE_LEN, sizeof(enc_event_t));
    ESP_RETURN_ON_FALSE(s_queue, ESP_ERR_NO_MEM, TAG, "queue");
    ESP_RETURN_ON_ERROR(setup_pcnt(), TAG, "pcnt");
    ESP_RETURN_ON_ERROR(setup_button(), TAG, "button");
    ESP_RETURN_ON_FALSE(xTaskCreate(encoder_task, "encoder", 2048, NULL, 5, NULL) == pdPASS,
                        ESP_ERR_NO_MEM, TAG, "task");
    ESP_LOGI(TAG, "Енкодер: A=%d B=%d SW=%d", ENCODER_GPIO_A, ENCODER_GPIO_B, ENCODER_GPIO_SW);
    return ESP_OK;
}

bool encoder_get_event(enc_event_t *ev, TickType_t timeout)
{
    return s_queue && xQueueReceive(s_queue, ev, timeout) == pdTRUE;
}
