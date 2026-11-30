// Обгортка над шиною I2C (новий драйвер i2c_master, ESP-IDF v5.x+)
#include "i2c_bus.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "driver/gpio.h"

static const char *TAG = "I2C_BUS";

#define I2C_PROBE_TIMEOUT_MS 50

static i2c_master_bus_handle_t s_bus;
static uint32_t                s_freq_hz;

// Діагностика ліній до створення шини.
// Вмикаємо підтяжку до GND: якщо модуль підключений і живлений, його резистори
// підтягують лінію до VCC і ми читаємо 1. Читаємо 0 — дріт не доходить, немає живлення
// або на модулі немає підтяжок.
static void check_line(int gpio, const char *name)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << gpio,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
    };
    gpio_config(&cfg);
    esp_rom_delay_us(100);
    int with_pd = gpio_get_level(gpio);

    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.pull_up_en = GPIO_PULLUP_ENABLE;
    gpio_config(&cfg);
    esp_rom_delay_us(100);
    int with_pu = gpio_get_level(gpio);

    if (with_pd == 1) {
        ESP_LOGI(TAG, "%s (GPIO %d): OK — є зовнішня підтяжка, модуль підключений", name, gpio);
    } else if (with_pu == 0) {
        ESP_LOGE(TAG, "%s (GPIO %d): лінія притиснута до GND (замикання або модуль без живлення тягне вниз)", name, gpio);
    } else {
        ESP_LOGW(TAG, "%s (GPIO %d): зовнішньої підтяжки немає — дріт не доходить, модуль без живлення або без резисторів", name, gpio);
    }
    gpio_reset_pin(gpio);
}

esp_err_t i2c_bus_init(int sda_gpio, int scl_gpio, uint32_t freq_hz)
{
    if (s_bus) return ESP_OK;                    // Шина вже створена

    check_line(sda_gpio, "SDA");
    check_line(scl_gpio, "SCL");

    i2c_master_bus_config_t cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .sda_io_num = sda_gpio,
        .scl_io_num = scl_gpio,
        .glitch_ignore_cnt = 7,                  // Фільтрація коротких завад на лінії
        .flags.enable_internal_pullup = true,    // Внутрішня підтяжка (краще додати зовнішні 4.7 кОм)
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&cfg, &s_bus), TAG, "new bus");
    s_freq_hz = freq_hz;
    ESP_LOGI(TAG, "Шина I2C: SDA=%d SCL=%d, %lu Гц", sda_gpio, scl_gpio, (unsigned long)freq_hz);
    return ESP_OK;
}

i2c_master_bus_handle_t i2c_bus_handle(void)
{
    return s_bus;
}

esp_err_t i2c_bus_add_device(uint8_t addr, uint32_t speed_hz, i2c_master_dev_handle_t *out)
{
    ESP_RETURN_ON_FALSE(s_bus, ESP_ERR_INVALID_STATE, TAG, "bus not initialized");
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = speed_hz ? speed_hz : s_freq_hz,
    };
    return i2c_master_bus_add_device(s_bus, &dev_cfg, out);
}

bool i2c_bus_probe(uint8_t addr)
{
    return s_bus && i2c_master_probe(s_bus, addr, I2C_PROBE_TIMEOUT_MS) == ESP_OK;
}

void i2c_bus_scan(void)
{
    for (uint8_t a = 0x08; a < 0x78; a++) {
        if (i2c_bus_probe(a)) {
            ESP_LOGI(TAG, "Знайдено пристрій: 0x%02X", a);
        }
    }
}
