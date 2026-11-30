// Драйвер SSD1306 128x64 по I2C: команди, кадровий буфер, вивід тексту
#include <string.h>
#include "esp_check.h"
#include "esp_log.h"
#include "driver/i2c_master.h"

#include "i2c_bus.h"
#include "ssd1306.h"
#include "font5x7.h"

static const char *TAG = "SSD1306";

// Керуючі байти протоколу SSD1306 (перший байт після адреси пристрою)
#define CTRL_CMD  0x00   // Co=0, D/C#=0 -> далі команди
#define CTRL_DATA 0x40   // Co=0, D/C#=1 -> далі дані для відеопам'яті (GDDRAM)

#define I2C_TIMEOUT_MS  100

static i2c_master_dev_handle_t s_dev;
static uint8_t s_fb[SSD1306_W * SSD1306_PAGES];         // Кадровий буфер (1024 байти)
static uint8_t s_tx[1 + SSD1306_W * SSD1306_PAGES];     // 0x40 + кадр для однієї I2C-транзакції

// ---------- низький рівень ----------

// Команда разом з аргументами (до 15 байт)
static esp_err_t cmds(const uint8_t *c, size_t n)
{
    uint8_t buf[16];
    if (n > sizeof(buf) - 1) return ESP_ERR_INVALID_SIZE;
    buf[0] = CTRL_CMD;
    memcpy(&buf[1], c, n);
    return i2c_master_transmit(s_dev, buf, n + 1, I2C_TIMEOUT_MS);
}

esp_err_t ssd1306_init(void)
{
    ESP_RETURN_ON_ERROR(i2c_bus_add_device(SSD1306_ADDR, 0, &s_dev), TAG, "add device");

    static const uint8_t init_seq[] = {
        0xAE,             // Display OFF на час налаштування
        0xD5, 0x80,       // Clock Divide Ratio — стандартна частота
        0xA8, 0x3F,       // Multiplex Ratio — 64 рядки
        0xD3, 0x00,       // Display Offset = 0
        0x40,             // Start Line = 0
        0x8D, 0x14,       // Charge Pump ON (обов'язково для живлення OLED)
        0x20, 0x00,       // Горизонтальна адресація
        0xA1,             // Segment Re-map (дзеркало по горизонталі)
        0xC8,             // COM Scan зверху вниз
        0xDA, 0x12,       // COM Pins для 128x64
        0x81, 0xCF,       // Контрастність
        0xD9, 0xF1,       // Pre-charge Period
        0xDB, 0x40,       // VCOMH Deselect Level
        0xA4,             // Вивід з RAM
        0xA6,             // Звичайний (не інверсний) режим
        0xAF              // Display ON
    };

    // Відправляємо кожну команду (1 байт або 2 байти з аргументом) окремою транзакцією
    size_t i = 0;
    while (i < sizeof(init_seq)) {
        uint8_t c = init_seq[i];
        size_t len = 1;
        if (c == 0xD5 || c == 0xA8 || c == 0xD3 || c == 0x8D || c == 0x20 ||
            c == 0xDA || c == 0x81 || c == 0xD9 || c == 0xDB) {
            len = 2;
        }
        ESP_RETURN_ON_ERROR(cmds(&init_seq[i], len), TAG, "init cmd 0x%02X", c);
        i += len;
    }

    ssd1306_clear();
    return ssd1306_flush();
}

esp_err_t ssd1306_flush(void)
{
    static const uint8_t col[]  = {0x21, 0, SSD1306_W - 1};       // Стовпці 0..127
    static const uint8_t page[] = {0x22, 0, SSD1306_PAGES - 1};   // Сторінки 0..7
    // Без логування: flush викликається часто, помилку логує застосунок
    esp_err_t err = cmds(col, sizeof(col));
    if (err == ESP_OK) err = cmds(page, sizeof(page));
    if (err != ESP_OK) return err;

    s_tx[0] = CTRL_DATA;
    memcpy(&s_tx[1], s_fb, sizeof(s_fb));
    return i2c_master_transmit(s_dev, s_tx, sizeof(s_tx), 1000);
}

// ---------- графіка ----------

void ssd1306_clear(void)
{
    memset(s_fb, 0, sizeof(s_fb));
}

void ssd1306_pixel(int x, int y, bool on)
{
    if (x < 0 || x >= SSD1306_W || y < 0 || y >= SSD1306_H) return;
    // Кожен байт — вертикальний стовпчик із 8 пікселів однієї сторінки
    if (on) s_fb[x + (y / 8) * SSD1306_W] |=  (1 << (y % 8));
    else    s_fb[x + (y / 8) * SSD1306_W] &= ~(1 << (y % 8));
}

void ssd1306_hline(int x, int y, int w)
{
    for (int i = 0; i < w; i++) ssd1306_pixel(x + i, y, true);
}

void ssd1306_rect(int x0, int y0, int x1, int y1)
{
    for (int x = x0; x <= x1; x++) { ssd1306_pixel(x, y0, 1); ssd1306_pixel(x, y1, 1); }
    for (int y = y0; y <= y1; y++) { ssd1306_pixel(x0, y, 1); ssd1306_pixel(x1, y, 1); }
}

static void draw_char(int x, int y, char c)
{
    if (c < 0x20 || c > 0x7E) c = '?';           // Невідомі символи -> '?'
    const uint8_t *g = font5x7[c - 0x20];
    for (int cx = 0; cx < 5; cx++)
        for (int cy = 0; cy < 8; cy++)
            ssd1306_pixel(x + cx, y + cy, g[cx] & (1 << cy));
}

int ssd1306_text(int x, int y, const char *s)
{
    for (; *s; s++, x += SSD1306_CHAR_W) draw_char(x, y, *s);
    return x;
}

void ssd1306_text_line(int page, const char *s)
{
    ssd1306_text(0, page * 8, s);
}

void ssd1306_text_centered(int page, const char *s)
{
    int w = (int)strlen(s) * SSD1306_CHAR_W - 1;
    ssd1306_text((SSD1306_W - w) / 2, page * 8, s);
}

void ssd1306_invert_page(int page)
{
    if (page < 0 || page >= SSD1306_PAGES) return;
    uint8_t *p = &s_fb[page * SSD1306_W];
    for (int i = 0; i < SSD1306_W; i++) p[i] ^= 0xFF;
}
