// Метеостанція-логер: ESP32-S3 + SSD1306 + DS1307 + BME280 + енкодер + UART
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "i2c_bus.h"
#include "ssd1306.h"
#include "ds1307.h"
#include "bme_sensor.h"
#include "encoder.h"
#include "history.h"
#include "uart_cmd.h"

static const char *TAG = "METEO";

// ---------------- Апаратна частина ----------------
#define I2C_SDA_GPIO    8
#define I2C_SCL_GPIO    10      // За завданням 9, але контакт GPIO 9 на платі не працює
#define I2C_FREQ_HZ     400000

// ---------------- Таймінги ----------------
#define LOOP_PERIOD_MS          50      // Період головного циклу (очікування подій енкодера)
#define RTC_READ_MS             200     // Опитування RTC (щоб секунди на екрані не "запізнювались")
#define SENSOR_READ_MS          1000    // Опитування BME280
#define SENSOR_RETRY_MS         5000    // Повторна ініціалізація датчика після помилки
#define UI_TIMEOUT_MS           30000   // Бездіяльність -> головний екран
#define DEFAULT_INTERVAL_IDX    3       // 10 с

// Набір інтервалів запису: 1 с … 1 год
static const uint32_t k_intervals[] = {1, 2, 5, 10, 15, 30, 60, 120, 300, 600, 900, 1800, 3600};
#define N_INTERVALS (sizeof(k_intervals) / sizeof(k_intervals[0]))

// ---------------- Стан інтерфейсу ----------------
typedef enum { UI_BROWSE, UI_HIST, UI_INTERVAL, UI_TIME, UI_CLEAR } ui_mode_t;

typedef enum { MENU_MAIN, MENU_HISTORY, MENU_INTERVAL, MENU_SET_TIME, MENU_CLEAR, MENU_COUNT } menu_item_t;
static const char *k_menu_names[MENU_COUNT] = {"MAIN", "HISTORY", "INTERVAL", "SET TIME", "CLEAR LOG"};

typedef enum { F_YEAR, F_MONTH, F_DAY, F_HOUR, F_MIN, F_SEC, F_COUNT } time_field_t;
static const char *k_field_names[F_COUNT] = {"YEAR", "MONTH", "DAY", "HOUR", "MINUTE", "SECOND"};

typedef enum { RTC_OK, RTC_ERROR, RTC_STOPPED } rtc_status_t;

// Дані застосунку
static struct {
    rtc_status_t rtc;
    struct tm    now;               // Останній зчитаний час (дійсний, якщо rtc == RTC_OK)
    bool         sensor_ok;
    bme_data_t   data;              // Останні покази датчика
    size_t       interval_idx;      // Індекс у k_intervals
    int64_t      last_log_us;
    bool         logged_once;
} s_app = { .rtc = RTC_OK, .interval_idx = DEFAULT_INTERVAL_IDX };

// Стан інтерфейсу
static struct {
    ui_mode_t    mode;
    menu_item_t  item;
    size_t       hist_pos;          // 0 — найновіший запис
    size_t       interval_sel;
    int          ed[F_COUNT];       // Редагований час: рік, місяць(1..12), день, год, хв, с
    time_field_t field;
    bool         clear_yes;
    int64_t      last_activity_us;
    bool         dirty;             // Потрібно перемалювати екран
} s_ui;

// ====================================================================
//  Допоміжні функції
// ====================================================================

static bool is_leap(int y) { return (y % 4 == 0 && y % 100 != 0) || y % 400 == 0; }

static int days_in_month(int y, int m)   // m = 1..12
{
    static const uint8_t d[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    return (m == 2 && is_leap(y)) ? 29 : d[m - 1];
}

// Число з фіксованою комою -> рядок: div = 100 -> "23.15", div = 10 -> "1013.2"
static void fmt_fixed(char *buf, size_t n, int32_t v, int32_t div)
{
    const char *sign = v < 0 ? "-" : "";
    unsigned long a = v < 0 ? (unsigned long)(-(int64_t)v) : (unsigned long)v;
    if (div == 100) snprintf(buf, n, "%s%lu.%02lu", sign, a / 100, a % 100);
    else            snprintf(buf, n, "%s%lu.%lu",   sign, a / 10,  a % 10);
}

static void fmt_interval(char *buf, size_t n, uint32_t s)
{
    if (s < 60)        snprintf(buf, n, "%lu s",   (unsigned long)s);
    else if (s < 3600) snprintf(buf, n, "%lu min", (unsigned long)(s / 60));
    else               snprintf(buf, n, "%lu h",   (unsigned long)(s / 3600));
}

// Unix-час -> "30.11.2026 14:00:00" (fmt задає формат strftime)
static void fmt_ts(char *buf, size_t n, uint32_t ts, const char *fmt)
{
    struct tm t;
    ds1307_unix_to_tm(ts, &t);
    strftime(buf, n, fmt, &t);
}

static const char *rtc_status_str(rtc_status_t st)
{
    return st == RTC_STOPPED ? "RTC STOPPED" : "RTC ERROR";
}

// Поточні покази -> запис історії (без float)
static record_t make_record(void)
{
    record_t r = {0};
    r.timestamp = (s_app.rtc == RTC_OK) ? ds1307_tm_to_unix(&s_app.now) : 0;

    int32_t t = s_app.data.temp_x100;
    if (t > INT16_MAX) t = INT16_MAX;
    if (t < INT16_MIN) t = INT16_MIN;
    r.temp_x100 = (int16_t)t;

    uint32_t h = s_app.data.hum_x100;
    r.hum_x100 = (uint16_t)(h > 10000 ? 10000 : h);

    uint32_t p = (s_app.data.press_pa + 5) / 10;          // Па -> десяті гПа з округленням
    r.press_x10 = (uint16_t)(p > UINT16_MAX ? UINT16_MAX : p);
    return r;
}

// ====================================================================
//  Зчитування пристроїв та логування
// ====================================================================

static void read_rtc(void)
{
    struct tm t;
    esp_err_t err = ds1307_read(&t);
    rtc_status_t st = (err == ESP_OK) ? RTC_OK
                    : (err == ESP_ERR_INVALID_STATE) ? RTC_STOPPED : RTC_ERROR;

    if (st != s_app.rtc) {
        if (st == RTC_OK) ESP_LOGI(TAG, "RTC знову працює");
        else              ESP_LOGW(TAG, "%s (%s)", rtc_status_str(st), esp_err_to_name(err));
        s_app.rtc = st;
        s_ui.dirty = true;
    }
    if (st == RTC_OK) {
        if (t.tm_sec != s_app.now.tm_sec || t.tm_min != s_app.now.tm_min) s_ui.dirty = true;
        s_app.now = t;
    }
}

static void read_sensor(void)
{
    static int64_t last_retry_us;
    bme_data_t d;
    esp_err_t err = bme_read(&d);

    // Датчик не ініціалізований -> періодично пробуємо ще раз
    if (err == ESP_ERR_INVALID_STATE) {
        int64_t now = esp_timer_get_time();
        if (now - last_retry_us >= SENSOR_RETRY_MS * 1000LL) {
            last_retry_us = now;
            if (bme_init() == ESP_OK) err = bme_read(&d);
        }
    }

    bool ok = (err == ESP_OK);
    if (ok != s_app.sensor_ok) {
        if (ok) ESP_LOGI(TAG, "Датчик BME280 працює");
        else    ESP_LOGW(TAG, "SENSOR ERROR (%s)", esp_err_to_name(err));
        s_app.sensor_ok = ok;
        s_ui.dirty = true;
    }
    if (ok) {
        if (memcmp(&d, &s_app.data, sizeof(d)) != 0) s_ui.dirty = true;
        s_app.data = d;
    }
}

static void log_record(void)
{
    if (!s_app.sensor_ok) {
        ESP_LOGW(TAG, "Запис пропущено: SENSOR ERROR");
        return;
    }
    record_t r = make_record();
    history_add(&r);

    char t[12], h[12], p[12], dt[32] = "час невідомий";   // кирилиця в UTF-8 — 2 байти на літеру
    fmt_fixed(t, sizeof(t), r.temp_x100, 100);
    fmt_fixed(h, sizeof(h), r.hum_x100, 100);
    fmt_fixed(p, sizeof(p), r.press_x10, 10);
    if (r.timestamp) fmt_ts(dt, sizeof(dt), r.timestamp, "%Y-%m-%d %H:%M:%S");
    ESP_LOGI(TAG, "Запис %u/%u: %s | T=%s C | H=%s %% | P=%s hPa",
             (unsigned)history_count(), (unsigned)history_capacity(), dt, t, h, p);
    s_ui.dirty = true;
}

// ====================================================================
//  Команди UART
// ====================================================================

static void cmd_get(void)
{
    char dt[24], t[12], h[12], p[12];
    if (s_app.rtc == RTC_OK) strftime(dt, sizeof(dt), "%Y-%m-%d %H:%M:%S", &s_app.now);
    else                     snprintf(dt, sizeof(dt), "%s", rtc_status_str(s_app.rtc));

    if (s_app.sensor_ok) {
        fmt_fixed(t, sizeof(t), s_app.data.temp_x100, 100);
        fmt_fixed(h, sizeof(h), (int32_t)s_app.data.hum_x100, 100);
        fmt_fixed(p, sizeof(p), (int32_t)((s_app.data.press_pa + 5) / 10), 10);
        printf("%s, T=%s C, H=%s %%, P=%s hPa\n", dt, t, h, p);
    } else {
        printf("%s, SENSOR ERROR\n", dt);
    }
    char iv[12];
    fmt_interval(iv, sizeof(iv), k_intervals[s_app.interval_idx]);
    printf("Records: %u/%u, interval: %s\n",
           (unsigned)history_count(), (unsigned)history_capacity(), iv);
}

static esp_err_t cmd_set_time(const struct tm *t)
{
    esp_err_t err = ds1307_write(t);
    if (err == ESP_OK) {
        char dt[24];
        strftime(dt, sizeof(dt), "%Y-%m-%d %H:%M:%S", t);
        ESP_LOGI(TAG, "Час встановлено через UART: %s", dt);
        read_rtc();
        s_ui.dirty = true;
    }
    return err;
}

static void cmd_dump(void)
{
    size_t n = history_count();
    printf("idx,timestamp,datetime,temp_C,hum_pct,press_hPa\n");
    for (size_t i = 0; i < n; i++) {             // Від найстарішого до найновішого
        record_t r;
        if (history_get_oldest(i, &r) != ESP_OK) break;
        char dt[24] = "", t[12], h[12], p[12];
        if (r.timestamp) fmt_ts(dt, sizeof(dt), r.timestamp, "%Y-%m-%d %H:%M:%S");
        fmt_fixed(t, sizeof(t), r.temp_x100, 100);
        fmt_fixed(h, sizeof(h), r.hum_x100, 100);
        fmt_fixed(p, sizeof(p), r.press_x10, 10);
        printf("%u,%" PRIu32 ",%s,%s,%s,%s\n", (unsigned)i, r.timestamp, dt, t, h, p);
    }
    ESP_LOGI(TAG, "DUMP: вивантажено %u записів", (unsigned)n);
}

static void cmd_clear(void)
{
    history_clear();
    s_ui.hist_pos = 0;
    s_ui.dirty = true;
    ESP_LOGI(TAG, "Історію очищено (UART)");
}

// ====================================================================
//  Автомат станів інтерфейсу
// ====================================================================

static void go_home(void)
{
    s_ui.mode = UI_BROWSE;
    s_ui.item = MENU_MAIN;
    s_ui.dirty = true;
}

static void open_item(void)
{
    switch (s_ui.item) {
    case MENU_MAIN:
        return;                                  // Головний екран і так відкритий
    case MENU_HISTORY:
        s_ui.hist_pos = 0;
        s_ui.mode = UI_HIST;
        break;
    case MENU_INTERVAL:
        s_ui.interval_sel = s_app.interval_idx;
        s_ui.mode = UI_INTERVAL;
        break;
    case MENU_SET_TIME:
        if (s_app.rtc == RTC_OK) {
            s_ui.ed[F_YEAR]  = s_app.now.tm_year + 1900;
            s_ui.ed[F_MONTH] = s_app.now.tm_mon + 1;
            s_ui.ed[F_DAY]   = s_app.now.tm_mday;
            s_ui.ed[F_HOUR]  = s_app.now.tm_hour;
            s_ui.ed[F_MIN]   = s_app.now.tm_min;
            s_ui.ed[F_SEC]   = s_app.now.tm_sec;
        } else {
            const int def[F_COUNT] = {2026, 1, 1, 0, 0, 0};
            memcpy(s_ui.ed, def, sizeof(def));
        }
        s_ui.field = F_YEAR;
        s_ui.mode = UI_TIME;
        break;
    case MENU_CLEAR:
        s_ui.clear_yes = false;                  // За замовчуванням NO
        s_ui.mode = UI_CLEAR;
        break;
    default:
        return;
    }
    ESP_LOGI(TAG, "Меню: відкрито %s", k_menu_names[s_ui.item]);
}

static int wrap(int v, int lo, int hi)
{
    if (v > hi) return lo;
    if (v < lo) return hi;
    return v;
}

static void edit_time_field(int delta)
{
    int *e = s_ui.ed;
    switch (s_ui.field) {
    case F_YEAR:  e[F_YEAR]  = wrap(e[F_YEAR] + delta, 2000, 2099); break;
    case F_MONTH: e[F_MONTH] = wrap(e[F_MONTH] + delta, 1, 12);     break;
    case F_DAY:   e[F_DAY]   = wrap(e[F_DAY] + delta, 1, days_in_month(e[F_YEAR], e[F_MONTH])); break;
    case F_HOUR:  e[F_HOUR]  = wrap(e[F_HOUR] + delta, 0, 23);      break;
    case F_MIN:   e[F_MIN]   = wrap(e[F_MIN] + delta, 0, 59);       break;
    case F_SEC:   e[F_SEC]   = wrap(e[F_SEC] + delta, 0, 59);       break;
    default: break;
    }
    // Після зміни року/місяця день може вийти за межі (31 -> лютий)
    int dim = days_in_month(e[F_YEAR], e[F_MONTH]);
    if (e[F_DAY] > dim) e[F_DAY] = dim;
}

static void save_edited_time(void)
{
    struct tm t = {
        .tm_year = s_ui.ed[F_YEAR] - 1900, .tm_mon = s_ui.ed[F_MONTH] - 1, .tm_mday = s_ui.ed[F_DAY],
        .tm_hour = s_ui.ed[F_HOUR], .tm_min = s_ui.ed[F_MIN], .tm_sec = s_ui.ed[F_SEC],
    };
    esp_err_t err = ds1307_write(&t);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "Час встановлено з меню: %04d-%02d-%02d %02d:%02d:%02d",
                 s_ui.ed[F_YEAR], s_ui.ed[F_MONTH], s_ui.ed[F_DAY],
                 s_ui.ed[F_HOUR], s_ui.ed[F_MIN], s_ui.ed[F_SEC]);
        read_rtc();
    } else {
        ESP_LOGE(TAG, "Не вдалося записати час: %s", esp_err_to_name(err));
    }
}

static void handle_event(enc_event_t ev)
{
    s_ui.last_activity_us = esp_timer_get_time();
    s_ui.dirty = true;
    int delta = (ev == ENC_CW) ? 1 : (ev == ENC_CCW) ? -1 : 0;
    bool press = (ev == ENC_PRESS);

    switch (s_ui.mode) {
    case UI_BROWSE:
        if (press) open_item();
        else s_ui.item = (menu_item_t)((s_ui.item + MENU_COUNT + delta) % MENU_COUNT);
        break;

    case UI_HIST: {
        if (press) { s_ui.mode = UI_BROWSE; break; }
        size_t n = history_count();
        if (delta > 0 && s_ui.hist_pos + 1 < n) s_ui.hist_pos++;   // CW -> старіший
        if (delta < 0 && s_ui.hist_pos > 0)     s_ui.hist_pos--;   // CCW -> новіший
        break;
    }

    case UI_INTERVAL:
        if (press) {
            s_app.interval_idx = s_ui.interval_sel;
            char iv[12];
            fmt_interval(iv, sizeof(iv), k_intervals[s_app.interval_idx]);
            ESP_LOGI(TAG, "Інтервал запису: %s", iv);
            s_ui.mode = UI_BROWSE;
            break;
        }
        if (delta > 0 && s_ui.interval_sel + 1 < N_INTERVALS) s_ui.interval_sel++;
        if (delta < 0 && s_ui.interval_sel > 0)               s_ui.interval_sel--;
        break;

    case UI_TIME:
        if (press) {
            s_ui.field++;
            if (s_ui.field >= F_COUNT) {         // Після секунд — запис у DS1307
                save_edited_time();
                go_home();
            }
        } else {
            edit_time_field(delta);
        }
        break;

    case UI_CLEAR:
        if (press) {
            if (s_ui.clear_yes) {
                history_clear();
                ESP_LOGI(TAG, "Історію очищено (меню)");
            } else {
                ESP_LOGI(TAG, "Очищення скасовано");
            }
            s_ui.mode = UI_BROWSE;
        } else {
            s_ui.clear_yes = !s_ui.clear_yes;
        }
        break;
    }
}

// ====================================================================
//  Екрани (8 рядків по 21 символу)
// ====================================================================

static void draw_title(const char *title)
{
    ssd1306_text_centered(0, title);
    ssd1306_hline(0, 10, SSD1306_W);
}

static void draw_bottom(const char *s)
{
    ssd1306_text_centered(7, s);
    ssd1306_invert_page(7);
}

static void draw_values(int first_page, int32_t t_x100, int32_t h_x100, int32_t p_x10)
{
    char v[12], b[24];
    fmt_fixed(v, sizeof(v), t_x100, 100); snprintf(b, sizeof(b), "T: %s C", v);   ssd1306_text(8, first_page * 8, b);
    fmt_fixed(v, sizeof(v), h_x100, 100); snprintf(b, sizeof(b), "H: %s %%", v);  ssd1306_text(8, (first_page + 1) * 8, b);
    fmt_fixed(v, sizeof(v), p_x10, 10);   snprintf(b, sizeof(b), "P: %s hPa", v); ssd1306_text(8, (first_page + 2) * 8, b);
}

static void draw_main(void)
{
    char b[24];
    if (s_app.rtc == RTC_OK) {
        strftime(b, sizeof(b), "%d.%m.%Y %H:%M:%S", &s_app.now);
        ssd1306_text_centered(0, b);
    } else {
        ssd1306_text_centered(0, rtc_status_str(s_app.rtc));
    }
    ssd1306_hline(0, 10, SSD1306_W);

    if (s_app.sensor_ok) {
        draw_values(2, s_app.data.temp_x100, (int32_t)s_app.data.hum_x100,
                    (int32_t)((s_app.data.press_pa + 5) / 10));
    } else {
        ssd1306_text_centered(3, "SENSOR ERROR");
    }

    char iv[12];
    fmt_interval(iv, sizeof(iv), k_intervals[s_app.interval_idx]);
    snprintf(b, sizeof(b), "Log:%u  Int:%s", (unsigned)history_count(), iv);
    ssd1306_text_centered(5, b);

    if (s_ui.item != MENU_MAIN) ssd1306_text_centered(6, "push to open");

    snprintf(b, sizeof(b), "< %s >", k_menu_names[s_ui.item]);
    draw_bottom(b);
}

static void draw_hist(void)
{
    char b[24];
    size_t n = history_count();
    if (n == 0) {
        draw_title("HISTORY");
        ssd1306_text_centered(3, "No records");
    } else {
        if (s_ui.hist_pos >= n) s_ui.hist_pos = n - 1;
        snprintf(b, sizeof(b), "HISTORY %u/%u", (unsigned)(s_ui.hist_pos + 1), (unsigned)n);
        draw_title(b);

        record_t r;
        history_get_newest(s_ui.hist_pos, &r);
        if (r.timestamp) fmt_ts(b, sizeof(b), r.timestamp, "%d.%m.%Y %H:%M:%S");
        else             snprintf(b, sizeof(b), "time unknown");
        ssd1306_text_centered(2, b);
        draw_values(3, r.temp_x100, r.hum_x100, r.press_x10);
    }
    draw_bottom("turn:scroll push:back");
}

static void draw_interval(void)
{
    char iv[12], b[24];
    draw_title("INTERVAL");
    fmt_interval(iv, sizeof(iv), k_intervals[s_ui.interval_sel]);
    snprintf(b, sizeof(b), "< %s >", iv);
    ssd1306_text_centered(3, b);
    fmt_interval(iv, sizeof(iv), k_intervals[s_app.interval_idx]);
    snprintf(b, sizeof(b), "now: %s", iv);
    ssd1306_text_centered(5, b);
    draw_bottom("push: save");
}

// Рядок по центру сторінки + підкреслення символів [off, off+len)
static void draw_underlined(int page, const char *s, int off, int len, bool underline)
{
    int x0 = (SSD1306_W - ((int)strlen(s) * SSD1306_CHAR_W - 1)) / 2;
    ssd1306_text_centered(page, s);
    if (underline) ssd1306_hline(x0 + off * SSD1306_CHAR_W, page * 8 + 9, len * SSD1306_CHAR_W - 1);
}

static void draw_time(void)
{
    // Позиція (зсув, довжина) кожного поля у рядках "YYYY-MM-DD" та "HH:MM:SS"
    static const int off[F_COUNT] = {0, 5, 8, 0, 3, 6};
    static const int len[F_COUNT] = {4, 2, 2, 2, 2, 2};
    const int *e = s_ui.ed;
    char b[24];

    draw_title("SET TIME");
    snprintf(b, sizeof(b), "%04d-%02d-%02d", e[F_YEAR], e[F_MONTH], e[F_DAY]);
    draw_underlined(2, b, off[s_ui.field], len[s_ui.field], s_ui.field <= F_DAY);
    snprintf(b, sizeof(b), "%02d:%02d:%02d", e[F_HOUR], e[F_MIN], e[F_SEC]);
    draw_underlined(4, b, off[s_ui.field], len[s_ui.field], s_ui.field >= F_HOUR);
    snprintf(b, sizeof(b), "Edit: %s", k_field_names[s_ui.field]);
    ssd1306_text_centered(6, b);
    draw_bottom("turn:+/- push:next");
}

static void draw_clear(void)
{
    char b[24];
    draw_title("CLEAR LOG?");
    snprintf(b, sizeof(b), "Records: %u", (unsigned)history_count());
    ssd1306_text_centered(2, b);

    const int y = 4 * 8, x_no = 30, x_yes = 80;
    ssd1306_text(x_no, y, "NO");
    ssd1306_text(x_yes, y, "YES");
    if (s_ui.clear_yes) ssd1306_rect(x_yes - 4, y - 3, x_yes + 3 * SSD1306_CHAR_W + 2, y + 9);
    else                ssd1306_rect(x_no - 4,  y - 3, x_no + 2 * SSD1306_CHAR_W + 2,  y + 9);
    draw_bottom("push: confirm");
}

static void redraw(void)
{
    static bool disp_err;
    ssd1306_clear();
    switch (s_ui.mode) {
    case UI_BROWSE:   draw_main();     break;
    case UI_HIST:     draw_hist();     break;
    case UI_INTERVAL: draw_interval(); break;
    case UI_TIME:     draw_time();     break;
    case UI_CLEAR:    draw_clear();    break;
    }
    esp_err_t err = ssd1306_flush();
    if ((err != ESP_OK) != disp_err) {           // Логуємо лише зміну стану
        disp_err = (err != ESP_OK);
        if (disp_err) ESP_LOGE(TAG, "Дисплей: %s", esp_err_to_name(err));
        else          ESP_LOGI(TAG, "Дисплей знову працює");
    }
}

// ====================================================================
//  main
// ====================================================================
void app_main(void)
{
    ESP_LOGI(TAG, "Метеостанція-логер: старт");

    // 1. Ініціалізація: I2C, дисплей, RTC, BME280, історія, енкодер, UART
    ESP_ERROR_CHECK(i2c_bus_init(I2C_SDA_GPIO, I2C_SCL_GPIO, I2C_FREQ_HZ));
    i2c_bus_scan();

    if (ssd1306_init() != ESP_OK) ESP_LOGE(TAG, "SSD1306 не ініціалізовано");
    if (ds1307_init() != ESP_OK)  ESP_LOGE(TAG, "DS1307 не зареєстровано");
    if (bme_init() != ESP_OK)     ESP_LOGE(TAG, "BME280 не ініціалізовано");
    ESP_ERROR_CHECK(history_init(HISTORY_DEFAULT_CAPACITY));
    ESP_ERROR_CHECK(encoder_init());

    const uart_cmd_handlers_t handlers = {
        .on_get = cmd_get,
        .on_set_time = cmd_set_time,
        .on_dump = cmd_dump,
        .on_clear = cmd_clear,
    };
    ESP_ERROR_CHECK(uart_cmd_init(&handlers));

    read_rtc();
    read_sensor();
    s_ui.last_activity_us = esp_timer_get_time();
    s_ui.dirty = true;

    int64_t t_rtc = 0, t_sensor = 0;

    // 2. Головний цикл
    while (1) {
        int64_t now = esp_timer_get_time();

        // Зчитування RTC і датчика
        if (now - t_rtc >= RTC_READ_MS * 1000LL)       { t_rtc = now;    read_rtc(); }
        if (now - t_sensor >= SENSOR_READ_MS * 1000LL) { t_sensor = now; read_sensor(); }

        // Запис в історію, якщо минув інтервал
        int64_t interval_us = (int64_t)k_intervals[s_app.interval_idx] * 1000000LL;
        if (!s_app.logged_once || now - s_app.last_log_us >= interval_us) {
            log_record();
            s_app.last_log_us = now;
            s_app.logged_once = true;
        }

        // Команди UART
        uart_cmd_poll();

        // Події енкодера (очікування до LOOP_PERIOD_MS задає темп циклу)
        enc_event_t ev;
        if (encoder_get_event(&ev, pdMS_TO_TICKS(LOOP_PERIOD_MS))) {
            do { handle_event(ev); } while (encoder_get_event(&ev, 0));
        }

        // Таймаут бездіяльності -> головний екран
        bool at_home = (s_ui.mode == UI_BROWSE && s_ui.item == MENU_MAIN);
        if (!at_home && esp_timer_get_time() - s_ui.last_activity_us >= UI_TIMEOUT_MS * 1000LL) {
            ESP_LOGI(TAG, "Таймаут бездіяльності -> MAIN");
            go_home();
        }

        // Перемальовування екрана (лише якщо щось змінилось)
        if (s_ui.dirty) {
            s_ui.dirty = false;
            redraw();
        }
    }
}
