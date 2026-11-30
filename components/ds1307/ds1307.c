// Годинник реального часу DS1307 по I2C
#include <string.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

#include "i2c_bus.h"
#include "ds1307.h"


#define DS1307_REG_SEC  0x00
#define I2C_TIMEOUT_MS  100

static i2c_master_dev_handle_t s_dev;

static inline uint8_t bcd2bin(uint8_t v) { return (v >> 4) * 10 + (v & 0x0F); }
static inline uint8_t bin2bcd(uint8_t v) { return ((v / 10) << 4) | (v % 10); }

esp_err_t ds1307_init(void)
{
    return i2c_bus_add_device(DS1307_ADDR, DS1307_I2C_FREQ_HZ, &s_dev);
}

// ---------- Unix-час (алгоритм days_from_civil, H. Hinnant) ----------

// Кількість днів від 1970-01-01 до дати y-m-d (m = 1..12)
static int32_t days_from_civil(int32_t y, int32_t m, int32_t d)
{
    y -= m <= 2;
    int32_t era = (y >= 0 ? y : y - 399) / 400;
    int32_t yoe = y - era * 400;                                   // [0, 399]
    int32_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;  // [0, 365]
    int32_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;           // [0, 146096]
    return era * 146097 + doe - 719468;
}

uint32_t ds1307_tm_to_unix(const struct tm *t)
{
    int32_t days = days_from_civil(t->tm_year + 1900, t->tm_mon + 1, t->tm_mday);
    return (uint32_t)days * 86400u + t->tm_hour * 3600u + t->tm_min * 60u + t->tm_sec;
}

void ds1307_unix_to_tm(uint32_t ts, struct tm *t)
{
    memset(t, 0, sizeof(*t));
    int32_t days = (int32_t)(ts / 86400u);
    uint32_t rem = ts % 86400u;
    t->tm_hour = rem / 3600;
    t->tm_min  = (rem % 3600) / 60;
    t->tm_sec  = rem % 60;
    t->tm_wday = (days + 4) % 7;                 // 1970-01-01 — четвер

    // civil_from_days
    int32_t z = days + 719468;
    int32_t era = (z >= 0 ? z : z - 146096) / 146097;
    int32_t doe = z - era * 146097;
    int32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    int32_t y = yoe + era * 400;
    int32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    int32_t mp = (5 * doy + 2) / 153;
    int32_t d = doy - (153 * mp + 2) / 5 + 1;
    int32_t m = mp + (mp < 10 ? 3 : -9);
    y += (m <= 2);

    t->tm_year = y - 1900;
    t->tm_mon  = m - 1;
    t->tm_mday = d;
    t->tm_yday = days - days_from_civil(y, 1, 1);
}

// ---------- обмін з чипом ----------

esp_err_t ds1307_write(const struct tm *t)
{
    // День тижня рахуємо самі, щоб не залежати від того, що заповнено у t
    struct tm norm;
    ds1307_unix_to_tm(ds1307_tm_to_unix(t), &norm);

    uint8_t buf[8] = {
        DS1307_REG_SEC,
        bin2bcd(norm.tm_sec) & 0x7F,             // CH = 0 -> годинник іде
        bin2bcd(norm.tm_min),
        bin2bcd(norm.tm_hour),                   // біт 6 = 0 -> 24-годинний режим
        bin2bcd(norm.tm_wday + 1),               // 1..7
        bin2bcd(norm.tm_mday),
        bin2bcd(norm.tm_mon + 1),
        bin2bcd(norm.tm_year - 100),             // 2000..2099 -> 00..99
    };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

esp_err_t ds1307_read(struct tm *t)
{
    uint8_t reg = DS1307_REG_SEC;
    uint8_t d[7];
    // Без логування: read викликається кожні 200 мс, статус помилки логує застосунок
    esp_err_t err = i2c_master_transmit_receive(s_dev, &reg, 1, d, sizeof(d), I2C_TIMEOUT_MS);
    if (err != ESP_OK) return err;

    if (d[0] & 0x80) return ESP_ERR_INVALID_STATE;   // CH=1: осцилятор зупинений

    struct tm r = {0};
    r.tm_sec = bcd2bin(d[0] & 0x7F);
    r.tm_min = bcd2bin(d[1] & 0x7F);
    if (d[2] & 0x40) {                               // 12-годинний режим
        int h = bcd2bin(d[2] & 0x1F) % 12;
        if (d[2] & 0x20) h += 12;                    // PM
        r.tm_hour = h;
    } else {
        r.tm_hour = bcd2bin(d[2] & 0x3F);
    }
    r.tm_mday = bcd2bin(d[4] & 0x3F);
    r.tm_mon  = bcd2bin(d[5] & 0x1F) - 1;
    r.tm_year = bcd2bin(d[6]) + 100;

    // Захист від сміття в регістрах (наприклад, новий чип без встановленого часу)
    if (r.tm_sec > 59 || r.tm_min > 59 || r.tm_hour > 23 ||
        r.tm_mday < 1 || r.tm_mday > 31 || r.tm_mon < 0 || r.tm_mon > 11) {
        return ESP_ERR_INVALID_STATE;
    }

    // Нормалізація + день тижня/року
    ds1307_unix_to_tm(ds1307_tm_to_unix(&r), t);
    return ESP_OK;
}
