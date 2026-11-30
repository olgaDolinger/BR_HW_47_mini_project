// BME280 по I2C через офіційний драйвер Bosch (bosch/bme280.c).
// Компонент збирається з BME280_32BIT_ENABLE: компенсація в цілих числах,
// T — у сотих °C, H — у 1/1024 %, P — у Па.
#include <string.h>
#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "driver/i2c_master.h"

#include "i2c_bus.h"
#include "bme280.h"
#include "bme_sensor.h"

static const char *TAG = "BME280";

#define I2C_TIMEOUT_MS  100

static i2c_master_dev_handle_t s_dev;
static struct bme280_dev       s_bme;
static bool                    s_ok;

/* ---------- callback-и для драйвера Bosch ---------- */
static BME280_INTF_RET_TYPE bme_i2c_read(uint8_t reg_addr, uint8_t *reg_data,
                                         uint32_t len, void *intf_ptr)
{
    i2c_master_dev_handle_t dev = (i2c_master_dev_handle_t)intf_ptr;
    esp_err_t err = i2c_master_transmit_receive(dev, &reg_addr, 1, reg_data, len, I2C_TIMEOUT_MS);
    return (err == ESP_OK) ? BME280_INTF_RET_SUCCESS : -1;
}

static BME280_INTF_RET_TYPE bme_i2c_write(uint8_t reg_addr, const uint8_t *reg_data,
                                          uint32_t len, void *intf_ptr)
{
    i2c_master_dev_handle_t dev = (i2c_master_dev_handle_t)intf_ptr;
    uint8_t buf[32];
    if (len > sizeof(buf) - 1) return -1;
    buf[0] = reg_addr;
    memcpy(&buf[1], reg_data, len);
    esp_err_t err = i2c_master_transmit(dev, buf, len + 1, I2C_TIMEOUT_MS);
    return (err == ESP_OK) ? BME280_INTF_RET_SUCCESS : -1;
}

static void bme_delay_us(uint32_t period, void *intf_ptr)
{
    (void)intf_ptr;
    esp_rom_delay_us(period);
}

/* ---------- API ---------- */
esp_err_t bme_init(void)
{
    s_ok = false;

    uint8_t addr = BME_ADDR_LOW;
    if (!i2c_bus_probe(BME_ADDR_LOW)) {
        addr = BME_ADDR_HIGH;
    }
    ESP_LOGD(TAG, "Адреса: 0x%02X", addr);   // D: init повторюється кожні 5 с при помилці

    if (!s_dev) {
        ESP_RETURN_ON_ERROR(i2c_bus_add_device(addr, 0, &s_dev), TAG, "add device");
    }

    s_bme.intf     = BME280_I2C_INTF;
    s_bme.read     = bme_i2c_read;
    s_bme.write    = bme_i2c_write;
    s_bme.delay_us = bme_delay_us;
    s_bme.intf_ptr = s_dev;

    if (bme280_init(&s_bme) != BME280_OK) {
        ESP_LOGD(TAG, "bme280_init: помилка (перевірте адресу/підключення)");
        return ESP_FAIL;
    }

    // Oversampling x1, нормальний режим, standby 0.5 мс, фільтр вимкнено
    struct bme280_settings st;
    bme280_get_sensor_settings(&st, &s_bme);
    st.osr_h = BME280_OVERSAMPLING_1X;
    st.osr_p = BME280_OVERSAMPLING_1X;
    st.osr_t = BME280_OVERSAMPLING_1X;
    st.filter = BME280_FILTER_COEFF_OFF;
    st.standby_time = BME280_STANDBY_TIME_0_5_MS;
    if (bme280_set_sensor_settings(BME280_SEL_ALL_SETTINGS, &st, &s_bme) != BME280_OK ||
        bme280_set_sensor_mode(BME280_POWERMODE_NORMAL, &s_bme) != BME280_OK) {
        return ESP_FAIL;
    }

    s_ok = true;
    return ESP_OK;
}

esp_err_t bme_read(bme_data_t *out)
{
    if (!s_ok) return ESP_ERR_INVALID_STATE;

    struct bme280_data d;
    if (bme280_get_sensor_data(BME280_ALL, &d, &s_bme) != BME280_OK) {
        return ESP_FAIL;
    }
    out->temp_x100 = d.temperature;                          // вже в сотих °C
    out->hum_x100  = (d.humidity * 100u + 512u) / 1024u;     // 1/1024 % -> сотi %
    out->press_pa  = d.pressure;                             // Па
    return ESP_OK;
}
