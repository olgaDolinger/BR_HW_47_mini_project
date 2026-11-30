idf_component_register(SRCS "bme_sensor.c" "bosch/bme280.c"
                       INCLUDE_DIRS "include"
                       PRIV_INCLUDE_DIRS "bosch"
                       PRIV_REQUIRES i2c_bus esp_driver_i2c)

# Цілочисельна компенсація Bosch: T у сотих °C, H у 1/1024 %, P у Па (без float)
target_compile_definitions(${COMPONENT_LIB} PRIVATE BME280_32BIT_ENABLE)
