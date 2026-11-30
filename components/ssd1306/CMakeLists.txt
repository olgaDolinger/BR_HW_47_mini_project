idf_component_register(SRCS "ssd1306.c" "font5x7.c"
                       INCLUDE_DIRS "include"
                       PRIV_INCLUDE_DIRS "."
                       PRIV_REQUIRES i2c_bus esp_driver_i2c)
