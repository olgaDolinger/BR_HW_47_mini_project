idf_component_register(SRCS "encoder.c"
                       INCLUDE_DIRS "include"
                       REQUIRES freertos
                       PRIV_REQUIRES esp_driver_pcnt esp_driver_gpio)
