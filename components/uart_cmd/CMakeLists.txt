idf_component_register(SRCS "uart_cmd.c"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES esp_driver_uart vfs)
