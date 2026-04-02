idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES ads1262 esp_driver_uart esp_timer app_services)
