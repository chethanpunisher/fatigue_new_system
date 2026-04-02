idf_component_register(
    SRCS "cytron_driver.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_gpio esp_driver_ledc
)
