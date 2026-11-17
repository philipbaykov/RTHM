idf_component_register(
    SRCS
        "main.c"
        "config.c"
        "acquisition.c"
        "classifier.c"
        "ble.c"
        "memory.c"
        "motion.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_gpio esp_driver_spi esp_driver_i2c esp_timer bt
)
