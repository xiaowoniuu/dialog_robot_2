idf_component_register(
    SRCS "bsp_i2c.c"
    INCLUDE_DIRS "include"
    REQUIRES bsp_pins
    PRIV_REQUIRES esp_driver_i2c esp_driver_gpio
)
