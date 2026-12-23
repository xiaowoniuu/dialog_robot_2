idf_component_register(
    SRCS "st7789.c" "ft5426.c"
    INCLUDE_DIRS "include"
    REQUIRES bsp_pins bsp_i2c
    PRIV_REQUIRES esp_driver_gpio esp_driver_spi esp_driver_ledc freertos log
)
