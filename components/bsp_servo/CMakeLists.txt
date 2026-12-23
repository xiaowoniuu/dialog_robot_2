idf_component_register(
    SRCS "bsp_servo.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES bsp_i2c freertos esp_driver_gpio esp_common bsp_pins log
)
