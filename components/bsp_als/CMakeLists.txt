idf_component_register(
    SRCS "bsp_als.c"
    INCLUDE_DIRS "include"
    REQUIRES bsp_pins bsp_i2c
    PRIV_REQUIRES freertos log
)
