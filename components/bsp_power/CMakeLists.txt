idf_component_register(
    SRCS "bsp_power.c"
    INCLUDE_DIRS "include"
    REQUIRES bsp_pins
    # driver/rtc_io.h 与 rtc_io.c 都在 esp_driver_gpio 组件里（v6.0 目录结构已核实），
    # 不存在独立的 esp_driver_rtc_io 组件，勿凭直觉写依赖名。
    PRIV_REQUIRES esp_driver_gpio freertos log
)
