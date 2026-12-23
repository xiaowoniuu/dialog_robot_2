idf_component_register(
    SRCS "bsp_led.c"
    INCLUDE_DIRS "include"
    REQUIRES bsp_pins
    # v6.0 目录结构已核实：RMT 的 TX 通道/编码器都在 esp_driver_rmt 组件里，
    # 不存在独立的 driver/rmt.h 兼容层（v6 已删除 legacy RMT 驱动）。
    PRIV_REQUIRES esp_driver_rmt freertos log
)
