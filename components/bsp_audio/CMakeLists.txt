idf_component_register(
    SRCS "bsp_audio.c"
    INCLUDE_DIRS "include"
    REQUIRES bsp_pins
    # esp_timer / heap 是"播放参考（AEC 用）"那一节引入的：
    # 环形缓冲要带头分配（heap），is_playing 要打时间戳（esp_timer）。
    PRIV_REQUIRES esp_driver_i2s esp_driver_gpio freertos log esp_timer heap
)
