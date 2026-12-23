# 纯头文件的"引脚唯一真源"组件：所有硬件相关的 GPIO 编号只在这里定义一次。
# 依据：技术方案 v9.15 §2.2 引脚分配总表（已与原理图逐脚核对通过）
#
# ★esp_driver_gpio 必须是【公开】依赖：
#   bsp_pins.h 里直接 #include "driver/gpio.h"（GPIO_NUM_x 宏），
#   只写 PRIV_REQUIRES 的话，bsp_pins 自己能编译，但所有 include 它的组件
#   都会 fatal error: driver/gpio.h: No such file or directory。
idf_component_register(
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_gpio
)
