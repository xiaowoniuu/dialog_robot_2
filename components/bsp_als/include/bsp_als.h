#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * BH1750FVI 数字环境光传感器（技术方案 §2.7）
 *
 *   I2C 地址 : 0x23（ADDR 脚接 GND；若接 VCC 则是 0x5C）
 *   量程     : 1 ~ 65535 lx ｜ 掉电电流 < 1 µA
 *   位置     : M5「光线检测小板」，装在头部顶面（主板上见不到光），
 *              4P 短线挂到 M3，共用 I2C0
 *
 * ⚠️ 模块电压坑（方案原文）：很多 GY-302 模块标注 "3–5V" 但板载 5V 稳压器，
 *    若用 5V 供电会把 I2C 上拉到 5V → 可能打坏 ESP32。**必须 3.3V 供电**。
 *
 * ⚠️ DVI 脚是【异步复位输入，低有效】：必须用 1kΩ↑3V3 + 1µF↓GND 的 RC 上电复位网络，
 *    **绝不能接 GND** —— 接 GND 会让芯片常驻复位、I²C 完全不响应。
 *    （本驱动探测不到 0x23 时，首先要怀疑的就是这个。）
 *
 * 职责边界：本驱动只做"采样"。lum → 背光百分比 的策略在 main/app_als.c。
 */

/* 初始化：幂等。器件不在总线上时返回 ESP_ERR_NOT_FOUND（不视为致命错误） */
esp_err_t bsp_als_init(void);

/* init 成功后为 true */
bool bsp_als_present(void);

/* 读一次照度（lx）。芯片工作在"连续 H 分辨率"模式，两次调用间隔需 ≥120ms */
esp_err_t bsp_als_read_lux(float *lux);

/* 深睡前置：进入 Power Down（< 1 µA） */
esp_err_t bsp_als_power_down(void);

#ifdef __cplusplus
}
#endif
