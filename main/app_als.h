#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 自动背光（BH1750 → LCD_BL）
 *
 * 策略（技术方案 §2.7）：
 *   ① 采样周期 1~2s
 *   ② 分段映射：<10lx→8% ｜ <100→30% ｜ <1000→60% ｜ 其余→100%
 *   ③ 迟滞 ±20% + 连续 3 次同档才切换（避免临界来回跳）
 *   ④ 缺件容错：探测不到 BH1750 → 降级为固定亮度，**绝不卡死其他功能**
 */

/* 启动（内部完成 bsp_als_init）。光感缺件时降级为固定亮度并返回 ESP_OK */
esp_err_t app_als_start(void);

/* 最近一次读到的照度（lux）；从未读到过为 0 */
float app_als_last_lux(void);

/* 当前自动背光是否接管中（缺件降级后为 false） */
bool app_als_is_auto(void);

/* 手动/自动切换。关掉后仍继续采样（als read 与上位机曲线还能用），
   只是不再写 LCD_BL。重新打开会让下一轮立刻按现场重新定档。 */
void app_als_set_auto(bool on);

/* BH1750 是否在总线上（探测成功过）。用于上位机显示"缺件" */
bool app_als_is_present(void);

/* 强制下一轮重新按环境定档（省电退出后调用：睡眠期间背光被人为置 0，
   内部记录的"当前档"已经和现场不一致了） */
void app_als_resync(void);

#ifdef __cplusplus
}
#endif
