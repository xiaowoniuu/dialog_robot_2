#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * FT5426 电容触摸（FocalTech FT5x26 家族，寄存器与 FT5x06 兼容）
 *
 * 硬件：I2C 7bit 地址 0x38，走共享 I2C0（见 bsp_i2c.h）
 *       TP_RST=IO8，TP_INT=IO9（RTC 域，深睡可作 EXT0 唤醒源，低有效）
 *
 * 与参考工程（桌面机器人）的差异：
 *   · 底层由 legacy i2c_cmd_link_* 改为 IDF 6.0 的 i2c_master API；
 *   · 总线互斥上移到 bsp_i2c（同总线上还有 BH1750/INA226/PY32）。
 */

#define FT5426_I2C_ADDR   0x38   /* 探测不到时试 0x39 */
#define FT5426_CHIPID_REG 0xA8   /* 家族值：0x54 → FT5426 */
#define FT5426_MAX_POINTS 5

typedef struct {
    uint16_t x;      /* 原始 12bit 坐标(0..4095)，需经 touch_cal_map() 换算 */
    uint16_t y;
    uint8_t  weight;
} ft5426_point_t;

typedef struct {
    uint8_t  count;   /* 本帧触点数量 */
    uint8_t  gesture; /* 手势寄存器值 */
    ft5426_point_t points[FT5426_MAX_POINTS];
} ft5426_touch_t;

esp_err_t ft5426_init(void);

/* 扫描一帧；无触点时 t->count = 0 且返回 ESP_OK */
esp_err_t ft5426_scan(ft5426_touch_t *t);

/* 打印芯片自检信息（chip id / firmware id / 是否在总线上） */
void ft5426_dump_info(void);

#ifdef __cplusplus
}
#endif
