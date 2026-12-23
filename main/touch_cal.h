#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 4 点触摸校准：把 FT5426 原始坐标映射到屏幕坐标，并自动判断轴向是否互换。
   校准结果保存在 NVS，掉电不丢。 */
void touch_cal_init(void);

bool touch_cal_valid(void);
bool touch_cal_active(void);

/* 进入校准流程（依次点击 左上/右上/右下/左下） */
void touch_cal_start(uint16_t w, uint16_t h);

/* 校准中喂入原始坐标；down=false 表示抬手（此时记录一个点） */
void touch_cal_feed(uint16_t raw_x, uint16_t raw_y, bool down);

/* 画校准界面（画到显存，由调用方 flush） */
void touch_cal_draw(void);

/* 原始坐标 → 屏幕坐标 */
void touch_cal_map(uint16_t raw_x, uint16_t raw_y,
                   int16_t *sx, int16_t *sy, uint16_t w, uint16_t h);

#ifdef __cplusplus
}
#endif
