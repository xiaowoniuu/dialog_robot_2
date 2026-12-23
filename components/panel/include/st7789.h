#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 面板原生分辨率（竖屏） */
#define ST7789_WIDTH   170
#define ST7789_HEIGHT  320

/*
 * ST7789V2 的 GRAM 为 240 x 320：
 *  - 竖屏(0/2)：170 宽落在 240 列中，X 方向需偏移 (240-170)/2 = 35
 *  - 横屏(1/3)：MV 位交换行列，320 行当横轴(偏移0)，170 落在 240 列上当纵轴(偏移35)
 */
#define ST7789_X_OFFSET 35
#define ST7789_Y_OFFSET 0

esp_err_t st7789_init(void);

/*
 * 旋转方向：
 *   0 = 竖屏 170x320
 *   1 = 横屏 320x170（90°）
 *   2 = 竖屏 170x320（180°）
 *   3 = 横屏 320x170（270°）
 */
esp_err_t st7789_rotation(uint8_t rot);

uint16_t st7789_width(void);
uint16_t st7789_height(void);

/* 显示区域裁剪为圆角矩形（半径 r），r=0 关闭裁剪。
   四角需先用 st7789_fill_screen_raw() 涂成背景色。 */
void st7789_set_corner_radius(uint16_t r);

/* 不裁剪的整屏填充（含圆角外区域），用于把四角涂黑 */
void st7789_fill_screen_raw(uint16_t color);

void st7789_clear(uint16_t color);
void st7789_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);
void st7789_fill_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color);
/* pixels: 原始 RGB565 数组（本机小端），内部自动换字节序 */
void st7789_blit_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const uint16_t *pixels);
void st7789_draw_pixel(uint16_t x, uint16_t y, uint16_t color);

/* ---------------- 背光（LEDC PWM，IO6） ---------------- */
esp_err_t st7789_backlight_init(void);
esp_err_t st7789_backlight_set(uint8_t percent);   /* 0..100 */
uint8_t   st7789_backlight_get(void);

/* ---------------- 面板休眠（空闲省电用） ----------------
 * SLPIN(0x10)：面板停止扫描、关闭内部升压，GRAM 内容保留；SLPOUT(0x11) 唤醒。
 * ★背光不受 SLPIN 控制，调用方必须先 st7789_backlight_set(0)。
 * ★唤醒后 GRAM 里是休眠前的内容，需要重绘一帧。 */
esp_err_t st7789_sleep(bool on);

static inline uint16_t st7789_rgb565(uint8_t r, uint8_t g, uint8_t b)
{
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

#ifdef __cplusplus
}
#endif
