#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 8x16 ASCII 点阵字库 + 显存渲染
 *
 * 数据来源：Espressif esp_painter 组件的 basic_font_16.c
 *           SPDX-License-Identifier: CC0-1.0（公共领域，可自由使用）
 * 布局    ：每个字形 16 字节 = 16 行；每字节一行 8 像素，**MSB 在左**。
 *           字形按 ASCII 顺序排列，偏移 = (c - 0x20) * 16。
 *
 * 只支持 0x20(' ')~0x7E('~') 的可打印 ASCII —— **不支持中文**。
 * 需要中文时得另配字库（本项目当前只做数字/英文读数）。
 */

#define UI_FONT8X16_W       8
#define UI_FONT8X16_H       16
#define UI_FONT8X16_GLYPHS  95      /* 0x20 .. 0x7E */

extern const uint8_t ui_font8x16[UI_FONT8X16_GLYPHS * UI_FONT8X16_H];

/* 画一个字符 / 一串字符。scale = 整数放大倍数（1 = 8x16，2 = 16x32）。
   (x,y) 是左上角；直接写进 gfx 显存，圆角裁剪与半屏重绘由 gfx 层负责。 */
void ui_font_draw_char(int16_t x, int16_t y, char c, uint16_t color, uint8_t scale);
void ui_font_draw_text(int16_t x, int16_t y, const char *s, uint16_t color, uint8_t scale);

/* 按 scale 算出的字符串像素宽度（用于居中/右对齐） */
int16_t ui_font_text_w(const char *s, uint8_t scale);

#ifdef __cplusplus
}
#endif
