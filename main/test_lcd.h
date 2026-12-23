#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 最小测试体：只初始化 ST7789 + 背光，然后死循环做显示测试。
 *
 * 用途 —— 排查"反复重启"到底是哪一类问题：
 *   · 跑这个还重启 / 花屏 / 白屏  → 屏幕、排线、供电（硬件）方向；
 *   · 跑这个稳如磐石，一换回正式固件就崩 → 上层软件（堆损坏）方向，
 *     崩溃点在 app_voice_start()/esp-dl 只是"第一个踩到坏堆的人"。
 *
 * 开关：main/app_config.h 的 APP_TEST_LCD_ONLY（1=只跑它）。
 * 本函数内部是死循环，不会返回。
 */
void test_lcd_only(void);

#ifdef __cplusplus
}
#endif
