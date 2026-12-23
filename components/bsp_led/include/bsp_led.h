#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * WS2812B 幻彩灯环（8 颗，IO39 → 74AHCT1G125 电平缓冲 → DIN）
 *
 * 物理链路
 *   IO39_LED_DATA --RMT--> U12(74AHCT1G125, VCC=+5V_LED) --> 灯环 DIN
 *   IO5  --U11 P-MOS--> +5V_LED（★高电平通电，见 bsp_power.c）
 *   灯环 DOUT 不接（8 颗一串，最后一颗的输出悬空即可）
 *
 * ★本驱动【只管数据，不管电】：
 *   灯珠由 +5V_LED 供电，必须 bsp_power_enable_led(true) 才亮。
 *   顺序建议：先上电 → 再 show（上电瞬间灯珠保持"灭"，直到收到第一帧）。
 *   断电前先 bsp_led_clear()+show()，避免下次上电残留上一帧的颜色。
 *
 * 时序（WS2812B，40MHz 分辨率 = 25ns/tick）
 *   T0H=350ns  T0L=900ns
 *   T1H=700ns  T1L=550ns   （周期均为 1250ns）
 *   帧间低电平 ≥300µs（本驱动 show() 尾部补 350µs）
 *   颜色顺序 GRB，24bit/颗，MSB first
 *
 * 电流提醒
 *   单颗全白 ≈ 50~60mA，8 颗 ≈ 0.5A。5V 轨（TPS61088）与 3V3 都可能被拉跌，
 *   进而影响 SPI（灰屏）/ I2C（probe 超时）。所以上层默认亮度只给 40%，
 *   调试全白时请确认 5V 轨已开且供电充足。
 */

/* 初始化 RMT 通道。count = 灯珠数（1~64）。重复调用返回 ESP_OK（幂等） */
esp_err_t bsp_led_init(uint16_t count);

/* 释放 RMT 通道（一般不用；仅测试用） */
esp_err_t bsp_led_deinit(void);

bool     bsp_led_ready(void);
uint16_t bsp_led_count(void);

/* 写缓冲区（不发送）。idx 越界自动忽略 */
void bsp_led_set_pixel(uint16_t idx, uint8_t r, uint8_t g, uint8_t b);
void bsp_led_fill(uint8_t r, uint8_t g, uint8_t b);
void bsp_led_clear(void);

/* 软件亮度 0~100（默认 40）。show() 时按比例缩放，不改变缓冲区里的颜色 */
void    bsp_led_set_brightness(uint8_t pct);
uint8_t bsp_led_get_brightness(void);

/* 把整条灯带的数据发出去：阻塞到发完 + 补复位低电平。
   供电没开也能调用（不报错，只是不亮）。 */
esp_err_t bsp_led_show(void);

#ifdef __cplusplus
}
#endif
