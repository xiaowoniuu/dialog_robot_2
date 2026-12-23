#pragma once

/*
 * 电源负载使能（v2：DC 5V 适配器直供）
 *
 * 与 v1（18650 + 分立软开关 + TPS61088 升压）相比，本文件删掉了：
 *   · bsp_power_hold_assert()  —— 没有 Q5/Q4 锁存回路，适配器插着就有电；
 *   · bsp_power_off_now()      —— 适配器还在时软件根本断不掉电（只会黑屏后报错重试），
 *                                 真正的关机手段是拔适配器 / 关掉排插；
 *   · bsp_power_start_key_task() —— 电源键（IO2）已不再使用（v2 实板 IO2 空置）；
 *   · bsp_power_enable_5v()    —— 没有 TPS61088，5V 直供，无可断的总轨。
 *
 * 现在只剩"下游支路开关"的普通输出脚（极性都收在 .c 里，改板只改那一处）：
 *   IO5  → U11 P-MOS → +5V_LED    灯带
 *   IO42 → U10 P-MOS → +5V_SERVO  舵机
 *   IO1  → U7 MT9700 → +5V_USB_A  相机（★与 USB 2:1 的 S 共用同一根线，
 *                                  切到相机 = 同时上电，见 bsp_pins.h 的 IO1 注释）
 *
 * ⚠️ 摄像头这一路不要直接调：它必须和 USB 2:1 的 SEL 脚配对切换（上电顺序错了
 *    相机不认 / 会在 D± 上带电插拔）。请统一走 app_usb.c 的 app_usb_set_camera() /
 *    app_usb_set_debug()，本文件的 bsp_power_enable_cam() 只作为它们内部的执行层。
 */

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 常规初始化：三路负载使能脚的初始状态（全部关断）+ BOOT 键输入。
 * 放在 app_main() 的最前面（DC 供电后没有"抢电源"的时间窗，但仍建议早做，
 * 免得 IO5/IO42 在配置前处于浮空态被外部上拉打开）。
 */
esp_err_t bsp_power_init(void);

/* ---- 负载使能 ---- */
void bsp_power_enable_led(bool on);      /* IO5  → 灯带 P-MOS（★实测高有效） */
void bsp_power_enable_servo(bool on);    /* IO42 → 舵机 P-MOS（★实测高有效） */
void bsp_power_enable_cam(bool on);      /* IO1（MT9700 EN）。★这根脚同时是 USB 2:1 的 S，
                                            单独调用会连带切换 USB 通路 —— 只由 app_usb.c 调用 */

bool bsp_power_led_is_on(void);
bool bsp_power_servo_is_on(void);
bool bsp_power_cam_is_on(void);

/* 使能脚【实际输出的电平】：true = 高。给触摸屏显示用 ——
   UI 不该自己按原理图去推极性（LED / SERVO 这两路的推断值都被实测推翻过），
   页面上直接写出引脚的真实电平，切 ON/OFF 时拿万用表量一次就能对上。 */
bool bsp_power_led_en_is_high(void);

#ifdef __cplusplus
}
#endif
