#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 空闲省电（分级）
 *
 *   一级（LOW）：10 分钟无互动 → 断 IO42（舵机）/ 断 IO5（灯带）/ 熄屏 / 功放静音；
 *               语音前端 / 麦克风 / I2S / WiFi 保持。
 *               → 触摸与语音唤醒都能【秒回】。
 *   二级（SLEEP）：一级再持续 APP_IDLE_LOW_TO_SLEEP_MS（默认 3 分钟）
 *               → 停 I2S、断 WiFi，只剩触摸能唤醒。
 *
 *   ★二级由 app_config.h 的 APP_IDLE_DEEP_ENABLE 控制：
 *     1 = 按上面分两级；0 = 永不进二级（插电版默认）。
 *     关掉后一级常驻：熄屏 + 断舵机/灯带照旧，但语音前端/麦克风/I2S/WiFi 全程保持，
 *     语音唤醒不会失效。（二级要 deinit I2S，语音唤醒在那个档位上不可能保留。）
 *
 * ★v2 的变化：DC 适配器直供 5V，固件里【没有任何 5V 总轨开关】可切，
 *   所以一级省电只关支路（舵机/灯带）与背光/功放，不再有"断 5V → 总线扰动
 *   → 自检回滚"这一整套；顺带把 v1 那个"断 5V 把 I2C 拉死"的老坑一起消掉。
 *   二级的意义仍然是"最后把 I2S 与 WiFi 也停掉"。
 *
 * 互动（喂狗）来源：
 *   · 触摸：app_input → app_evt_send() 统一喂（见 app_events.c）
 *   · 语音唤醒/命令：同样走事件总线（二级省电后语音前端已停）
 *   · v2 起没有软开关/电源键（IO2 空置），不再轮询按键。
 *
 * 引脚与"哪些能断"的硬件前提见 bsp_pins.h。
 */

/* 启动空闲监控任务（幂等）。放在 app_voice_start() 之后、app_net_start() 之后均可，
 * 但必须在语音前端起来之后 —— 进省电时要 app_voice_pause()。 */
esp_err_t app_idle_start(void);

/* 记录一次"人机互动"：刷新空闲计时；若正处于省电，则请求唤醒。
 * 只写全局变量，可在任意任务上下文调用（不可在中断里调用）。 */
void app_idle_note_activity(void);

/* 当前是否处于【任意一级】省电（UI/舵机/自动背光据此跳过工作）。
   一级省电也返回 true —— 屏幕已经黑了、舵机已经失电，它们本就该停。 */
bool app_idle_is_asleep(void);

/* 是否已经进入二级（深度）省电。false + is_asleep()=true 即"一级省电" */
bool app_idle_is_deep_sleep(void);

/* 请求立即唤醒（等价于 note_activity，语义更明确） */
void app_idle_wake(void);

/* 调试用：忽略 10 分钟超时，立即进【一级】省电（3 分钟后自动转二级） */
void app_idle_sleep_now(void);

/* 调试用：立即进二级省电（先走完一级的断电流程，再停 I2S/断 WiFi） */
void app_idle_deep_sleep_now(void);

/* 已空闲多少毫秒（自上次互动起） */
uint32_t app_idle_idle_ms(void);

#ifdef __cplusplus
}
#endif
