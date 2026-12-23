#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 人体红外（PIR，HC-SR501 类）@ IO4
 *
 * 现状：只做【观测 + 迎宾事件】，不做深睡唤醒。
 *   · IO4 是 RTC GPIO，将来做 EXT1 唤醒源不用改硬件；
 *   · 高有效、外部 100k↓GND（断电时不会误报）；
 *   · 模块自己的两个电位器决定"灵敏度"和"高电平保持时间"，
 *     固件测到的 busy_ms 就是那个保持时间的实测值。
 *
 * 事件：上升沿且过了 APP_PIR_COOLDOWN_MS → 发 EV_PIR_WAKE（无人也发，见下）
 *   ★冷却期内不发，但统计照常累计 —— 调试时能看到真实触发次数。
 */

typedef struct {
    bool     enabled;        /* 是否允许发 EV_PIR_WAKE */
    int      level;          /* 当前电平：1 = 检测到人 */
    uint32_t triggers;       /* 上升沿次数（= 检测到人的次数，不受冷却影响） */
    uint32_t edges;          /* 去抖后的边沿总数（上升 + 下降） */
    uint32_t busy_ms;        /* 本次高电平已持续（ms；0 = 当前没人） */
    uint32_t high_total_ms;  /* 累计高电平时间（ms） */
    uint32_t last_trig_ms;   /* 距上次上升沿的毫秒数；0xFFFFFFFF = 从未触发 */
    uint32_t cooldown_ms;    /* 迎宾冷却还剩多久（ms；0 = 可立即触发） */
} app_pir_stats_t;

/* 启动（幂等）。IO4 恒可用，没有"缺件探测"这一说：接没接靠 level 与 triggers 判断。 */
esp_err_t app_pir_start(void);

/* 取状态快照（任意任务可调） */
void app_pir_get_stats(app_pir_stats_t *out);

/* 迎宾事件开关（false = 只统计、不发 EV_PIR_WAKE） */
void app_pir_enable(bool on);
bool app_pir_is_enabled(void);

/* 统计清零（不清电平状态） */
void app_pir_clear(void);

#ifdef __cplusplus
}
#endif
