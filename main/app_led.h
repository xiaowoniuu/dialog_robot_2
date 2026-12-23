#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 灯环（WS2812B × 8 @ IO39）—— 灯效层
 *
 * 分工：
 *   bsp_led   只管时序与像素缓冲区（RMT + GRB 编码）
 *   app_led   管"效果"和电源：呼吸/彩虹/追逐/手动，以及 +5V_LED 的通断
 *
 * 两层用法：
 *   · 效果层（set_effect / set_color / fill / set_pixel）—— 手动调试、上位机
 *   · 场景层（scene_set）—— 对话与情绪联动：唤醒/聆听/思考/说话/开心/难过/
 *     生气/低电各一个语义场景，配色与保持时长集中在 app_led.c 的场景表里。
 *
 * 省电联动：
 *   app_idle 进入省电时的顺序是"app_led 停效果 → bsp_power_enable_led(false)"，
 *   本模块的灯效任务检测到 app_idle_is_asleep() 会自动停手，退出省电后接着跑。
 *
 * 电流纪律：
 *   单颗全白 ~50mA，8 颗 ~0.4A。默认亮度 40%，命令行 `led bright 100`
 *   之前先确认 5V 轨（IO40）是通的、电池电量足够。
 */

typedef enum {
    APP_LED_OFF = 0,
    APP_LED_SOLID,      /* 常亮（单色） */
    APP_LED_BREATH,     /* 呼吸（同一颜色，亮度正弦起伏） */
    APP_LED_RAINBOW,    /* 彩虹流转 */
    APP_LED_CHASE,      /* 单点绕圈 + 拖尾 */
    APP_LED_MANUAL,     /* 由 CLI/上位机逐颗点控 */
} app_led_effect_t;

/*
 * 场景（情绪 / 对话）—— 在"效果"之上再加一层语义
 *
 * 为什么不直接用 set_effect：对话里有 5 个阶段、情绪有 4 种，各调用点
 * 自己挑颜色和效果会立刻失控（改一次配色要翻七八个文件）。场景把
 * "谁在什么时候亮什么"收拢成一张表，调用方只说语义。
 *
 * 叠加规则：
 *   · 后到者覆盖。对话链路是串行的（唤醒 → 聆听 → 思考 → 说话 → 待机），
 *     事件到达顺序就是状态顺序；再做优先级仲裁反而会让"聆听"被 800ms 前的
 *     "唤醒"闪光挡住。
 *   · 每个场景可自带保持时长（如唤醒 800ms、情绪 2.5s），到点自动回待机；
 *     思考/说话也有兜底超时，云端卡死不会把灯永远留在紫/绿。
 *   · 手动接口（set_effect / set_color / fill / set_pixel）会把场景置 NONE，
 *     即"人工接管"：此时只有"回待机"被忽略（`led effect chase` 调完不会被
 *     呼吸灯刷掉），真正有交互时（唤醒/聆听/思考/说话/情绪/低电）仍会接管。
 *     要显式退出场景层用 app_led_scene_release()。
 */
typedef enum {
    APP_LED_SCENE_NONE = 0,   /* 场景层不接管（手动模式） */
    APP_LED_SCENE_IDLE,       /* 待机：青色慢呼吸 */
    APP_LED_SCENE_LISTEN,     /* 聆听：蓝色呼吸 */
    APP_LED_SCENE_THINK,      /* 思考（ASR/LLM 等云端）：紫色追圈 */
    APP_LED_SCENE_SPEAK,      /* 说话（TTS 播放中）：绿色呼吸 */
    APP_LED_SCENE_WAKE,       /* 唤醒：亮青常亮一闪 */
    APP_LED_SCENE_HAPPY,      /* 开心：彩虹 */
    APP_LED_SCENE_SAD,        /* 难过：深蓝常亮 */
    APP_LED_SCENE_ANGRY,      /* 生气：红色常亮 */
    APP_LED_SCENE_COUNT
} app_led_scene_t;

typedef struct {
    app_led_effect_t effect;
    app_led_scene_t  scene; /* 当前场景（NONE = 手动模式） */
    uint8_t  r, g, b;       /* 当前基色 */
    uint8_t  bright;        /* 0~100 */
    bool     power;         /* +5V_LED 是否通电 */
    bool     ready;         /* RMT 是否初始化成功 */
    uint16_t count;         /* 灯珠数 */
} app_led_status_t;

/* 启动：初始化 RMT → 建灯效任务 → 按 APP_LED_BOOT_EFFECT 起效。
   缺件/初始化失败只降级（返回 ESP_OK），不影响其他功能。 */
esp_err_t app_led_start(void);

/* 切换效果。切到非 OFF 时会自动给 +5V_LED 上电 */
void app_led_set_effect(app_led_effect_t effect);
app_led_effect_t app_led_get_effect(void);

/* 设置基色（solid/breath/chase/rainbow 都用它作为主色；rainbow 忽略） */
void app_led_set_color(uint8_t r, uint8_t g, uint8_t b);

void    app_led_set_brightness(uint8_t pct);   /* 0~100 */
uint8_t app_led_get_brightness(void);

/* 逐颗点控：自动切到 APP_LED_MANUAL。
   app_led_fill 会把整环刷成同一颜色；set_pixel 只改一颗。 */
void app_led_fill(uint8_t r, uint8_t g, uint8_t b);
void app_led_set_pixel(uint16_t idx, uint8_t r, uint8_t g, uint8_t b);

/* 强制刷新一次（MANUAL 模式下无需调用，任务会以 25fps 持续输出） */
void app_led_refresh(void);

void app_led_get_status(app_led_status_t *out);

const char *app_led_effect_name(app_led_effect_t e);
bool        app_led_effect_from_name(const char *name, app_led_effect_t *out);

/* ---------------- 场景（情绪 / 对话联动） ----------------
 *
 * 全部非阻塞：只写几个受互斥量保护的状态变量，送帧由灯效任务做。
 * 因此可以在事件任务、语音任务、TTS 任务里随意调用（包括中断外的任意上下文，
 * 但不要在 ISR 里调 —— 它要拿互斥量）。
 *
 * ★NONE 不会被 app_led_scene_set() 接受（那是"手动接管"的标记）；
 *   要恢复手动模式用 app_led_scene_release()。
 */
void            app_led_scene_set(app_led_scene_t scene);
void            app_led_scene_release(void);      /* 退回 NONE，灯保持当前样子 */
app_led_scene_t app_led_scene_get(void);

const char *app_led_scene_name(app_led_scene_t s);
bool        app_led_scene_from_name(const char *name, app_led_scene_t *out);

#ifdef __cplusplus
}
#endif
