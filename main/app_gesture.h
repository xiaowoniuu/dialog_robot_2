#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 说话手势（阶段 8 · P8）：让机器人在说话时"手舞足蹈"
 * ============================================================================
 * 位置：TTS 真正出声那一刻起 → 播完立刻停。
 *
 * 为什么不用 app_anim 的示教动画：
 *   app_anim 回放要【整段持有动作锁】（10 秒的动画就 10 秒没人能动），
 *   会直接挡住唤醒转头、关键帧预览等一切动作。
 *
 * 这里的做法相反 —— **每拍取一次锁**：
 *     取到 → 动一下 → 放锁 → 停顿 → 再来
 *   拿不到（别的动作正在跑）就跳过这一拍，绝不等待。
 *   代价是动作可能被打断，收益是"永远不阻塞任何东西"。
 *
 * ★幅度必须小（见 app_config.h 的 APP_GESTURE_*DEG100）：
 *   ① 视觉上是"说话时的小动作"，不是抽筋；
 *   ② 舵机和 TTS 抢 5V，幅度大容易 brownout（主文件里有 brownout 复位提示）。
 * ========================================================================== */

typedef enum {
    APP_GESTURE_TALK = 0,   /* 说话：手臂小幅摆 + 头部轻点（默认） */
    APP_GESTURE_LISTEN,     /* 聆听：只做头部的轻微侧倾 */
    APP_GESTURE_HAPPY,      /* 开心：两臂一起动，幅度略大 */
    APP_GESTURE_NUM,
} app_gesture_t;

typedef struct {
    bool          started;    /* 模块是否起来了 */
    bool          running;    /* 是否正在做手势 */
    app_gesture_t kind;       /* 当前手势类型 */
    uint32_t      beats;      /* 已完成的拍数 */
    uint32_t      moves;      /* 成功下发的次数 */
    uint32_t      skips;      /* 因为拿不到动作锁而跳过的次数（正常现象） */
    uint32_t      runs;       /* 累计启动次数 */
    uint32_t      last_ms;    /* 上一次持续时长（ms） */
} app_gesture_stats_t;

/* 启动模块（幂等）：只建一个低优先级任务，不做任何动作。
 * ★必须在 app_servo 之后调用（要读位置缓存）。 */
esp_err_t app_gesture_start(void);

/* 开始一段手势。max_ms 到了自动停（0 = 用 APP_GESTURE_MAX_MS）。
 * ★异步、立即返回：内部只置标志 + 唤醒任务，绝不在这里等舵机。
 * 返回 ESP_ERR_INVALID_STATE = 模块没起来 / 舵机不在线。 */
esp_err_t app_gesture_start_kind(app_gesture_t kind, uint32_t max_ms);

/* 停止并平滑回位（在任务里做，同样立即返回）。
 * 已经在停 / 没在跑时是空操作。 */
void app_gesture_stop(void);

bool app_gesture_is_running(void);

void app_gesture_get_stats(app_gesture_stats_t *out);

const char *app_gesture_name(app_gesture_t kind);

#ifdef __cplusplus
}
#endif
