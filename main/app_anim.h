#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "bsp_servo.h"
#include "face.h"     /* app_anim_hit_t 要带表情（阶段 8 · P8） */

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 示教录制 / 动画回放（⑥-e）
 *
 * 流程：
 *   1. `svo rec start`  → 5 路先松开（目标=当前位置，从机输出 0），用手摆机器人
 *   2. 每 50ms 采一帧（5 路实际角度 + 与上一帧的时间差）
 *   3. `svo rec stop`   → 停止采样，帧留在内存
 *   4. `svo anim save <名字>` → 写进 NVS（4 个槽位，掉电不丢）
 *   5. `svo anim play <名字>` → 按录下来的时间轴逐帧下发，还原动作
 *   6. `svo anim bind <名字> <触发词>` → 之后说这个词就会播这段动画
 *
 * 设计取舍：
 *   · 采样走【直接读寄存器】而不是 200ms 的位置缓存 —— 缓存会给出重复值，
 *     录出来的动作是"阶梯"的。
 *   · 录制/回放全程持有动作锁，语音动作与 UI 微调会排队，不会把手感带偏。
 *   · 缓冲区只有一份（APP_ANIM_MAX_FRAMES 帧）：录完不保存就去播别的动画，
 *     未保存的录制会被覆盖 —— 这是刻意的，省 7KB RAM。
 */

#define APP_ANIM_NAME_LEN     16
#define APP_ANIM_MAX_SLOTS    8        /* 原 4 → 8：NVS key 仍为 m0..m7 / a0..a7，旧数据兼容 */
#define APP_ANIM_MAX_FRAMES   600      /* 600 × 50ms ≈ 30 秒 */

/* 关键帧数量上限（与 600 帧录制共用同一块缓冲，取小值够用） */
#define APP_ANIM_MAX_KF       32
/* 关键帧默认过渡时长（ms）：从上一帧过渡到本帧的用时 */
#define APP_ANIM_KF_TRANSIT_MS 400

typedef struct {
    char     name[APP_ANIM_NAME_LEN];
    uint16_t frames;
    uint16_t duration_ms;
    uint8_t  loop;
    char     keyword[APP_ANIM_NAME_LEN];   /* 语音触发词；空 = 未绑定 */
} app_anim_info_t;

/* 启动：NVS 检查 + 建必要资源（幂等，可重复调用） */
esp_err_t app_anim_start(void);

/* ---------------- 录制 ---------------- */
esp_err_t app_anim_record_start(void);     /* 内部会先 relax_all */
esp_err_t app_anim_record_stop(void);
/* 清空录制缓冲（s_n = 0）。录制中调用返回 ESP_ERR_INVALID_STATE。
 * 注意：保存/删除动画都不会自动清空缓冲，需要显式调用。 */
esp_err_t app_anim_record_clear(void);
bool      app_anim_is_recording(void);
uint16_t  app_anim_record_frames(void);
uint16_t  app_anim_record_ms(void);

/* 把当前录制的帧存为 name（覆盖同名；槽满返回 ESP_ERR_NO_MEM） */
esp_err_t app_anim_save(const char *name);

/* ---------------- 回放 ---------------- */
esp_err_t app_anim_play(const char *name);   /* 异步：建任务后立即返回 */
esp_err_t app_anim_stop(void);               /* 提前结束回放 */
bool      app_anim_is_playing(void);

/* ---------------- 管理 ---------------- */
/* 填 out，返回有效条目数（最多 max） */
int       app_anim_list(app_anim_info_t *out, int max);
esp_err_t app_anim_delete(const char *name);
esp_err_t app_anim_bind(const char *name, const char *keyword);

/* ---------------- 动画的"表情 + 应答话术"（阶段 8 · P8） ----------------
 *
 * 以前命中触发词只有舵机在动，脸和嘴完全没反应 —— 这是"命令很割裂"的主因。
 * 现在每个动画可以额外绑两样东西：
 *   expr —— 播这段动画时摆什么表情（FACE_COUNT = 不指定，用默认）
 *   say  —— 同时说一句什么。★值是 app_say.h 里的短句名（ok/got/nod/move，
 *           预先烘进 flash，几毫秒出声），写别的文本则退回云端 TTS。
 *
 * ★存储上【另开一套 NVS key（x0..x7）】，绝不往 anim_meta_t 里加字段：
 *   meta_read() 用 `len != sizeof(*m)` 判"这个槽不存在"，结构体一改长度，
 *   用户已经录好的 8 个动画会全部凭空消失。
 */
#define APP_ANIM_FX_SAY_LEN 24

typedef struct {
    char        name[APP_ANIM_NAME_LEN];
    uint16_t    duration_ms;
    face_expr_t expr;                       /* FACE_COUNT = 没绑表情 */
    char        say[APP_ANIM_FX_SAY_LEN];   /* 空 = 不指定 */
} app_anim_hit_t;

/* 只做【匹配】，不播放。命中时把动作名/时长/表情/话术一起填进 hit（hit 可为 NULL）。
 * ★给 app_react 用：由它统一决定"表情 + 声音 + 动作"的先后顺序。 */
bool app_anim_find_by_text(const char *text, app_anim_hit_t *hit);

/* 给某段动画绑表情 / 绑应答话术。传 FACE_COUNT / 空串 = 解绑。 */
esp_err_t app_anim_set_feel(const char *name, face_expr_t e);
esp_err_t app_anim_set_say(const char *name, const char *say);

/* 读回绑定（任一项可为 NULL）。没绑过时返回 ESP_ERR_NOT_FOUND。 */
esp_err_t app_anim_get_fx(const char *name, face_expr_t *e, char *say, size_t say_n);

/* 语音用：text 里出现某动画的绑定词 → 开始播放并返回 true。
 * ★关键词要求 ≥2 个字符，避免单字误触发。
 * ★调用点：app_nls.c 识别结果分支（2026-10-21 起真正接线；此前是死代码）。
 * ★P8 起 app_nls 改用 app_anim_find_by_text() + app_react_on_cmd()，
 *   本函数保留给 CLI / 老调用方（语义 = 匹配 + 立刻播放）。 */
bool app_anim_play_by_text(const char *text);

/* ---------------- 关键帧编辑 ----------------
 *
 * 与示教录制【共用同一块 s_frames 缓冲】，但语义不同：
 *   deg[5] = 该关键帧的姿态
 *   dt_ms  = 从【上一帧】过渡到本帧的时长（首帧为起始过渡）
 *
 * 典型流程：
 *   svo kf clear → 摆好姿态 → svo kf add 400（重复）→
 *   svo kf play（带插补预览）→ svo kf save 挥手 招招手（存槽位 + 绑语音词）
 *
 * ★录制中 / 回放中调用会返回 ESP_ERR_INVALID_STATE（缓冲被占用）。
 * ★kf_save 直接复用 app_anim_save()，写的就是原来那 8 个 NVS 槽位。
 */
esp_err_t app_anim_kf_clear(void);
int       app_anim_kf_count(void);
/* deg == NULL → 自动抓 5 路当前实际位置（要求 POS_VALID 全为 1）
   transit_ms == 0 → 用 APP_ANIM_KF_TRANSIT_MS */
esp_err_t app_anim_kf_add(const int16_t deg[BSP_SERVO_JOINT_NUM], uint16_t transit_ms);
esp_err_t app_anim_kf_set(int idx, const int16_t deg[BSP_SERVO_JOINT_NUM], uint16_t transit_ms);
esp_err_t app_anim_kf_del(int idx);
esp_err_t app_anim_kf_get(int idx, int16_t out_deg[BSP_SERVO_JOINT_NUM], uint16_t *out_ms);
esp_err_t app_anim_kf_goto(int idx);                  /* 单帧预览，无插补 */
esp_err_t app_anim_kf_play(uint16_t min_transit_ms);  /* 带插补异步回放 */
esp_err_t app_anim_kf_save(const char *name, const char *keyword);

#ifdef __cplusplus
}
#endif
