#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "face.h"
#include "app_anim.h"     /* app_anim_hit_t：命令命中时"动作 + 表情 + 话术"一起带过来 */

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 反应编排（阶段 8 · P8）：把"表情 + 声音 + 动作"编成一条时间线
 * ============================================================================
 * 改动前的问题（三个都真实存在）：
 *   ① 表情在【收到回复】的瞬间就变了，而 TTS 还要合成 + 预缓冲 1.5~2.5 秒
 *      才出声 —— 用户看到"脸变了但没声"，割裂感的头号来源。
 *   ② 聆听/思考期间完全没有表情，只有"在不在听"的灯。
 *   ③ 命中动画触发词时只有舵机在动，脸和嘴毫无反应。
 *
 * 现在的时序（每一步都是"发生的那一刻"）：
 *
 *   唤醒 ──→ 惊讶 + 摇头 + 灯闪
 *   开始听 ─→ 微笑专注（状态表情，不过期）
 *   上云了 ─→ 思考脸 + 紫色追圈
 *   回复到 ─→ 只把表情【挂起】，脸仍然是思考脸
 *   TTS 出声 ─→ 挂起的表情生效 + 说话手势开始      ★关键：和第一个字同帧
 *   播完 ───→ 手势停 + 回位 + 状态清空
 *
 * ★所有非触摸的表情来源都必须走这里（或 mood_feel）；表情页每帧都会
 *   跑 mood_update() 覆盖，直接 face_set_expression() 会被冲掉。
 * ========================================================================== */

/* 用户这句话的情绪（模型在标记前半段给出，见 app_config.h 的 APP_LLM_EXPR_TAG2）。
 * 用途：共情表情的兜底、手势幅度、TTS 语速/语调。 */
typedef enum {
    APP_USER_MOOD_NEUTRAL = 0,
    APP_USER_MOOD_HAPPY,
    APP_USER_MOOD_SAD,
    APP_USER_MOOD_ANGRY,
    APP_USER_MOOD_ANXIOUS,
    APP_USER_MOOD_TIRED,
    APP_USER_MOOD_EXCITED,
} app_react_user_mood_t;

/* 会话状态（只影响"状态表情"和灯环，不直接决定动作） */
typedef enum {
    APP_REACT_IDLE = 0,
    APP_REACT_WAKE,      /* 刚被唤醒 */
    APP_REACT_LISTEN,    /* 正在录音 */
    APP_REACT_THINK,     /* 已提交云端，等回答 */
    APP_REACT_SPEAK,     /* 正在出声 */
} app_react_state_t;

typedef struct {
    bool                  started;
    app_react_state_t     state;
    bool                  pending_on;    /* 有没有挂起中的表情（等出声才生效） */
    face_expr_t           pending;
    app_react_user_mood_t user_mood;

    uint32_t state_changes;
    uint32_t speaks;                     /* 进入"出声"的次数 */
    uint32_t cmds;                       /* 命令命中次数 */
    uint32_t say_fallbacks;              /* 本地应答音缺失 → 退回 TTS 的次数 */
    const char *last_cmd;
} app_react_stats_t;

/* 启动（幂等）。★必须在 app_tts_start() 之后调：它要注册 TTS 状态回调。
 * 内部会顺带把手势模块起起来。 */
esp_err_t app_react_start(void);

/* 切换会话状态（各调用点见 app_voice.c / app_ui.c / app_nls.c / app_llm.c） */
void app_react_set_state(app_react_state_t st);

/* ASR 出文字、即将上云（或本地直答）。→ 思考脸 */
void app_react_on_query(void);

/* 拿到模型回复。e = 回答情绪；um = 用户情绪；text = 已剥干净的正文。
 * ★这里【不切表情】，只挂起 —— 等 TTS 真正出声（app_react_on_speak_start）。 */
void app_react_on_reply(face_expr_t e, app_react_user_mood_t um, const char *text);

/* 命中动画触发词：表情 + 本地应答音 + 动画，三件事一起做。
 * ★动作由本函数负责播（调用方不要再调 app_anim_play）。
 * hit 来自 app_anim_find_by_text()。 */
void app_react_on_cmd(const app_anim_hit_t *hit);

/* TTS 状态回调的两端（由 app_tts 调用，业务代码不用管） */
void app_react_on_speak_start(void);
void app_react_on_speak_end(void);

/* 用户情绪 → TTS 语速/语调（在 app_tts_speak 之前设置才生效） */
void app_react_set_prosody(app_react_user_mood_t um);

void app_react_get_stats(app_react_stats_t *out);
const char *app_react_state_name(app_react_state_t st);
const char *app_react_mood_name(app_react_user_mood_t um);

#ifdef __cplusplus
}
#endif
