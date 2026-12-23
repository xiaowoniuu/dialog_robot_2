/*
 * 反应编排（阶段 8 · P8）
 *
 * 一句话概括这个文件存在的理由：
 *   **"什么时候变脸"比"变什么脸"更影响体验。**
 *
 * 以前表情在 llm 任务拿到回复的那一行就切了，而喇叭还要 1.5~2.5 秒才出声
 * （DeepSeek 往返 + TTS 合成 + 1 秒预缓冲）。用户看到的是"表情先动、声音后到"，
 * 于是无论提示词里的情绪标得多准，都显得割裂。
 *
 * 现在把"表情"拆成两拍：
 *   收到回复  → 挂起（s_pending），脸上仍然是"思考"
 *   TTS 出声  → 挂起的表情 + 说话手势一起开始
 * 两拍之间隔着 SYNTH 状态，正好就是用户在等的那一两秒。
 */

#include <stdio.h>
#include <string.h>

#include "esp_log.h"

#include "app_config.h"
#include "face.h"
#include "mood.h"
#include "app_led.h"
#include "app_tts.h"
#include "app_say.h"
#include "app_anim.h"
#include "app_gesture.h"
#include "app_react.h"

static const char *TAG = "react";

static bool               s_started;
static app_react_state_t  s_state = APP_REACT_IDLE;

/* 挂起中的"回答表情"：拿到回复时先存着，TTS 出声那一帧才真正生效 */
static bool        s_pending_on;
static face_expr_t s_pending = FACE_NEUTRAL;
static uint32_t    s_pending_hold;

static app_react_user_mood_t s_user_mood = APP_USER_MOOD_NEUTRAL;
static bool                  s_in_speech;         /* 本轮语音是否"进行中" */

/* ★必须自己存一份：hit 是调用方的栈上变量，存指针会立刻悬空 */
static char s_last_cmd[APP_ANIM_NAME_LEN];

static app_react_stats_t s_st;

/* ==================== 小工具 ==================== */

const char *app_react_state_name(app_react_state_t st)
{
    switch (st) {
    case APP_REACT_IDLE:    return "idle";
    case APP_REACT_WAKE:    return "wake";
    case APP_REACT_LISTEN:  return "listen";
    case APP_REACT_THINK:   return "think";
    case APP_REACT_SPEAK:   return "speak";
    default:                return "?";
    }
}

const char *app_react_mood_name(app_react_user_mood_t um)
{
    switch (um) {
    case APP_USER_MOOD_NEUTRAL: return "neutral";
    case APP_USER_MOOD_HAPPY:   return "happy";
    case APP_USER_MOOD_SAD:     return "sad";
    case APP_USER_MOOD_ANGRY:   return "angry";
    case APP_USER_MOOD_ANXIOUS: return "anxious";
    case APP_USER_MOOD_TIRED:   return "tired";
    case APP_USER_MOOD_EXCITED: return "excited";
    default:                    return "?";
    }
}

/* 本地短句缺音频时的兜底文本（退回云端 TTS，慢一点但不会没声） */
static const char *say_text_of(app_say_id_t id)
{
    switch (id) {
    case APP_SAY_OK:   return "好的";
    case APP_SAY_GOT:  return "收到";
    case APP_SAY_NOD:  return "嗯嗯";
    case APP_SAY_MOVE: return "我动一下";
    case APP_SAY_EI:
    default:           return "诶";
    }
}

/* 表情保持时长：按正文长度估播报时长（与 app_llm.c 的 expr_hold_ms 同口径）。
 * ★这里算出来只是"上限"，真正的收尾靠 TTS 的 IDLE 回调 —— 不靠猜。 */
static uint32_t hold_for_text(const char *text)
{
    const size_t n = (text != NULL) ? strlen(text) : 0;
    uint32_t ms = 4000u + (uint32_t)n * 60u;
    if (ms > 30000u) ms = 30000u;
    return ms;
}

/* ==================== 灯环 ==================== */

static void apply_led(void)
{
#if APP_LED_SCENE_ENABLE
    switch (s_state) {
    case APP_REACT_WAKE:   app_led_scene_set(APP_LED_SCENE_WAKE);   break;
    case APP_REACT_LISTEN: app_led_scene_set(APP_LED_SCENE_LISTEN); break;
    case APP_REACT_THINK:  app_led_scene_set(APP_LED_SCENE_THINK);  break;
    case APP_REACT_SPEAK:  app_led_scene_set(APP_LED_SCENE_SPEAK);  break;
    case APP_REACT_IDLE:
    default:               app_led_scene_set(APP_LED_SCENE_IDLE);   break;
    }
#endif
}

/* ==================== 状态表情 ==================== */

static void apply_state_expr(void)
{
    switch (s_state) {
    case APP_REACT_WAKE:
        /* 唤醒：先给一下"惊讶"，随后由 LISTEN 状态接手。
           ★用 mood_feel（临时表情）而不是 mood_state：它应该自己消失。 */
        mood_state_clear();
        mood_feel(FACE_SURPRISED, 900);
        break;

    case APP_REACT_LISTEN:
        mood_state((face_expr_t)APP_REACT_LISTEN_EXPR);
        break;

    case APP_REACT_THINK:
        mood_state((face_expr_t)APP_REACT_THINK_EXPR);
        break;

    case APP_REACT_SPEAK:
        /* 说话时的表情由"挂起的那一个"决定，这里不动 */
        break;

    case APP_REACT_IDLE:
    default:
        mood_state_clear();
        break;
    }
}

void app_react_set_state(app_react_state_t st)
{
    if (st >= APP_REACT_SPEAK + 1) return;

    const bool changed = (st != s_state);
    s_state = st;

    if (changed) {
        s_st.state_changes++;
        ESP_LOGD(TAG, "状态 → %s", app_react_state_name(st));
    }

    apply_state_expr();
    apply_led();
}

/* ==================== 语速 / 语调 ==================== */

void app_react_set_prosody(app_react_user_mood_t um)
{
    int sr = 0, pr = 0;      /* 默认 = app_config.h 里的 APP_TTS_SPEECH_RATE/PITCH_RATE */

    switch (um) {
    case APP_USER_MOOD_EXCITED: sr =  120; pr =  40; break;   /* 更轻快 */
    case APP_USER_MOOD_HAPPY:   sr =   80; pr =  20; break;
    case APP_USER_MOOD_ANGRY:   sr =  -60; pr = -10; break;   /* 收敛，不嬉皮笑脸 */
    case APP_USER_MOOD_ANXIOUS: sr =  -90; pr = -20; break;
    case APP_USER_MOOD_SAD:     sr = -120; pr = -40; break;   /* 放慢、压低 */
    case APP_USER_MOOD_TIRED:   sr = -150; pr = -50; break;
    case APP_USER_MOOD_NEUTRAL:
    default:                    sr =    0; pr =   0; break;
    }

    app_tts_set_prosody(sr, pr);
}

/* ==================== TTS 状态回调 ==================== */

void app_react_on_speak_start(void)
{
    if (s_state != APP_REACT_SPEAK) {
        /* 不走 app_react_set_state(SPEAK)：那会把状态表情重算一遍，
           而这里要的是"挂起的临时表情 + 不动状态层"。 */
        s_state = APP_REACT_SPEAK;
        s_st.state_changes++;
        apply_led();
    }

    s_st.speaks++;

    if (s_pending_on) {
        /* ★和第一个字同帧切脸 */
        mood_state_clear();                 /* 说话的临时表情优先，思考脸让位 */
        mood_feel(s_pending, s_pending_hold);
        ESP_LOGI(TAG, "出声 → 表情生效（expr=%d，保持 %u ms）",
                 (int)s_pending, (unsigned)s_pending_hold);
        s_pending_on = false;
    }

    /* 说话手势：只在"没在放示教动画"时启动 —— 那边整段持有动作锁，
     * 这里去抢只会白白超时，还会把节奏带乱。 */
    if (!app_anim_is_playing()) {
        (void)app_gesture_start_kind(APP_GESTURE_TALK, s_pending_hold ? s_pending_hold
                                                                     : APP_GESTURE_MAX_MS);
    }
}

void app_react_on_speak_end(void)
{
    app_gesture_stop();

    /* 挂起但一直没生效的（合成失败）也丢掉，别留到下一句；
       时长也一起清掉 —— 手势的 max_ms 取的就是它，留着会带来上一句的节奏 */
    s_pending_on   = false;
    s_pending      = FACE_NEUTRAL;
    s_pending_hold = 0;

    /* 状态表情清掉 → 回落到好感度基础表情。
       ★不在这里设"开心"之类：回答可能是难过的，硬塞一个笑脸很怪。 */
    app_react_set_state(APP_REACT_IDLE);
}

static void on_tts_state(app_tts_state_t st)
{
    switch (st) {
    case APP_TTS_STATE_SYNTH:
        /* 已经入队、正在合成/预缓冲：还没有声音，但用户已经在等了 → 思考脸 */
        s_in_speech = true;
        if (s_state != APP_REACT_SPEAK) app_react_set_state(APP_REACT_THINK);
        break;

    case APP_TTS_STATE_PLAY:
        s_in_speech = true;
        app_react_on_speak_start();
        break;

    case APP_TTS_STATE_IDLE:
        if (s_in_speech) {
            s_in_speech = false;
            app_react_on_speak_end();
        }
        break;

    default:
        break;
    }
}

/* ==================== 对外接口 ==================== */

esp_err_t app_react_start(void)
{
    if (s_started) return ESP_OK;

    memset(&s_st, 0, sizeof(s_st));
    s_st.state = APP_REACT_IDLE;

    /* 手势任务先起：TTS 回调随时可能来，来了就要能启动手势 */
    (void)app_gesture_start();

    /* ★注册必须在 app_tts_start() 之后（见 main.c 的顺序说明）。
       注册瞬间会补一次当前状态（IDLE），s_in_speech 为假，所以不会误触发收尾。 */
    app_tts_set_state_cb(on_tts_state);

    s_started = true;
    s_st.started = true;

    ESP_LOGI(TAG, "反应编排就绪：聆听=expr%d 思考=expr%d，命令应答音=\"%s\"",
             APP_REACT_LISTEN_EXPR, APP_REACT_THINK_EXPR, APP_REACT_CMD_SAY);
    return ESP_OK;
}

void app_react_on_query(void)
{
    ESP_LOGI(TAG, "已提交云端 → 思考表情");
    app_react_set_state(APP_REACT_THINK);
}

void app_react_on_reply(face_expr_t e, app_react_user_mood_t um, const char *text)
{
    if (e >= FACE_COUNT) e = FACE_NEUTRAL;

    s_user_mood = um;
    s_pending     = e;
    s_pending_on  = true;
    s_pending_hold = hold_for_text(text);

    /* ★语速/语调必须在这之前设置：请求体是 tts 任务里拼的，
       而本函数返回后紧接着就会 app_tts_speak()。 */
    app_react_set_prosody(um);

    /* 还在等云端（差这一步就到出声）：保持思考脸，别提前变 */
    if (s_state != APP_REACT_SPEAK) app_react_set_state(APP_REACT_THINK);

    ESP_LOGI(TAG, "回复情绪=%d 用户情绪=%s → 挂起，等出声再切（预计保持 %u ms）",
             (int)e, app_react_mood_name(um), (unsigned)s_pending_hold);
}

void app_react_on_cmd(const app_anim_hit_t *hit)
{
    if (hit == NULL || hit->name[0] == '\0') return;

    s_st.cmds++;
    snprintf(s_last_cmd, sizeof(s_last_cmd), "%s", hit->name);
    s_st.last_cmd = s_last_cmd;

    /* ---- 1. 表情：立刻生效（命令要有即时反馈，不能等） ---- */
    const face_expr_t e = (hit->expr != FACE_COUNT) ? hit->expr
                                                    : (face_expr_t)APP_REACT_CMD_EXPR;
    uint32_t hold = (uint32_t)hit->duration_ms + 1200u;
    if (hold < 2000u)  hold = 2000u;
    if (hold > 30000u) hold = 30000u;

    mood_state_clear();                 /* 命令是"临时表情"，别被聆听脸压住 */
    mood_feel(e, hold);

    /* ---- 2. 声音：优先本地预烘的短句（几毫秒出声） ---- */
    const char *want = (hit->say[0] != '\0') ? hit->say : APP_REACT_CMD_SAY;

    if (want != NULL && want[0] != '\0') {
        bool found = false;
        const app_say_id_t id = app_say_from_name(want, &found);

        if (found && app_say_available(id)) {
            if (!app_say_play(id)) {
                ESP_LOGD(TAG, "本地应答音正忙 → 这次不叠加");
            }
        } else if (found) {
            /* 名字认识、但音频还没烘进固件：退回云端 TTS，别让命令"哑掉" */
            s_st.say_fallbacks++;
            ESP_LOGW(TAG, "本地应答音 \"%s\" 还没烘焙 → 退回云端 TTS"
                          "（python tools/say/make_aliyun.py --all）", want);
            (void)app_tts_speak(say_text_of(id));
        } else {
            /* 不是短句名：当成一句普通话术，交给 TTS */
            (void)app_tts_speak(want);
        }
    }

    /* ---- 3. 动作：动画优先；舵机不可用/正在录 → 退化成小幅手势 ---- */
    const esp_err_t aerr = app_anim_play(hit->name);
    if (aerr == ESP_OK) {
        ESP_LOGI(TAG, "命令 \"%s\"：表情 %d + 应答 + 动画（%u ms）",
                 hit->name, (int)e, (unsigned)hit->duration_ms);
    } else {
        ESP_LOGW(TAG, "动画 \"%s\" 没播成：%s → 改用手势表达",
                 hit->name, esp_err_to_name(aerr));
        (void)app_gesture_start_kind(APP_GESTURE_HAPPY, hold);
    }
}

void app_react_get_stats(app_react_stats_t *out)
{
    if (out == NULL) return;
    *out = s_st;
    out->started    = s_started;
    out->state      = s_state;
    out->pending_on = s_pending_on;
    out->pending    = s_pending;
    out->user_mood  = s_user_mood;
}
