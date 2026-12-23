#include <stdlib.h>
#include "esp_log.h"
#include "face.h"
#include "mood.h"

static const char *TAG = "mood";

#define IDLE_MS       8000    /* 空闲多久开始打瞌睡 */
#define TAP_MS        250     /* 轻点最大时长 */
#define TAP_MOVE      14      /* 轻点允许的位移 */
#define LONGPRESS_MS  600     /* 长按阈值 */

static int         s_mood = 50;
static uint32_t    s_idle = 0;
static bool        s_temp_on = false;
static uint32_t    s_temp_ms = 0;
static face_expr_t s_temp = FACE_NEUTRAL;

/* 用户手动选的表情（单击切换）：不自己过期，优先级低于临时表情、高于打瞌睡 */
static bool        s_hold_on = false;
static face_expr_t s_hold = FACE_NEUTRAL;

/* 会话状态表情（聆听/思考/说话）：由 app_react 设置，不自己过期。
 * 优先级：临时表情(mood_feel) > 状态表情 > 手动锁定 > 打瞌睡 > 好感度基础。 */
static bool        s_state_on = false;
static face_expr_t s_state = FACE_NEUTRAL;
static uint32_t    s_state_ms = 0;      /* 保险丝：见 mood_update() */

/* 状态表情最长存活（ms）。够覆盖一次完整的"聆听→思考→播报"，超时就当链路断了 */
#define STATE_MAX_MS  60000

static bool     s_down = false;
static int16_t  s_dx = 0, s_dy = 0;
static uint32_t s_down_ms = 0;
static uint16_t s_move = 0;
static uint32_t s_pet_acc = 0;    /* 长按加分累计 */
static uint32_t s_decay_acc = 0;  /* 好感度衰减累计 */

static void set_temp(face_expr_t e, uint32_t ms)
{
    s_temp = e; s_temp_ms = ms; s_temp_on = true;
}

/*
 * 外部情绪输入（语音唤醒 / PIR / 摇一摇…）。
 *
 * ★为什么必须走这里：mood_update() 每帧都会无条件调 face_set_expression()，
 *   谁绕过 mood 直接切表情，20ms 后就会被覆盖回去。所以 mood 是表情的
 *   【唯一出口】—— 所有非触摸的情绪来源都从这个口子进。
 *   （将来情绪来源变多时，这里再升级成真正的 app_emotion 仲裁器。）
 *
 * 语义：临时表情优先于"好感度基础表情"；同时把空闲计时清零
 *       （有人喊它也算互动，不该马上打瞌睡）。
 */
void mood_feel(face_expr_t e, uint32_t hold_ms)
{
    if (e >= FACE_COUNT) return;

    /* ★已经是帧动画表情时再触发一次 → 帧动画从头播一遍。
       首次切入不用管：face_set_expression() 的过渡完成时会自己记起点。
       （不能把重播写进 face_set_expression：mood_update 每帧都调它。） */
    if (face_expression_is_animated(e) && face_get_expression() == e) {
        face_replay_anim();
    }

    set_temp(e, hold_ms);
    s_idle = 0;
    ESP_LOGI(TAG, "feel expr=%d hold=%ums（外部情绪输入）", (int)e, (unsigned)hold_ms);
}

void mood_state(face_expr_t e)
{
    if (e >= FACE_COUNT) return;
    if (s_state_on && s_state == e) return;     /* 同状态反复设置不刷日志 */

    s_state_on = true;
    s_state    = e;
    s_state_ms = STATE_MAX_MS;
    s_idle     = 0;
    ESP_LOGI(TAG, "state expr=%d（会话状态）", (int)e);
}

void mood_state_clear(void)
{
    if (!s_state_on) return;
    s_state_on = false;
    s_state    = FACE_NEUTRAL;
    ESP_LOGD(TAG, "state cleared（回落到基础表情）");
}

face_expr_t mood_state_get(void)
{
    return s_state_on ? s_state : FACE_NEUTRAL;
}

void mood_hold(face_expr_t e)
{
    if (e >= FACE_COUNT) return;
    s_hold_on = true;
    s_hold    = e;
    s_idle    = 0;                 /* 手动切表情也算互动：别刚切完就打瞌睡 */
    /* ★手动切换要立刻生效：清掉正在进行的临时表情（否则会被它盖住几秒） */
    s_temp_on = false;
    s_temp_ms = 0;
    ESP_LOGI(TAG, "hold expr=%d（手动选择，保持到下次切换）", (int)e);
}

void mood_hold_clear(void)
{
    if (!s_hold_on) return;
    s_hold_on = false;
    s_hold    = FACE_NEUTRAL;
    s_idle    = 0;                 /* 刚解除也算互动：先别立刻打瞌睡 */
    ESP_LOGI(TAG, "hold cleared（回落到好感度基础表情）");
}

static face_expr_t base_from_mood(int m)
{
    if (m < 30) return FACE_SAD;
    if (m > 90) return FACE_LOVE;
    if (m > 70) return FACE_HAPPY;
    return FACE_NEUTRAL;
}

void mood_init(void)
{
    s_mood = 50; s_idle = 0;
    s_temp_on = false; s_temp_ms = 0;
    s_hold_on = false; s_hold = FACE_NEUTRAL;
    s_state_on = false; s_state = FACE_NEUTRAL; s_state_ms = 0;
    s_down = false; s_down_ms = 0; s_move = 0;
    s_pet_acc = s_decay_acc = 0;
    face_set_expression(FACE_NEUTRAL);
}

void mood_feed_touch(bool down, int16_t sx, int16_t sy, uint32_t dt)
{
    if (down) {
        s_idle = 0;

        if (!s_down) {                       /* 刚按下 */
            s_down = true; s_down_ms = 0; s_move = 0;
            s_dx = sx; s_dy = sy;
        } else {
            int32_t d = abs(sx - s_dx) + abs(sy - s_dy);
            if (d > (int32_t)s_move) s_move = (uint16_t)d;
        }
        s_down_ms += dt;

        face_look_at(sx, sy);                /* MVP1：眼球跟随手指 */

        if (s_down_ms >= LONGPRESS_MS) {     /* MVP3：长按 = 享受 */
            set_temp(FACE_ENJOY, 250);
            s_pet_acc += dt;
            while (s_pet_acc >= 500) {
                s_pet_acc -= 500;
                if (s_mood < 100) s_mood++;
            }
        }
    } else if (s_down) {
        if (s_down_ms < TAP_MS && s_move < TAP_MOVE) {   /* MVP2：轻点 */
            face_trigger_blink();
            /* ★不再 set_temp(FACE_HAPPY)：轻点已改成"切换下一个表情"（app_ui 负责），
               这里再设 HAPPY 会把它盖掉 800ms。好感度照旧 +2。 */
            if (s_mood < 100) s_mood += 2;
            ESP_LOGI(TAG, "tap -> mood=%d（表情由 app_ui 切换）", s_mood);
        }
        s_down = false; s_down_ms = 0; s_move = 0; s_pet_acc = 0;
    }
}

void mood_update(uint32_t dt)
{
    if (s_down) s_idle = 0; else s_idle += dt;

    if (s_temp_on) {
        s_temp_ms = (s_temp_ms > dt) ? (s_temp_ms - dt) : 0;
        if (s_temp_ms == 0) s_temp_on = false;
    }

    /* ★会话状态表情的保险丝（P8）：
       正常流程里状态一定会被下一次切换清掉，但如果哪条链路半路断了
       （唤醒后再没说话、TTS 回调丢了、网络断在提交之后），
       没有这道保险就会永远停在"聆听/思考"脸上，再也不会打瞌睡。
       60 秒足够覆盖任何一次真实对话。 */
    if (s_state_on) {
        s_state_ms = (s_state_ms > dt) ? (s_state_ms - dt) : 0;
        if (s_state_ms == 0) {
            s_state_on = false;
            ESP_LOGD(TAG, "state 超时 → 回落到基础表情");
        }
    }

    /* 好感度每 2 秒向 50 靠拢 1 点 */
    s_decay_acc += dt;
    while (s_decay_acc >= 2000) {
        s_decay_acc -= 2000;
        if (s_mood < 50) s_mood++;
        else if (s_mood > 50) s_mood--;
    }

    face_expr_t e;
    if (s_temp_on)              e = s_temp;                 /* 临时表情优先（对话/唤醒/命令） */
    else if (s_state_on)        e = s_state;                /* 会话状态：聆听/思考/说话（P8） */
    else if (s_hold_on)         e = s_hold;                 /* 用户手动选的表情 */
    else if (s_idle > IDLE_MS)  e = FACE_SLEEPY;            /* MVP4：打瞌睡 */
    else                        e = base_from_mood(s_mood); /* 好感度决定基础表情 */

    face_set_expression(e);
}

int mood_value(void) { return s_mood; }
