/*
 * 说话手势（阶段 8 · P8）
 *
 * 目标只有一句话：让"说话"和"身体"同时发生，而不是各说各的。
 *
 * 设计上最关键的一条是【绝不长持动作锁】：
 *   示教动画（app_anim）回放会整段持有动作锁，那是它的正确做法（要还原轨迹）；
 *   但手势是"背景装饰"，一旦它敢持有 10 秒，唤醒转头就会被顶到超时，
 *   现象是"喊它没反应，只有眼睛在眨"。所以这里每拍都重新取锁、拿不到就跳过。
 *
 * 第二关键的是【幅度小 + 有间歇】：
 *   连续满载抖动既难看又费电，舵机和 TTS 一起拉 5V 时容易 brownout。
 *   所以一拍 = 出去 320ms + 回来 + 停 140ms，平均占空比不到 50%。
 */

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_timer.h"

#include "app_config.h"
#include "app_servo.h"
#include "app_gesture.h"

static const char *TAG = "gesture";

#if !APP_GESTURE_ENABLE

esp_err_t app_gesture_start(void) { return ESP_OK; }
esp_err_t app_gesture_start_kind(app_gesture_t kind, uint32_t max_ms)
{
    (void)kind; (void)max_ms;
    return ESP_ERR_NOT_SUPPORTED;
}
void app_gesture_stop(void) { }
bool app_gesture_is_running(void) { return false; }
void app_gesture_get_stats(app_gesture_stats_t *out)
{
    if (out) memset(out, 0, sizeof(*out));
}
const char *app_gesture_name(app_gesture_t kind) { (void)kind; return "off"; }

#else  /* APP_GESTURE_ENABLE */

/* 回位插补用时（ms）：短一点，用户感觉不到"归位"这件事 */
#define GESTURE_RESTORE_MS   400
/* 回位时取动作锁的等待上限（ms）：拿不到就算了，绝不卡住手势任务 */
#define GESTURE_LOCK_MS      200

typedef struct {
    bsp_servo_id_t id;
    int16_t        amp;      /* 摆幅（0.1°） */
} g_joint_t;

static TaskHandle_t s_task;
static volatile bool s_started;
static volatile bool s_req;        /* 请求态（app_gesture_stop 立刻清它） */
static volatile bool s_run;        /* 任务真的在跑 */
static app_gesture_t s_kind = APP_GESTURE_TALK;
static volatile uint32_t s_deadline_ms;

static int16_t  s_base[BSP_SERVO_JOINT_NUM];   /* 起手姿态：每拍都回这里 */
static g_joint_t s_plan[4];
static int      s_plan_n;

/* 诊断用：本段手势里各关节"真的走出去多远"（0.1°），结束时打印 */
static int16_t  s_peak[BSP_SERVO_JOINT_NUM];
/* 连续堵转计数：STATUS 堵转位是锁存的，不能一看到就收工（详见循环里的注释） */
static uint8_t  s_stall_cnt[BSP_SERVO_JOINT_NUM];

static app_gesture_stats_t s_st;

static inline uint32_t g_now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

const char *app_gesture_name(app_gesture_t kind)
{
    switch (kind) {
    case APP_GESTURE_TALK:   return "talk";
    case APP_GESTURE_LISTEN: return "listen";
    case APP_GESTURE_HAPPY:  return "happy";
    default:                 return "?";
    }
}

/* 1 基关节号 → 0 基；越界返回 -1（配置写错了不该让整个模块失效） */
static int joint_from_cfg(int one_based)
{
    if (one_based < 1 || one_based > BSP_SERVO_JOINT_NUM) return -1;
    return one_based - 1;
}

static void plan_build(app_gesture_t kind)
{
    s_plan_n = 0;

    const int arm_l = joint_from_cfg(APP_GESTURE_JOINT_ARM_L);
    const int arm_r = joint_from_cfg(APP_GESTURE_JOINT_ARM_R);
    const int head  = joint_from_cfg(APP_GESTURE_JOINT_HEAD);
    const int body  = joint_from_cfg(APP_GESTURE_JOINT_BODY);

    const int16_t mult = (kind == APP_GESTURE_HAPPY) ? 14 : 10;   /* ×1.4 / ×1.0 */

    if (kind != APP_GESTURE_LISTEN) {
        if (arm_l >= 0) {
            s_plan[s_plan_n++] = (g_joint_t){ (bsp_servo_id_t)arm_l,
                                              (int16_t)(APP_GESTURE_ARM_DEG100 * mult / 10) };
        }
        if (arm_r >= 0) {
            s_plan[s_plan_n++] = (g_joint_t){ (bsp_servo_id_t)arm_r,
                                              (int16_t)(APP_GESTURE_ARM_DEG100 * mult / 10) };
        }
        if (APP_GESTURE_USE_BODY && body >= 0) {
            s_plan[s_plan_n++] = (g_joint_t){ (bsp_servo_id_t)body,
                                              (int16_t)(APP_GESTURE_BODY_DEG100 * mult / 10) };
        }
    }

    /* 头部放最后：奇数拍时先动手臂，看起来更自然 */
    if (head >= 0) {
        s_plan[s_plan_n++] = (g_joint_t){ (bsp_servo_id_t)head, APP_GESTURE_HEAD_DEG100 };
    }

    if (s_plan_n == 0) {
        ESP_LOGW(TAG, "关节配置全部越界（APP_GESTURE_JOINT_*），这次不做手势");
    }
}

static void base_capture(void)
{
    memset(s_peak, 0, sizeof(s_peak));
    memset(s_stall_cnt, 0, sizeof(s_stall_cnt));

    for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
        const bsp_servo_id_t id = (bsp_servo_id_t)i;
        s_base[i] = app_servo_is_pos_valid(id) ? app_servo_get_pos(id)
                                               : app_servo_get_target(id);
    }

    /* ★起手先清一次【历史】堵转标志。
       从机把"堵转"锁存在 STATUS 里，几小时前堵过一次就一直是 1，
       直到某次成功下发目标才清掉。不清的话，第一拍就会被旧标志判定为
       堵转 —— 实测现象就是"手势开始 6ms 后结束，一个关节都没动"。
       clear_stall 还会顺便给这一路一个新的启动窗口。 */
    for (int i = 0; i < s_plan_n; i++) {
        if (app_servo_is_stalled(s_plan[i].id)) {
            (void)app_servo_clear_stall(s_plan[i].id);
            ESP_LOGI(TAG, "J%d 有历史堵转标志 → 起手前先清掉", (int)s_plan[i].id + 1);
        }
    }
}

/* 1 基关节号 → 本段位移峰值；越界返回 -1（配置写错时不该越界读数组） */
static int peak_of(int one_based)
{
    const int i = joint_from_cfg(one_based);
    return (i >= 0) ? (int)s_peak[i] : -1;
}

static int16_t clamp_deg(int32_t v)
{
    if (v < BSP_SERVO_DEG_MIN) return (int16_t)BSP_SERVO_DEG_MIN;
    if (v > BSP_SERVO_DEG_MAX) return (int16_t)BSP_SERVO_DEG_MAX;
    return (int16_t)v;
}

/* 平滑回位。★只有这一步会短暂持有动作锁（400ms），而且只在收尾时做一次。 */
static void gesture_restore(void)
{
    if (!app_servo_online()) return;

    if (!app_servo_motion_begin(GESTURE_LOCK_MS)) {
        /* 别的动作正占着锁（比如示教回放）：不去抢，逐路下发即可 */
        for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
            (void)app_servo_set_angle((bsp_servo_id_t)i, s_base[i]);
        }
        return;
    }

    (void)app_servo_move_interp(s_base, GESTURE_RESTORE_MS);
    app_servo_motion_end();
}

static void gesture_task(void *arg)
{
    (void)arg;

    for (;;) {
        /* 等"开始"信号（通知值当二值信号量用） */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        if (!app_servo_online()) {
            ESP_LOGD(TAG, "舵机不在线 → 不做手势");
            s_run = false;
            continue;
        }

        /* ★顺序不能反：base_capture() 里要用 s_plan 清历史堵转标志 */
        plan_build(s_kind);
        base_capture();
        if (s_plan_n == 0) {
            s_run = false;
            continue;
        }

        s_run = true;
        s_st.kind = s_kind;
        s_st.runs++;
        const uint32_t t0 = g_now_ms();

        ESP_LOGI(TAG, "手势开始：%s（%d 个关节，最长 %u ms）",
                 app_gesture_name(s_kind), s_plan_n,
                 (unsigned)(s_deadline_ms - t0));

        int beat = 0;
        while (s_req && app_servo_online()) {
            if ((int32_t)(g_now_ms() - s_deadline_ms) >= 0) break;

            const g_joint_t *j = &s_plan[beat % s_plan_n];

            if (!app_servo_is_pos_valid(j->id)) {          /* 该路读数不可信：跳过 */
                s_st.skips++;
                vTaskDelay(pdMS_TO_TICKS(APP_GESTURE_BEAT_MS));
                beat++;
                continue;
            }

            /* ★堵转判据：连续 3 拍都还在堵才收工，而不是一看到标志位就退。
               原因：STATUS 里的堵转位是【锁存】的 —— 几分钟前堵过一次，
               这个位会一直是 1，直到某次成功下发目标才由从机清掉。
               第一版就是在这里"看到旧标志立刻 break"，实测日志是
               "手势开始 → J1 堵转 → 手势结束（6 ms）"，一个关节都没动。
               另外 STATUS 来自 200ms 的轮询缓存，本身也有滞后。 */
            if (app_servo_is_stalled(j->id)) {
                if (++s_stall_cnt[j->id] >= 3) {
                    ESP_LOGW(TAG, "J%d 连续 3 拍堵转 → 手势停止（真的卡住了，先 `svo st`）",
                             (int)j->id + 1);
                    break;
                }
            } else {
                s_stall_cnt[j->id] = 0;
            }

            /* 奇数拍反向：出去 → 回来，两拍就是左右摆一次 */
            const int32_t sign = (beat & 1) ? -1 : 1;
            const int16_t target = clamp_deg((int32_t)s_base[j->id] + sign * j->amp);

            const esp_err_t e = app_servo_set_angle(j->id, target);
            if (e == ESP_OK) {
                s_st.moves++;
            } else {
                /* 拿不到动作锁是常态（别的动作在跑），不是错误 */
                s_st.skips++;
            }

            vTaskDelay(pdMS_TO_TICKS(APP_GESTURE_BEAT_MS));

            /* 记一下"真的走出去多远"：位置缓存 200ms 刷新一次，
               一拍 400ms 至少能采到一次。结束时打出来，
               就能区分"代码没跑"和"舵机收到指令但不跟随"。 */
            {
                const int16_t p = app_servo_get_pos(j->id);
                int32_t d = (int32_t)p - (int32_t)s_base[j->id];
                if (d < 0) d = -d;
                if (d > s_peak[j->id]) s_peak[j->id] = (int16_t)d;
            }

            if (s_req) {
                (void)app_servo_set_angle(j->id, s_base[j->id]);
            }
            vTaskDelay(pdMS_TO_TICKS(APP_GESTURE_HOLD_MS));

            beat++;
            s_st.beats++;
        }

        s_run = false;
        s_st.last_ms = g_now_ms() - t0;

        gesture_restore();

        ESP_LOGI(TAG, "手势结束：%u 拍 / 下发 %u 次 / 跳过 %u 次（%u ms）",
                 (unsigned)s_st.beats, (unsigned)s_st.moves,
                 (unsigned)s_st.skips, (unsigned)s_st.last_ms);

        /* 实测位移：0 就是"舵机收到指令但没动"（松轴/堵转/POS_VALID=0），
           接近设定幅度就说明整条链路是通的，只是幅度或节拍需要调大。 */
        ESP_LOGI(TAG, "实际位移（0.1°）：J%d=%d J%d=%d J%d=%d（设定幅度 %d/%d/%d）",
                 APP_GESTURE_JOINT_ARM_L, peak_of(APP_GESTURE_JOINT_ARM_L),
                 APP_GESTURE_JOINT_ARM_R, peak_of(APP_GESTURE_JOINT_ARM_R),
                 APP_GESTURE_JOINT_HEAD,  peak_of(APP_GESTURE_JOINT_HEAD),
                 APP_GESTURE_ARM_DEG100, APP_GESTURE_ARM_DEG100, APP_GESTURE_HEAD_DEG100);
    }
}

esp_err_t app_gesture_start(void)
{
    if (s_started) return ESP_OK;

    memset(&s_st, 0, sizeof(s_st));
    s_st.started = true;

    if (xTaskCreate(gesture_task, "task_gesture", APP_GESTURE_TASK_STACK, NULL,
                    APP_GESTURE_TASK_PRIO, &s_task) != pdPASS) {
        ESP_LOGE(TAG, "任务创建失败（内存不足？）");
        s_st.started = false;
        return ESP_ERR_NO_MEM;
    }

    s_started = true;
    ESP_LOGI(TAG, "说话手势就绪（J%d/J%d/J%d，拍 %ums，最大 %u ms）",
             APP_GESTURE_JOINT_ARM_L, APP_GESTURE_JOINT_ARM_R, APP_GESTURE_JOINT_HEAD,
             (unsigned)(APP_GESTURE_BEAT_MS + APP_GESTURE_HOLD_MS),
             (unsigned)APP_GESTURE_MAX_MS);
    return ESP_OK;
}

esp_err_t app_gesture_start_kind(app_gesture_t kind, uint32_t max_ms)
{
    if (!s_started) return ESP_ERR_INVALID_STATE;
    if (kind >= APP_GESTURE_NUM) return ESP_ERR_INVALID_ARG;
    if (!app_servo_online()) return ESP_ERR_INVALID_STATE;

    if (max_ms == 0 || max_ms > APP_GESTURE_MAX_MS) max_ms = APP_GESTURE_MAX_MS;

    s_kind         = kind;
    s_deadline_ms  = g_now_ms() + max_ms;
    s_req          = true;

    if (s_task != NULL) xTaskNotifyGive(s_task);
    return ESP_OK;
}

void app_gesture_stop(void)
{
    /* ★只清标志，不在这里等任务结束：调用点在 TTS 的回调上下文里，必须立刻返回。
       任务最多再走完一拍（≈460ms）就会看到 s_req=false 并回位。 */
    s_req = false;
}

bool app_gesture_is_running(void)
{
    return s_req && s_run;
}

void app_gesture_get_stats(app_gesture_stats_t *out)
{
    if (out == NULL) return;
    *out = s_st;
    out->started = s_started;
    out->running = s_req && s_run;
}

#endif /* APP_GESTURE_ENABLE */
