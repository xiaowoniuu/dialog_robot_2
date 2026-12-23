/*
 * 灯环效果层（WS2812B × 8 @ IO39）
 *
 * 设计取舍
 *   ① 只有【一个】任务碰 RMT：CLI / 上位机只改状态和像素缓冲，由任务统一送帧。
 *      RMT 的 transmit 不支持多任务并发，谁都能 show 的话必然撞车。
 *   ② 电源也由任务统一管：效果 != OFF 且不在省电 → 自动 +5V_LED 上电；
 *      OFF / 省电 → 先清灯珠再断电（避免下次上电残留上一帧颜色）。
 *   ③ 亮度缩放放在 bsp_led（send 时才乘），所以改亮度不用重画缓冲区。
 */

#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"

#include "bsp_led.h"
#include "bsp_power.h"

#include "app_config.h"
#include "app_idle.h"
#include "app_led.h"

static const char *TAG = "led";

#define LED_TASK_STACK   3072
#define LED_TASK_PRIO    3
#define LED_FRAME_MS     (1000 / APP_LED_FPS)

static SemaphoreHandle_t s_lock;
static bool              s_started;
static bool              s_ready;

static app_led_effect_t  s_effect;
static uint8_t           s_r, s_g, s_b;
static uint8_t           s_bright;
static uint32_t          s_phase;      /* 帧计数，驱动所有动画 */
static bool              s_refresh;    /* 需要立刻重绘（切效果/改颜色后） */

/* ---- 场景层 ---- */
static app_led_scene_t   s_scene;
static uint32_t          s_scene_until;  /* 0 = 一直保持；否则到点回落待机 */

static inline void lock(void)   { if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY); }
static inline void unlock(void) { if (s_lock) xSemaphoreGive(s_lock); }

static inline uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* ------------------------------------------------------------ 场景表 */

/*
 * 场景的"唯一真相"：颜色、效果、优先级、保持时长。
 * 改配色只改这里（或 app_config.h 的 APP_LED_*_R/G/B），调用点不用动。
 *
 * prio 只作表内自文档（当前是"后到者覆盖"，不做仲裁）；hold = 0 表示不自动回落，
 * 待机、聆听这种"状态型"的由后续事件收尾。
 */
typedef struct {
    app_led_effect_t effect;
    uint8_t          r, g, b;
    uint8_t          prio;
    uint32_t         hold_ms;
} led_scene_cfg_t;

static const led_scene_cfg_t s_scene_cfg[APP_LED_SCENE_COUNT] = {
    [APP_LED_SCENE_NONE] = { APP_LED_OFF, 0, 0, 0, 0, 0 },

    [APP_LED_SCENE_IDLE] = { APP_LED_BREATH,
                             APP_LED_IDLE_R, APP_LED_IDLE_G, APP_LED_IDLE_B, 10, 0 },

    [APP_LED_SCENE_LISTEN] = { APP_LED_BREATH,
                               APP_LED_LISTEN_R, APP_LED_LISTEN_G, APP_LED_LISTEN_B,
                               30, 0 },

    [APP_LED_SCENE_THINK] = { APP_LED_CHASE,
                              APP_LED_THINK_R, APP_LED_THINK_G, APP_LED_THINK_B,
                              40, APP_LED_HOLD_THINK_MS },

    [APP_LED_SCENE_SPEAK] = { APP_LED_BREATH,
                              APP_LED_SPEAK_R, APP_LED_SPEAK_G, APP_LED_SPEAK_B,
                              45, APP_LED_HOLD_SPEAK_MS },

    [APP_LED_SCENE_WAKE] = { APP_LED_SOLID,
                             APP_LED_WAKE_R, APP_LED_WAKE_G, APP_LED_WAKE_B,
                             50, APP_LED_HOLD_WAKE_MS },

    [APP_LED_SCENE_HAPPY] = { APP_LED_RAINBOW, 0, 0, 0,
                              60, APP_LED_HOLD_EMOTION_MS },

    [APP_LED_SCENE_SAD] = { APP_LED_SOLID,
                            APP_LED_SAD_R, APP_LED_SAD_G, APP_LED_SAD_B,
                            60, APP_LED_HOLD_EMOTION_MS },

    [APP_LED_SCENE_ANGRY] = { APP_LED_SOLID,
                              APP_LED_ANGRY_R, APP_LED_ANGRY_G, APP_LED_ANGRY_B,
                              60, APP_LED_HOLD_EMOTION_MS },
};

/* 必须在 lock 内调用：场景 → 实际效果 / 颜色 / 保持期 */
static void scene_apply_locked(app_led_scene_t sc)
{
    if (sc < APP_LED_SCENE_NONE || sc >= APP_LED_SCENE_COUNT) return;

    const led_scene_cfg_t *c = &s_scene_cfg[sc];

    s_scene       = sc;
    s_effect      = c->effect;
    s_r = c->r; s_g = c->g; s_b = c->b;
    s_phase       = 0;
    s_refresh     = true;
    s_scene_until = c->hold_ms ? (now_ms() + c->hold_ms) : 0;
}

/* ---------------------------------------------------------------- HSV */

static void hsv_to_rgb(uint16_t h, uint8_t s, uint8_t v,
                       uint8_t *r, uint8_t *g, uint8_t *b)
{
    h %= 360;
    if (s == 0) { *r = *g = *b = v; return; }

    uint16_t region = h / 60;             /* 0..5 */
    uint16_t rem    = (h % 60) * 255 / 60; /* 0..255 */
    uint8_t  p = (uint8_t)((uint16_t)v * (255 - s) / 255);
    uint8_t  q = (uint8_t)((uint16_t)v * (255 - (uint16_t)s * rem / 255) / 255);
    uint8_t  t = (uint8_t)((uint16_t)v * (255 - (uint16_t)s * (255 - rem) / 255) / 255);

    switch (region) {
    case 0:  *r = v; *g = t; *b = p; break;
    case 1:  *r = q; *g = v; *b = p; break;
    case 2:  *r = p; *g = v; *b = t; break;
    case 3:  *r = p; *g = q; *b = v; break;
    case 4:  *r = t; *g = p; *b = v; break;
    default: *r = v; *g = p; *b = q; break;
    }
}

/* ------------------------------------------------------------ 渲染 */

static void render(app_led_effect_t e, uint8_t r, uint8_t g, uint8_t b, uint16_t n)
{
    switch (e) {
    case APP_LED_OFF:
        bsp_led_clear();
        break;

    case APP_LED_SOLID:
        bsp_led_fill(r, g, b);
        break;

    case APP_LED_BREATH: {
        /* 2.4s 一个周期；用 (1-cos)/2 保证两端平滑，不会在谷底"啪"地跳变 */
        const float t   = (float)(s_phase % (APP_LED_FPS * 24 / 10)) /
                          (float)(APP_LED_FPS * 24 / 10);
        const float env = 0.5f - 0.5f * cosf(2.0f * (float)M_PI * t);
        const uint8_t k = (uint8_t)(env * 255.0f);
        bsp_led_fill((uint8_t)((uint16_t)r * k / 255),
                     (uint8_t)((uint16_t)g * k / 255),
                     (uint8_t)((uint16_t)b * k / 255));
        break;
    }

    case APP_LED_RAINBOW:
        for (uint16_t i = 0; i < n; i++) {
            uint8_t rr, gg, bb;
            hsv_to_rgb((uint16_t)((s_phase * 4 + (uint32_t)i * 360 / n) % 360),
                       255, 255, &rr, &gg, &bb);
            bsp_led_set_pixel(i, rr, gg, bb);
        }
        break;

    case APP_LED_CHASE: {
        /* 一个亮点绕圈，后面两格渐隐 */
        const uint16_t head = (uint16_t)((s_phase / 3) % n);
        for (uint16_t i = 0; i < n; i++) {
            const uint16_t dist = (uint16_t)((i + n - head) % n);
            if (dist >= 3) { bsp_led_set_pixel(i, 0, 0, 0); continue; }
            const uint8_t k = (dist == 0) ? 255 : (dist == 1 ? 90 : 30);
            bsp_led_set_pixel(i,
                              (uint8_t)((uint16_t)r * k / 255),
                              (uint8_t)((uint16_t)g * k / 255),
                              (uint8_t)((uint16_t)b * k / 255));
        }
        break;
    }

    case APP_LED_MANUAL:
        /* 缓冲区由 app_led_fill / app_led_set_pixel 直接写，这里不动 */
        break;
    }
}

static void led_task(void *arg)
{
    (void)arg;
    /* 只关"自己开的那一次"：用户可能从触屏 [LED] 页手动上电，
       那时效果是 off，本任务不能一直把他关掉（那页要靠电平做极性标定）。 */
    bool power_owned = false;

    while (1) {
        /* 省电期间完全停手：断电与恢复都由 app_idle 负责 */
        if (app_idle_is_asleep()) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (!s_ready) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        lock();
        /* 保持期到点 → 回落待机。放在这里而不是定时器里，是因为灯效任务本来
           就在跑；THINK/SPEAK 的兜底超时（云端卡死/播报失败）也由它收尾。 */
        if (s_scene > APP_LED_SCENE_IDLE && s_scene_until != 0 &&
            (int32_t)(now_ms() - s_scene_until) >= 0) {
            scene_apply_locked(APP_LED_SCENE_IDLE);
        }

        const app_led_effect_t e = s_effect;
        const uint8_t r = s_r, g = s_g, b = s_b;
        const uint8_t bright = s_bright;
        const bool    force  = s_refresh;     /* 刚改过参数：这一帧立刻出 */
        s_refresh = false;
        unlock();

        const bool want = (e != APP_LED_OFF);
        /* ★每次都查真实状态，不用本地缓存：UI / app_idle 也会改这一路电源 */
        const bool powered = bsp_power_led_is_on();

        /* 断电方向：先把颜色清掉，再关电，避免残留 */
        if (!want) {
            if (power_owned && powered) {
                lock();
                bsp_led_set_brightness(0);
                bsp_led_clear();
                unlock();
                (void)bsp_led_show();
                bsp_power_enable_led(false);
                power_owned = false;
            }
            vTaskDelay(pdMS_TO_TICKS(LED_FRAME_MS));
            continue;
        }

        /* 上电方向：先上电，再送第一帧（灯珠上电到能收数据 ~100µs） */
        if (!powered) {
            bsp_power_enable_led(true);
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        power_owned = true;

        lock();
        bsp_led_set_brightness(bright);
        render(e, r, g, b, bsp_led_count());
        unlock();

        (void)bsp_led_show();

        /* 动画推进；solid/manual 不需要，但 phase 归零不影响任何东西 */
        if (e == APP_LED_BREATH || e == APP_LED_RAINBOW || e == APP_LED_CHASE) {
            s_phase++;
        }

        /* 参数刚变过就尽快出下一帧（上位机拖滑块时体感更跟手） */
        vTaskDelay(pdMS_TO_TICKS(force ? 1 : LED_FRAME_MS));
    }
}

/* ------------------------------------------------------------ 对外 */

esp_err_t app_led_start(void)
{
    if (s_started) return ESP_OK;

#if !APP_LED_ENABLE
    ESP_LOGI(TAG, "灯环已关闭（APP_LED_ENABLE=0）");
    s_started = true;
    return ESP_OK;
#else
    s_r = APP_LED_BOOT_R;
    s_g = APP_LED_BOOT_G;
    s_b = APP_LED_BOOT_B;
    s_bright  = APP_LED_BRIGHT_DEFAULT;
    s_effect  = (app_led_effect_t)APP_LED_BOOT_EFFECT;

    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) return ESP_ERR_NO_MEM;

    if (bsp_led_init(APP_LED_COUNT) != ESP_OK) {
        ESP_LOGW(TAG, "WS2812 初始化失败 —— 灯环不可用（其余功能不受影响）");
        s_ready = false;
    } else {
        s_ready = true;
    }

    if (xTaskCreate(led_task, "task_led", LED_TASK_STACK, NULL, LED_TASK_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "灯效任务创建失败");
        return ESP_ERR_NO_MEM;
    }

    s_started = true;
    ESP_LOGI(TAG, "灯环已启动：%d 颗，亮度 %u%%，开机效果 %s，场景联动 %s",
             APP_LED_COUNT, (unsigned)s_bright, app_led_effect_name(s_effect),
             APP_LED_SCENE_ENABLE ? "开" : "关");
    return ESP_OK;
#endif
}

void app_led_set_effect(app_led_effect_t effect)
{
    if (effect > APP_LED_MANUAL) effect = APP_LED_OFF;
    lock();
    s_effect  = effect;
    s_phase   = 0;
    s_refresh = true;
    s_scene   = APP_LED_SCENE_NONE;     /* 人工接管：对话事件不再覆盖 */
    unlock();
}

app_led_effect_t app_led_get_effect(void)
{
    lock();
    app_led_effect_t e = s_effect;
    unlock();
    return e;
}

void app_led_set_color(uint8_t r, uint8_t g, uint8_t b)
{
    lock();
    s_r = r; s_g = g; s_b = b;
    s_refresh = true;
    s_scene   = APP_LED_SCENE_NONE;     /* 人工接管 */
    /* 当前是 OFF 时给个默认效果：用户说"改颜色"通常就是想让灯亮 */
    if (s_effect == APP_LED_OFF) s_effect = APP_LED_SOLID;
    unlock();
}

void app_led_set_brightness(uint8_t pct)
{
    if (pct > 100) pct = 100;
    lock();
    s_bright = pct;
    s_refresh = true;
    unlock();
}

uint8_t app_led_get_brightness(void)
{
    lock();
    uint8_t v = s_bright;
    unlock();
    return v;
}

/* ------------------------------------------------------------ 场景对外 */

void app_led_scene_set(app_led_scene_t scene)
{
#if !APP_LED_SCENE_ENABLE
    (void)scene;
#else
    /* NONE = "手动接管"标记，不允许从事件里设；要退出场景走 release */
    if (scene <= APP_LED_SCENE_NONE || scene >= APP_LED_SCENE_COUNT) return;

    lock();

    /* 后到者覆盖：对话链路本身是串行的（唤醒 → 聆听 → 思考 → 说话 → 待机），
       事件到达顺序就是状态顺序，不需要优先级仲裁 —— 仲裁反而会让"聆听"
       被 800ms 前的"唤醒"闪光挡住。 */
    const led_scene_cfg_t *c = &s_scene_cfg[scene];

    /* 手动模式（NONE）下，"回待机"不生效：用户刚用 led effect 挑的灯效不该被
       一次对话收尾改成呼吸灯。其它场景（唤醒/聆听/思考/说话/情绪/低电）
       仍然会接管 —— 有交互时联动优先，没交互时保持用户选的样子。 */
    if (s_scene == APP_LED_SCENE_NONE && scene == APP_LED_SCENE_IDLE) {
        unlock();
        return;
    }

    /* 同一场景重复设置只续期，不重启相位 —— 否则彩虹/追圈会被连续事件按在原地 */
    if (scene == s_scene) {
        s_scene_until = c->hold_ms ? (now_ms() + c->hold_ms) : 0;
        unlock();
        return;
    }

    scene_apply_locked(scene);
    unlock();
#endif
}

void app_led_scene_release(void)
{
    lock();
    s_scene       = APP_LED_SCENE_NONE;
    s_scene_until = 0;
    unlock();
}

app_led_scene_t app_led_scene_get(void)
{
    lock();
    app_led_scene_t s = s_scene;
    unlock();
    return s;
}

void app_led_fill(uint8_t r, uint8_t g, uint8_t b)
{
    lock();
    s_effect  = APP_LED_MANUAL;
    s_refresh = true;
    s_scene   = APP_LED_SCENE_NONE;     /* 人工接管 */
    bsp_led_fill(r, g, b);
    unlock();
}

void app_led_set_pixel(uint16_t idx, uint8_t r, uint8_t g, uint8_t b)
{
    lock();
    s_effect  = APP_LED_MANUAL;
    s_refresh = true;
    s_scene   = APP_LED_SCENE_NONE;     /* 人工接管 */
    bsp_led_set_pixel(idx, r, g, b);
    unlock();
}

void app_led_refresh(void)
{
    lock();
    s_refresh = true;
    unlock();
}

void app_led_get_status(app_led_status_t *out)
{
    if (!out) return;
    lock();
    out->effect = s_effect;
    out->scene  = s_scene;
    out->r = s_r; out->g = s_g; out->b = s_b;
    out->bright = s_bright;
    out->ready  = s_ready;
    out->count  = s_ready ? bsp_led_count() : 0;
    out->power  = bsp_power_led_is_on();
    unlock();
}

const char *app_led_effect_name(app_led_effect_t e)
{
    switch (e) {
    case APP_LED_OFF:     return "off";
    case APP_LED_SOLID:   return "solid";
    case APP_LED_BREATH:  return "breath";
    case APP_LED_RAINBOW: return "rainbow";
    case APP_LED_CHASE:   return "chase";
    case APP_LED_MANUAL:  return "manual";
    default:              return "?";
    }
}

bool app_led_effect_from_name(const char *name, app_led_effect_t *out)
{
    if (!name || !out) return false;
    if (!strcmp(name, "off"))     { *out = APP_LED_OFF;     return true; }
    if (!strcmp(name, "solid"))   { *out = APP_LED_SOLID;   return true; }
    if (!strcmp(name, "breath"))  { *out = APP_LED_BREATH;  return true; }
    if (!strcmp(name, "rainbow")) { *out = APP_LED_RAINBOW; return true; }
    if (!strcmp(name, "chase"))   { *out = APP_LED_CHASE;   return true; }
    if (!strcmp(name, "manual"))  { *out = APP_LED_MANUAL;  return true; }
    return false;
}

const char *app_led_scene_name(app_led_scene_t s)
{
    switch (s) {
    case APP_LED_SCENE_NONE:     return "none";
    case APP_LED_SCENE_IDLE:     return "idle";
    case APP_LED_SCENE_LISTEN:   return "listen";
    case APP_LED_SCENE_THINK:    return "think";
    case APP_LED_SCENE_SPEAK:    return "speak";
    case APP_LED_SCENE_WAKE:     return "wake";
    case APP_LED_SCENE_HAPPY:    return "happy";
    case APP_LED_SCENE_SAD:      return "sad";
    case APP_LED_SCENE_ANGRY:    return "angry";
    default:                     return "?";
    }
}

bool app_led_scene_from_name(const char *name, app_led_scene_t *out)
{
    if (!name || !out) return false;
    for (int i = 0; i < APP_LED_SCENE_COUNT; i++) {
        if (!strcmp(name, app_led_scene_name((app_led_scene_t)i))) {
            *out = (app_led_scene_t)i;
            return true;
        }
    }
    return false;
}
