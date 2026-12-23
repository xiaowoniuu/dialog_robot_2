/*
 * 人体红外（PIR）观测层 —— ⑥-b 的第一半
 *
 * 为什么用轮询而不是中断：
 *   HC-SR501 的输出是【秒级】的（高电平保持 0.3~18s，由模块电位器决定），
 *   50ms 轮询已经足够细；中断反而要处理抖动、ISR 里不能发事件、还要考虑
 *   深睡时的唤醒源配置。先把"看得见"做出来，深睡唤醒留给阶段⑦。
 *
 * 为什么去抖要等 100ms 再确认：
 *   PIR 模块和舵机/灯带共用 5V，电机启动时 IO4 上会有几十 µs 的毛刺。
 *   等 100ms 复读一次能滤掉绝大多数；代价是真实边沿晚 100ms 上报，
 *   对"迎宾"这种场景无感。
 */

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "bsp_pins.h"
#include "app_config.h"
#include "app_events.h"
#include "app_pir.h"

static const char *TAG = "pir";

#define PIR_TASK_STACK  2560
#define PIR_TASK_PRIO   2

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static bool     s_started;
static bool     s_enabled = true;
static int      s_level;
static uint32_t s_triggers;
static uint32_t s_edges;
static uint32_t s_high_total;        /* 已结束的高电平累计 */
static uint32_t s_high_start;        /* 本次高电平开始时刻 */
static bool     s_high_open;         /* 本次高电平还没结算 */
static uint32_t s_last_trig;         /* 时刻；0 = 从未触发 */
static uint32_t s_cooldown_until;

static inline uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void pir_task(void *arg)
{
    (void)arg;

    int level = gpio_get_level(BSP_PIR_OUT);

    portENTER_CRITICAL(&s_mux);
    s_level      = level;
    s_high_open  = (level != 0);
    s_high_start = now_ms();
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "监控开始：IO4 当前电平=%d（1 = 有人）", level);

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(APP_PIR_POLL_MS));

        const int raw = gpio_get_level(BSP_PIR_OUT);
        if (raw == level) continue;

        /* 去抖：等一会再读，两次一致才认 */
        vTaskDelay(pdMS_TO_TICKS(APP_PIR_DEBOUNCE_MS));
        const int stable = gpio_get_level(BSP_PIR_OUT);
        if (stable != raw || stable == level) continue;   /* 毛刺 */

        level = stable;
        const uint32_t t = now_ms();

        bool     fire = false;
        uint32_t trig = 0;
        uint32_t busy = 0;

        portENTER_CRITICAL(&s_mux);
        s_level = level;
        s_edges++;
        if (level) {
            s_triggers++;
            s_high_start = t;
            s_high_open  = true;
            s_last_trig  = t;
            if (s_enabled && (int32_t)(t - s_cooldown_until) >= 0) {
                s_cooldown_until = t + APP_PIR_COOLDOWN_MS;
                fire = true;
            }
        } else {
            if (s_high_open) {
                busy = t - s_high_start;
                s_high_total += busy;
                s_high_open   = false;
            }
        }
        trig = s_triggers;
        portEXIT_CRITICAL(&s_mux);

        if (level) {
            ESP_LOGI(TAG, "IO4 → 1（检测到人，第 %u 次%s）", (unsigned)trig,
                     fire ? "" : "，冷却中不发事件");
        } else {
            ESP_LOGI(TAG, "IO4 → 0（人离开，本次高电平 %u ms）", (unsigned)busy);
        }

        if (fire) {
            app_evt_send_simple(EV_PIR_WAKE, 0, 0);
        }
    }
}

esp_err_t app_pir_start(void)
{
    if (s_started) return ESP_OK;

#if !APP_PIR_ENABLE
    ESP_LOGI(TAG, "PIR 已关闭（APP_PIR_ENABLE=0）");
    s_started = true;
    return ESP_OK;
#else
    const gpio_config_t io = {
        .pin_bit_mask = (1ULL << BSP_PIR_OUT),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,   /* 板上已有 100k↓GND */
        .intr_type    = GPIO_INTR_DISABLE,
    };

    const esp_err_t err = gpio_config(&io);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "IO%d 配置失败: %s", (int)BSP_PIR_OUT, esp_err_to_name(err));
        return err;
    }

    if (xTaskCreate(pir_task, "task_pir", PIR_TASK_STACK, NULL, PIR_TASK_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "PIR 任务创建失败（内存不足）");
        return ESP_ERR_NO_MEM;
    }

    s_started = true;
    ESP_LOGI(TAG, "就绪：IO%d，轮询 %d ms，去抖 %d ms，迎宾冷却 %d s",
             (int)BSP_PIR_OUT, APP_PIR_POLL_MS, APP_PIR_DEBOUNCE_MS,
             APP_PIR_COOLDOWN_MS / 1000);
    return ESP_OK;
#endif
}

void app_pir_get_stats(app_pir_stats_t *out)
{
    if (!out) return;

    const uint32_t t = now_ms();

    portENTER_CRITICAL(&s_mux);
    out->enabled      = s_enabled;
    out->level        = s_level;
    out->triggers     = s_triggers;
    out->edges        = s_edges;
    out->busy_ms      = (s_level && s_high_open) ? (t - s_high_start) : 0;
    out->high_total_ms = s_high_total + out->busy_ms;
    out->last_trig_ms = s_last_trig ? (t - s_last_trig) : 0xFFFFFFFFu;
    out->cooldown_ms  = ((int32_t)(s_cooldown_until - t) > 0) ? (s_cooldown_until - t) : 0;
    portEXIT_CRITICAL(&s_mux);
}

void app_pir_enable(bool on)
{
    portENTER_CRITICAL(&s_mux);
    s_enabled = on;
    portEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "迎宾事件 %s（统计照常）", on ? "开启" : "关闭");
}

bool app_pir_is_enabled(void)
{
    bool v;
    portENTER_CRITICAL(&s_mux);
    v = s_enabled;
    portEXIT_CRITICAL(&s_mux);
    return v;
}

void app_pir_clear(void)
{
    portENTER_CRITICAL(&s_mux);
    s_triggers     = 0;
    s_edges        = 0;
    s_high_total   = 0;
    s_last_trig    = 0;
    s_cooldown_until = 0;
    if (s_level) s_high_start = now_ms();   /* 正在高电平就从现在重算 */
    portEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "统计已清零");
}
