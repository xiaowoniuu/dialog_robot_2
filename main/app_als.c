#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "st7789.h"
#include "bsp_als.h"

#include "app_config.h"
#include "app_als.h"
#include "app_idle.h"

static const char *TAG = "als";

/*
 * 分段映射（方案 §2.7 原文）：3 个边界 → 4 档
 *   边界 : 10 / 100 / 1000 lx
 *   档位 : 8%  / 30% / 60% / 100%
 */
static const uint16_t s_lv_lux[3] = { 10, 100, 1000 };
static const uint8_t  s_lv_pct[4] = { 8, 30, 60, 100 };
#define LV_COUNT 4

static volatile float s_lux;
static volatile bool  s_auto;
static volatile bool  s_resync;      /* 省电退出后强制重设一次背光 */

/* 按边界判档 */
static int lux_to_level(uint16_t lux)
{
    int lv = 0;
    while (lv < LV_COUNT - 1 && lux >= s_lv_lux[lv]) lv++;
    return lv;
}

/* 带 ±20% 迟滞的判档：向上要跨过"当前档上边界 ×1.2"，向下要低于"下边界 ×0.8" */
static int lux_to_level_hyst(uint16_t lux, int cur)
{
    int lv = lux_to_level(lux);
    if (lv == cur) return cur;

    if (lv > cur) {
        /* 向上：必须先越过 cur 档的上边界再多 20% */
        uint32_t up = (uint32_t)s_lv_lux[cur] * 12u / 10u;
        if (lux < up) return cur;
    } else {
        /* 向下：必须比"上一档的下边界再低 20%" */
        uint32_t dn = (uint32_t)s_lv_lux[cur - 1] * 8u / 10u;
        if (lux > dn) return cur;
    }
    return lv;
}

static void als_task(void *arg)
{
    (void)arg;

    int cur = -1;              /* 当前已生效的档位，-1 = 还没定 */
    int cand = -1;             /* 候选档位 */
    int cand_cnt = 0;

    while (1) {
        /* ★省电期间不采样、也不写背光：背光已被 app_idle 置 0，
           这里若照常调 st7789_backlight_set() 会立刻把屏幕点亮。 */
        if (app_idle_is_asleep()) {
            vTaskDelay(pdMS_TO_TICKS(APP_ALS_PERIOD_MS));
            continue;
        }

        /* 从省电回来：cur 记录的档位已不代表现场，强制下一轮重新定档 */
        if (s_resync) {
            s_resync = false;
            cur      = -1;
        }

        float lux = 0;
        if (bsp_als_read_lux(&lux) == ESP_OK) {
            s_lux = lux;

            /* 手动模式下只更新读数（`als read` / 上位机曲线要用），不碰背光 */
            if (!s_auto) {
                vTaskDelay(pdMS_TO_TICKS(APP_ALS_PERIOD_MS));
                continue;
            }

            uint16_t l = (lux <= 0.0f) ? 0u : (uint16_t)(lux + 0.5f);

            if (cur < 0) {
                /* 第一次采样直接生效，别让屏幕先暗 3 秒 */
                cur = lux_to_level(l);
                cand = -1;
                cand_cnt = 0;
                st7789_backlight_set(s_lv_pct[cur]);
                ESP_LOGI(TAG, "背光 → %u%%（%.0f lx，初始）", s_lv_pct[cur], lux);
            } else {
                int lv = lux_to_level_hyst(l, cur);
                if (lv == cur) {
                    cand = -1;
                    cand_cnt = 0;
                } else if (lv == cand) {
                    if (++cand_cnt >= APP_ALS_SWITCH_SAMPLES) {
                        cur = lv;
                        cand = -1;
                        cand_cnt = 0;
                        st7789_backlight_set(s_lv_pct[cur]);
                        ESP_LOGI(TAG, "背光 → %u%%（%.0f lx）", s_lv_pct[cur], lux);
                    }
                } else {
                    cand = lv;
                    cand_cnt = 1;
                }
            }
        } else {
            ESP_LOGW(TAG, "BH1750 读取失败，保持当前背光");
        }

        vTaskDelay(pdMS_TO_TICKS(APP_ALS_PERIOD_MS));
    }
}

esp_err_t app_als_start(void)
{
    s_auto = false;
    s_lux  = 0;

#if !APP_ALS_ENABLE
    ESP_LOGI(TAG, "自动背光已关闭（APP_ALS_ENABLE=0），沿用固定亮度");
    return ESP_OK;
#else
    /* 缺件容错（方案 §2.7）：探测失败 → 固定亮度，绝不卡死 */
    if (bsp_als_init() != ESP_OK) {
        st7789_backlight_set(APP_ALS_FALLBACK_PCT);
        ESP_LOGW(TAG, "光感缺件 → 降级为固定背光 %d%%", APP_ALS_FALLBACK_PCT);
        return ESP_OK;                     /* 不是致命错误 */
    }

    if (xTaskCreate(als_task, "task_als", 3072, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE(TAG, "自动背光任务创建失败");
        return ESP_ERR_NO_MEM;
    }

    s_auto = true;
    ESP_LOGI(TAG, "自动背光已启动（周期 %dms，迟滞 ±20%% + 连续 %d 次同档）",
             APP_ALS_PERIOD_MS, APP_ALS_SWITCH_SAMPLES);
    return ESP_OK;
#endif
}

float app_als_last_lux(void) { return s_lux; }
bool  app_als_is_auto(void)  { return s_auto; }

void app_als_set_auto(bool on)
{
    s_auto = on;
    /* 重新接管时让下一轮按现场重新定档（中间背光可能被手动调过） */
    if (on) s_resync = true;
}

bool app_als_is_present(void)
{
    return bsp_als_present();
}

void app_als_resync(void)
{
    s_resync = true;
}
