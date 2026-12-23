#include "app_input.h"
#include "app_events.h"
#include "ft5426.h"
#include "touch_cal.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "input";

#define INPUT_STACK      3072
#define INPUT_PRIO       5        /* 比 UI 高：触摸要准时采样，否则丢手势 */
#define INPUT_PERIOD_MS  20       /* 50Hz */
#define HOLD_MS          3000     /* 稳定按住多久算"长按" */
#define HOLD_JITTER_PX   30       /* 抖动容差：超过就重新计时（按着滑动不算长按） */
#define MOVE_PUBLISH_PX  3        /* 位移超过这么多像素才发 MOVE（别刷爆队列） */

static uint16_t s_w = 0, s_h = 0;   /* 屏幕逻辑分辨率，用于坐标映射 */

static void input_task(void *arg)
{
    (void)arg;

    bool     last_down = false;
    bool     hold_sent = false;
    uint32_t held_ms = 0, steady_ms = 0;
    int16_t  psx = 0, psy = 0;               /* 按下点（屏幕坐标）：抖动判定基准 */
    int16_t  last_px = 0, last_py = 0;       /* 上次发布 MOVE 的位置 */
    uint16_t last_rx = 0, last_ry = 0;       /* 最后一个有效原始坐标 */
    int16_t  last_sx = 0, last_sy = 0;       /* 最后一个有效屏幕坐标 */
    TickType_t last = xTaskGetTickCount();

    while (1) {
        TickType_t now = xTaskGetTickCount();
        uint32_t dt = (uint32_t)((now - last) * portTICK_PERIOD_MS);
        last = now;
        if (dt > 200) dt = 200;

        ft5426_touch_t t = {0};
        bool ok   = (ft5426_scan(&t) == ESP_OK);
        bool down = ok && (t.count > 0);
        uint16_t rx = down ? t.points[0].x : 0;
        uint16_t ry = down ? t.points[0].y : 0;

        /* 过滤 0xFFF(4095) 之类"无有效数据"的读数：否则会误触发动作/误进校准 */
        if (down && (rx >= 4000 || ry >= 4000)) down = false;

        int16_t sx = last_sx, sy = last_sy;
        if (down) {
            touch_cal_map(rx, ry, &sx, &sy, s_w, s_h);
            last_rx = rx; last_ry = ry;
            last_sx = sx; last_sy = sy;
        }

        if (down) {
            if (!last_down) {
                /* ---------- 按下 ---------- */
                held_ms = 0; steady_ms = 0; hold_sent = false;
                psx = sx; psy = sy;
                last_px = sx; last_py = sy;

                app_evt_t e = {0};
                e.type = EV_TOUCH_DOWN;
                e.x = sx; e.y = sy; e.rx = rx; e.ry = ry;
                app_evt_send(&e, 0);
            } else {
                /* ---------- 拖动 ---------- */
                int dx = (sx > last_px) ? (sx - last_px) : (last_px - sx);
                int dy = (sy > last_py) ? (sy - last_py) : (last_py - sy);
                if (dx >= MOVE_PUBLISH_PX || dy >= MOVE_PUBLISH_PX) {
                    last_px = sx; last_py = sy;

                    app_evt_t e = {0};
                    e.type = EV_TOUCH_MOVE;
                    e.x = sx; e.y = sy; e.rx = rx; e.ry = ry;
                    app_evt_send(&e, 0);
                }
            }

            held_ms += dt;

            /* ---------- 稳定长按判定 ---------- */
            int jx = (sx > psx) ? (sx - psx) : (psx - sx);
            int jy = (sy > psy) ? (sy - psy) : (psy - sy);
            if (jx > HOLD_JITTER_PX || jy > HOLD_JITTER_PX) {
                steady_ms = 0; psx = sx; psy = sy;   /* 手指在移动 → 重新计时 */
            } else if (!hold_sent) {
                steady_ms += dt;
                if (steady_ms >= HOLD_MS) {
                    hold_sent = true;
                    app_evt_t e = {0};
                    e.type = EV_TOUCH_HOLD;
                    e.x = sx; e.y = sy; e.rx = rx; e.ry = ry;
                    app_evt_send(&e, 0);
                    ESP_LOGI(TAG, "长按 3 秒（x=%d y=%d）", (int)sx, (int)sy);
                }
            }
        } else if (last_down) {
            /* ---------- 抬起 ---------- */
            app_evt_t e = {0};
            e.type = EV_TOUCH_UP;
            e.x = last_sx; e.y = last_sy;
            e.rx = last_rx; e.ry = last_ry;
            e.arg = held_ms;
            app_evt_send(&e, 0);

            ESP_LOGD(TAG, "抬起：按住 %ums", (unsigned)held_ms);
            held_ms = 0; steady_ms = 0; hold_sent = false;
        }

        last_down = down;
        vTaskDelay(pdMS_TO_TICKS(INPUT_PERIOD_MS));
    }
}

esp_err_t app_input_start(uint16_t disp_w, uint16_t disp_h)
{
    s_w = disp_w;
    s_h = disp_h;

    if (xTaskCreate(input_task, "task_input", INPUT_STACK, NULL, INPUT_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "输入任务创建失败");
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "输入任务启动（%dHz 轮询）", 1000 / INPUT_PERIOD_MS);
    return ESP_OK;
}
