#include "app_events.h"
#include "app_idle.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

static const char *TAG = "evt";

#define EVT_QUEUE_LEN   16      /* 够装下几帧内产生的触摸事件 */

static QueueHandle_t s_q = NULL;

esp_err_t app_evt_init(void)
{
    if (s_q) return ESP_OK;

    s_q = xQueueCreate(EVT_QUEUE_LEN, sizeof(app_evt_t));
    if (!s_q) {
        ESP_LOGE(TAG, "事件队列创建失败");
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "事件队列就绪（长度 %d）", EVT_QUEUE_LEN);
    return ESP_OK;
}

bool app_evt_send(const app_evt_t *e, uint32_t timeout_ms)
{
    if (!s_q || !e) return false;

    if (xQueueSend(s_q, e, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        ESP_LOGW(TAG, "事件队列满，丢弃 type=%d", (int)e->type);
        return false;
    }

    /* ★空闲省电的唯一喂狗点：触摸、语音唤醒/命令、校准请求都从这里过。
       ★v2 已经没有任何"后台自动上报"的事件（电量事件随电池一起去掉），
         所以这里无条件喂狗即可。 */
    app_idle_note_activity();
    return true;
}

bool app_evt_send_simple(app_evt_type_t type, uint32_t arg, uint32_t timeout_ms)
{
    app_evt_t e = {0};
    e.type = type;
    e.arg  = arg;
    return app_evt_send(&e, timeout_ms);
}

bool app_evt_receive(app_evt_t *e, uint32_t timeout_ms)
{
    if (!s_q || !e) return false;
    return xQueueReceive(s_q, e, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}
