/*
 * 阶段 8 · P5b：本地应答音（“诶”）
 *
 * 全文件只做一件事：把 flash 里的一段 const PCM 用最短的路径送到喇叭。
 *
 * 为什么值得单独开一个模块（而不是在 app_voice 里直接写 I2S）：
 *   ① 唤醒命中的那段代码跑在 AFE fetch 任务里，它一卡，唤醒就变迟钝 ——
 *      所以"入队"和"写 I2S"必须分开，写的那一半要能随便阻塞；
 *   ② 以后还会有"网络连不上""没听清""我在"这些本地短句，
 *      它们都要走同一条路径（app_config.h 里一个开关、tools/say 里一个 wav）。
 *
 * ★与 app_tts 的区别：那边是"边收边播"的流式播放（内容未知、长度未知），
 *   这边是"整段已知"的一次性播放，所以可以做得极简：
 *   没有 HTTP、没有环形缓冲、没有中止标志 —— 只有指针、长度、分块写。
 *
 * ★会与 TTS 抢 I2S：bsp_audio 内部有互斥，两路同时写不会崩，但听起来会叠音。
 *   实际时序上很难撞上（"诶"只出现在唤醒瞬间，那时 TTS 一般没在说话）。
 */

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_check.h"
#include "esp_timer.h"

#include "bsp_audio.h"

#include "app_config.h"
#include "app_say.h"
#include "say_pcm.h"

static const char *TAG = "say";

/* 任务优先级 4：低于采集(6)与动作(5)，高于会话提示音(3)。
 * 它大部分时间阻塞在 I2S 写上，不会挤占别人；但"诶"要第一时间出来，
 * 所以也不能排到 UI 后面去。 */
#define SAY_TASK_STACK   3072
#define SAY_TASK_PRIO    4
#define SAY_Q_LEN        2

/* 一次写 256 样本 = 16ms @16k：与 I2S 的写入粒度一致，块再大只会增加延迟 */
#define SAY_CHUNK        256
#define SAY_WRITE_MS     1000

/* TX DMA 里还压着约 90ms 的样本（6 描述符 × 240 帧）才会真正从喇叭出来。
 * 这段时间必须算进"正在播"，否则上层会在声音还没响完时就判定播完。 */
#define SAY_DRAIN_MS     100

static QueueHandle_t   s_q;
static TaskHandle_t    s_task;
static bool            s_started;
static bool            s_enabled = true;
static volatile bool   s_playing;      /* 单字标志：入队即置位，DMA 排空后清零 */
static app_say_stats_t s_st;

static inline uint32_t say_now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* 音频表：加新短句 → say_pcm.h 里加 extern → tools/say 里加 wav → 这里加一行 */
static const int16_t *say_pcm_of(app_say_id_t id, uint32_t *n)
{
    switch (id) {
    case APP_SAY_EI:  *n = app_say_ei_pcm_n;  return app_say_ei_pcm;
    case APP_SAY_OK:  *n = app_say_ok_pcm_n;  return app_say_ok_pcm;
    case APP_SAY_GOT: *n = app_say_got_pcm_n; return app_say_got_pcm;
    case APP_SAY_NOD: *n = app_say_nod_pcm_n; return app_say_nod_pcm;
    case APP_SAY_MOVE:*n = app_say_move_pcm_n;return app_say_move_pcm;
    default:          *n = 0;                 return NULL;
    }
}

const char *app_say_name(app_say_id_t id)
{
    switch (id) {
    case APP_SAY_EI:   return "ei";
    case APP_SAY_OK:   return "ok";
    case APP_SAY_GOT:  return "got";
    case APP_SAY_NOD:  return "nod";
    case APP_SAY_MOVE: return "move";
    default:           return "?";
    }
}

/* 内部沿用原来的日志口径（say_name_of 是旧名字，保留以免改动日志行） */
static const char *say_name_of(app_say_id_t id)
{
    return app_say_name(id);
}

app_say_id_t app_say_from_name(const char *name, bool *found)
{
    if (found) *found = true;
    if (name == NULL || name[0] == '\0') {
        if (found) *found = false;
        return APP_SAY_EI;
    }

    for (int i = 0; i < (int)APP_SAY_NUM; i++) {
        if (strcmp(name, app_say_name((app_say_id_t)i)) == 0) {
            return (app_say_id_t)i;
        }
    }
    if (found) *found = false;
    return APP_SAY_EI;
}

bool app_say_available(app_say_id_t id)
{
    uint32_t n = 0;
    return say_pcm_of(id, &n) != NULL && n > 0;
}

/* 真正的播放：分块写 + 等 DMA 排空。阻塞，只能在 say 任务或 CLI 里调。 */
static esp_err_t say_play_now(app_say_id_t id)
{
    uint32_t n = 0;
    const int16_t *pcm = say_pcm_of(id, &n);
    if (pcm == NULL || n == 0) {
        /* ★标志必须清回来，否则 wait_idle() 会一直等到超时 */
        s_playing = false;
        s_st.playing = false;
        return ESP_ERR_INVALID_ARG;
    }

    const uint32_t t0 = say_now_ms();

    /* 省电（idle 二级）会把功放 SD 拉低，这里幂等打开 —— 否则"诶"是哑的 */
    (void)bsp_audio_amp_enable(true);

    esp_err_t err = ESP_OK;
    for (uint32_t off = 0; off < n; off += SAY_CHUNK) {
        const uint32_t k = (n - off > SAY_CHUNK) ? SAY_CHUNK : (n - off);
        err = bsp_audio_write_mono(pcm + off, (size_t)k, SAY_WRITE_MS);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "写 I2S 失败：%s（本次中止）", esp_err_to_name(err));
            break;
        }
    }

    vTaskDelay(pdMS_TO_TICKS(SAY_DRAIN_MS));

    s_playing     = false;
    s_st.playing  = false;
    s_st.last_ms  = say_now_ms() - t0;
    s_st.volume_db = bsp_audio_get_volume_db();
    if (err == ESP_OK) s_st.played++;

    ESP_LOGI(TAG, "播出 \"%s\"（%u 样本 / %u ms）%s",
             say_name_of(id), (unsigned)n, (unsigned)s_st.last_ms,
             (err == ESP_OK) ? "" : "，★中途失败");
    return err;
}

static void say_task(void *arg)
{
    (void)arg;

    while (1) {
        app_say_id_t id = APP_SAY_EI;
        if (xQueueReceive(s_q, &id, portMAX_DELAY) != pdTRUE) continue;
        (void)say_play_now(id);
    }
}

esp_err_t app_say_start(void)
{
    if (s_started) return ESP_OK;

    s_q = xQueueCreate(SAY_Q_LEN, sizeof(app_say_id_t));
    ESP_RETURN_ON_FALSE(s_q != NULL, ESP_ERR_NO_MEM, TAG, "创建队列失败");

    if (xTaskCreate(say_task, "task_say", SAY_TASK_STACK, NULL,
                    SAY_TASK_PRIO, &s_task) != pdPASS) {
        vQueueDelete(s_q);
        s_q = NULL;
        ESP_LOGE(TAG, "创建任务失败（内存不足？）");
        return ESP_ERR_NO_MEM;
    }

    s_enabled = (APP_VOICE_SAY_ENABLE != 0);
    s_started = true;

    s_st.started  = true;
    s_st.enabled  = s_enabled;
    s_st.volume_db = bsp_audio_get_volume_db();

    ESP_LOGI(TAG, "本地应答音就绪：\"诶\" %u ms（%u 样本，const 在 flash 里）%s",
             (unsigned)app_say_ms(APP_SAY_EI), (unsigned)app_say_ei_pcm_n,
             s_enabled ? "" : "，★已被 APP_VOICE_SAY_ENABLE 关闭");
    return ESP_OK;
}

bool app_say_play(app_say_id_t id)
{
    if (!s_started || !s_enabled) return false;

    s_st.plays++;

    /* ★正在播就不排队叠加："诶"只有一声，叠起来只会糊成一团；
     *   而且这本来就是"一次唤醒一声"的语义。 */
    if (s_playing) {
        s_st.dropped++;
        return false;
    }

    if (xQueueSend(s_q, &id, 0) != pdTRUE) {
        s_st.dropped++;
        ESP_LOGW(TAG, "队列满 → 这次不播（前面还有一段没放完）");
        return false;
    }

    /* 入队即置位：从入队到任务真正开始写 I2S 之间还有几毫秒，
     * 这段时间里再来的请求必须被挡住，否则会排上第二声。 */
    s_playing    = true;
    s_st.playing = true;
    return true;
}

esp_err_t app_say_play_blocking(app_say_id_t id)
{
    if (!s_started) return ESP_ERR_INVALID_STATE;
    if (s_playing)  return ESP_ERR_INVALID_STATE;   /* 别和队列里的那段叠音 */

    s_playing    = true;
    s_st.playing = true;
    return say_play_now(id);
}

bool app_say_is_playing(void)
{
    return s_playing;
}

bool app_say_wait_idle(uint32_t timeout_ms)
{
    const uint32_t t0 = say_now_ms();

    while (s_playing) {
        if ((say_now_ms() - t0) >= timeout_ms) return false;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return true;
}

void app_say_set_enable(bool on)
{
    s_enabled = on;
    s_st.enabled = on;
    ESP_LOGI(TAG, "本地应答音：%s", on ? "开" : "关");
}

bool app_say_is_enabled(void)
{
    return s_enabled;
}

uint32_t app_say_ms(app_say_id_t id)
{
    uint32_t n = 0;
    (void)say_pcm_of(id, &n);
    return n * 1000u / (uint32_t)BSP_AUDIO_SAMPLE_RATE;
}

void app_say_get_stats(app_say_stats_t *out)
{
    if (out == NULL) return;
    *out = s_st;
    out->playing  = s_playing;
    out->started  = s_started;
    out->enabled  = s_enabled;
    if (s_started) out->volume_db = bsp_audio_get_volume_db();
}
