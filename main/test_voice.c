/*
 * test_voice.c —— 只跑语音前端（AFE + WakeNet）的最小可运行体（诊断用）
 *
 * 为什么需要它：
 *   正式固件里 [HP] 显示 "AFE create 前 完整 OK"，随后 create_from_config()
 *   内部第一次 malloc 就踩到坏堆（tlsf block_trim_free 断言）。堆在 4 微秒前
 *   还是干净的 → 破坏来自 esp-sr/esp-dl 内部，或来自"内部 RAM 太紧"。
 *
 *   这个测试体把除语音以外的一切都拿掉（屏幕/gfx/表情/触摸/舵机/灯环/PIR/
 *   麦克风电平/WiFi/CLI 全不启动），于是：
 *     · 内部 RAM 从 164KB 抬到 340KB 左右 → 若这次能创建成功，
 *       说明元凶是【内部 RAM 不够】，修法是给语音腾内存，不是改 esp-sr；
 *     · 若照样在 create 里崩 → 与我们的其它模块无关，是 esp-sr/esp-dl 与
 *       IDF 6.0.3 / 该唤醒词模型的组合本身有问题，方向改为换模型或换配置。
 *
 * 配置刻意与 app_voice.c 保持一致（同一个 APP_VOICE_* 宏），所以结论可迁移。
 */

#include "test_voice.h"

#include <string.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "esp_chip_info.h"

/* esp-sr */
#include "model_path.h"
#include "esp_afe_config.h"
#include "esp_afe_sr_iface.h"
#include "esp_afe_sr_models.h"
#include "esp_wn_iface.h"

#include "bsp_audio.h"
#include "app_config.h"
#include "heap_diag.h"

static const char *TAG = "voicetest";

static int16_t s_mic[2048];      /* 单片声道原始样本（chunk 上限 2048） */
static int16_t s_mic2[2048];

void test_voice_only(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);

    ESP_LOGW(TAG, "=================================================");
    ESP_LOGW(TAG, "★语音单体检诊断模式（APP_TEST_VOICE_ONLY=1）");
    ESP_LOGW(TAG, "  只做 I2S1 输入 + AFE(WakeNet) 创建，其它全不启动");
    ESP_LOGW(TAG, "  内部 RAM 充裕（约 340KB）→ 用于区分「内存不够」和「esp-sr 本身」");
    ESP_LOGW(TAG, "=================================================");
    ESP_LOGI(TAG, "芯片: %s rev%d.%d, 复位原因=%d", CONFIG_IDF_TARGET,
             chip.revision / 100, chip.revision % 100, (int)esp_reset_reason());
    HP_DIAG(TAG, "启动");

    /* ---- 1. I2S1 输入（AFE 的唯一外部依赖） ---- */
    esp_err_t e = bsp_audio_in_init();
    ESP_LOGI(TAG, "bsp_audio_in_init → %s", esp_err_to_name(e));
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "麦克风打不开，后面没法测；先解决 I2S1");
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }
    HP_DIAG(TAG, "I2S1");

    /* ---- 2. model 分区 ---- */
    srmodel_list_t *models = esp_srmodel_init("model");
    if (models == NULL) {
        ESP_LOGE(TAG, "打不开 model 分区（分区表 / srmodels.bin 没烧）");
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }
    const char *wn = esp_srmodel_filter(models, ESP_WN_PREFIX, NULL);
    ESP_LOGI(TAG, "唤醒词模型：%s", wn ? wn : "无（下面必然失败）");
    HP_DIAG(TAG, "model 分区");

    /* ---- 3. AFE 配置（与 app_voice.c 完全同参） ---- */
    afe_config_t *cfg = afe_config_init(APP_VOICE_INPUT_FORMAT, models, AFE_TYPE_SR,
                                        APP_VOICE_AFE_LOW_COST ? AFE_MODE_LOW_COST
                                                               : AFE_MODE_HIGH_PERF);
    if (cfg == NULL) {
        ESP_LOGE(TAG, "afe_config_init 失败");
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }
    cfg->afe_perferred_core     = 1;
    cfg->afe_perferred_priority = 5;
    cfg->wakenet_mode           = APP_VOICE_WN_AGGRESSIVE ? DET_MODE_95 : DET_MODE_90;
    cfg->se_init                = (APP_VOICE_SE_ENABLE != 0);
#if APP_VOICE_AEC_ENABLE && (APP_VOICE_AEC_FILTER_LEN > 0)
    cfg->aec_filter_length      = APP_VOICE_AEC_FILTER_LEN;
#endif

    ESP_LOGI(TAG, "格式=\"%s\" 麦克风 %d 路 + 参考 %d 路，判决模式 %s，AEC=%d SE=%d",
             APP_VOICE_INPUT_FORMAT, cfg->pcm_config.mic_num, cfg->pcm_config.ref_num,
             (cfg->wakenet_mode == DET_MODE_95) ? "DET_MODE_95" : "DET_MODE_90",
             (int)cfg->aec_init, (int)cfg->se_init);
    HP_DIAG(TAG, "config_init 后");

    const esp_afe_sr_iface_t *afe = esp_afe_handle_from_config(cfg);
    if (afe == NULL) {
        ESP_LOGE(TAG, "esp_afe_handle_from_config 失败");
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }
    HP_DIAG(TAG, "handle 后");

    /* ★崩点就在这一行（正式固件里对应 app_voice.c:1641） */
    ESP_LOGW(TAG, "开始 create_from_config()（正式固件的崩溃点）…");
    esp_afe_sr_data_t *afe_data = afe->create_from_config(cfg);
    if (afe_data == NULL) {
        ESP_LOGE(TAG, "create_from_config 返回 NULL（内存不够？模型不匹配？）");
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }
    HP_DIAG(TAG, "create 后");

    int chunk = afe->get_feed_chunksize(afe_data);
    int nch   = afe->get_feed_channel_num(afe_data);
    int mic_n = cfg->pcm_config.mic_num;
    ESP_LOGW(TAG, "★AFE 创建成功！feed %d 样本/帧 × %d 通道，开始喂数据…", chunk, nch);

    if (chunk > (int)(sizeof(s_mic) / sizeof(s_mic[0]))) {
        chunk = sizeof(s_mic) / sizeof(s_mic[0]);
    }

    int16_t *fb = heap_caps_malloc((size_t)chunk * nch * sizeof(int16_t),
                                   MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (fb == NULL) {
        ESP_LOGE(TAG, "feed 缓冲分配失败");
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }

    uint32_t frames = 0, hits = 0;
    TickType_t t_log = xTaskGetTickCount();

    while (true) {
        size_t got = 0;
        esp_err_t r = bsp_audio_read_stereo(s_mic, s_mic2, (size_t)chunk, &got, 500);
        if (r != ESP_OK || got == 0) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        /* 单麦时把有信号的那一路复制到所有麦克风通道（与 app_voice.c 同策略） */
        const int16_t *src = s_mic;
        if (APP_VOICE_MIC_NUM <= 1) {
            int32_t pl = 0, pr = 0;
            for (size_t i = 0; i < got; i++) {
                int32_t a = s_mic[i], b = s_mic2[i];
                pl += (a < 0 ? -a : a);
                pr += (b < 0 ? -b : b);
            }
            if (pr > pl) {
                src = s_mic2;
                memcpy(s_mic, s_mic2, got * sizeof(int16_t));
            }
        }

        int16_t *p = fb;
        for (int c = 0; c < mic_n && c < nch; c++) {
            memcpy(p, src, got * sizeof(int16_t));
            p += got;
        }
        /* 参考通道：本测试体不播声音，全 0（AEC 有参考更贴近正式路径） */
        for (int c = mic_n; c < nch; c++) {
            memset(p, 0, got * sizeof(int16_t));
            p += got;
        }

        afe->feed(afe_data, fb);
        frames++;

        afe_fetch_result_t *res = afe->fetch(afe_data);
        if (res && res->wakeup_state == WAKENET_DETECTED) {
            hits++;
            ESP_LOGW(TAG, "★唤醒命中 \"%s\"（第 %u 次）", APP_VOICE_WAKE_WORD, (unsigned)hits);
        }

        if ((xTaskGetTickCount() - t_log) >= pdMS_TO_TICKS(2000)) {
            t_log = xTaskGetTickCount();
            ESP_LOGI(TAG, "喂了 %u 帧 · 命中 %u 次 · 内部堆 %u B · 堆完整性 %s",
                     (unsigned)frames, (unsigned)hits,
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                     heap_caps_check_integrity_all(false) ? "OK" : "★损坏");
        }
    }
}
