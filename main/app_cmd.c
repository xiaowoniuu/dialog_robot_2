#include <math.h>
#include <stddef.h>

#include "esp_log.h"

#include "bsp_audio.h"
#include "app_config.h"
#include "app_cmd.h"

/* APP_VOICE_TONE_ENABLE=1 时唯一的 ESP_LOGD 在 #else 分支里被编掉，
   TAG 就没引用了。加 unused 属性：宏怎么翻都不报警。 */
static const char *TAG __attribute__((unused)) = "cmd";

/* 单写者约定：只有会话任务调这里。
   ★用文件作用域的静态缓冲而不是局部数组：调用链（会话任务栈）本来就不宽裕，
     256 样本 = 512 字节没必要压在栈上。 */
static int16_t s_buf[256];

void app_cmd_tone(float freq_hz, int ms)
{
    enum { CHUNK = sizeof(s_buf) / sizeof(s_buf[0]), FADE_MS = 8 };

    const float amp   = powf(10.0f, APP_VOICE_TONE_VOL_DB / 20.0f);
    const int   total = BSP_AUDIO_SAMPLE_RATE * ms / 1000;
    const int   fade  = BSP_AUDIO_SAMPLE_RATE * FADE_MS / 1000;
    if (total <= 0 || fade <= 0 || freq_hz <= 0.0f) return;

    /* 首尾各做 8ms 淡入淡出：直接切方波会在喇叭上"啪"一声 */
    for (int done = 0; done < total; done += CHUNK) {
        const int n = (total - done < CHUNK) ? (total - done) : CHUNK;
        for (int i = 0; i < n; i++) {
            const int idx = done + i;
            float env = 1.0f;
            if (idx < fade)              env = (float)idx / (float)fade;
            else if (idx > total - fade) env = (float)(total - idx) / (float)fade;
            if (env < 0.0f) env = 0.0f;

            s_buf[i] = (int16_t)(sinf(2.0f * (float)M_PI * freq_hz * (float)idx
                                      / (float)BSP_AUDIO_SAMPLE_RATE)
                                 * env * amp * 32767.0f);
        }
        (void)bsp_audio_write_mono(s_buf, (size_t)n, 2000);
    }
}

void app_cmd_cue(app_cmd_cue_t cue)
{
#if APP_VOICE_TONE_ENABLE
    /* 幂等：上层为省电关过功放时，这里负责重新打开 */
    (void)bsp_audio_amp_enable(true);

    switch (cue) {
    case APP_CMD_CUE_LISTEN_START:
        app_cmd_tone(880.0f, 120);
        app_cmd_tone(1320.0f, 160);
        break;
    case APP_CMD_CUE_LISTEN_END:
        app_cmd_tone(1320.0f, 110);
        app_cmd_tone(880.0f, 150);
        break;
    case APP_CMD_CUE_EMPTY:
        app_cmd_tone(440.0f, 260);
        break;
    case APP_CMD_CUE_OK:
        app_cmd_tone(1760.0f, 70);
        app_cmd_tone(2200.0f, 80);
        break;
    case APP_CMD_CUE_ERR:
        app_cmd_tone(440.0f, 140);
        app_cmd_tone(330.0f, 200);
        break;
    default:
        break;
    }
#else
    (void)cue;
    ESP_LOGD(TAG, "提示音已关闭（APP_VOICE_TONE_ENABLE=0）");
#endif
}
