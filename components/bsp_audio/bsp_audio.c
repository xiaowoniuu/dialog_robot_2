#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "driver/gpio.h"
#include "driver/i2s_std.h"

#include "bsp_pins.h"
#include "bsp_audio.h"

static const char *TAG = "bsp_audio";

/* 每次写入/读取的帧数：256 帧 @16kHz = 16ms，兼顾实时性与调用开销 */
#define OUT_CHUNK_FRAMES 256
#define IN_CHUNK_FRAMES  256

static i2s_chan_handle_t s_tx = NULL;      /* I2S0 → 功放 */
static i2s_chan_handle_t s_rx = NULL;      /* I2S1 ← 双麦 */

static int16_t  s_out_buf[OUT_CHUNK_FRAMES * 2];   /* 交错 L/R */
static int32_t  s_in_raw[IN_CHUNK_FRAMES * 2];

static int32_t s_gain_q15;                 /* Q15 软件音量，32768 = 0dB */
static float   s_volume_db;
static bool    s_amp_on;
static uint8_t s_mic_shift = BSP_AUDIO_MIC_SHIFT_DEFAULT;

/* ---- 播放参考（AEC 用）：环形缓冲，见 bsp_audio.h 的说明 ---- */
#define REF_RING_MS          1000    /* 环形缓冲长度（ms）；1 秒足够，读取周期只有 16ms */
#define REF_PLAYING_HOLD_MS  200     /* 最后一次写入之后这么久内都算"正在放音" */

static int16_t *s_ref_ring;                  /* 环形缓冲（PSRAM 优先） */
static size_t   s_ref_cap;                   /* 容量（样本数） */
static volatile uint32_t s_ref_w;            /* 累计写入的样本数（单调递增，取模即下标） */
static volatile uint32_t s_ref_tick;         /* 最后一次写入的时刻（ms） */
static bool     s_ref_on;                    /* 回灌开关（默认关：只在使用方要求时才记录） */
static float    s_ref_delay_ms;              /* 参考相对采集的延迟（见头文件） */

static inline uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* ==================== 功放 SD（GPIO7） ==================== */

static void amp_gpio_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << BSP_AUDIO_AMP_EN),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,   /* 板上已有 10k↓GND */
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    gpio_set_level(BSP_AUDIO_AMP_EN, 0);         /* 先静音 */
    s_amp_on = false;
}

esp_err_t bsp_audio_amp_enable(bool enable)
{
    /* 不能只看软件状态：GPIO 可能被别处（gpio_config / 外部强拉）改回静音，
       那样 `spk on` 会因为 "已经是 true" 而什么都不做。这里以真实电平为准。 */
    const int want = enable ? 1 : 0;
    if (enable == s_amp_on && gpio_get_level(BSP_AUDIO_AMP_EN) == want) return ESP_OK;

    if (enable) {
        /* 先开功放再给数据，避免前几个样本被放大成爆音 */
        gpio_set_level(BSP_AUDIO_AMP_EN, 1);
        vTaskDelay(pdMS_TO_TICKS(20));           /* MAX98357A 启动 ~10ms，留一倍余量 */
    } else {
        gpio_set_level(BSP_AUDIO_AMP_EN, 0);     /* 立即 shutdown，顺便省电 */
    }
    s_amp_on = enable;
    ESP_LOGI(TAG, "功放 %s", enable ? "开启" : "关闭（静音）");
    return ESP_OK;
}

bool bsp_audio_amp_is_enabled(void)
{
    return s_amp_on;
}

bool bsp_audio_out_is_ready(void)
{
    return s_tx != NULL;
}

int bsp_audio_amp_gpio_level(void)
{
    /* 读回真实电平：能区分"软件以为开了"和"引脚真的高了" */
    return gpio_get_level(BSP_AUDIO_AMP_EN) ? 1 : 0;
}

/* ==================== 输出：I2S0 → MAX98357A ==================== */

esp_err_t bsp_audio_out_init(void)
{
    if (s_tx) return ESP_OK;

    amp_gpio_init();

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.auto_clear = true;                  /* 数据断流时清 DMA，防止旧数据反复播出成"嗡嗡"声 */
    esp_err_t ret = i2s_new_channel(&chan_cfg, &s_tx, NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "i2s_new_channel(TX) 失败: %s", esp_err_to_name(ret));
        return ret;
    }

    /* STEREO 而非 MONO —— 原因见 bsp_audio.h 顶部：IDF 的 MONO 只填左 slot，
       而本板 MAX98357A 的 SD 被 GPIO7 拉到 3.3V，芯片只取其中一路声道；
       L/R 都填同一份数据，SD 落在哪一档都不会静音。 */
    i2s_std_config_t std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(BSP_AUDIO_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                        I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,             /* MAX98357A 不需要 MCLK */
            .bclk = BSP_I2S0_BCLK,
            .ws   = BSP_I2S0_WS,
            .dout = BSP_I2S0_DOUT,
            .din  = I2S_GPIO_UNUSED,
            .invert_flags = { .mclk_inv = false, .bclk_inv = false, .ws_inv = false },
        },
    };
    ret = i2s_channel_init_std_mode(s_tx, &std_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "init_std_mode(TX) 失败: %s", esp_err_to_name(ret));
        return ret;
    }
    ret = i2s_channel_enable(s_tx);
    if (ret != ESP_OK) return ret;

    s_volume_db = 0.0f;
    s_gain_q15  = 32768;

    /* 播放参考环形缓冲（AEC 用）。★这一路按【可选增强】处理：分配失败只告警，
       绝不挡住 I2S 出声 —— 没有它，语音前端就只能配 "MM"（不做回声消除）。 */
    if (s_ref_ring == NULL) {
        const size_t want = (size_t)BSP_AUDIO_SAMPLE_RATE * REF_RING_MS / 1000u;
        s_ref_ring = heap_caps_malloc(want * sizeof(int16_t), MALLOC_CAP_SPIRAM);
        if (s_ref_ring == NULL) {
            s_ref_ring = heap_caps_malloc(want * sizeof(int16_t), MALLOC_CAP_INTERNAL);
        }
        if (s_ref_ring) {
            memset(s_ref_ring, 0, want * sizeof(int16_t));
            s_ref_cap  = want;
            s_ref_w    = 0;
            s_ref_tick = 0;
        } else {
            ESP_LOGW(TAG, "播放参考缓冲分配失败（%u KB）→ AEC 不可用，"
                          "APP_VOICE_INPUT_FORMAT 只能保持 \"MM\"",
                     (unsigned)(want * 2 / 1024));
        }
    }

    ESP_LOGI(TAG, "I2S0 TX 就绪：%dHz 16bit STEREO  BCLK=IO%d WS=IO%d DOUT=IO%d",
             BSP_AUDIO_SAMPLE_RATE, (int)BSP_I2S0_BCLK, (int)BSP_I2S0_WS, (int)BSP_I2S0_DOUT);

    /* 上电即开功放：便于联调时立刻听到声音；省电由上层决定是否关 */
    return bsp_audio_amp_enable(true);
}

esp_err_t bsp_audio_out_deinit(void)
{
    if (!s_tx) return ESP_OK;
    bsp_audio_amp_enable(false);
    i2s_channel_disable(s_tx);
    i2s_del_channel(s_tx);
    s_tx = NULL;
    return ESP_OK;
}

esp_err_t bsp_audio_set_volume_db(float db)
{
    if (db < BSP_AUDIO_VOLUME_MIN_DB) db = BSP_AUDIO_VOLUME_MIN_DB;
    if (db > BSP_AUDIO_VOLUME_MAX_DB) db = BSP_AUDIO_VOLUME_MAX_DB;

    s_volume_db = db;
    float gain  = powf(10.0f, db / 20.0f);       /* 电压增益 */
    s_gain_q15  = (int32_t)(gain * 32768.0f + 0.5f);
    if (s_gain_q15 < 0) s_gain_q15 = 0;
    return ESP_OK;
}

float bsp_audio_get_volume_db(void)
{
    return s_volume_db;
}

esp_err_t bsp_audio_write_mono(const int16_t *pcm, size_t samples, uint32_t timeout_ms)
{
    if (!s_tx || !pcm || samples == 0) return ESP_ERR_INVALID_ARG;

    size_t done = 0;
    while (done < samples) {
        size_t n = samples - done;
        if (n > OUT_CHUNK_FRAMES) n = OUT_CHUNK_FRAMES;

        /* ★参考回灌与输出【用同一份加了音量的样本】：
           功放实际放的是软件增益之后的信号，AEC 要抵消的也是它，
           所以参考必须取增益后的值，不能用原始 pcm。 */
        const bool ref_on = (s_ref_on && s_ref_ring);
        size_t ref_w = 0;
        if (ref_on) ref_w = (size_t)(s_ref_w % (uint32_t)s_ref_cap);

        for (size_t i = 0; i < n; i++) {
            /* 软件音量 + 饱和截断（无 codec ⇒ 没有硬件音量可用） */
            int32_t v = ((int32_t)pcm[done + i] * s_gain_q15) >> 15;
            if (v > 32767) v = 32767;
            else if (v < -32768) v = -32768;

            int16_t s = (int16_t)v;
            s_out_buf[2 * i]     = s;   /* L */
            s_out_buf[2 * i + 1] = s;   /* R：复制一份，兼容功放只取右声道 */

            if (ref_on) {
                s_ref_ring[ref_w] = s;
                if (++ref_w >= s_ref_cap) ref_w = 0;
            }
        }
        if (ref_on) {
            s_ref_w   += (uint32_t)n;
            s_ref_tick = now_ms();      /* 供 bsp_audio_is_playing() 判断"在放音" */
        }

        size_t written = 0;
        esp_err_t ret = i2s_channel_write(s_tx, s_out_buf, n * 2 * sizeof(int16_t),
                                          &written, timeout_ms);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "i2s_channel_write 失败: %s（已写 %u/%u 帧）",
                     esp_err_to_name(ret),
                     (unsigned)(done + written / (2 * sizeof(int16_t))),
                     (unsigned)samples);
            return ret;
        }
        /* ★written 是【字节数】，一帧 = L+R = 2 × int16_t = 4 字节。
           以前这里写成 written / 2（把"2 个声道"当成了"2 字节"），
           于是每写 256 帧就当成写了 512 帧 —— 循环提前结束，
           约一半 PCM 被丢掉：听到的是"时长减半 / 声音发飘"，
           而不是干净的静音。 */
        done += written / (2 * sizeof(int16_t));

        if (written == 0) break;  /* 超时且没写进去，避免死循环 */
    }
    return ESP_OK;
}

esp_err_t bsp_audio_tone(float freq_hz, uint32_t ms, float amp)
{
    if (!s_tx) return ESP_ERR_INVALID_STATE;
    /* 16kHz 采样：>=8kHz 会混叠，直接拒绝而不是放出一段怪声 */
    if (!(freq_hz >= 20.0f && freq_hz < (float)BSP_AUDIO_SAMPLE_RATE / 2.0f)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (ms == 0 || ms > 10000) return ESP_ERR_INVALID_ARG;
    if (!(amp > 0.0f)) amp = 0.3f;
    if (amp > 1.0f)    amp = 1.0f;

    enum { CHUNK = 256 };
    int16_t buf[CHUNK];

    const size_t total = (size_t)((uint64_t)BSP_AUDIO_SAMPLE_RATE * ms / 1000);
    const float  w     = 2.0f * (float)M_PI * freq_hz / (float)BSP_AUDIO_SAMPLE_RATE;
    size_t fade        = (size_t)(BSP_AUDIO_SAMPLE_RATE / 200);   /* 5ms */

    float phase = 0.0f;
    size_t done = 0;

    while (done < total) {
        size_t n = total - done;
        if (n > CHUNK) n = CHUNK;

        for (size_t i = 0; i < n; i++) {
            /* 淡入淡出：两端各 5ms，避免"啪"的爆音 */
            float env = 1.0f;
            if (done + i < fade) {
                env = (float)(done + i) / (float)fade;
            } else if (total - (done + i) < fade) {
                env = (float)(total - (done + i)) / (float)fade;
            }

            buf[i] = (int16_t)(sinf(phase) * amp * env * 32767.0f);

            phase += w;
            if (phase >= 2.0f * (float)M_PI) phase -= 2.0f * (float)M_PI;
        }

        esp_err_t err = bsp_audio_write_mono(buf, n, 200);
        if (err != ESP_OK) return err;

        done += n;
    }
    return ESP_OK;
}

/* ==================== 播放参考（AEC 用） ==================== */

esp_err_t bsp_audio_ref_enable(bool enable)
{
    if (enable && !s_ref_ring) return ESP_ERR_INVALID_STATE;
    if (enable == s_ref_on) return ESP_OK;

    s_ref_on = enable;
    if (enable) {
        s_ref_w    = 0;              /* 重新计数：别让上一轮的残响混进新一轮参考 */
        s_ref_tick = 0;
    }
    ESP_LOGI(TAG, "播放参考回灌 %s（供 AEC）", enable ? "开启" : "关闭");
    return ESP_OK;
}

bool bsp_audio_ref_is_enabled(void)
{
    return s_ref_on && s_ref_ring != NULL;
}

bool bsp_audio_is_playing(void)
{
    if (!s_ref_on || s_ref_tick == 0) return false;
    return (now_ms() - s_ref_tick) < REF_PLAYING_HOLD_MS;
}

void bsp_audio_set_ref_delay_ms(float ms)
{
    if (ms < 0.0f)   ms = 0.0f;
    if (ms > 300.0f) ms = 300.0f;
    s_ref_delay_ms = ms;
    ESP_LOGI(TAG, "参考延迟 = %.1f ms（0 = 用最新写入的样本）", (double)ms);
}

float bsp_audio_get_ref_delay_ms(void)
{
    return s_ref_delay_ms;
}

esp_err_t bsp_audio_ref_read(int16_t *dst, size_t frames)
{
    if (!dst || frames == 0) return ESP_ERR_INVALID_ARG;
    if (!bsp_audio_ref_is_enabled()) return ESP_ERR_INVALID_STATE;

    /* ★没在放音 → 参考必须是 0。
       否则 AFE 会拿一段陈旧的参考去抵消并不存在的回声，把近端人声也削掉。 */
    if (!bsp_audio_is_playing()) {
        memset(dst, 0, frames * sizeof(int16_t));
        return ESP_OK;
    }

    const uint32_t w     = s_ref_w;                     /* 快照：写入总数 */
    const uint32_t delay = (uint32_t)(s_ref_delay_ms * (BSP_AUDIO_SAMPLE_RATE / 1000.0f)
                                      + 0.5f);
    const uint32_t end   = (w > delay) ? (w - delay) : 0;   /* 要返回的最后一个样本（不含） */

    if ((uint32_t)frames > end) {                       /* 刚开机，历史不足 */
        memset(dst, 0, frames * sizeof(int16_t));
        return ESP_OK;
    }
    const uint32_t oldest = end - (uint32_t)frames;
    if (w - oldest > (uint32_t)s_ref_cap) {             /* 读太晚，被覆盖了 */
        memset(dst, 0, frames * sizeof(int16_t));
        return ESP_OK;                                  /* 宁可不喂，也不错位喂 */
    }

    const size_t idx   = (size_t)(oldest % (uint32_t)s_ref_cap);
    size_t       first = s_ref_cap - idx;
    if (first > frames) first = frames;

    memcpy(dst, &s_ref_ring[idx], first * sizeof(int16_t));
    if (first < frames) {
        memcpy(&dst[first], s_ref_ring, (frames - first) * sizeof(int16_t));
    }
    return ESP_OK;
}

/* ==================== 输入：I2S1 ← ZTS6672 ==================== */

esp_err_t bsp_audio_in_init(void)
{
    if (s_rx) return ESP_OK;

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
    esp_err_t ret = i2s_new_channel(&chan_cfg, NULL, &s_rx);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "i2s_new_channel(RX) 失败: %s", esp_err_to_name(ret));
        return ret;
    }

    /* ZTS6672（pin-to-pin 兼容 ICS-43434）：24bit 数据左对齐在 32bit slot 中，
       故 slot/数据位宽都取 32。与原来的 INMP441 方案完全一致，换麦不改配置。 */
    i2s_std_config_t std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(BSP_AUDIO_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT,
                                                        I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = BSP_I2S1_BCLK,
            .ws   = BSP_I2S1_WS,
            .dout = I2S_GPIO_UNUSED,
            .din  = BSP_I2S1_DIN,
            .invert_flags = { .mclk_inv = false, .bclk_inv = false, .ws_inv = false },
        },
    };
    ret = i2s_channel_init_std_mode(s_rx, &std_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "init_std_mode(RX) 失败: %s", esp_err_to_name(ret));
        return ret;
    }
    ret = i2s_channel_enable(s_rx);
    if (ret != ESP_OK) return ret;

    ESP_LOGI(TAG, "I2S1 RX 就绪：%dHz 32bit STEREO  BCLK=IO%d WS=IO%d DIN=IO%d（左麦=L 右麦=R）",
             BSP_AUDIO_SAMPLE_RATE, (int)BSP_I2S1_BCLK, (int)BSP_I2S1_WS, (int)BSP_I2S1_DIN);
    return ESP_OK;
}

esp_err_t bsp_audio_in_deinit(void)
{
    if (!s_rx) return ESP_OK;
    i2s_channel_disable(s_rx);
    i2s_del_channel(s_rx);
    s_rx = NULL;
    return ESP_OK;
}

void bsp_audio_set_mic_shift(uint8_t shift)
{
    if (shift > 24) shift = 24;
    s_mic_shift = shift;
    ESP_LOGI(TAG, "麦克风右移量 = %u（越小越响，也越容易削顶）", shift);
}

uint8_t bsp_audio_get_mic_shift(void)
{
    return s_mic_shift;
}

static inline int16_t mic_to_pcm(int32_t raw)
{
    int32_t v = raw >> s_mic_shift;              /* 算术右移，对负数为向下取整 */
    if (v > 32767) v = 32767;
    else if (v < -32768) v = -32768;
    return (int16_t)v;
}

esp_err_t bsp_audio_read_stereo(int16_t *l, int16_t *r, size_t frames,
                                size_t *got, uint32_t timeout_ms)
{
    if (!s_rx || !l || !r || frames == 0) return ESP_ERR_INVALID_ARG;
    if (got) *got = 0;

    size_t done = 0;
    while (done < frames) {
        size_t n = frames - done;
        if (n > IN_CHUNK_FRAMES) n = IN_CHUNK_FRAMES;

        size_t rd = 0;
        esp_err_t ret = i2s_channel_read(s_rx, s_in_raw, n * 2 * sizeof(int32_t),
                                         &rd, timeout_ms);
        if (ret != ESP_OK) {
            if (got) *got = done;
            return ret;
        }
        size_t got_frames = rd / (2 * sizeof(int32_t));

        for (size_t i = 0; i < got_frames; i++) {
            l[done + i] = mic_to_pcm(s_in_raw[2 * i]);       /* 左麦 */
            r[done + i] = mic_to_pcm(s_in_raw[2 * i + 1]);   /* 右麦 */
        }
        done += got_frames;

        if (got_frames < n) break;   /* 超时读到多少算多少 */
    }
    if (got) *got = done;
    return ESP_OK;
}

/* ==================== 排障：原始 32bit slot 转储 ==================== */

/* 采样引脚电平，数翻转次数：用来确认 I2S1 到底有没有在输出时钟。
 * 读的是 GPIO 输入通路（引脚配成 I2S 复用功能后仍然可以读回电平），
 * 所以"BCLK 翻转次数 ≈ 0"可以直接判定【外设没在跑 / 引脚没被 I2S 接管】。 */
static void probe_i2s1_pins(void)
{
    const int n = 200000;
    int pb = gpio_get_level(BSP_I2S1_BCLK);
    int pw = gpio_get_level(BSP_I2S1_WS);
    int pd = gpio_get_level(BSP_I2S1_DIN);
    int bclk_chg = 0, ws_chg = 0, din_chg = 0;

    for (int i = 0; i < n; i++) {
        int b = gpio_get_level(BSP_I2S1_BCLK);
        int w = gpio_get_level(BSP_I2S1_WS);
        int d = gpio_get_level(BSP_I2S1_DIN);
        if (b != pb) { bclk_chg++; pb = b; }
        if (w != pw) { ws_chg++;   pw = w; }
        if (d != pd) { din_chg++;  pd = d; }
    }

    ESP_LOGW(TAG, "引脚活动检测（%d 次采样）：BCLK(IO%d) 翻转 %d 次，WS(IO%d) 翻转 %d 次，"
                  "DIN(IO%d) 翻转 %d 次",
             n, (int)BSP_I2S1_BCLK, bclk_chg, (int)BSP_I2S1_WS, ws_chg,
             (int)BSP_I2S1_DIN, din_chg);

    if (bclk_chg == 0 && ws_chg == 0) {
        ESP_LOGE(TAG, "★BCLK/WS 完全没有翻转 → I2S1 外设没在跑（或引脚没被 I2S 接管），"
                      "这【不是】麦克风的问题");
    } else if (din_chg == 0) {
        ESP_LOGE(TAG, "★BCLK/WS 在跑，但 DIN 一直是 %d 不变 → 麦克风没有驱动数据线",
                 gpio_get_level(BSP_I2S1_DIN));

        /* 悬空 vs 被拉低：临时打开内部上/下拉各测一次。
           麦正常驱动时 SD 是【推挽输出】，上下拉都拉不动它；
           走线断了（高阻）时上拉能读到 1、下拉能读到 0 —— 这是"线没接上"的铁证。 */
        gpio_set_pull_mode(BSP_I2S1_DIN, GPIO_PULLUP_ONLY);
        vTaskDelay(pdMS_TO_TICKS(2));
        const int with_pu = gpio_get_level(BSP_I2S1_DIN);

        gpio_set_pull_mode(BSP_I2S1_DIN, GPIO_PULLDOWN_ONLY);
        vTaskDelay(pdMS_TO_TICKS(2));
        const int with_pd = gpio_get_level(BSP_I2S1_DIN);

        gpio_set_pull_mode(BSP_I2S1_DIN, GPIO_FLOATING);   /* 恢复：I2S 默认无上下拉 */

        ESP_LOGW(TAG, "DIN 内部上拉时读到 %d，内部下拉时读到 %d", with_pu, with_pd);
        if (with_pu != with_pd) {
            ESP_LOGE(TAG, "★DIN 是【高阻悬空】→ 这根线在 IO48 到麦克风 SD 之间没接通"
                          "（焊点/断线/麦没装到焊盘上），换什么麦克风都不会有数据");
        } else {
            ESP_LOGE(TAG, "★DIN 被外部【牢牢固定在 %d】→ 要么麦在驱动恒 %d（麦没工作），"
                          "要么这条线对地/对电源短路", with_pu, with_pu);
        }
    } else {
        ESP_LOGI(TAG, "★三条线都有活动 → 时钟与数据线都正常，回去看对齐/增益");
    }
}

void bsp_audio_mic_raw_dump(int frames)
{
    if (!s_rx) {
        ESP_LOGE(TAG, "麦克风未初始化，先调 bsp_audio_in_init()");
        return;
    }
    if (frames <= 0) frames = 200;

    probe_i2s1_pins();

    static int32_t buf[IN_CHUNK_FRAMES * 2];

    uint32_t n = 0, zeros = 0, ones = 0;
    uint32_t any_bits[2]  = {0, 0};             /* 这些位至少为 1 过一次 */
    uint32_t all_bits[2]  = {0xFFFFFFFFu, 0xFFFFFFFFu}; /* 这些位一直是 1 */
    int32_t  peak[4][2]   = {{0}};              /* [shift 索引][声道] */
    static const uint8_t shifts[4] = {8, 12, 14, 16};
    int printed = 0;

    ESP_LOGW(TAG, "=== 原始数据转储（%d 帧，请对着麦说话/拍手）===", frames);

    while (n < (uint32_t)frames) {
        size_t rd = 0;
        if (i2s_channel_read(s_rx, buf, sizeof(buf), &rd, 500) != ESP_OK) break;

        size_t got = rd / sizeof(int32_t);
        for (size_t i = 0; i + 1 < got; i += 2) {
            uint32_t vl = (uint32_t)buf[i], vr = (uint32_t)buf[i + 1];

            if (vl == 0 && vr == 0) zeros++;
            if (vl == 0xFFFFFFFFu && vr == 0xFFFFFFFFu) ones++;

            any_bits[0] |= vl;  all_bits[0] &= vl;
            any_bits[1] |= vr;  all_bits[1] &= vr;

            for (int s = 0; s < 4; s++) {
                for (int c = 0; c < 2; c++) {
                    int32_t v = ((c == 0) ? buf[i] : buf[i + 1]) >> shifts[s];
                    if (v < 0) v = -v;
                    if (v > peak[s][c]) peak[s][c] = v;
                }
            }

            if (printed < 8) {
                ESP_LOGI(TAG, "raw[%d] L=0x%08x R=0x%08x", printed,
                         (unsigned)vl, (unsigned)vr);
                printed++;
            }
            n++;
        }
    }

    if (n == 0) {
        ESP_LOGE(TAG, "一帧都没读到 —— I2S1 根本没进数据");
        return;
    }

    ESP_LOGI(TAG, "共 %u 帧：L/R 同时全 0 = %u 帧，同时全 F = %u 帧", (unsigned)n, zeros, ones);
    for (int c = 0; c < 2; c++) {
        uint32_t changed = any_bits[c] & ~all_bits[c];
        ESP_LOGI(TAG, "  %s: 常 1 位=0x%08x  变过的位=0x%08x", c ? "R" : "L",
                 (unsigned)all_bits[c], (unsigned)changed);
    }
    for (int s = 0; s < 4; s++) {
        ESP_LOGI(TAG, "  右移 %2u → 峰值 L=%d R=%d", shifts[s],
                 (int)peak[s][0], (int)peak[s][1]);
    }

    /* 直接给结论，省得现场再猜 */
    if (zeros == n) {
        ESP_LOGE(TAG, "★判读：SD 线【一点数据都没有】。查供电、SCK/WS 是否真的在跑、LR 脚是否悬空");
    } else if (ones == n) {
        ESP_LOGE(TAG, "★判读：SD 线被【拉高/悬空】，麦克风没有驱动它");
    } else if ((any_bits[0] & ~all_bits[0] & 0x00FFFFFFu) != 0 &&
               (any_bits[0] & ~all_bits[0] & 0xFF000000u) == 0) {
        ESP_LOGW(TAG, "★判读：数据是【右对齐】的低 24 位 → 右移量应改成 8，而不是 16");
    } else {
        ESP_LOGI(TAG, "★判读：数据在高 24 位、有变化 → 对齐方式正常，问题在别处（增益/门限）");
    }
}

/* ==================== 自检：标定 mic shift ==================== */

void bsp_audio_mic_selftest(int seconds)
{
    if (!s_rx) {
        ESP_LOGE(TAG, "麦克风未初始化，先调 bsp_audio_in_init()");
        return;
    }

    /* ★先打原始数据：全静音时这一步能立刻分清"没数据 / 线被拉死 / 对齐错"。
       正常有声音时它会顺带证明通道/对齐是对的，不影响后面的统计。 */
    bsp_audio_mic_raw_dump(200);

    ESP_LOGI(TAG, "麦克风自检开始：录制 %d 秒（请正常说话/拍手）", seconds);

    int32_t peak_raw[2] = {0, 0};
    int32_t min_raw[2]  = {0, 0};
    double  sum_sq[2]   = {0, 0};
    uint32_t total = 0, clipped[2] = {0, 0};

    static int16_t l[512], r[512];
    const uint32_t frames_target =
        (uint32_t)BSP_AUDIO_SAMPLE_RATE * (uint32_t)seconds;

    while (total < frames_target) {
        size_t got = 0;
        if (bsp_audio_read_stereo(l, r, 512, &got, 200) != ESP_OK) break;

        for (size_t i = 0; i < got; i++) {
            int32_t vl = l[i], vr = r[i];
            if (vl > peak_raw[0]) peak_raw[0] = vl;
            if (vl < min_raw[0])  min_raw[0]  = vl;
            if (vr > peak_raw[1]) peak_raw[1] = vr;
            if (vr < min_raw[1])  min_raw[1]  = vr;

            sum_sq[0] += (double)vl * vl;
            sum_sq[1] += (double)vr * vr;

            if (vl >= 32767 || vl <= -32768) clipped[0]++;
            if (vr >= 32767 || vr <= -32768) clipped[1]++;
        }
        total += got;
    }

    if (total == 0) {
        ESP_LOGE(TAG, "一帧都没读到 —— 检查 ZTS6672 的 SCK/WS/SD 与 L/R 跳线");
        return;
    }

    for (int ch = 0; ch < 2; ch++) {
        double rms = sqrt(sum_sq[ch] / (double)total);
        ESP_LOGI(TAG, "%s声道: 峰值=%d/%d  RMS=%.0f  削顶=%u/%u (%.2f%%)",
                 ch == 0 ? "左(左耳麦)" : "右(右耳麦)",
                 (int)peak_raw[ch], (int)min_raw[ch], rms,
                 (unsigned)clipped[ch], (unsigned)total,
                 100.0 * clipped[ch] / (double)total);
    }

    ESP_LOGI(TAG, "判读方法：");
    ESP_LOGI(TAG, "  · 若安静时 RMS 只有几十 → 移位量偏大（太安静），把 shift 调小 1~2 试试");
    ESP_LOGI(TAG, "  · 若说话时削顶比例 > 1% → 移位量偏小（放大过头），把 shift 调大");
    ESP_LOGI(TAG, "  · 目标：正常说话 RMS 约 1000~6000，削顶率接近 0");
    ESP_LOGI(TAG, "  改完用 bsp_audio_set_mic_shift() 生效，定稿后写回 BSP_AUDIO_MIC_SHIFT_DEFAULT");
}
