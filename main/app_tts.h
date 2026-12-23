#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 阶段 8 · P5a：云端语音合成（阿里云 NLS · 短文本合成）
 * ============================================================================
 * 位置：DeepSeek 出回复之后、喇叭播放之前。
 *
 *   回复文字 → POST nls-gateway-cn-shanghai.aliyuncs.com/stream/v1/tts
 *              appkey + token（与 ASR 共用）+ text
 *           → 16kHz / 单声道 / int16 裸 PCM
 *           → bsp_audio_write_mono() 分块播放（AEC 参考自动回灌）
 *
 * ★为什么用 pcm 不用 mp3：bsp_audio 吃的就是 16bit PCM，直接播，
 *   不需要引解码器；代价是流量大一些（60 字约 1MB，家用 WiFi 无压力）。
 * ★边收边播：不把整段音频攒在内存里（60 字 16k 单声道约 2MB，PSRAM 也不该这么用）。
 * ★Token 复用 app_nls_token_get()，不重复换票。
 * ========================================================================== */

/* 待合成文本上限（★字节数，不是字符数：一个汉字 3 字节）。
 * ★原来 320 ≈ 106 汉字，而系统提示词让模型"回答不超过 100 汉字"（= 300 字节），
 *   顶格回答会被切掉最后几个字。512 ≈ 170 汉字，留足余量；
 *   阿里云短文本接口本身收 300 字符，离上限还很远。 */
#define APP_TTS_TEXT_MAX 512

typedef struct {
    bool     started;               /* 模块是否起来了 */
    bool     busy;                  /* 正在合成/播放（此时新的播报会被拒绝） */

    uint32_t reqs;                  /* 播报次数（含失败） */
    uint32_t ok;                    /* 成功次数 */
    uint32_t err;                   /* 失败次数 */
    int      last_http;             /* 上次 HTTP 状态码 */
    uint32_t last_ms;               /* 上次总耗时（合成 + 播放，ms） */
    uint32_t last_bytes;            /* 上次收到的 PCM 字节数（≈ 字节/32 = 毫秒） */

    char     last_text[APP_TTS_TEXT_MAX];  /* 上次念的内容 */
} app_tts_stats_t;

/* 启动（幂等）。只建任务，不联网；没配 AK/SK 也不报错（播报时会提示）。 */
esp_err_t app_tts_start(void);

/* 取状态快照（任意任务可调） */
void app_tts_get_stats(app_tts_stats_t *out);

/* ---------------- 播报状态回调（阶段 8 · P8） ----------------
 *
 * ★为什么需要它：表情如果跟着"收到回复"就变，会比声音早 1.5~2.5 秒
 *   （DeepSeek 往返 + TTS 合成 + 1 秒预缓冲），看起来就是"脸变了但没声"。
 *   有了 PLAY 这一跳，表情/手势才能和第一个字一起发生。
 *
 *   状态迁移：IDLE → SYNTH（已入队，正在合成/预缓冲）→ PLAY（第一帧进了 I2S）
 *            → IDLE（放完 / 失败）
 *
 * ⚠️ 回调在 tts 任务 / 播放任务里执行，必须几微秒内返回（只做标志位和队列投递）。
 */
typedef enum {
    APP_TTS_STATE_IDLE = 0,   /* 空闲：没有在合成也没有在放 */
    APP_TTS_STATE_SYNTH,      /* 正在合成 / 预缓冲：还没有声音 */
    APP_TTS_STATE_PLAY,       /* 第一帧已经写进 I2S：真的在出声 */
} app_tts_state_t;

typedef void (*app_tts_state_cb_t)(app_tts_state_t st);
void app_tts_set_state_cb(app_tts_state_cb_t cb);
app_tts_state_t app_tts_get_state(void);

/* 是否正在【出声】（不含合成阶段）。手势引擎靠它决定什么时候收工 */
bool app_tts_is_playing(void);

/* 语速 / 语调按"用户情绪"微调（-500~500，0 = 用 app_config.h 的默认值）。
 * ★必须在 app_tts_speak() 之前设置：请求体在 tts 任务里拼，改晚了这一句不生效。
 * ★播报结束（状态回 IDLE）会自动复位成默认值，不会污染下一句。 */
void app_tts_set_prosody(int speech_rate, int pitch_rate);

/* 异步播报：把文本拷进内部缓冲后立刻返回，由内部任务合成并播放。
 * ★返回 false = 正在播 / 文本为空 / 模块没起来（播报不排队：攒着过期的话没意义）。 */
bool app_tts_speak(const char *text);

/* 有没有可用的配置（起来了 且 阿里云三件套齐） */
bool app_tts_available(void);

/* 音频格式开关（默认取 APP_TTS_FORMAT_MP3）：
 *   true  = mp3，32kbps ≈ 4KB/s，弱网也能喂满（设备端用 minimp3 解码）
 *   false = pcm，16k/16bit = 32KB/s，不用解码但很吃带宽 —— 卡不卡一听就知道
 * ★运行时切换，下一次播报生效；`tts fmt pcm` / `tts fmt mp3` 就是调它。 */
void app_tts_set_mp3(bool on);
bool app_tts_use_mp3(void);

/* 合成采样率（默认 APP_TTS_SAMPLE_RATE = 16000）：8000 = 码率减半。
 *   mp3 32kbps ≈ 4.4KB/s → 16kbps ≈ 2.2KB/s，"需要"这一项直接砍掉一半。
 * ★这是【单路】唯一能救吞吐的旋钮：实测单流只有 2.6~4.7 KB/s，
 *   4.4 的需求永远踩线；降到 2.2 就不会再喂不空。
 * ★8k 的 mp3 解出来是 8kHz，设备端把每个样本复制两遍升到 16k 再播，
 *   播放链路一行都不用改。服务端若不支持 8k 会照旧给 16k（无副作用）。
 * ★运行时切换，下一次播报生效；`tts rate 8000` 就是调它。 */
void app_tts_set_rate(int hz);
int  app_tts_get_rate(void);

/* 预缓冲（默认 1000 ms，可调 250~4000）：开播前先攒够这么多音频再开口。
 * ★这是"用完就没了"的存量：攒得越多，开头那段网络抖动越吃得下，
 *   代价是"说完话到听见第一个字"的延迟等量增加 —— 4 秒预缓冲 = 等 4 秒才开口。
 * ★它只保开头，不保中途：中途一旦被抽干，后面的段不会重新攒。
 * ★上限 4 秒 = 128000 字节，占每段缓冲（256KB）的一半；再大就变成
 *   "整段下载完才开口"，不如直接听整段。
 * ★运行时切换，下一次播报生效；`tts prebuf 2000` 就是调它。 */
void app_tts_set_prebuf_ms(int ms);
int  app_tts_get_prebuf_ms(void);

#ifdef __cplusplus
}
#endif
