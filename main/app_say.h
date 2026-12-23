#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 阶段 8 · P5b：本地应答音（“诶”）
 * ============================================================================
 * 位置：唤醒命中 → 立刻出声 → 同时转头/摇头（app_voice 的动作任务）。
 *
 * 为什么不用 app_tts（云端合成）：
 *   一次往返 300~800ms。用户喊完"你好小智"要等将近 1 秒才听到回应，
 *   那个"诶"就没有应答感了，更谈不上跟转头同步。
 *   本地这段 PCM 从命中到出声只有几毫秒（入队 + 256 样本一次 I2S 写）。
 *
 * 为什么不用文件系统：
 *   "诶"是一段 276ms / 8.6KB 的固定音频，编成 const 数组直接躺在 flash 里，
 *   播放路径 = 指针 → bsp_audio_write_mono()。不挂载、不读文件、不解码。
 *
 * ★和 AEC 的关系（重要）：
 *   本模块走的就是 bsp_audio_write_mono()，所以播放的样本会自动回灌成
 *   AFE 的参考信号 —— 播"诶"的同时麦克风里的回声会被消掉，
 *   既不会自激，也不会把自己当成唤醒词/人声。
 *
 * ★线程模型：
 *   app_say_play() 只入队（几微秒），真正的 I2S 写在 say 任务里做。
 *   绝对不要在 AFE 的 fetch 任务里做阻塞播放 —— 那会把唤醒拖慢。
 * ========================================================================== */

/* 每一句都是一段 const PCM（tools/say 里一个 wav → say_pcm.c 一个数组）。
 * ★没有素材的那几句会被编译成"长度 0"的占位数组：app_say_available() 返回 false，
 *   调用方（app_react）据此退回云端 TTS —— 不会因为"忘了烘音频"就彻底没声。 */
typedef enum {
    APP_SAY_EI = 0,     /* “诶” —— 唤醒应答 */
    APP_SAY_OK,         /* “好的” —— 通用确认（命令命中默认用它） */
    APP_SAY_GOT,        /* “收到” */
    APP_SAY_NOD,        /* “嗯嗯” —— 短促的应和 */
    APP_SAY_MOVE,       /* “我动一下” —— 动作类命令 */
    APP_SAY_NUM,
} app_say_id_t;

typedef struct {
    bool     started;       /* 模块是否起来了 */
    bool     enabled;       /* APP_VOICE_SAY_ENABLE */
    bool     playing;       /* 正在播（含 TX DMA 里还没放出来的那段） */

    uint32_t plays;         /* 请求次数（含被丢弃的） */
    uint32_t played;        /* 真正播完的次数 */
    uint32_t dropped;       /* 正在播 / 队列满 → 被丢弃的次数 */
    uint32_t last_ms;       /* 上一段从开始写到"出完声"的耗时 */

    float    volume_db;     /* 播放时 bsp_audio 的全局音量（本模块不改它） */
} app_say_stats_t;

/* 启动（幂等）：建队列 + 一个低优先级任务。不改音量、不初始化 I2S。 */
esp_err_t app_say_start(void);

/* 异步播放：入队后立刻返回。
 * 返回 false = 没起来 / 已关闭 / 正在播（不排队叠加）/ 队列满。 */
bool app_say_play(app_say_id_t id);

/* 阻塞播完（CLI 调试用）。★不要在 fetch 任务 / 会话任务里调。 */
esp_err_t app_say_play_blocking(app_say_id_t id);

bool app_say_is_playing(void);

/* 等它播完（含 TX DMA 排空的那 ~100ms）：返回 false = 超时仍在播。
 * 用途：会话窗口开录音之前必须等 —— 否则句首会把这声"诶"收进录音。
 * ★不能在 say 任务自己里调（会等到超时）。 */
bool app_say_wait_idle(uint32_t timeout_ms);

/* 运行时开关（掉了/太吵时可以静音，不重启） */
void app_say_set_enable(bool on);
bool app_say_is_enabled(void);

/* 某段音频的时长（ms）：给"动作要和说话同步"的调用方用 */
uint32_t app_say_ms(app_say_id_t id);

/* 这一段到底有没有烘进固件（n > 0）。false = 该句还没生成，调用方应退回 TTS。 */
bool app_say_available(app_say_id_t id);

/* 名字 ↔ 枚举（名字就是 tools/say 里的 wav 名：ei / ok / got / nod / move）。
 * app_anim 的应答话术字段存的就是这个名字，运行时靠它找回音频。 */
const char   *app_say_name(app_say_id_t id);
app_say_id_t  app_say_from_name(const char *name, bool *found);

void app_say_get_stats(app_say_stats_t *out);

#ifdef __cplusplus
}
#endif
