#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 本地应答音的 PCM 数据（自动生成，见 tools/say/say_build.py）
 * ============================================================================
 * 素材来源：阿里云 NLS 短文本合成（发音人 = APP_TTS_VOICE 的 aitong，16k），
 * 也就是机器人平时说话的那个声音 —— 只是提前合成好、烘进固件，
 * 免得唤醒时还要等一次网络往返。生成脚本：tools/say/make_aliyun.py
 *
 * 格式固定为 BSP_AUDIO_SAMPLE_RATE(16kHz) / 单声道 / int16 —— 和 bsp_audio
 * 以及 app_tts 吃掉的是同一种东西，所以播放路径只有一行：
 *
 *     bsp_audio_write_mono(app_say_ei_pcm, app_say_ei_pcm_n, 1000);
 *
 * ★放在 .rodata 而不是 SPIFFS：唤醒那一刻要立刻出声，挂载文件系统 + 打开
 *   文件 + 读 13KB 至少几十毫秒，还多一处失败可能。const 数组在 flash 里，
 *   指针直接能喂 I2S，也不占 RAM（不进 DRAM，读的时候走 cache）。
 * ========================================================================== */

/* “诶”（唤醒应答），4422 样本 ≈ 276 ms */
extern const int16_t app_say_ei_pcm[];
extern const unsigned  app_say_ei_pcm_n;

/* 命令应答音（阶段 8 · P8），由 tools/say 生成：
 *   python tools/say/make_aliyun.py --all   # 合成缺失的 wav（--force 可重做）
 *   python tools/say/say_build.py           # 烘成这个文件
 *
 * ★某个 wav 缺失时这里会是 `{0}` 空数组、`_n == 0`，
 *   app_say_available() 返回 false，命令应答自动退回云端 TTS
 *   （能出声，只是慢 1 秒左右）。当前 5 句都已烘焙。 */
extern const int16_t app_say_ok_pcm[];
extern const unsigned  app_say_ok_pcm_n;
extern const int16_t app_say_got_pcm[];
extern const unsigned  app_say_got_pcm_n;
extern const int16_t app_say_nod_pcm[];
extern const unsigned  app_say_nod_pcm_n;
extern const int16_t app_say_move_pcm[];
extern const unsigned  app_say_move_pcm_n;

#ifdef __cplusplus
}
#endif
