#pragma once

/*
 * 音频：两个独立 I2S 端口，无 codec，裸 i2s_std（对应技术方案 §2.5）
 *
 *   I2S0 (TX) → MAX98357A 功放：16kHz · 16bit · Philips · 无 MCLK
 *   I2S1 (RX) ← ZTS6672       ：16kHz · 32bit slot · STEREO · 无 MCLK
 *
 * ⚠️ 与方案 §2.5 表格的一处【刻意偏离】，务必先读：
 *   方案写的是 I2S0 用 MONO，但 IDF 的 Philips 默认配置里
 *       .slot_mask = (mono) ? I2S_STD_SLOT_LEFT : I2S_STD_SLOT_BOTH
 *   即 MONO 只往【左 slot】填数据；而本板 MAX98357A 的 SD 脚由 GPIO7 直驱，
 *   高电平 3.3V 落在 SD 的最高档（MAX98357A：>1.4V=左声道，0.77~1.4V=右声道，
 *   0.16~0.77V=(L+R)/2，<0.16V=shutdown）。这一档只取一个声道的数据，
 *   一旦档位判断错（或换板后分压变了）就会变成静音。
 *   因此这里改用 STEREO，由软件把单声道样本复制到 L/R 两个 slot（16kHz 下开销可忽略），
 *   这样 SD 落在哪一档都能出声 —— 代价只是多占一倍 I2S 带宽。
 *
 *   下一版硬件建议：SD 脚加 0Ω 跳线改接分压（使 SD 落在 0.16~0.77V），
 *   让芯片走 (L+R)/2 模式，那时才能安全用回 MONO。
 *
 * 另一处方案已明确的软件影响：无 codec ⇒ 没有硬件音量，必须做【软件增益】（带饱和截断）。
 * 以及 AEC 参考信号要手动喂：播放的 PCM 需要复制一份给 ESP-SR AFE。
 *   —— 已在阶段 6i 实现，见本文件末尾的"播放参考（AEC 用）"一组接口。
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_AUDIO_SAMPLE_RATE   16000
#define BSP_AUDIO_VOLUME_MIN_DB (-40.0f)
#define BSP_AUDIO_VOLUME_MAX_DB (12.0f)

/*
 * 麦克风数据对齐（ZTS6672，2026-11-16 起本板换用；原方案是 INMP441）：
 *
 *   ZTS6672 = 钰太 I2S/TDM 数字 MEMS 麦，【pin-to-pin 兼容 ICS-43434】，
 *   24bit 输出、数据在 32bit slot 里左对齐、灵敏度 -26dBFS（与 INMP441 相同）。
 *   ⇒ 接口层面与旧麦等价，所以 I2S1 的 32bit slot / STEREO / 右移 16 全部沿用，
 *     换麦不需要改驱动，只需要实测确认电平（见下）。
 *
 * 右移量 16 = "24bit → 16bit 的等量映射"：取 24bit 数据的高 16 位，不放大、不削顶。
 * 保留运行时接口 bsp_audio_set_mic_shift()：
 *   用 bsp_audio_mic_selftest() 打印 raw 峰值后再决定要移到多少。
 *   （移位越小 = 放大越多：14 相当于 +12dB，安静环境下更"响"但大音量会削顶）
 *
 * ⚠️ 换麦后务必跑一次自检（`mic st` 或 APP_AUDIO_SELFTEST=1）确认：
 *   安静时 RMS 几十以内、正常说话 RMS 1000~6000、削顶率≈0；
 *   若整体偏低/偏高，就调本宏（每 ±1 ≈ ∓6dB）。ZTS6672 自带 SmartTrim 校准，
 *   不同批次灵敏度差 ±1dB 以内，正常情况下这个 16 不用动。
 */
#define BSP_AUDIO_MIC_SHIFT_DEFAULT 16

/* ---------------- 输出（I2S0 → 功放） ---------------- */

esp_err_t bsp_audio_out_init(void);
esp_err_t bsp_audio_out_deinit(void);

/* 功放 SD 使能（高=工作）。内部带静音/去爆音延时：先静音再改配置，最后才开 */
esp_err_t bsp_audio_amp_enable(bool enable);
bool      bsp_audio_amp_is_enabled(void);

/* ---------------- 联调诊断（"没声音"时先看这三个） ----------------
 *
 * 读回的是【真实引脚电平】而不是软件记录的状态 —— 两者不一致通常意味着
 * GPIO 被别的外设复用、或板子上 SD 被外部电阻拉死在低电平（=功放常关）。
 *   ready = 0 → I2S0 没初始化成功（看开机日志的 I2S0 TX 就绪 / 失败）
 *   sd    = 0 → 功放处于 shutdown，喇叭一定没声（先查 IO7 与 10k↓GND）
 */
bool bsp_audio_out_is_ready(void);
int  bsp_audio_amp_gpio_level(void);   /* 0 / 1 */

/* 写单声道 PCM（16bit）：内部自动复制到 L/R 两个 slot，带超时阻塞 */
esp_err_t bsp_audio_write_mono(const int16_t *pcm, size_t samples, uint32_t timeout_ms);

/* 软件音量（dB）。0dB = 原始电平；实现为 Q15 定点增益 + 饱和截断 */
esp_err_t bsp_audio_set_volume_db(float db);
float     bsp_audio_get_volume_db(void);

/*
 * 播放一段单频正弦（联调"功放→喇叭"通路用，不依赖 TTS/网络）。
 *
 *   freq_hz : 20 ~ 8000（16kHz 采样，超过 Nyquist 会混叠，直接拒绝）
 *   ms      : 1 ~ 10000
 *   amp     : 峰值幅度 0~1（0.3 左右比较舒服；最终音量仍由 set_volume_db 决定）
 *
 * 阻塞调用：内部按 256 样本分块写 I2S，带 5ms 淡入淡出（防爆音）。
 * 要求 bsp_audio_out_init() 已成功；未初始化返回 ESP_ERR_INVALID_STATE。
 */
esp_err_t bsp_audio_tone(float freq_hz, uint32_t ms, float amp);

/* ---------------- 输入（I2S1 ← 双麦） ---------------- */

esp_err_t bsp_audio_in_init(void);
esp_err_t bsp_audio_in_deinit(void);

/* 读一帧双声道（每声道 16bit）。frames 为"帧数"，l/r 各写 frames 个样本。
 * got 返回实际读到的帧数（可能小于 frames，属正常）。 */
esp_err_t bsp_audio_read_stereo(int16_t *l, int16_t *r, size_t frames,
                                size_t *got, uint32_t timeout_ms);

/* 标定用：把 24bit→16bit 的右移量设为 shift（越小越响，也越容易削顶） */
void bsp_audio_set_mic_shift(uint8_t shift);

/* 【排障专用】原始 32bit slot 转储：不做任何移位，直接把 I2S1 收到的裸数据打出来。
 * 用途 —— 麦克风"全静音"时区分到底是哪一种毛病：
 *   ① 全是 0x00000000  → SD 线上没有任何数据：麦没供电 / 没时钟 / 接线错 / LR 悬空
 *   ② 全是 0xFFFFFFFF  → 线被拉高或悬空（麦没驱动 SD）
 *   ③ 变过的位集中在 0xFFxxxxxx（高 24 位）→ 正常的左对齐 24bit，配置没问题
 *   ④ 变过的位只在 0x00FFFFFF（低 24 位）→ 数据是右对齐的，右移量要从 16 改成 8
 * 同时打印 >>8 / >>12 / >>14 / >>16 四种移位下的峰值，一眼看出该用哪个 shift。
 * ★只能在 I2S1 空闲时调用（app_mic / app_voice 都别在跑）。 */
void bsp_audio_mic_raw_dump(int frames);
uint8_t bsp_audio_get_mic_shift(void);

/* 自检：录制 seconds 秒并打印左右声道 raw 峰值/RMS/削顶比例，用于确定上面的 shift */
void bsp_audio_mic_selftest(int seconds);

/* ---------------- 播放参考（AEC 用，阶段 6i） ----------------
 *
 * 无 codec ⇒ 没有硬件回采，但 AEC 必须知道"喇叭此刻在放什么"，所以只能把
 * 送进 I2S 的样本复制一份存起来，让 AFE 按时间对齐地取走。
 *
 * ★对齐这件事是本模块最容易出错的地方，务必读：
 *   I2S0(TX) 与 I2S1(RX) 是两个独立外设。写进 TX 的样本要先过一段 DMA 队列
 *   （IDF 默认 6 描述符 × 240 帧 ≈ 90ms）才真正从喇叭放出来 ——
 *   也就是说"最新写进去的那个样本"其实【超前】于此刻空气中的声音。
 *   bsp_audio_ref_read() 默认返回最新写进去的样本（ref_delay = 0），
 *   于是参考信号【超前】实际回声 0~90ms。这个偏差方向是安全的：
 *   AEC 的自适应滤波器只能补"正延迟"，参考超前它就自己学一个延时来对齐；
 *   反过来（参考滞后于回声）它无能为力 —— 所以宁可超前，不要滞后。
 *   若实测抑制量不够，用 bsp_audio_set_ref_delay_ms() 微调（`voice echo` 会告诉你）。
 *
 * ★没在放音时参考必须是【0】：否则 AFE 会拿一段陈旧的参考去抵消并不存在的回声，
 *   反而把近端人声削掉。bsp_audio_ref_read() 内部已经处理（见 is_playing）。
 */
esp_err_t bsp_audio_ref_enable(bool enable);
bool      bsp_audio_ref_is_enabled(void);

/* 最近 REF_PLAYING_HOLD_MS 内写过 I2S ⇒ 认为"正在放音"（参考此时才有效） */
bool      bsp_audio_is_playing(void);

/* 取"此刻应在空气中"的那 frames 个单声道样本。
 * 返回 ESP_ERR_INVALID_STATE = 参考没启用（调用方应补 0，别当致命错误）。
 * 历史不足（刚开机）或被覆盖时会补 0，不会返回错位的数据。 */
esp_err_t bsp_audio_ref_read(int16_t *dst, size_t frames);

/* 参考相对采集的延迟（ms）。0 = 用最新写入的样本（默认，偏超前，安全）。
 * ★调大 = 让参考变"旧"：超过 DMA 队列深度（约 90ms）之后参考就滞后于回声了，
 *   AEC 会失效 —— 所以只在实测抑制量不足时才小步调，并每次复测。 */
void  bsp_audio_set_ref_delay_ms(float ms);
float bsp_audio_get_ref_delay_ms(void);

#ifdef __cplusplus
}
#endif
