#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 语音前端（esp-sr）：AFE + WakeNet 唤醒词 + 唤醒后的"会话窗口"
 *
 * 已做：
 *   ① 唤醒 —— 喊唤醒词 → 机器人转头 + 眨眼；
 *   ② 会话窗口（阶段 6h）—— 唤醒后播应答音 → 录用户的一整句（VAD 判句尾）→
 *      播结束音 → 把整句 PCM 交给云端识别（app_nls）。
 * ★离线命令词（MultiNet）与所有命令动作已删除：唤醒后不再听短命令，
 *   也不再点/转/挥手，只会"整句上云"。提示音由 app_cmd 提供。
 *
 * ★与 app_mic 的关系（重要）：
 *   两者都要读 I2S1。同时读会把 I2S DMA 的帧撕开，谁都拿不到完整数据，
 *   所以本模块启动时会 app_mic_pause()，把 I2S1 的所有权接过来；
 *   app_voice_stop() 再还回去。这就是"单一采集者"原则。
 */

/* 会话（唤醒后的一轮交互）状态。用 `voice st` 一眼看出卡在哪一步 */
typedef enum {
    APP_VOICE_SESSION_IDLE = 0,   /* 待机：只做唤醒检测 */
    APP_VOICE_SESSION_ACK,        /* 正播应答音（此时【不】录音，见 app_config.h 的说明） */
    APP_VOICE_SESSION_LISTEN,     /* 正在录用户说的话 */
    APP_VOICE_SESSION_TALK,       /* 正播机器人说的话（留给 TTS 阶段，目前不用） */
} app_voice_session_state_t;

typedef struct {
    bool     running;         /* AFE 是否在跑 */
    bool     afe_ok;          /* AFE 是否创建成功（false = 模型分区/内存有问题） */
    const char *wake_word;    /* 期望的唤醒词（APP_VOICE_WAKE_WORD，显示用） */
    const char *wake_model;   /* 实际加载的唤醒词模型名（来自 model 分区） */
    const char *input_format; /* AFE 输入格式："MM" / "MMR" */
    uint32_t wake_count;      /* 唤醒命中累计次数 */
    uint32_t last_wake_ms;    /* 距上次命中的毫秒数（运行时刻，判断"刚醒过"） */
    uint32_t feed_blocks;     /* 已喂给 AFE 的帧数（不涨 = 采集卡住了） */
    uint32_t feed_errs;       /* 采集失败次数 */
    uint32_t fetch_blocks;    /* AFE 已吐出的帧数 */

    /* ---- "AFE 到底有没有被喂饱/取空"（回答 Ringbuffer of AFE(FEED) is full） ----
       正常：feed_drops=0、fetch_late=0、fetch_max_gap_ms≈一帧（32ms）。
       feed_drops>0 = AFE 的输入缓冲满过、采集数据被丢掉（唤醒率会因此下降）；
       fetch_late>0 = fetch 任务被别的活挤住了，间隔超过 2 帧。 */
    uint32_t feed_drops;      /* feed() 返回 -1 的次数（= 被 AFE 丢掉的帧数） */
    uint32_t fetch_nulls;     /* fetch 等满 200ms 仍没数据（= DSP 流水线没在产数据） */
    uint32_t fetch_late;      /* fetch 间隔 > 2 帧的次数 */
    uint32_t fetch_max_gap_ms;/* 相邻两次 fetch 的最大间隔（正常≈一帧） */
    uint32_t fetch_gap_ms;    /* 最近一次的 fetch 间隔 */
    float    ringbuf_pct;     /* AFE 自报的 ringbuff_free_pct（文档：>0.5 表示缓冲繁忙） */

    /* ---- 采集任务的"加工"耗时：★这一项超过 feed_budget_ms 就一定唤不醒 ----
       afe_feed() 是同步跑 AEC/SE/VAD/WakeNet 的（不是另开任务），所以
       feed_proc_ms 就是"一帧 64ms 的音频花了多少 ms 处理"。 */
    uint32_t feed_proc_ms;    /* 最近一帧的加工耗时（ms） */
    uint32_t feed_proc_max_ms;/* 同上，峰值（能到多少就知道余量有多少） */
    uint32_t feed_budget_ms;  /* 一帧的时长预算（= 1000 × feed 帧样本数 / 16k） */
    uint32_t feed_over_budget;/* 超预算的帧数（>0 = 余量不足，随时可能掉链子） */

    /* ---- 会话窗口（唤醒后的一轮：应答音 → 听一句 → 结束音） ---- */
    app_voice_session_state_t session;  /* 当前状态 */
    bool     session_ok;      /* 录音通路是否可用（false = PSRAM 分配失败，只剩唤醒） */
    uint32_t session_count;   /* 已完整录到一句的轮数 */
    uint32_t utt_samples;     /* 本轮已录样本数（LISTEN 时实时增长，不涨 = 没在录） */
    uint32_t utt_ms;          /* 本轮已录时长（ms） */
    float    utt_peak_db;     /* 本轮的实时峰值（dBFS） */
    int      last_utt_ms;     /* 上一句时长（ms；-1 = 还没录到过） */
    int      last_utt_samples;/* 上一句样本数 */
    float    last_utt_peak_db;/* 上一句峰值（dBFS） */

    /* ---- AFE 实际启用了哪些模块（false 的项就是"没在工作"的那一环） ---- */
    bool     wakenet_init;    /* ★false = 唤醒词根本没启用，永远唤不醒 */
    bool     aec_init;
    bool     se_init;
    bool     ns_init;
    bool     vad_init;
    const char *wakenet_model;/* AFE 自己选中的唤醒词模型名（与 wake_model 对照） */

    /* ---- 送进 AFE 之前的那份数据的电平（回答"麦克风到底有没有声音"） ----
       注意：这几个数是【在 app_voice 里】量的，与 [MIC] 页无关 ——
       所以即使 [MIC] 页因为暂停而冻住，这里照样能看出有没有数据。 */
    float    mic_live_l_db;   /* 当前这一帧的 RMS（dBFS，0 = 满量程） */
    float    mic_live_r_db;
    float    mic_peak_l_db;   /* 峰值保持：自启动（或上次 voice peakclr）以来的最大电平 */
    float    mic_peak_r_db;
    uint32_t mic_peak_ms;     /* 峰值保持最后一次被刷新的时刻（ms，运行时刻） */

    /* ---- AEC（回声消除，阶段 6i）验收 ----
       playing/afe_out_db/aec_att_db 是"放音时到底消掉了多少"的唯一证据：
       没有 AEC 时，喇叭的声音会原样出现在 AFE 输出里（抑制量≈0）。 */
    bool     ref_on;          /* 播放参考回灌是否可用（false → 只能退回 "MM"，没有 AEC） */
    float    ref_delay_ms;    /* 参考延迟（ms，0 = 用最新写入的样本） */
    bool     playing;         /* 喇叭此刻正在放音（这时 AEC 才有活干） */
    float    afe_out_db;      /* AFE 输出（res->data）的 RMS，dBFS —— 即 AEC 之后的结果 */
    float    aec_att_db;      /* 抑制量 = 麦克风原始电平 - AFE 输出电平（正数 = 消掉了） */

    /* ---- 灵敏度诊断 ---- */
    int8_t   shift_tip;       /* 建议的 mic 移位量：0 = 不用改；-1 = 没有信号（不是增益问题）；
                                 其它 = 建议值（比当前小 = 要放大） */
    uint8_t  mic_shift;       /* 当前 bsp_audio 的移位量 */
    float    lr_diff_db;      /* 左右峰值差（dB）。>20 且双麦时 = 一路麦没信号 */
    int      mic_ch_num;      /* AFE 实际使用的通道数（1 = 单麦 "M"，2 = 双麦 "MM"） */
    int      live_ch;         /* 单麦时实际有信号的那一路：0 = 左，1 = 右 */
    uint8_t  clip_pct_l;      /* 削顶比例（%）：>0 说明增益给太大 */
    uint8_t  clip_pct_r;

    bool     turn_enable;     /* 唤醒时是否转头（APP_VOICE_TURN_ENABLE） */
    int      turn_joint;      /* 转头关节号（1..5） */
} app_voice_stats_t;

/* 启动（幂等）。缺件容错：AFE 建不起来（没有 model 分区 / 内存不足）只告警并降级，
   与 app_als / app_mic 一致，绝不阻塞开机。 */
esp_err_t app_voice_start(void);

/* 暂停 / 恢复（暂停后 I2S1 交还给 app_mic，可继续用 [MIC] 页看电平/DOA） */
void app_voice_pause(void);
void app_voice_resume(void);
bool app_voice_is_running(void);

/* 取状态快照（任意任务可调） */
void app_voice_get_stats(app_voice_stats_t *out);

/* 手动触发一次"唤醒动作"（转头 + 眨眼）。不用喊唤词，专门用来单独验证
   动作与界面那一半 —— 排查问题时能把"识别"和"执行"分开看。 */
void app_voice_trigger_action(void);

/* 手动开始一轮"会话窗口"（应答音 → 听一句 → 结束音），不用喊唤醒词。
   用途与 trigger_action 一样：把"识别"和"会话/录音"分开验证。
   ★上一轮刚结束的 APP_VOICE_SESSION_REARM_MS 内会被忽略（躲提示音）。 */
void app_voice_session_begin(void);

/* 连续对话（阶段 8 · P6）：播报结束后开一个"免唤醒续听"窗口。
 *   TTS 念完一句后调用一次；窗口内用户直接说话即可接着聊（不用喊唤醒词）。
 *   ★不播提示音、不转头，只在会话任务里延迟 APP_VOICE_FOLLOWUP_DELAY_MS
 *     后进入 LISTEN（躲开扬声器尾音）。
 *   ★窗口内没人说话就安静退出，不播"没听清"低音。
 *   返回 false = 语音前端没跑 / 已经在一轮会话里 / 队列满。 */
bool app_voice_followup_begin(void);

/* 当前这一轮是不是"免唤醒续听"（`voice st` 显示用） */
bool app_voice_followup_active(void);

/* 拒绝下一次自动续听窗口（有效期见 APP_VOICE_STOP_BLOCK_MS）。
 * ★停止口令用：用户说"不用了"之后，TTS 的收尾音念完不该再自动开听，
 *   否则"答完→再听→噪音当接话→又答"的循环停不下来。 */
void app_voice_followup_cancel(void);

/* 立刻中止当前这一轮聆听（ACK/LISTEN → IDLE，正在录的音频丢弃）。
 * ★停止口令用：不等"说完后的静音"超时，当场把收音停掉，
 *   免得那半句废话被传上去再触发一轮回答。 */
void app_voice_session_abort(void);

/* 取上一句的录音（供后续接 ASR 用）。返回 false = 当前没有可用录音。
   ★返回的指针指向内部缓冲，下一轮会话开始后即失效；要留就自己拷走。 */
bool app_voice_last_utterance(const int16_t **pcm, uint32_t *samples);

/* AEC 验收（阶段 6i）：播 seconds 秒测试噪声，边播边打印
   "麦克风原始电平 / AFE 输出电平 / 抑制量"。抑制量就是回声被消掉多少 dB。
   ★必须在语音前端运行时用（要读 AFE 的输出）；暂停时会直接拒绝。 */
void app_voice_echo_test(int seconds);

/* 清峰值保持（排查"刚才麦到底响过没有"时用：清零 → 说句话 → voice st） */
void app_voice_clear_peak(void);

#ifdef __cplusplus
}
#endif
