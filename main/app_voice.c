#include <string.h>
#include <stdio.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"

/* esp-sr（AFE = 音频前端，WakeNet = 唤醒词） */
#include "esp_afe_config.h"
#include "esp_afe_sr_iface.h"
#include "esp_afe_sr_models.h"
#include "esp_wn_iface.h"
#include "esp_wn_models.h"
#include "model_path.h"

#include "bsp_audio.h"
#include "bsp_servo.h"

#include "app_config.h"
#include "app_events.h"
#include "app_mic.h"
#include "app_servo.h"
#include "app_cmd.h"          /* 提示音：开始听 / 说完了 / 没听清（唯一的外部反馈） */
#include "app_say.h"          /* 本地应答音"诶"：唤醒那一刻出声，不等云端 TTS */
#include "app_led.h"          /* 灯环场景：唤醒后转"聆听"（只有状态，非阻塞） */
#include "app_react.h"        /* ★P8：聆听/唤醒的表情与动作统一由编排层决定 */
#include "app_voice.h"
#include "heap_diag.h"        /* ★诊断：AFE 创建前后各查一次堆，定位是谁写坏了元数据 */
#if APP_NLS_ENABLE
#include "app_nls.h"       /* 阶段 8 · P2：把这一句 PCM 送云端识别 */
#endif

static const char *TAG = "voice";

/*
 * ============================ 唤醒词 "Hi EVE" ============================
 *
 * ESP-SR 内置模型里【没有 "Hi EVE"】—— 内置英文唤醒词只有 Hi ESP / Hi Lexin /
 * Hey Ivy / Hey Nova / Hey Hermes / Hey Buddy / Alexa 等（完整清单见
 * managed_components/espressif__esp-sr/wakeword_list.md）。
 * 所以本文件按"两步走"来落地：
 *
 *   第一步（现在）：先用内置里发音最接近的 heyivy（"Hey Ivy"）把
 *     采集 → AFE → 唤醒命中 → 动作/表情 这整条链路跑通并验证。
 *     此时要喊的就是 "Hey Ivy"。
 *
 *   第二步（换真名）：向乐鑫提"唤醒词定制"，拿回 wn9_xxxx.bin（含
 *     _MODEL_INFO_ 的模型目录）。放到工程的 models/ 下，打开
 *     CONFIG_ESP_SR_EXTERNAL_MODEL_PATH 指向它并选中该唤醒词即可 ——
 *     不要把手写文件塞进 managed_components/，那是组件管理器管的，
 *     下次拉依赖会被覆盖。改完只需同步修改 APP_VOICE_WAKE_WORD 这一行显示名。
 *
 * ============================ 与 app_mic 的分工 ============================
 *
 * app_mic 与 AFE 都要读 I2S1。两个任务各读一次会把 I2S 的 DMA 帧撕开，
 * 谁都拿不到完整数据（表现是电平乱跳、唤醒率极低）。所以【单一采集者】：
 *   · 本模块启动 → app_mic_pause()，AFE 接管 I2S1；
 *   · app_voice_pause() → I2S1 还给 app_mic，[MIC] 页继续可用。
 * 想同时要"电平表 + 唤醒"，正确做法是让 AFE 的 feed 帧再分发给计量模块，
 * 而不是开两个消费者（留给后续阶段）。
 *
 * ============================ 会话窗口（阶段 6h） ============================
 *
 * 唤醒只证明"听懂了在叫它"。唤醒之后要能【听清一整句话】，才叫语音交互。
 * 一轮的样子（状态见 app_voice_session_state_t）：
 *
 *   唤醒命中 ──► ACK（播上行两声提示音，不录音）
 *                    │ 提示音播完、由会话任务把状态推到 LISTEN
 *                    ▼
 *              LISTEN（把 AFE 的增强单路输出 res->data 攒成一句话）
 *                    │ VAD 判句尾：语音开始后连续静音 > END_SILENCE_MS
 *                    │ 兜底：超过 MAX_UTT_MS 强制收尾 /
 *                    │       一直没听到语音超过 NO_SPEECH_MS 放弃
 *                    ▼
 *              IDLE（播结束音 → 发 EV_VOICE_END → 打印这一句的时长/峰值）
 *
 * ★三个容易踩的点，都在代码里标了：
 *   ① 录音起点必须在提示音【之后】—— 没有 AEC，喇叭的声音会原样进麦克风，
 *      只能用"先播完再开录"的时序躲。这是阶段 6i 之前唯一可行的办法。
 *   ② 结束音刚播完，AFE 流水线里还有残留，可能马上又唤醒一次 →
 *      用 APP_VOICE_SESSION_REARM_MS 做再武装延时。
 *   ③ 录音缓冲放 PSRAM（8 秒 @16kHz = 256KB，内部 RAM 放不下），
 *      分配失败只降级为"仅唤醒"，绝不阻塞开机。
 *
 * ============================ AEC 参考回灌（阶段 6i） ============================
 *
 * 本项目没有 codec、没有硬件回采，所以 AFE 的 AEC 参考通道【必须由软件喂】：
 * bsp_audio 在写 I2S 的同时把同一份（增益后的）样本存进环形缓冲，
 * 这里每个采集帧把对应的一段取回来，拼成 "MMR" 三通道喂给 AFE。
 *
 * 三个必须记住的点：
 *   ① 参考取的必须是【增益后】的样本 —— 功放放的是那个，AEC 要抵消的也是那个。
 *   ② 参考相对真实回声会超前 0~90ms（TX 的 DMA 队列深度）：
 *      这个方向安全（AEC 的滤波器只能补正延迟，超前它学得出来，滞后它没辙），
 *      所以默认 ref_delay = 0；不够就 `voice refdelay <ms>` 小步调 + `voice echo` 复测。
 *   ③ 没在放音时参考必须是 0（bsp_audio_ref_read 内部保证）：
 *      否则 AFE 会拿陈旧参考去抵消不存在的回声，把近端人声一起削掉。
 *
 * 怎么知道它真的在工作：`voice echo 6` 播一段噪声，同时看
 *   麦克风原始电平 vs AFE 输出电平 —— 差值就是抑制量（≥15dB 算良好）。
 * 打开/关闭：app_config.h 的 APP_VOICE_AEC_ENABLE（同时决定输入格式 "MMR"/"MM"）。
 */

#define VOICE_FEED_STACK    4096
#define VOICE_FETCH_STACK   4096
#define VOICE_ACT_STACK     3072
#define VOICE_SESS_STACK    3072

/* 采集任务优先级最高：它有硬期限（I2S DMA 只有约 90ms 缓冲），
   掉帧的代价是唤醒率直接下降。
 * ★动作任务原来是 2（最低），实测问题很明显：喊完"你好小智"屏幕立刻眨眼，
 *   电机却要等一会儿才动 —— 因为 UI(4)、servo 回读(3)、会话播报(3) 都比它高，
 *   一有活就把它挤掉。动作任务是"下发一次 I2C + 可中断延时"，本身几乎不占 CPU，
 *   提到 5（低于采集，高于 UI）就能做到"收到就动"，也不会饿死别的任务。 */
#define VOICE_FEED_PRIO     6
#define VOICE_FETCH_PRIO    6
#define VOICE_ACT_PRIO      5
/* 会话任务只播提示音（会阻塞在 I2S 写），排在采集/取数之下、动作之上 */
#define VOICE_SESS_PRIO     3

/* ★★ 采集与取数【必须分核】★★
   栈回溯证明：afe_feed() 不是"把数据塞进队列就返回"，它【同步】跑完整条
   DSP 链路 —— esp_afe_sr_2mic.c:674 → esp_aec.c:59 → esp_aec3_dlfft_fp32.c:145
   → dl_rfft_f32_run → dl_rfft_post_proc_fc32_ansi。也就是说 AEC 的 FFT
   就在 task_vfeed 里算，一帧 64ms 的算力经常把这个核吃满。

   fetch 只是纯粹的下游消费者（从输出环形缓冲里取帧）。如果它和 feed 同核，
   就只能在 feed 的缝里排队 → 输出缓冲满 → afe_feed() 开始丢帧（那句
   "Ringbuffer of AFE(FEED) is full"）→ WakeNet 拿不到连续音频 → 唤不醒。
   所以：feed 独占 core0（跟 I2S 中断同核），fetch 单独放 core1，
   只要 feed 还活着，取数就一定跟得上。 */
#define VOICE_FEED_CORE     0
#define VOICE_FETCH_CORE    1

#define VOICE_READ_TIMEOUT  200     /* ms */

static const char *TAG_WAKE = "wake";   /* 唤醒专用 tag，方便串口过滤 */

static const esp_afe_sr_iface_t *s_afe;
static esp_afe_sr_data_t        *s_afe_data;
static srmodel_list_t           *s_models;

static volatile bool s_running;
static bool          s_tasks_up;
static bool          s_afe_ok;

static int16_t *s_l;            /* 左麦 */
static int16_t *s_r;            /* 右麦 */
static int16_t *s_ref;          /* 播放参考（AEC 用；只有 "MMR" 时才用得上） */
static int16_t *s_in;           /* 交错后的 AFE 输入 */
static int      s_chunk;        /* feed_chunksize（每通道样本数） */
static int      s_nch;          /* AFE 期望的通道数 */

/* 动作队列里的编码（命令词删掉后只剩两种消息） */
enum {
    VOICE_ACT_WAKE_TURN = 1,    /* 唤醒/手动触发：转头 + 眨眼 */
    VOICE_ACT_SELFCHECK = 100,  /* 采集任务跑到第 N 帧时投递：打一份自检报告 */
};

static QueueHandle_t  s_act_q;
static bool           s_turn_right = true;   /* 一次左一次右，来回摆 */

static portMUX_TYPE     s_lock = portMUX_INITIALIZER_UNLOCKED;
static app_voice_stats_t s_st;

/* ==================== 会话窗口（唤醒后的一轮） ==================== */

#if APP_VOICE_SESSION_ENABLE

enum {
    SESS_CMD_BEGIN = 1,     /* 播上行两声 → 开始听 */
    SESS_CMD_END   = 2,     /* 播下行两声 → 说完了 */
    SESS_CMD_EMPTY = 3,     /* 播一声低音 → 没听清 */
    SESS_CMD_BEGIN_FOLLOWUP = 4,  /* 连续对话：不播提示音，直接续听 */
};

static int16_t      *s_utt;          /* 本轮录音缓冲（PSRAM） */
static uint32_t      s_utt_cap;      /* 缓冲容量（样本数） */
static int           s_fchunk;       /* AFE fetch 每帧样本数 */
static uint32_t      s_frame_ms;     /* 每帧毫秒数 */
static QueueHandle_t s_sess_q;
static uint32_t      s_listen_t0;    /* LISTEN 起点（运行时刻 ms） */
static uint32_t      s_sess_end_ms;  /* 上一轮结束的时刻（再武装延时用） */
static int32_t       s_utt_peak;     /* 本轮峰值（原始 int16 幅度，未转 dB） */
static int32_t       s_utt_speech_ms;/* 本轮"判定为语音"的累计时长 */
static int32_t       s_utt_silence_ms;/* 语音开始后的连续静音时长 */
/* 本轮第一帧被 VAD 判定为"语音"的样本下标（-1 = 还没出现）。
 * ★用途：上传云端前把句首那一大段静音裁掉。唤醒后的命令窗口最长 3 秒，
 *   用户往往在窗口中间说话，录音缓冲里前后全是空气 —— 实测 5.1 秒录音里
 *   真正的人声只有 1 秒左右，而上传耗时是按字节算的（81KB ≈ 5.8 秒）。 */
static int32_t       s_utt_voice_start = -1;
/* 本轮"第一次听到人声"的时刻（ms）。★最长录音按它算，而不是按"开始听"算：
 *   续听窗口有 6 秒，用户在窗口末尾才开口时，按开窗算就只剩 2 秒可用。 */
static uint32_t      s_voice_t0;

/* 当前这轮 LISTEN 是不是"免唤醒续听"（TTS 播完后自动开的窗口）：
 *   ① 不播提示音、不转头；
 *   ② "没人说话"的超时用 APP_VOICE_FOLLOWUP_MS（而不是唤醒后的 2 秒）；
 *   ③ 窗口超时就安静退出，不播"没听清"。 */
static volatile bool s_followup;

/* 停止口令挂下的"拒绝续听"截止时刻（ms，0 = 没有）。见 app_voice_followup_cancel()。 */
static volatile uint32_t s_followup_block_until;

/* 中止令牌：app_voice_session_abort() 每调一次自增。
 * ★会话任务在"把状态推到 LISTEN"之前要核对它 —— 否则刚被叫停的这一轮，
 *   会在自己的 FOLLOWUP_DELAY / 提示音播完之后又被推回 LISTEN，等于没停。 */
static volatile uint32_t s_sess_abort_gen;

static inline uint32_t voice_now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

#endif /* APP_VOICE_SESSION_ENABLE */

/* ==================== 电平表（送进 AFE 之前的数据） ==================== */

/*
 * 为什么要在这里再量一次电平：
 *   [MIC] 页（app_mic）被暂停了，一旦唤醒不工作，就完全看不出"是麦克风没声音"
 *   还是"声音太小/识别不出来"。本表直接量 AFE 的输入，
 *   于是 `voice st` 一个命令就能把问题切成两半：
 *     峰值一直是 -90dBFS（地板）  → 麦克风根本没送数据进来（硬件/接线/移位量）
 *     峰值能到 -40dBFS 以上       → 数据是好的，问题在识别（唤醒词/模型/门限）
 */
/*
 * 算出"mic 移位量该改成多少"。
 *   每降 1 ≈ +6dB；目标峰值 APP_VOICE_GAIN_TARGET_DBFS。
 *   返回 0 = 不用改，-1 = 没有信号（不是增益的问题），其它 = 建议值。
 */
static int voice_shift_tip(float peak_db)
{
    if (peak_db <= -80.0f) return -1;                 /* 全静音：先查硬件，不是调增益 */

    const float need_db = APP_VOICE_GAIN_TARGET_DBFS - peak_db;
    if (need_db < 3.0f) return 0;                     /* 已经在目标附近 */

    const int cur = (int)bsp_audio_get_mic_shift();
    int steps = (int)((need_db + 5.99f) / 6.0f);      /* 6dB 一档，向上取整 */
    int tip = cur - steps;
    if (tip < 10) tip = 10;                           /* 最多 +36dB，再多就全是噪声 */
    if (tip >= cur) tip = cur - 1;
    return tip;
}

static int voice_meter(const int16_t *l, const int16_t *r, int n)
{
    int32_t pl = 0, pr = 0;
    double  sl = 0, sr = 0;
    uint32_t cl = 0, cr = 0;

    for (int i = 0; i < n; i++) {
        const int32_t vl = l[i], vr = r[i];
        const int32_t al = (vl < 0) ? -vl : vl;
        const int32_t ar = (vr < 0) ? -vr : vr;
        if (al > pl) pl = al;
        if (ar > pr) pr = ar;
        if (vl >= 32767 || vl <= -32768) cl++;
        if (vr >= 32767 || vr <= -32768) cr++;
        sl += (double)vl * vl;
        sr += (double)vr * vr;
    }

    /* 单麦模式下用它挑出真正接了麦的通道：麦板 L/R 跳线决定它在左还是在右，
       代码不写死 —— 取能量大的那一路 */
    const int live_ch = (sl >= sr) ? 0 : 1;

    const float live_l = (sl < 1.0) ? -90.0f : 10.0f * log10f((float)(sl / n) / (32768.0f * 32768.0f));
    const float live_r = (sr < 1.0) ? -90.0f : 10.0f * log10f((float)(sr / n) / (32768.0f * 32768.0f));

    portENTER_CRITICAL(&s_lock);
    s_st.mic_live_l_db = live_l;
    s_st.mic_live_r_db = live_r;
    if (pl > 0) {
        const float pk = 20.0f * log10f((float)pl / 32768.0f);
        if (pk > s_st.mic_peak_l_db) {
            s_st.mic_peak_l_db = pk;
            s_st.mic_peak_ms   = (uint32_t)(esp_timer_get_time() / 1000);
        }
    }
    if (pr > 0) {
        const float pk = 20.0f * log10f((float)pr / 32768.0f);
        if (pk > s_st.mic_peak_r_db) {
            s_st.mic_peak_r_db = pk;
            s_st.mic_peak_ms   = (uint32_t)(esp_timer_get_time() / 1000);
        }
    }

    /* 灵敏度诊断：峰值(取更响的一路) → 建议的移位量；
       同时算左右差 —— 双麦模式下差得多说明有一路麦没信号（波束成形会因此抵消） */
    const float pk_max = (s_st.mic_peak_l_db > s_st.mic_peak_r_db)
                       ? s_st.mic_peak_l_db : s_st.mic_peak_r_db;
    s_st.mic_shift   = bsp_audio_get_mic_shift();
    s_st.shift_tip   = (int8_t)voice_shift_tip(pk_max);
    s_st.lr_diff_db  = fabsf(s_st.mic_peak_l_db - s_st.mic_peak_r_db);
    s_st.live_ch     = live_ch;
    s_st.clip_pct_l  = (uint8_t)(cl * 100u / (unsigned)n);
    s_st.clip_pct_r  = (uint8_t)(cr * 100u / (unsigned)n);
    portEXIT_CRITICAL(&s_lock);

    return live_ch;
}

/* 5 秒（约 150 帧）后自动打一份自检报告 —— 不接串口命令也能看懂问题在哪 */
#define VOICE_SELFCHECK_BLOCKS  150

static void voice_selfcheck(void)
{
    app_voice_stats_t s;
    app_voice_get_stats(&s);

    ESP_LOGI(TAG, "———— 语音自检（已跑 %.1f 秒）————",
             (double)(s.feed_blocks * s.feed_budget_ms) / 1000.0);
    ESP_LOGI(TAG, "采集：喂入 %u 帧 / 失败 %u 次；AFE 吐出 %u 帧；命中 %u 次",
             (unsigned)s.feed_blocks, (unsigned)s.feed_errs,
             (unsigned)s.fetch_blocks, (unsigned)s.wake_count);
    /* ★最重要的一行：加工时间 vs 一帧的时长预算 */
    ESP_LOGI(TAG, "加工：最近 %u ms / 峰值 %u ms（预算 %u ms/帧）%s",
             (unsigned)s.feed_proc_ms, (unsigned)s.feed_proc_max_ms,
             (unsigned)s.feed_budget_ms,
             (s.feed_budget_ms && s.feed_proc_max_ms > s.feed_budget_ms)
                 ? "★超预算：DSP 追不上实时，必丢帧" : "（有余量）");
    if (s.feed_drops || s.fetch_late || s.fetch_nulls) {
        ESP_LOGW(TAG, "★实时性：AFE 丢帧 %u 次，AFE 无输出 %u 次，fetch 迟到 %u 次"
                      "（最大间隔 %u ms，正常一帧 %u ms）—— 采集数据被丢过，唤醒率会受影响",
                 (unsigned)s.feed_drops, (unsigned)s.fetch_nulls, (unsigned)s.fetch_late,
                 (unsigned)s.fetch_max_gap_ms, (unsigned)(s_frame_ms ? s_frame_ms : 32u));
    }
    ESP_LOGI(TAG, "电平（AFE 输入）：L 当前 %.1f / 峰值 %.1f dBFS；"
                  "R 当前 %.1f / 峰值 %.1f dBFS",
             (double)s.mic_live_l_db, (double)s.mic_peak_l_db,
             (double)s.mic_live_r_db, (double)s.mic_peak_r_db);
    ESP_LOGI(TAG, "AFE 模块：唤醒词=%s(%d) AEC=%d SE=%d NS=%d VAD=%d",
             s.wakenet_model ? s.wakenet_model : "无", (int)s.wakenet_init,
             (int)s.aec_init, (int)s.se_init, (int)s.ns_init, (int)s.vad_init);

    if (s.feed_blocks == 0) {
        ESP_LOGE(TAG, "★一帧都没喂进去 —— I2S1 采集卡住了（不是识别问题）");
        ESP_LOGI(TAG, "————————————————————————————");
        return;
    }

    if (s.wakenet_init == false) {
        ESP_LOGE(TAG, "★AFE 里 WakeNet 没启用 → 永远唤不醒：检查 menuconfig 里"
                      "勾了哪个唤醒词（SR_WN_*）、model 分区是否烧了 srmodels.bin");
    }

    if (s.mic_peak_l_db < -80.0f && s.mic_peak_r_db < -80.0f) {
        ESP_LOGE(TAG, "★麦克风是【全静音】（峰值在地板上）—— 这 5 秒里没听到任何声音。");
        ESP_LOGE(TAG, "  先 `voice off` 再 `mic st` 用 app_mic 复核一遍；仍是静音就查：");
        ESP_LOGE(TAG, "  ① ZTS6672 的 3V3/GND ② SCK=IO47 WS=IO38 SD=IO48 是否接反/虚焊");
        ESP_LOGE(TAG, "  ③ 麦板 L/R 跳线（左麦→GND，右麦→3V3）");
    } else if (APP_VOICE_MIC_NUM >= 2 && s.lr_diff_db > 20.0f) {
        ESP_LOGW(TAG, "★左右麦峰值差了 %.0f dB —— 有一路麦没信号，"
                      "而 APP_VOICE_MIC_NUM 配的是双麦，阵列处理会把声音抵消掉。",
                 (double)s.lr_diff_db);
        ESP_LOGW(TAG, "  只接一只麦 → APP_VOICE_MIC_NUM 改成 1；"
                      "两只都接了却差这么多 → 用 `mic st` 查差的那一侧接线与 L/R 跳线");
    } else {
        ESP_LOGI(TAG, "麦克风接法：%s（有信号的是%s那一路）",
                 (APP_VOICE_MIC_NUM <= 1) ? "单麦（数据已复制到各通道）" : "双麦",
                 (s.live_ch == 0) ? "左" : "右");
    }

    /* ---- 灵敏度建议：整条链路最大的那个旋钮 ---- */
    if (s.shift_tip > 0) {
        ESP_LOGW(TAG, "★灵敏度：语音峰值才 %.1f dBFS（目标是 -18~-12）。",
                 (double)((s.mic_peak_l_db > s.mic_peak_r_db) ? s.mic_peak_l_db : s.mic_peak_r_db));
        ESP_LOGW(TAG, "  → 执行 `mic shift %d`（当前 %u）即可 +%d dB，不必重编。",
                 s.shift_tip, (unsigned)s.mic_shift, (int)(s.mic_shift - (uint8_t)s.shift_tip) * 6);
        ESP_LOGW(TAG, "  调完再说一句话，用 `voice st` 确认峰值到 -18dB 以内且削顶仍为 0%%");
    } else if (s.shift_tip == 0 && s.wakenet_init) {
        ESP_LOGI(TAG, "灵敏度：语音峰值 %.1f dBFS，已在合理区间。",
                 (double)((s.mic_peak_l_db > s.mic_peak_r_db) ? s.mic_peak_l_db : s.mic_peak_r_db));
        ESP_LOGI(TAG, "若仍喊不醒：① 喊的是 \"Hey Ivy\"（不是 Hi EVE）② 靠近到 30cm 内、"
                      "语速放慢 ③ 模型是 _tts2（合成语音训练，对真人声音偏严）");
    }
    ESP_LOGI(TAG, "————————————————————————————");
}

/* ==================== AEC 验收：放一段噪声，看消掉多少 ==================== */

/*
 * 为什么不能靠"听起来有没有回声"判断：
 *   喇叭的声音和人的声音在麦克风里本来就是混在一起的，时域上听不出来。
 *   但【电平差】可以量化：AFE 输出是消完之后的东西，麦克风原始信号是消之前的，
 *   两者相减就是被消掉多少 dB。
 *
 * ★播什么很重要：这里用噪声而不是纯正弦。
 *   纯音只有一两个频点，是 AEC 最容易收敛的信号，用它测会得到虚高的抑制量；
 *   噪声的频谱更接近 TTS 语音，测出来的数才有参考价值。
 *
 * ★口径：这个抑制量是 AEC + 残留抑制(NLP) + 降噪(NS) 的总和。
 *   要单独看 AEC 的功劳，把 APP_VOICE_AEC_ENABLE 关掉再跑一次做对比。
 */
void app_voice_echo_test(int seconds)
{
    if (!s_running || !s_afe_data) {
        ESP_LOGE(TAG, "语音前端没在跑 → 量不到 AFE 的输出。先 `voice on`");
        return;
    }
    if (!bsp_audio_ref_is_enabled()) {
        ESP_LOGE(TAG, "参考回灌没开（APP_VOICE_AEC_ENABLE=0，或 bsp_audio 缓冲分配失败）"
                      "→ 没有 AEC 可验");
        return;
    }
    if (seconds < 2)  seconds = 2;
    if (seconds > 30) seconds = 30;

    enum { CHUNK = 256 };                 /* 一帧 16ms，与 I2S 的写入粒度一致 */
    static int16_t buf[CHUNK];
    uint32_t lcg = 0x13579BDFu;

    ESP_LOGI(TAG, "========== AEC 抑制量自检（%d 秒，请保持安静）==========", seconds);
    ESP_LOGI(TAG, "  播放噪声约 -18dBFS；麦克风那一路是回声+人声，AFE 输出是消完之后的");

    const bool amp_was = bsp_audio_amp_is_enabled();
    bsp_audio_amp_enable(true);

    const int64_t t0     = esp_timer_get_time();
    int64_t       t_next = t0 + 500000;    /* 每 500ms 打一行 */
    float  att_min = 1e9f, att_max = -1e9f, att_sum = 0.0f;
    int    att_n = 0;
    int    quiet_frames = 0;

    while ((esp_timer_get_time() - t0) < (int64_t)seconds * 1000000) {
        for (int i = 0; i < CHUNK; i++) {
            lcg = lcg * 1103515245u + 12345u;
            /* 取高位当噪声，压到 ±4096 ≈ -18dBFS：接近 TTS 的正常播放电平 */
            buf[i] = (int16_t)(((int32_t)((lcg >> 16) & 0xFFFFu) - 32768) >> 3);
        }
        bsp_audio_write_mono(buf, CHUNK, 200);

        if (esp_timer_get_time() < t_next) continue;
        t_next += 500000;

        app_voice_stats_t s;
        app_voice_get_stats(&s);
        if (!s.playing || s.feed_blocks < 10) continue;   /* 起止瞬间参考还没进流水线 */

        const float mic = (s.mic_live_l_db > s.mic_live_r_db)
                        ? s.mic_live_l_db : s.mic_live_r_db;
        if (mic < -80.0f) quiet_frames++;

        ESP_LOGI(TAG, "  麦克风原始 %6.1f dBFS | AFE 输出 %6.1f dBFS | 抑制 %6.1f dB",
                 (double)mic, (double)s.afe_out_db, (double)s.aec_att_db);

        if (mic >= -80.0f) {
            if (s.aec_att_db < att_min) att_min = s.aec_att_db;
            if (s.aec_att_db > att_max) att_max = s.aec_att_db;
            att_sum += s.aec_att_db;
            att_n++;
        }
    }

    bsp_audio_amp_enable(amp_was);

    ESP_LOGI(TAG, "--------------------------------------------------");
    if (att_n == 0) {
        ESP_LOGE(TAG, "★没量到有效数据：麦克风全程是地板电平（%d 次采样）—— "
                      "喇叭的声音根本没被麦克风收进来，无法判断 AEC。", quiet_frames);
        ESP_LOGE(TAG, "  先确认喇叭真的在响（刚才是 %d 秒噪声），"
                      "再用 `voice st` 看电平峰值有没有在动", seconds);
    } else {
        const float avg = att_sum / (float)att_n;
        ESP_LOGI(TAG, "  抑制量：平均 %.1f dB（最低 %.1f / 最高 %.1f），共 %d 次采样",
                 (double)avg, (double)att_min, (double)att_max, att_n);
        if (avg >= 15.0f) {
            ESP_LOGI(TAG, "  结论：AEC 工作正常 —— 喇叭的声音基本被消掉了，"
                          "可以放心接 TTS 播报");
        } else if (avg >= 8.0f) {
            ESP_LOGW(TAG, "  结论：消掉了一部分，但不够干净。按顺序试：");
            ESP_LOGW(TAG, "    ① `voice refdelay 20` / `40` / `60`，每调一次重跑本命令");
            ESP_LOGW(TAG, "    ② APP_VOICE_AEC_FILTER_LEN 调到 12~16 再编一次");
        } else {
            ESP_LOGE(TAG, "  结论：基本没消掉。按顺序查：");
            ESP_LOGE(TAG, "    ① `voice st` 里 AEC 是不是 1（0 = 没启用，看开机日志的原因）");
            ESP_LOGE(TAG, "    ② 输入格式是不是 \"MMR\"（`voice st` 会写出来）");
            ESP_LOGE(TAG, "    ③ `voice refdelay 0` 回到默认再复测（调大反而可能失效）");
        }
        ESP_LOGI(TAG, "  口径提醒：这是 AEC+NLP+NS 的总和；要看 AEC 单独的贡献，"
                      "把 APP_VOICE_AEC_ENABLE 关掉再跑一次对比");
    }
    ESP_LOGI(TAG, "==================================================");
}

#if APP_VOICE_SESSION_ENABLE

/* ==================== 一句话的攒取与收尾 ==================== */

/* 这一帧算不算"有人在说话"：
   优先用 AFE 的 VAD（判决来自降噪后的信号，比能量门限稳）；
   ★AFE 没启用 VAD 时退回能量门限 —— 否则会话窗口会因为"永远判不出语音"
     而每次都走到 NO_SPEECH 超时。 */
static bool voice_res_is_speech(const afe_fetch_result_t *res)
{
    if (s_st.vad_init) return (res->vad_state == VAD_SPEECH);
    return (res->data_volume > APP_VOICE_VAD_DBFS);
}

/* 上传前裁掉句首静音。
 * ★为什么值得：唤醒后的命令窗口最长 3 秒，用户往往在窗口中间才开口，
 *   录音缓冲前面全是空气；而云端 ASR 是整段上传，耗时正比于字节数
 *   （实测 81KB ≈ 5.8 秒，其中真正的人声只有 1 秒左右）。
 * ★起点来自 VAD 判定（含命令窗口期间的那一段），往前多留 300ms 防止削掉字头。
 * ★只裁句首不裁句尾：句尾已被 VAD 的静音收尾控制在 APP_VOICE_END_SILENCE_MS
 *   以内，收益很小，而误裁会把最后一个字削掉。 */
static uint32_t voice_trim_head(const int16_t **ppcm, uint32_t cnt)
{
    const int32_t start = s_utt_voice_start;
    if (start < 0 || (uint32_t)start >= cnt) return cnt;      /* 没标记：原样上传 */

    const uint32_t pad = (uint32_t)BSP_AUDIO_SAMPLE_RATE * 3u / 10u;   /* 300ms */
    const uint32_t off = ((uint32_t)start > pad) ? ((uint32_t)start - pad) : 0;

    /* 省不到 100ms 就别折腾（也避免对"很短的一句"做无意义截断） */
    if (off < (uint32_t)BSP_AUDIO_SAMPLE_RATE / 10u) return cnt;

    *ppcm += off;
    return cnt - off;
}

/* 收尾这一轮：落状态、算结论、发事件、通知会话任务放结束音。
   got_speech=false（没听到有效语音）不算一轮成功的对话，也就没有录音可用。 */
static void voice_session_close(bool got_speech, const char *reason)
{
    uint32_t n, ms;
    float    peak;
    bool     followup;

    portENTER_CRITICAL(&s_lock);
    followup      = s_followup;
    s_followup    = false;                 /* 一轮结束，标记立刻作废 */
    s_st.session  = APP_VOICE_SESSION_IDLE;
    n         = s_st.utt_samples;
    ms        = s_st.utt_ms;
    peak      = s_st.utt_peak_db;
    if (got_speech) {
        s_st.session_count++;
        s_st.last_utt_ms      = (int)ms;
        s_st.last_utt_samples = (int)n;
        s_st.last_utt_peak_db = peak;
    }
    s_sess_end_ms = voice_now_ms();
    portEXIT_CRITICAL(&s_lock);

    if (got_speech) {
        ESP_LOGI(TAG_WAKE, "收到一句%s：%u ms / %u 样本 / 峰值 %.1f dBFS（%s）",
                 followup ? "（免唤醒接话）" : "",
                 (unsigned)ms, (unsigned)n, (double)peak, reason);
#if APP_NLS_ENABLE
        /* 阶段 8 · P2/P3：把这一句丢给云端识别（异步）。
         * ★必须异步：这里是 AFE 的 fetch 任务，上传要 2~4 秒，
         *   在这儿等会把唤醒和录音一起拖死。
         * ★必须在锁外调 —— voice_session_close 已经退出了临界区。 */
        const int16_t *pcm = NULL;
        uint32_t       cnt = 0;
        if (app_voice_last_utterance(&pcm, &cnt)) {
            const uint32_t raw = cnt;
            cnt = voice_trim_head(&pcm, cnt);
            if (cnt != raw) {
                ESP_LOGI(TAG_WAKE, "上传前裁掉句首静音 %u ms（%u → %u 样本）",
                         (unsigned)((raw - cnt) / (BSP_AUDIO_SAMPLE_RATE / 1000)),
                         (unsigned)raw, (unsigned)cnt);
            }
            if (!app_nls_submit(pcm, cnt)) {
                ESP_LOGW(TAG_WAKE, "云端识别没接住这一句（AK/SK 未配 / 上一句还在传）");
            }
        }
#endif
        app_evt_send_simple(EV_VOICE_END, ms, 0);
        const int32_t cmd = SESS_CMD_END;
        if (xQueueSend(s_sess_q, &cmd, 0) != pdTRUE) ESP_LOGD(TAG, "会话队列忙，结束音跳过");
    } else if (followup) {
        /* ★续听窗口没人接话：安静退出。
           这里绝不能播"没听清"——用户只是没想继续说，机器人不该自言自语。 */
        ESP_LOGI(TAG_WAKE, "免唤醒窗口结束（没听到接话）→ 回到只听唤醒词");
    } else {
        ESP_LOGW(TAG_WAKE, "没听到有效说话（录了 %u ms / %u 样本 / 峰值 %.1f dBFS）—— %s",
                 (unsigned)ms, (unsigned)n, (double)peak, reason);
        ESP_LOGW(TAG_WAKE, "  ① 峰值 < -60dBFS → 麦克风根本没进来（先 `voice off` 用 `mic st` 复核）"
                           " ② 峰值正常 → 说话太轻/太远，或 APP_VOICE_MIN_SPEECH_MS 偏长");
        const int32_t cmd = SESS_CMD_EMPTY;
        if (xQueueSend(s_sess_q, &cmd, 0) != pdTRUE) ESP_LOGD(TAG, "会话队列忙，结束音跳过");
    }
}

/* 把 AFE 吐出的增强单路音频（res->data）攒成"一句话"，并判句尾。
   ★调用者是 fetch 任务 —— res->data 的生命周期只到下一次 fetch，
     所以必须在这里立刻拷走，不能存指针。 */
static void voice_session_feed(const afe_fetch_result_t *res)
{
    if (res->data == NULL || res->data_size <= 0) return;

    const int  n      = res->data_size / (int)sizeof(int16_t);
    const bool speech = voice_res_is_speech(res);

    bool        close_ok = false, close_empty = false;
    const char *why      = NULL;

    portENTER_CRITICAL(&s_lock);
    if (s_st.session != APP_VOICE_SESSION_LISTEN) { portEXIT_CRITICAL(&s_lock); return; }

    for (int i = 0; i < n; i++) {
        const int32_t v = res->data[i];
        const int32_t a = (v < 0) ? -v : v;
        if (a > s_utt_peak) s_utt_peak = a;
    }

    if ((uint32_t)s_st.utt_samples + (uint32_t)n <= s_utt_cap) {
        memcpy(&s_utt[s_st.utt_samples], res->data, (size_t)n * sizeof(int16_t));
        s_st.utt_samples += (uint32_t)n;
    }

    if (speech) {
        if (s_utt_voice_start < 0) {
            const int32_t start = (int32_t)s_st.utt_samples - n;
            s_utt_voice_start = (start > 0) ? start : 0;
            s_voice_t0        = voice_now_ms();   /* 最长录音从"开口"那一刻算 */
        }
        s_utt_speech_ms += (int32_t)s_frame_ms;
        s_utt_silence_ms = 0;
    } else if (s_utt_speech_ms >= APP_VOICE_MIN_SPEECH_MS) {
        s_utt_silence_ms += (int32_t)s_frame_ms;   /* 语音【开始之后】的静音才算收尾依据 */
    } else if (s_utt_voice_start < 0) {
        /* ★还没开口：只留最近 APP_VOICE_PREROLL_MS 的静音，别把 8 秒缓冲吃光。
           续听窗口有 6 秒，用户在末尾才开口时，不留这一步就只剩 2 秒可用。
           memmove 的量最多 300ms（9.6KB），一帧一次，代价可忽略。 */
        const uint32_t preroll = (uint32_t)BSP_AUDIO_SAMPLE_RATE * APP_VOICE_PREROLL_MS / 1000u;
        if (s_st.utt_samples > preroll) {
            memmove(s_utt, s_utt + (s_st.utt_samples - preroll),
                    (size_t)preroll * sizeof(int16_t));
            s_st.utt_samples = preroll;
        }
    }
    s_st.utt_ms      = s_st.utt_samples / (BSP_AUDIO_SAMPLE_RATE / 1000u);
    s_st.utt_peak_db = (s_utt_peak > 0) ? 20.0f * log10f((float)s_utt_peak / 32768.0f) : -90.0f;

    const bool     sp_ok = (s_utt_speech_ms >= APP_VOICE_MIN_SPEECH_MS);
    const uint32_t el    = voice_now_ms() - s_listen_t0;
    /* 语音开始后录了多久（sp_ok 之前 s_voice_t0 还是 0，这里算出来不用） */
    const uint32_t speak_el = (s_utt_voice_start >= 0)
                            ? (voice_now_ms() - s_voice_t0) : 0;
    /* ★续听窗口要等满 APP_VOICE_FOLLOWUP_MS 才算"没人接话"：
       唤醒后的 2 秒太短，用户刚听完回答、还没开口就超时了。 */
    const uint32_t idle_ms = s_followup ? (uint32_t)APP_VOICE_FOLLOWUP_MS
                                        : (uint32_t)APP_VOICE_NO_SPEECH_MS;
    /* 最长录音：缓冲里已经垫了 PREROLL，所以阈值也要扣掉它，否则末尾会被静默截断 */
    const uint32_t max_utt = (uint32_t)APP_VOICE_MAX_UTT_MS - (uint32_t)APP_VOICE_PREROLL_MS;

    if (sp_ok && s_utt_silence_ms >= APP_VOICE_END_SILENCE_MS) {
        close_ok = true;  why = "说完后的静音";                    /* 正常收尾 */
    } else if (sp_ok && speak_el >= max_utt) {
        close_ok = true;  why = "到达最长录音时长";                /* 开口后录满 */
    } else if (!sp_ok && el >= idle_ms) {
        close_empty = true;
        why = s_followup ? "免唤醒窗口内没人接话" : "唤醒后一直没听到说话";
    }
    portEXIT_CRITICAL(&s_lock);

    /* ★收尾必须在锁【外面】做：voice_session_close 自己也要拿同一把锁 */
    if (close_ok)         voice_session_close(true,  why);
    else if (close_empty) voice_session_close(false, why);
}

/* ==================== 会话任务 ==================== */

/*
 * 只干两件事：播"开始听"的提示音、播"结束了"的提示音。
 * ★它不碰 AFE、也不碰录音缓冲 —— 录音在 fetch 任务里做（那里才有 res->data）。
 *   分成两个任务的原因：提示音会阻塞在 I2S 写上，绝不能让它卡住 fetch。
 */
static void voice_session_task(void *arg)
{
    (void)arg;

    while (1) {
        int32_t cmd = 0;
        if (xQueueReceive(s_sess_q, &cmd, portMAX_DELAY) != pdTRUE) continue;

        const uint32_t gen = s_sess_abort_gen;   /* 本轮开始时的中止令牌 */

        if (!s_running) {              /* 暂停期间收到的命令直接丢弃，状态归位 */
            portENTER_CRITICAL(&s_lock);
            s_st.session = APP_VOICE_SESSION_IDLE;
            portEXIT_CRITICAL(&s_lock);
            continue;
        }

        if (cmd == SESS_CMD_BEGIN || cmd == SESS_CMD_BEGIN_FOLLOWUP) {
            const bool followup = (cmd == SESS_CMD_BEGIN_FOLLOWUP);

            if (followup) {
                /* ★播报刚结束：先等扬声器尾音 + I2S DMA 排空再开麦。
                   不等的话，自己最后半个字会被当成"用户接话"录进去，
                   然后拿去识别，得出一个莫名其妙的句子。 */
                vTaskDelay(pdMS_TO_TICKS(APP_VOICE_FOLLOWUP_DELAY_MS));
                if (!s_running) {          /* 这期间被 `voice off` 了 */
                    portENTER_CRITICAL(&s_lock);
                    s_st.session = APP_VOICE_SESSION_IDLE;
                    portEXIT_CRITICAL(&s_lock);
                    continue;
                }
            } else {
                /* 唤醒应答音“诶”是在 voice_on_wake() 里异步发出去的，这里先等它播完：
                   录音窗口一打开，喇叭里的声音就会被麦克风原样收进来 —— 这是
                   "先播完再录"的老规矩，只是接上"诶"之后这段等待变长了。
                   ★超时也照常往下走：宁可能有一声串进录音，也不能把一轮会话卡死。 */
#if APP_VOICE_SAY_ENABLE
                if (!app_say_wait_idle(APP_VOICE_SAY_WAIT_MS)) {
                    ESP_LOGW(TAG_WAKE, "应答音还没播完就开录（等了 %d ms）",
                             APP_VOICE_SAY_WAIT_MS);
                }
#endif

                /* 上行两声 = 我在听（功放开关、淡入淡出都在 app_cmd 里）。
                   ★配了"诶"之后这两声就是多余的：它白占 280ms，而"诶"本身
                     已经完成了"我听到了"的应答（见 APP_VOICE_SAY_REPLACE_CUE）。
                   ★续听时也不播：用户刚听完回答，再来一声"叮咚"很吵。 */
#if !(APP_VOICE_SAY_ENABLE && APP_VOICE_SAY_REPLACE_CUE)
                app_cmd_cue(APP_CMD_CUE_LISTEN_START);
#endif
            }

            /* ★顺序不能反：先把本轮计数清零，再把状态推到 LISTEN。
               反过来的话，两行之间挤进来的那一帧会带着上一轮的残留计数被算进这一句 */
            s_utt_peak        = 0;
            s_utt_speech_ms   = 0;
            s_utt_silence_ms  = 0;
            s_utt_voice_start = -1;      /* 新一轮：重新找这句话的起点 */
            s_voice_t0        = 0;       /* 开口时刻（最长录音从它算） */
            s_listen_t0       = voice_now_ms();

            portENTER_CRITICAL(&s_lock);
            if (s_sess_abort_gen != gen) {
                /* 上面那段延迟 / 提示音期间被停止口令叫停了：
                   不要把状态推回 LISTEN，否则"说停"之后还会继续录。 */
                s_st.session = APP_VOICE_SESSION_IDLE;
                s_followup   = false;
                portEXIT_CRITICAL(&s_lock);
                ESP_LOGI(TAG_WAKE, "本轮已被停止口令中止 → 不进入聆听");
                continue;
            }
            s_st.utt_samples = 0;
            s_st.utt_ms      = 0;
            s_st.utt_peak_db = -90.0f;
            s_followup       = followup;  /* feed 用它决定超时与"不播提示音" */
            s_st.session     = APP_VOICE_SESSION_LISTEN;
            portEXIT_CRITICAL(&s_lock);

            /* 灯环：进入"聆听"（蓝色呼吸）。
               只能放在临界区外：场景接口自己拿互斥量。 */
            app_led_scene_set(APP_LED_SCENE_LISTEN);
            /* ★P8：脸也要跟着进"专注聆听"。以前这里只有灯在变，
               屏幕从唤醒的惊讶直接掉回面无表情。 */
            app_react_set_state(APP_REACT_LISTEN);

            if (followup) {
                ESP_LOGI(TAG_WAKE, "★免唤醒续听已开：%d 秒内直接说话（不用喊唤醒词；"
                                   "语音后静音 %d ms 收尾）",
                         APP_VOICE_FOLLOWUP_MS / 1000, APP_VOICE_END_SILENCE_MS);
            } else {
                ESP_LOGI(TAG_WAKE, "提示音播完 → 开始听（最长 %d 秒；语音后静音 %d ms 收尾）",
                         APP_VOICE_MAX_UTT_MS / 1000, APP_VOICE_END_SILENCE_MS);
            }

        } else if (cmd == SESS_CMD_END) {
            app_cmd_cue(APP_CMD_CUE_LISTEN_END);   /* 下行两声 = 说完了 */
        } else {
            app_cmd_cue(APP_CMD_CUE_EMPTY);        /* 一声低音 = 没听清 */
        }
    }
}

void app_voice_session_begin(void)
{
    if (!s_afe_ok || s_utt == NULL || s_sess_q == NULL) {
        ESP_LOGW(TAG, "会话窗口不可用（AFE 未就绪 / 录音缓冲没分配）→ 只有唤醒");
        return;
    }
    if (!s_running) {
        ESP_LOGW(TAG, "语音前端已暂停（I2S1 归 app_mic）→ 先 `voice on` 再来一轮");
        return;
    }

    /* 结束音刚播完，AFE 流水线里还有它的残留（没有 AEC），马上开新一轮会被自己吵到 */
    const uint32_t t = voice_now_ms();
    if (s_sess_end_ms != 0 && (t - s_sess_end_ms) < (uint32_t)APP_VOICE_SESSION_REARM_MS) {
        ESP_LOGD(TAG, "上一轮刚结束 %u ms（再武装 %d ms），这次不开始新一轮",
                 (unsigned)(t - s_sess_end_ms), APP_VOICE_SESSION_REARM_MS);
        return;
    }

    app_voice_session_state_t cur;
    portENTER_CRITICAL(&s_lock);
    cur = s_st.session;
    s_st.utt_samples = 0;
    s_st.utt_ms      = 0;
    s_st.utt_peak_db = -90.0f;
    if (cur == APP_VOICE_SESSION_IDLE) s_st.session = APP_VOICE_SESSION_ACK;
    portEXIT_CRITICAL(&s_lock);

    if (cur != APP_VOICE_SESSION_IDLE) {
        ESP_LOGD(TAG, "已在一轮会话里（状态 %d），忽略这次开始请求", (int)cur);
        return;
    }

    const int32_t cmd = SESS_CMD_BEGIN;
    if (xQueueSend(s_sess_q, &cmd, 0) != pdTRUE) {
        ESP_LOGW(TAG, "会话队列满 → 取消这一轮");
        portENTER_CRITICAL(&s_lock);
        s_st.session = APP_VOICE_SESSION_IDLE;
        portEXIT_CRITICAL(&s_lock);
    }
}

bool app_voice_followup_begin(void)
{
#if !APP_VOICE_FOLLOWUP_ENABLE
    return false;
#else
    if (!s_afe_ok || s_utt == NULL || s_sess_q == NULL) return false;
    if (!s_running) return false;

    /* ★停止口令挂下的"拒绝续听"：有效期内的窗口一律不开。
       用截止时刻而不是纯一次性标志 —— 命中口令后提示音可能播失败，
       那样本函数根本不会被调用，一个纯标志会一直挂着，把下一次正常回答也拒掉。 */
    {
        uint32_t until;
        portENTER_CRITICAL(&s_lock);
        until = s_followup_block_until;
        if (until != 0 && (int32_t)(voice_now_ms() - until) >= 0) {
            s_followup_block_until = 0;      /* 过期了，清掉 */
            until = 0;
        }
        portEXIT_CRITICAL(&s_lock);

        if (until != 0) {
            ESP_LOGI(TAG_WAKE, "停止口令生效中（还剩 %d ms）→ 这次不开免唤醒窗口",
                     (int32_t)(until - voice_now_ms()));
            return false;
        }
    }

    /* 已经在录/正在放应答音时不要重开（例如用户刚好在说话） */
    app_voice_session_state_t cur;
    portENTER_CRITICAL(&s_lock);
    cur = s_st.session;
    if (cur == APP_VOICE_SESSION_IDLE) {
        s_st.utt_samples = 0;
        s_st.utt_ms      = 0;
        s_st.utt_peak_db = -90.0f;
        s_st.session     = APP_VOICE_SESSION_ACK;   /* 复用 ACK：表示"正在开窗" */
    }
    portEXIT_CRITICAL(&s_lock);

    if (cur != APP_VOICE_SESSION_IDLE) {
        ESP_LOGD(TAG_WAKE, "已在会话中（状态 %d）→ 不重复开续听窗口", (int)cur);
        return false;
    }

    const int32_t cmd = SESS_CMD_BEGIN_FOLLOWUP;
    if (xQueueSend(s_sess_q, &cmd, 0) != pdTRUE) {
        ESP_LOGW(TAG_WAKE, "会话队列满 → 续听窗口没开成");
        portENTER_CRITICAL(&s_lock);
        s_st.session = APP_VOICE_SESSION_IDLE;
        portEXIT_CRITICAL(&s_lock);
        return false;
    }

    ESP_LOGI(TAG_WAKE, "播报结束 → %d ms 后开免唤醒续听窗口（%d 秒）",
             APP_VOICE_FOLLOWUP_DELAY_MS, APP_VOICE_FOLLOWUP_MS / 1000);
    return true;
#endif
}

bool app_voice_followup_active(void)
{
    return s_followup;
}

void app_voice_followup_cancel(void)
{
    const uint32_t now = voice_now_ms();
    uint32_t until = now + (uint32_t)APP_VOICE_STOP_BLOCK_MS;

    /* 0 在这里是"没有生效"的哨兵值，别让回绕把它变成 0 */
    if (until == 0) until = 1;

    bool was_followup;
    portENTER_CRITICAL(&s_lock);
    s_followup_block_until = until;
    was_followup = s_followup;
    portEXIT_CRITICAL(&s_lock);

    ESP_LOGI(TAG_WAKE, "停止口令 → 拒绝续听 %d ms（当前正在续听：%s）",
             APP_VOICE_STOP_BLOCK_MS, was_followup ? "是" : "否");
}

void app_voice_session_abort(void)
{
    app_voice_session_state_t cur;

    portENTER_CRITICAL(&s_lock);
    cur              = s_st.session;
    s_st.session     = APP_VOICE_SESSION_IDLE;
    s_st.utt_samples = 0;
    s_st.utt_ms      = 0;
    s_st.utt_peak_db = -90.0f;
    s_followup       = false;
    portEXIT_CRITICAL(&s_lock);

    /* 令牌自增：会话任务若正卡在 FOLLOWUP_DELAY / 提示音那一段，
       醒来后会发现令牌变了，不再把状态推回 LISTEN。 */
    s_sess_abort_gen++;

    ESP_LOGI(TAG_WAKE, "中止本轮聆听（原状态 %d）", (int)cur);
}

bool app_voice_last_utterance(const int16_t **pcm, uint32_t *samples)
{
    if (pcm == NULL || samples == NULL) return false;

    uint32_t n;
    portENTER_CRITICAL(&s_lock);
    n = (s_st.last_utt_samples > 0) ? (uint32_t)s_st.last_utt_samples : 0u;
    portEXIT_CRITICAL(&s_lock);

    if (n == 0 || s_utt == NULL) return false;
    *pcm     = s_utt;          /* 本轮缓存的第 0 个样本就是这一句的开头 */
    *samples = n;
    return true;
}

#else  /* APP_VOICE_SESSION_ENABLE == 0 —— 只要唤醒，不要会话窗口 */

void app_voice_session_begin(void)
{
    ESP_LOGI(TAG, "会话窗口已关闭（APP_VOICE_SESSION_ENABLE=0）→ 唤醒后只转头眨眼");
}

bool app_voice_followup_begin(void)  { return false; }   /* 没有会话窗口就谈不上续听 */
bool app_voice_followup_active(void) { return false; }
void app_voice_followup_cancel(void) {}                  /* 没有续听，自然也没什么可拒 */
void app_voice_session_abort(void)   {}

bool app_voice_last_utterance(const int16_t **pcm, uint32_t *samples)
{
    (void)pcm; (void)samples;
    return false;
}

#endif /* APP_VOICE_SESSION_ENABLE */

/* ==================== 唤醒动作（转头 + 眨眼） ==================== */

/*
 * 转头由本模块直接做（app_servo → I2C，bsp_i2c 内部有互斥，跨任务调用是安全的）；
 * 眨眼必须由 UI 任务做（屏幕/显存只有 task_ui 能碰）→ 发事件。
 *
 * ★动作放在独立的小任务里，不在 AFE 的 fetch 任务里延时：
 *   fetch 任务一旦卡住 700ms，AFE 的输出队列就会堆满，唤醒会跟着迟钝。
 */
static void voice_act_task(void *arg)
{
    (void)arg;

    while (1) {
        int32_t cmd = 0;
        if (xQueueReceive(s_act_q, &cmd, portMAX_DELAY) != pdTRUE) continue;

        /* 自检报告：由采集任务在跑到第 N 帧时投递过来，在这里打日志 ——
           本任务是优先级最低的那个，打几十行日志把 CPU 占掉也无所谓。 */
        if (cmd == VOICE_ACT_SELFCHECK) { voice_selfcheck(); continue; }

        if (cmd != 1) continue;

#if APP_VOICE_TURN_ENABLE
        if (APP_VOICE_TURN_JOINT < 1 || APP_VOICE_TURN_JOINT > BSP_SERVO_JOINT_NUM) {
            ESP_LOGW(TAG, "APP_VOICE_TURN_JOINT=%d 超出 1..%d，跳过转头",
                     APP_VOICE_TURN_JOINT, BSP_SERVO_JOINT_NUM);
            continue;
        }
        /* ★刚被唤醒时，系统可能还停在省电状态里：5V 正在爬升、舵机总线刚重新
           枚举/同步。此时立刻判"不在线"就会整个跳过 —— 现象正是
           "刚开机时转头干脆利落，用一阵子之后只眨眼/只动一半"。
           这里给最多 1 秒的缓冲：等到总线回来再做，等不到才放弃。
           代价只是动作任务（最低优先级）多等一会儿，不影响唤醒响应。 */
        for (int i = 0; i < 20 && !app_servo_online(); i++) {
            vTaskDelay(pdMS_TO_TICKS(50));
            if (i == 0) ESP_LOGI(TAG, "舵机还没上线（省电唤醒中？）→ 等一会儿再转头");
        }

        if (!app_servo_online()) {
            ESP_LOGW(TAG, "舵机不在线 → 这次只眨眼不转头");
            continue;
        }

        const bsp_servo_id_t id = (bsp_servo_id_t)(APP_VOICE_TURN_JOINT - 1);

        /* ★整套动作用动作锁串起来。以前这里是"下发 → 固定等 350ms → 下发"：
             1) 350ms 是拍脑袋的值，电机没走完就被要求掉头 → 看起来"只动一下"；
             2) 等待函数一看到队列里有新指令就提前返回 → 更容易半路掉头；
             3) 回正只是一次 I2C 写，失败没人补发 → 头停在半路，直到下次事件
                才"自己摆正"（也就是"隔好久才又摆正"）。
           现在：持锁 → 等到【实际位置】到位 → 停一下 → 回正 → 再等到位 → 放锁。 */
        if (!app_servo_motion_begin(APP_VOICE_TURN_LOCK_MS)) {
            ESP_LOGW(TAG, "另一套动作还没结束 → 这次只眨眼不转头");
            continue;
        }

        /* 基准取【实际位置】：上一轮回正若丢包，s_target 会漂，连续几次就越摆越偏。
           位置不可信时退回目标缓存（wait_arrived 会立刻认出不可信并放弃等待）。 */
        const int16_t back = app_servo_is_pos_valid(id) ? app_servo_get_pos(id)
                                                       : app_servo_get_target(id);

        /* 左右摇摆：back → 一侧 → 另一侧 → back。
           ★要和"诶"同步：应答音约 280ms，单向摆动也是几百毫秒，两者同时开始，
             听感上就是"应了一声，头也跟着摇了一下"。
           APP_VOICE_SWAY_BEATS=1 就是原来的行为：往一侧摆一下再回正（每次换边）。 */
        const int16_t dir = s_turn_right ? APP_VOICE_TURN_DEG100
                                         : -APP_VOICE_TURN_DEG100;
        s_turn_right = !s_turn_right;

        int16_t   to  = back;
        esp_err_t err = ESP_OK;

        for (int beat = 0; beat < APP_VOICE_SWAY_BEATS; beat++) {
            /* 偶数拍往 dir 那一侧，奇数拍往反方向 —— 相对【基准】取目标，
               所以两拍就是"右 25° → 左 25°"，三拍再来一次右，以此类推。 */
            const int16_t side = (beat % 2 == 0) ? dir : (int16_t)(-dir);
            to = (int16_t)(back + side);

            /* 相对摆动 + 粗夹紧：不做闭环追踪，只是"打个招呼"。
               真要做"看向声源"是一次性对准 + 死区，属于后续 DOA 转头那一节。 */
            if (to < 0)    to = 0;
            if (to > 3600) to = 3600;

            err = app_servo_set_angle(id, to);
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "第 %d 拍指令没发出去：%s", beat + 1, esp_err_to_name(err));
                break;
            }
            /* 等到位再换边，但最多等 APP_VOICE_TURN_MS(250ms)：
               位置缓存 200ms 才刷新一次，用 900ms 的全局上限会把每拍拖成秒级；
               等不到（卡住 / 位置不可信）也照样换下一拍 —— 节奏优先。 */
            (void)app_servo_wait_arrived(id, to, APP_SERVO_ARRIVE_TOL_DEG,
                                         APP_VOICE_TURN_MS);

            /* 顶点停一下：动作才有"节奏"，也给机械结构一点缓冲 */
            vTaskDelay(pdMS_TO_TICKS(APP_VOICE_TURN_HOLD_MS));
        }

        /* 回正：失败重发一次并等到位。这一步以前是"发完就不管" —— 丢一次就永久歪头。 */
        err = app_servo_set_angle(id, back);
        if (err != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(5));
            err = app_servo_set_angle(id, back);
        }
        if (err == ESP_OK) {
            /* 回正同样只给 250ms 窗口：这是整套动作的最后一段，
               用 900ms 的上限会让"摆完"变成一条长尾。 */
            (void)app_servo_wait_arrived(id, back, APP_SERVO_ARRIVE_TOL_DEG,
                                         APP_VOICE_TURN_MS);
        }

        app_servo_motion_end();

        ESP_LOGI(TAG, "J%d 摇摆 %d 拍：%d → %d → %d（0.1°）%s",
                 APP_VOICE_TURN_JOINT, APP_VOICE_SWAY_BEATS, back, to, back,
                 (err == ESP_OK) ? "" : "，★回正失败");
#endif
    }
}

/* ==================== 唤醒命中 ==================== */

static void voice_on_wake(int word_index)
{
    uint32_t n;
    portENTER_CRITICAL(&s_lock);
    s_st.wake_count++;
    s_st.last_wake_ms = (uint32_t)(esp_timer_get_time() / 1000);
    n = s_st.wake_count;
    portEXIT_CRITICAL(&s_lock);

    ESP_LOGI(TAG_WAKE, "★唤醒命中 \"%s\"（第 %u 次, wake_word_index=%d）",
             APP_VOICE_WAKE_WORD, (unsigned)n, word_index);

    /* 应答音"诶"：本地 PCM，只入队（几微秒），真正的 I2S 写在 say 任务里。
       ★必须放在会话开始【之前】：会话任务会先等它播完再开录音，
         否则句首会把这声"诶"一起录进去（见 voice_session_task）。
       ★和转头同时发出：两个任务各自排队，动作任务那边第一拍几百毫秒，
         刚好和 280ms 的"诶"压在一起 —— 这就是"应声 + 摇头"的同步感。 */
#if APP_VOICE_SAY_ENABLE
    if (!app_say_play(APP_SAY_EI)) {
        ESP_LOGW(TAG_WAKE, "应答音没播出去（正在播 / 队列满）→ 这声\"诶\"跳过");
    }
#endif

    /* 会话窗口：应答音 → 听一句 → 结束音。
       ★这里只【发起】：提示音与录音分别在会话任务/采集任务里做，本函数立即返回，
         绝不能因为放提示音或录音把 fetch 任务卡在那里（它一卡，唤醒就变迟钝）。 */
    app_voice_session_begin();

    /* 动作：不阻塞 fetch 任务，丢给动作任务。
       ★队列满 = 正在演一条长动作（扭一扭/伸懒腰要 2~3 秒）。此时"我刚被叫醒"
         比"把上个表演演完"更重要：清掉排队中的旧动作，只保留这次转头。
         体验上"喊了没反应"比"表演被打断"糟得多。 */
    const int32_t cmd = 1;
    if (xQueueSend(s_act_q, &cmd, 0) != pdTRUE) {
        xQueueReset(s_act_q);
        if (xQueueSend(s_act_q, &cmd, 0) != pdTRUE) {
            ESP_LOGW(TAG_WAKE, "动作队列异常，本次只眨眼");
        } else {
            ESP_LOGI(TAG_WAKE, "动作队列满 → 丢掉排队的旧动作，优先本次转头");
        }
    }

    /* 屏幕：眨眼 + 换表情（UI 任务执行） */
    app_evt_send_simple(EV_VOICE_WAKE, n, 0);
}

/* ==================== AFE 采集 / 输出 ==================== */

/*
 * 量 AFE【输出】的电平，用来判断 AEC 到底消掉了多少。
 *
 * 为什么值得每帧算一次：
 *   麦克风里既有"人说话"也有"喇叭的声音"，两者混在一起是看不见的。
 *   但 AFE 的输出是【回声消除 + 降噪之后】的结果，于是
 *       麦克风原始电平 - AFE 输出电平 = 被消掉的部分
 *   放音时这个差值就是回声抑制量；不放音时它应该接近 0（没回声可消）。
 *   没有 AEC 时，喇叭放的声音会原样留在输出里 → 这个差值≈0。
 *
 * ★口径提醒：这个数是 AEC + NLP（非线性残留抑制）+ NS（降噪）的【总和】。
 *   想单独看 AEC 的功劳，把 APP_VOICE_AEC_ENABLE 关掉再跑一次 `voice echo` 对比。
 */
static void voice_measure_afe_out(const afe_fetch_result_t *res)
{
    if (res->data == NULL || res->data_size <= 0) return;
    const int n = res->data_size / (int)sizeof(int16_t);
    if (n <= 0) return;

    /* ★用 int64 而不是 double 累加：S3 的 FPU 只有单精度，double 运算是软件模拟，
       每帧 512 个样本就是几万个周期的纯开销 —— 而这段代码跑在 fetch 任务里，
       fetch 一慢，AFE 的 FEED 缓冲就满。平方和最大 512×32768² ≈ 5.5e11，int64 装得下。 */
    int64_t sum = 0;
    for (int i = 0; i < n; i++) {
        const int32_t v = res->data[i];
        sum += (int64_t)v * v;
    }
    const float out_db = (sum < 1)
                       ? -90.0f
                       : 10.0f * log10f((float)sum / (float)n / (32768.0f * 32768.0f));

    const bool playing = bsp_audio_is_playing();

    portENTER_CRITICAL(&s_lock);
    s_st.playing    = playing;
    s_st.afe_out_db = out_db;
    /* 抑制量只在放音时有意义：不放音时两边量的是同一个环境声，差值本来就≈0 */
    const float mic = (s_st.mic_live_l_db > s_st.mic_live_r_db)
                    ? s_st.mic_live_l_db : s_st.mic_live_r_db;
    s_st.aec_att_db = playing ? (mic - out_db) : 0.0f;
    portEXIT_CRITICAL(&s_lock);
}

static void voice_feed_task(void *arg)
{
    (void)arg;

    uint32_t last_over_ms = 0;      /* "加工超预算"告警的限流时刻 */

    while (1) {
        if (!s_running) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }

        size_t got = 0;
        const esp_err_t err = bsp_audio_read_stereo(s_l, s_r, (size_t)s_chunk,
                                                   &got, VOICE_READ_TIMEOUT);
        if (err != ESP_OK || got == 0) {
            portENTER_CRITICAL(&s_lock);
            s_st.feed_errs++;
            portEXIT_CRITICAL(&s_lock);
            ESP_LOGW(TAG, "读麦克风失败：%s（got=%u）", esp_err_to_name(err), (unsigned)got);
            vTaskDelay(pdMS_TO_TICKS(100));   /* 别把日志刷爆 */
            continue;
        }

        /* ★这一帧的"加工时间"从读完之后开始算：量电平 → 装交错帧 → feed()。
           feed() 里面是【同步】的 AEC/SE/VAD/WakeNet（有栈回溯为证），
           所以这个数就是"一帧 64ms 的音频，我们花了多少 ms 去处理"：
           一旦超过 64ms，流水线必然越来越落后，谁也救不回来。 */
        const uint32_t t_proc_us = (uint32_t)esp_timer_get_time();

        /* 先量电平：量的是【原始 PCM】，AFE 内部的 AGC/NS 不影响这里。
           它还返回"更响的那一路"，单麦模式下靠它挑出真正接了麦的通道 */
        const int live_ch = voice_meter(s_l, s_r, (int)got);
        const int16_t *live = (live_ch == 0) ? s_l : s_r;

        /* 播放参考（AEC 用）：取"此刻应在空气中"的那一段。
           ★没在放音 / 参考没启用时它返回全 0 —— 等价于"没有回声"，
             AEC 退化成直通，既不影响唤醒，也绝不会拿陈旧参考去削人声。 */
        const bool ref_ok = (s_nch >= 3);
        if (ref_ok) {
            memset(s_ref, 0, sizeof(int16_t) * (size_t)s_chunk);
            if (got) (void)bsp_audio_ref_read(s_ref, got);   /* 失败就保持全 0 */
        }

        /* 按通道数装配一帧（AFE 要的是【通道交错】：ch0[0] ch1[0] ch0[1] ch1[1] …）
         * 通道约定由 INPUT_FORMAT 决定：前几路是麦克风，【最后一路】是播放参考。
         *
         * ★单麦（MIC_NUM==1）：把【有信号的那一路复制进每个麦克风通道】。这样
         *   ① 不存在"一路恒 0"把阵列处理坑死的问题；
         *   ② 两路完全一致 → 波束成形退化成相干叠加（+6dB）；
         *   ③ AFE 挑哪一路做输出都拿得到声音，与 L/R 跳线无关。 */
        const int mic_slots = ref_ok ? (s_nch - 1) : s_nch;   /* 最后一路留给参考 */
        for (size_t i = 0; i < (size_t)s_chunk; i++) {
            int16_t   *p    = &s_in[i * s_nch];
            const bool have = (i < got);

            if (APP_VOICE_MIC_NUM <= 1) {
                const int16_t v = have ? live[i] : 0;
                for (int c = 0; c < mic_slots; c++) p[c] = v;
            } else {
                p[0] = have ? s_l[i] : 0;
                if (mic_slots >= 2) p[1] = have ? s_r[i] : 0;
            }
            if (ref_ok) p[mic_slots] = s_ref[i];
        }

        /* ★feed() 的返回值必须看：AFE 内部的 FEED 环形缓冲只有几帧深，
           fetch 一侧一落后，这里就返回 -1 并把这一帧【静默丢掉】——
           串口上那句 "Ringbuffer of AFE(FEED) is full, Please use fetch() to read data..."
           就是它的告警。以前忽略返回值，丢帧只能靠 esp-sr 自己那行 W 猜。 */
        const int fed = s_afe->feed(s_afe_data, s_in);

        const uint32_t proc_ms = ((uint32_t)esp_timer_get_time() - t_proc_us) / 1000u;

        portENTER_CRITICAL(&s_lock);
        s_st.feed_blocks++;
        if (fed < 0) s_st.feed_drops++;
        s_st.feed_proc_ms = proc_ms;
        if (proc_ms > s_st.feed_proc_max_ms) s_st.feed_proc_max_ms = proc_ms;
        const uint32_t nb     = s_st.feed_blocks;
        const uint32_t drops  = s_st.feed_drops;
        const uint32_t budget = s_st.feed_budget_ms;
        const bool     over   = (budget != 0u && proc_ms > budget);
        if (over) s_st.feed_over_budget++;
        portEXIT_CRITICAL(&s_lock);

        /* 超预算就说明"这一帧算不完"，但别每帧都喊（丢帧数为 0 时按次数限流会失效）：
           改成 1 秒最多一条。 */
        if (over) {
            const uint32_t t = voice_now_ms();
            if (t - last_over_ms >= 1000u) {
                last_over_ms = t;
                ESP_LOGW(TAG, "单帧加工 %u ms > 预算 %u ms → AFE 流水线追不上实时"
                              "（AEC/SE/WakeNet 吃满了这个核），丢帧 %u 次",
                         (unsigned)proc_ms, (unsigned)budget, (unsigned)drops);
            }
        }

        /* 开跑约 5 秒后自动打一份自检报告（只打一次，不刷屏）。
           ★丢给动作任务去打：十几行日志走 UART 要 100ms 以上，在本任务里打
             等于主动停采 100ms（I2S 的 DMA 绕圈丢声，恢复后还会突发补喂几帧，
             正好把 AFE 的 FEED 缓冲顶满）。 */
        if (nb == VOICE_SELFCHECK_BLOCKS) {
            const int32_t c = VOICE_ACT_SELFCHECK;
            (void)xQueueSend(s_act_q, &c, 0);   /* 队列满就跳过，绝不在采集任务里等 */
        }
    }
}

static void voice_fetch_task(void *arg)
{
    (void)arg;

    uint32_t last_ret_us  = 0;
    uint32_t last_warn_ms = 0;
    uint32_t null_run     = 0;      /* 当前连续"空手而归"的次数 */

    while (1) {
        if (!s_running) { vTaskDelay(pdMS_TO_TICKS(20)); last_ret_us = 0; null_run = 0; continue; }

        afe_fetch_result_t *res = s_afe->fetch_with_delay(s_afe_data, pdMS_TO_TICKS(200));
        if (res == NULL) {
            /* ★空手而归 ≠ "fetch 任务慢"：每次都要等满 200ms 才返回 NULL，
               说明 AFE 内部的 DSP 流水线【一个输出帧都没产】——问题在产数据那一侧。
               连续 5 次（≈1 秒）还在空转，就是彻底卡死（实测会一直卡到重启）。 */
            null_run++;
            portENTER_CRITICAL(&s_lock);
            s_st.fetch_nulls++;
            portEXIT_CRITICAL(&s_lock);

            if (null_run == 5u || (null_run != 0u && (null_run % 25u) == 0u)) {
                ESP_LOGW(TAG, "AFE 连续 %u 次没吐出数据（每次等 200ms）→ "
                              "DSP 流水线卡住了，唤醒此刻是死的",
                         (unsigned)null_run);
            }
            continue;
        }
        null_run = 0;

        /* ---- "喂进去的到底有没有被及时取走"的量化证据 ----
           正常节奏：两次 fetch 的间隔 = 一帧（32ms）。这个间隔一旦变大，
           就说明本任务被别的活挤住了；间隔一长，AFE 的 FEED 缓冲立刻顶满，
           然后就是那句 "Ringbuffer of AFE(FEED) is full" + 采集数据被丢。
           ★所以这一项（而不是 CPU 占用率）才是判断"要不要削负载"的直接依据。 */
        const uint32_t now_us   = (uint32_t)esp_timer_get_time();
        const uint32_t frame_ms = s_frame_ms ? s_frame_ms : 32u;
        uint32_t gap_ms = 0;
        if (last_ret_us != 0) gap_ms = (now_us - last_ret_us) / 1000u;
        last_ret_us = now_us;

        const bool late = (gap_ms > frame_ms * 2u);

        portENTER_CRITICAL(&s_lock);
        s_st.fetch_blocks++;
        s_st.fetch_gap_ms = gap_ms;
        if (gap_ms > s_st.fetch_max_gap_ms) s_st.fetch_max_gap_ms = gap_ms;
        if (late) s_st.fetch_late++;
        s_st.ringbuf_pct = res->ringbuff_free_pct;
        const app_voice_session_state_t sess = s_st.session;
        portEXIT_CRITICAL(&s_lock);

        if (late) {
            const uint32_t t = voice_now_ms();
            if (t - last_warn_ms >= 1000u) {      /* 每秒最多一条，别把串口刷爆 */
                last_warn_ms = t;
                ESP_LOGW(TAG, "fetch 迟到：本次间隔 %u ms（正常一帧 %u ms）→ "
                              "AFE 缓冲顶不住会开始丢采集数据",
                         (unsigned)gap_ms, (unsigned)frame_ms);
            }
        }

        /* ---- AEC 验收用电平（每帧算一次，代价可忽略）---- */
        voice_measure_afe_out(res);

        /* ---- 会话录音：把 AFE 的增强单路输出攒成一句话（句尾由 VAD 判） ----
           ★放在唤醒判断【之前】：这一帧的 res->data 只活到下一次 fetch，
             先录下来再处理唤醒，免得被后面任何 return 漏掉。 */
        if (sess == APP_VOICE_SESSION_LISTEN) voice_session_feed(res);

        /* WAKENET_DETECTED 才是"命中"；WAKENET_CHANNEL_VERIFIED(-1) 只是通道确认 */
        if (res->wakeup_state == WAKENET_DETECTED) {
            voice_on_wake(res->wake_word_index);
        } else if (res->wakeup_state != WAKENET_NO_DETECT) {
            /* 非 0 非 1 的状态（如通道确认）也打出来：
               "接近命中"的 frames 是判断"喊得对不对"的最直接证据 */
            ESP_LOGD(TAG, "AFE 状态=%d（非命中）word_index=%d",
                     (int)res->wakeup_state, res->wake_word_index);
        }
    }
}

/* ==================== 对外接口 ==================== */

void app_voice_get_stats(app_voice_stats_t *out)
{
    if (!out) return;
    portENTER_CRITICAL(&s_lock);
    *out = s_st;
    portEXIT_CRITICAL(&s_lock);
}

void app_voice_clear_peak(void)
{
    portENTER_CRITICAL(&s_lock);
    s_st.mic_peak_l_db = -90.0f;
    s_st.mic_peak_r_db = -90.0f;
    s_st.mic_peak_ms   = 0;
    portEXIT_CRITICAL(&s_lock);
    ESP_LOGI(TAG, "峰值保持已清零（现在说一句话，再看 voice st）");
}

void app_voice_trigger_action(void)
{
    const int32_t cmd = 1;
    if (xQueueSend(s_act_q, &cmd, 0) != pdTRUE) {
        ESP_LOGW(TAG, "动作队列忙，忽略");
        return;
    }
    app_evt_send_simple(EV_VOICE_WAKE, 0, 0);
    ESP_LOGI(TAG, "手动触发唤醒动作（转头 + 眨眼）");
}

bool app_voice_is_running(void) { return s_running && s_afe_ok; }

void app_voice_pause(void)
{
    if (!s_running) return;
    s_running = false;

    portENTER_CRITICAL(&s_lock);
    s_st.running = false;
    s_st.session = APP_VOICE_SESSION_IDLE;   /* 暂停时半截的会话直接作废，别留着状态 */
#if APP_VOICE_SESSION_ENABLE
    s_followup = false;                      /* 续听窗口也一起作废 */
#endif
    portEXIT_CRITICAL(&s_lock);

    vTaskDelay(pdMS_TO_TICKS(60));      /* 给采集任务收尾 */
    app_mic_resume();                   /* I2S1 交还给 app_mic */
    ESP_LOGI(TAG, "语音前端已暂停（I2S1 已还给 app_mic，[MIC] 页可继续用）");
}

void app_voice_resume(void)
{
    if (!s_tasks_up || s_running || !s_afe_ok) return;

    app_mic_pause();                    /* 单一采集者：AFE 收回 I2S1 */

    /* ★恢复前把 AFE 的环缓冲清干净（此时采集/取数任务都还在 20ms 空转里）：
       暂停期间 I2S 的 DMA 里积的是几秒前的旧音频；如果流水线在暂停前就已经
       落后，这些残留帧会让它一直追不上（FEED 满了就丢数据 → 唤醒失灵）。
       清完再从"此刻"开始，等价于给 DSP 一次重新对齐的机会；
       `voice off` → `voice on` 也就成了不用重启的复位手段。 */
    if (s_afe && s_afe_data && s_afe->reset_buffer) {
        (void)s_afe->reset_buffer(s_afe_data);
    }

    s_running = true;

    portENTER_CRITICAL(&s_lock);
    s_st.running = true;
    portEXIT_CRITICAL(&s_lock);
    ESP_LOGI(TAG, "语音前端已恢复");
}

esp_err_t app_voice_start(void)
{
    if (s_tasks_up) { app_voice_resume(); return ESP_OK; }

#if !APP_VOICE_ENABLE
    ESP_LOGI(TAG, "语音前端已关闭（APP_VOICE_ENABLE=0）");
    return ESP_OK;
#else
    memset(&s_st, 0, sizeof(s_st));
    s_st.wake_word    = APP_VOICE_WAKE_WORD;
    s_st.wake_model   = APP_VOICE_WAKE_MODEL;
    s_st.turn_enable  = (APP_VOICE_TURN_ENABLE != 0);
    s_st.turn_joint   = APP_VOICE_TURN_JOINT;

    /* ★memset 之后 dBFS 是 0.0 = 满量程！必须手动压到地板，
       否则自检会把"一个样本都没有"误报成"信号很强" */
    s_st.mic_live_l_db = s_st.mic_live_r_db = -90.0f;
    s_st.mic_peak_l_db = s_st.mic_peak_r_db = -90.0f;
    s_st.utt_peak_db   = -90.0f;
    s_st.last_utt_ms   = -1;         /* -1 = 还没录到过任何一句（memset 会给 0） */

    /* ---- 1. I2S1 所有权：先请 app_mic 让位（单一采集者原则） ---- */
    app_mic_pause();
    if (bsp_audio_in_init() != ESP_OK) {
        ESP_LOGW(TAG, "I2S1 打不开 → 语音前端降级（I2S1 还给 app_mic）");
        app_mic_resume();
        return ESP_OK;
    }

    /* ---- 1b. 播放参考回灌（AEC 的前提）----
       ★必须【先开参考，再决定输入格式】：
         参考拿不到（bsp_audio 的缓冲没分配成功）时，喂 "MMR" 只会让 AEC
         拿到一路全 0 的参考 —— 白占资源还看不出问题。所以这里直接退回 "MM"。 */
    const char *fmt = APP_VOICE_INPUT_FORMAT;
#if APP_VOICE_AEC_ENABLE
    if (bsp_audio_ref_enable(true) == ESP_OK) {
        bsp_audio_set_ref_delay_ms(APP_VOICE_REF_DELAY_MS);
        ESP_LOGI(TAG, "AEC 参考回灌已开启：取音延迟 %.1f ms（0 = 用最新写入的样本）",
                 (double)bsp_audio_get_ref_delay_ms());
    } else {
        fmt = "MM";
        ESP_LOGE(TAG, "★AEC 参考回灌不可用（bsp_audio 的参考缓冲没分配成功）→ "
                      "本次退回 \"MM\"：没有回声消除，喇叭一出声就会被当成"
                      "\"有人在说话\"（自唤醒/录进自己的声音）");
    }
#else
    ESP_LOGI(TAG, "AEC 已关闭（APP_VOICE_AEC_ENABLE=0）→ 输入格式 %s，无回声消除；"
                  "做 TTS 播报前应当打开", fmt);
#endif
    s_st.input_format = fmt;
    s_st.ref_on       = bsp_audio_ref_is_enabled();
    s_st.ref_delay_ms = bsp_audio_get_ref_delay_ms();

    /* ---- 2. 从 model 分区加载模型 ---- */
    s_models = esp_srmodel_init("model");
    if (s_models == NULL) {
        ESP_LOGE(TAG, "打不开 model 分区 —— 检查 partitions.csv 里是否有 "
                      "`model` 这一行，以及烧录时是否下载了 srmodels.bin");
        app_mic_resume();
        return ESP_OK;
    }

    const char *wn = esp_srmodel_filter(s_models, ESP_WN_PREFIX, NULL);
    if (wn == NULL) {
        ESP_LOGE(TAG, "model 分区里没有唤醒词模型 —— 在 menuconfig 里勾一个唤醒词"
                      "（SR_WN_*），重新编译会自动把 srmodels.bin 打进 model 分区");
        app_mic_resume();
        return ESP_OK;
    }
    ESP_LOGI(TAG, "model 分区里的唤醒词模型：%s", wn);

    /* ---- 3. AFE 配置与创建 ---- */

    /* 先用公开的解析函数自检一遍格式串：格式串写错（比如 "M"）不会报错，
       只会让 mic_num/ref_num 与接线不符，运行期的表现是"一次都唤不醒"。
       能在这里拦住，就别等它到运行期。 */
    afe_pcm_config_t probe;
    memset(&probe, 0, sizeof(probe));
    if (!afe_parse_input_format(fmt, &probe)) {
        ESP_LOGE(TAG, "AFE 不认这个输入格式串 \"%s\"（合法写法如 \"MM\" / \"MR\" / \"MMR\" / \"MMNR\"）",
                 fmt);
        app_mic_resume();
        return ESP_OK;
    }

    /* ★模式选择决定算力占用：
         HIGH_PERF 用 AEC3（FP32 FFT），实测单帧 90ms > 32ms 一帧的预算，
         task_vfeed 把 core0 占死、IDLE0 饿死、采集永久落后 → 唤醒/命令词全哑。
         LOW_COST 用 AEC2 + 轻量 SE，算力量级降到 1/3。 */
    const afe_mode_t afe_mode = APP_VOICE_AFE_LOW_COST ? AFE_MODE_LOW_COST
                                                       : AFE_MODE_HIGH_PERF;
    afe_config_t *cfg = afe_config_init(fmt, s_models, AFE_TYPE_SR, afe_mode);
    ESP_LOGI(TAG, "AFE 模式：%s", APP_VOICE_AFE_LOW_COST ? "LOW_COST（省算力）"
                                                        : "HIGH_PERF（AEC3，吃 CPU）");
    if (cfg == NULL) {
        ESP_LOGE(TAG, "afe_config_init 失败（输入格式 \"%s\" 可能不被接受）", fmt);
        app_mic_resume();
        return ESP_OK;
    }

    /* ★先摆清事实（栈回溯实测）：afe_feed() 里【同步】跑着整条 DSP 链路 ——
         esp_afe_sr_2mic.c:674 → esp_aec.c:59 → esp_aec3_dlfft_fp32.c:145 → dl_rfft_f32_run
       也就是说 AEC 的 FFT 是在调用者（task_vfeed）里算的，并不存在一个
       "AFE 内部 DSP 任务"可以把优先级调高。这两个字段只影响 esp-sr 可能另建的
       SE 任务，放 core1 不会跟采集抢核，留着无害。 */
    cfg->afe_perferred_core     = 1;
    cfg->afe_perferred_priority = 5;

    /* 把 AFE 对输入格式的【实际解析结果】打出来。这一步很值：
       格式串写错（比如把 "MM" 写成 "MMR"）不会报错，只会让 mic_num/ref_num
       与接线不符 —— 那种错误在运行期的表现是"永远唤不醒"，很难查。 */
    ESP_LOGI(TAG, "AFE 输入格式 \"%s\" → 麦克风 %d 路 + 参考 %d 路（共 %d 路），采样率 %d",
             fmt, cfg->pcm_config.mic_num, cfg->pcm_config.ref_num,
             cfg->pcm_config.total_ch_num, cfg->pcm_config.sample_rate);

    /* 通道数必须与本板实际接的麦克风对上。单麦配了 "MM" 是"能跑但很蠢"的错
       （阵列处理会被那路静音拖垮），所以这里只允许 1 或 2，并把不匹配的风险讲清楚 */
    if (cfg->pcm_config.mic_num < 1 || cfg->pcm_config.mic_num > 2) {
        ESP_LOGE(TAG, "AFE 解析出 %d 路麦克风，本板只支持 1 路（单麦）或 2 路（双麦）—— "
                      "APP_VOICE_INPUT_FORMAT(\"%s\") 写错了",
                 cfg->pcm_config.mic_num, APP_VOICE_INPUT_FORMAT);
        afe_config_free(cfg);
        app_mic_resume();
        return ESP_OK;
    }
    if (APP_VOICE_MIC_NUM <= 1) {
        ESP_LOGI(TAG, "单麦模式：把【有信号的那一路】复制进 %d 个通道再喂给 AFE"
                      "（等效相干叠加，且与 L/R 跳线无关）", cfg->pcm_config.mic_num);
    }

    /* 唤醒词判决模式：wn10 系支持激进模式，命中率明显更高 */
    cfg->wakenet_mode = APP_VOICE_WN_AGGRESSIVE ? DET_MODE_95 : DET_MODE_90;
    ESP_LOGI(TAG, "唤醒词判决模式：%s",
             (cfg->wakenet_mode == DET_MODE_95) ? "DET_MODE_95 激进（模型走 PSRAM）"
                                                : "DET_MODE_90 常规");

    /* 没有参考通道就不做回声消除。
       有参考（"MMR"）时 afe_config_init 默认就会把 aec_init 打开，这里只做兜底。 */
    if (cfg->pcm_config.ref_num <= 0) {
        cfg->aec_init = false;
        ESP_LOGW(TAG, "无参考通道 → 关闭 AEC（喇叭放音时会被当成有人在说话，"
                      "TTS 播报前必须先打开 APP_VOICE_AEC_ENABLE）");
    } else if (!cfg->aec_init) {
        cfg->aec_init = true;
        ESP_LOGW(TAG, "AFE 默认没打开 AEC，但输入里有参考通道 → 由我们打开");
    }

#if APP_VOICE_AEC_ENABLE && (APP_VOICE_AEC_FILTER_LEN > 0)
    /* 滤波器长度决定它能"学"出多大的延迟。我们的参考会超前真实回声 0~90ms
       （TX 的 DMA 队列深度），这段超前全靠它学出来，所以留够余量。 */
    cfg->aec_filter_length = APP_VOICE_AEC_FILTER_LEN;
    ESP_LOGI(TAG, "AEC 滤波器长度 = %d（单位≈16ms，越大越吃算力）",
             cfg->aec_filter_length);
#endif
    if (cfg->aec_init) {
        ESP_LOGI(TAG, "AEC 已启用：模式=%d 滤波器=%d 残留抑制级别=%d"
                      "（抑制量用 `voice echo 6` 实测）",
                 (int)cfg->aec_mode, cfg->aec_filter_length, (int)cfg->aec_nlp_level);
    }

    /* 波束成形/降噪开关。★有一路麦没信号时必须关掉它：
       两麦阵列里一路没数据 → 固定波束会把声音抵消，"喊很多次才醒一次" */
    cfg->se_init = (APP_VOICE_SE_ENABLE != 0);
    if (!cfg->se_init) {
        ESP_LOGW(TAG, "SE（波束成形）已关闭 —— WakeNet 只用单路数据，"
                      "若左右麦都好，灵敏度反而会下降，记得做完对比再决定");
    }

#if APP_VOICE_SESSION_ENABLE
    /* 会话窗口靠 VAD 判"说完了"。
       ★这里【不强开】VAD：AFE_TYPE_SR 默认一般会开，但不同模型组合下不保证；
         万一没开，强行打开有让 create_from_config 失败的风险（那就连唤醒都没了）。
         所以只告警，运行期由 voice_res_is_speech() 退回能量门限兜底。 */
    if (cfg->vad_init) {
        cfg->vad_min_speech_ms = APP_VOICE_MIN_SPEECH_MS;   /* 要求 > 32 ms */
        cfg->vad_min_noise_ms  = APP_VOICE_END_SILENCE_MS;  /* 要求 > 64 ms */
        ESP_LOGI(TAG, "会话窗口：用 AFE 的 VAD 判句尾（最短语句 %d ms，尾静音 %d ms，"
                      "最长录音 %d ms）",
                 cfg->vad_min_speech_ms, cfg->vad_min_noise_ms, APP_VOICE_MAX_UTT_MS);
    } else {
        ESP_LOGW(TAG, "AFE 没启用 VAD → 会话窗口退回【能量门限 %.1f dBFS】判句尾"
                      "（能跑，但对噪声不如 VAD 稳）；要更好的效果就在 menuconfig 里选一个 VAD 模型",
                 (double)APP_VOICE_VAD_DBFS);
    }
#endif

    s_afe = esp_afe_handle_from_config(cfg);
    if (s_afe == NULL) {
        ESP_LOGE(TAG, "esp_afe_handle_from_config 失败");
        afe_config_free(cfg);
        app_mic_resume();
        return ESP_OK;
    }

    /* ★把 AFE 自己决定的模块开关打出来。wakenet_init==false 是"永远唤不醒"的
       头号原因（模型没选/没进 model 分区），这种错必须一眼看见，不能靠猜 */
    ESP_LOGI(TAG, "AFE 模块：唤醒词=%s(%d) AEC=%d SE=%d NS=%d VAD=%d AGC=%d",
             cfg->wakenet_model_name ? cfg->wakenet_model_name : "无",
             (int)cfg->wakenet_init, (int)cfg->aec_init, (int)cfg->se_init,
             (int)cfg->ns_init, (int)cfg->vad_init, (int)cfg->agc_init);
    if (!cfg->wakenet_init) {
        ESP_LOGE(TAG, "★AFE 没有启用唤醒词 → 永远唤不醒。"
                      "检查 menuconfig 里 SR_WN_* 勾了哪个、以及 model 分区是否烧了 srmodels.bin");
    }

    /* ★诊断：如果这里就已经"损坏"，说明元凶在 create 之前（即更早的启动阶段），
       这一行不改，create 内部第一次 malloc 就会踩到残骸并断言 */
    HP_DIAG(TAG, "AFE create 前");
    s_afe_data = s_afe->create_from_config(cfg);
    HP_DIAG(TAG, "AFE create 后");
    if (s_afe_data == NULL) {
        ESP_LOGE(TAG, "AFE 创建失败 —— 多半是内部 RAM/PSRAM 不够，"
                      "或唤醒词模型与芯片不匹配");
        afe_config_free(cfg);
        app_mic_resume();
        return ESP_OK;
    }

    s_chunk = s_afe->get_feed_chunksize(s_afe_data);
    s_nch   = s_afe->get_feed_channel_num(s_afe_data);

    /* 一帧音频的时长 = 加工时间的硬预算（1024 样本 = 64ms）。
       超出这个数，AFE 流水线就永远追不上实时 —— 这是"唤不醒"的机械原因。 */
    s_st.feed_budget_ms = (uint32_t)((int64_t)s_chunk * 1000 / BSP_AUDIO_SAMPLE_RATE);

    ESP_LOGI(TAG, "AFE 就绪：feed %d 样本/帧 × %d 通道（每帧 %u ms 预算），fetch %d 样本/帧",
             s_chunk, s_nch, (unsigned)s_st.feed_budget_ms,
             s_afe->get_fetch_chunksize(s_afe_data));

    /* ★通道数必须与格式串解析出来的一致（麦克风 + 参考）。
       不一致说明格式串与实际接线/喂法不符，这种错误在运行期表现为"永远唤不醒"，
       不如在这里直接拦住。 */
    const int want_ch = cfg->pcm_config.mic_num + cfg->pcm_config.ref_num;
    if (s_nch != want_ch) {
        ESP_LOGE(TAG, "AFE 期望 %d 通道，但按 \"%s\" 装配出来的是 %d 路"
                      "（麦克风 %d + 参考 %d）—— 格式串与实际喂法不符",
                 s_nch, fmt, want_ch, cfg->pcm_config.mic_num, cfg->pcm_config.ref_num);
        s_afe->destroy(s_afe_data);
        s_afe_data = NULL;
        afe_config_free(cfg);
        app_mic_resume();
        return ESP_OK;
    }
    const bool have_ref = (cfg->pcm_config.ref_num > 0);
    if (have_ref && !bsp_audio_ref_is_enabled()) {
        ESP_LOGE(TAG, "★输入里有参考通道，但 bsp_audio 的参考回灌没开 —— "
                      "AEC 拿到的会是一路全 0，等于没做，先查 bsp_audio 的分配日志");
    }

    /* ---- 4. 缓冲与任务 ----
     * ★★ 内存账（踩过的坑，别改回去）★★
     *   内部 RAM 在开机阶段就被这几家分完了：
     *     屏幕 framebuffer  108800 B（gfx.c 优先 MALLOC_CAP_DMA|INTERNAL）
     *     AFE 内部缓冲     几十 KB
     *   之前这 4 块缓冲（2K+2K+6K+2K ≈ 12KB）全要内部 RAM，实测在第 4594ms
     *   分配失败 → 整个语音前端被销毁 → 唤不醒、采集 0 帧、电平 -90dB。
     *   症状看起来像"麦克风坏了/唤醒词不对"，其实是这里没拿到内存。
     *
     * ★这四块【一块都不需要 DMA，所以一块都不该占内部 RAM】：
     *   bsp_audio_read_stereo() 的 DMA 落点是 bsp_audio 自己的 s_in_raw（内部 RAM），
     *   这里的 s_l / s_r 只是它换算完的分声道副本，s_ref 是参考副本，
     *   s_in 是 CPU 逐样本装配出来的交错帧 —— 全是 CPU 读写，放 PSRAM 完全没问题。
     *   PSRAM 有 8MB，不存在"抢不到"，这一改内部压力从 12KB 直接降到 0。 */
    const size_t chunk_bytes = sizeof(int16_t) * (size_t)s_chunk;

    s_l   = heap_caps_malloc(chunk_bytes, MALLOC_CAP_SPIRAM);
    s_r   = heap_caps_malloc(chunk_bytes, MALLOC_CAP_SPIRAM);
    s_ref = have_ref ? heap_caps_malloc(chunk_bytes, MALLOC_CAP_SPIRAM) : NULL;
    s_in  = heap_caps_malloc(sizeof(int16_t) * (size_t)s_chunk * (size_t)s_nch,
                             MALLOC_CAP_SPIRAM);

    /* PSRAM 万一没分配成功（几乎不可能），再退回内部 RAM 兜底 */
    if (s_l   == NULL) s_l   = heap_caps_malloc(chunk_bytes, MALLOC_CAP_INTERNAL);
    if (s_r   == NULL) s_r   = heap_caps_malloc(chunk_bytes, MALLOC_CAP_INTERNAL);
    if (s_in  == NULL) {
        s_in = heap_caps_malloc(sizeof(int16_t) * (size_t)s_chunk * (size_t)s_nch,
                                MALLOC_CAP_INTERNAL);
    }

    if (!s_l || !s_r || !s_in || (have_ref && !s_ref)) {
        ESP_LOGE(TAG, "采集缓冲分配失败（每帧约 %d B × %d 路 + 双麦；"
                      "内部 RAM 剩 %u / 最大连续块 %u）",
                 s_chunk * 2, s_nch,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
        if (s_l)   { heap_caps_free(s_l);   s_l = NULL; }
        if (s_r)   { heap_caps_free(s_r);   s_r = NULL; }
        if (s_ref) { heap_caps_free(s_ref); s_ref = NULL; }
        if (s_in)  { heap_caps_free(s_in);  s_in = NULL; }
        s_afe->destroy(s_afe_data);
        s_afe_data = NULL;
        afe_config_free(cfg);
        app_mic_resume();
        return ESP_ERR_NO_MEM;
    }

    /* 深度 8：连续喊几条命令时不再丢。原先是 2，队列一满新动作就掉，
       表现就是"屏幕有反应、电机没动"。 */
    s_act_q = xQueueCreate(8, sizeof(int32_t));
    if (s_act_q == NULL) {
        ESP_LOGE(TAG, "动作队列创建失败");
        s_afe->destroy(s_afe_data);
        s_afe_data = NULL;
        afe_config_free(cfg);
        app_mic_resume();          /* ★不能忘了把 I2S1 还回去，否则麦克风彻底哑掉 */
        return ESP_ERR_NO_MEM;
    }

#if APP_VOICE_SESSION_ENABLE
    /* ---- 4b. 会话窗口：录音缓冲（PSRAM）+ 会话任务 ----
       ★这一路按【可选增强】处理：分配失败就降级成"仅唤醒"，绝不挡住语音前端启动
         （与 app_als 的缺件容错一致）。
         8 秒 @16kHz = 256KB，内部 RAM 放不下，必须走 PSRAM。 */
    s_fchunk   = s_afe->get_fetch_chunksize(s_afe_data);
    s_frame_ms = (s_fchunk > 0) ? (uint32_t)((int64_t)s_fchunk * 1000 / BSP_AUDIO_SAMPLE_RATE) : 0;
    s_utt_cap  = (uint32_t)BSP_AUDIO_SAMPLE_RATE * APP_VOICE_MAX_UTT_MS / 1000u;
    s_utt      = heap_caps_malloc(sizeof(int16_t) * s_utt_cap, MALLOC_CAP_SPIRAM);

    if (s_utt == NULL || s_fchunk <= 0) {
        ESP_LOGW(TAG, "会话窗口不可用（录音缓冲 %u KB 分配失败 / fetch 帧长异常 %d）"
                      "→ 只保留唤醒（`voice listen` 会提示不可用），不影响唤醒功能",
                 (unsigned)(s_utt_cap * 2u / 1024u), s_fchunk);
        if (s_utt) { heap_caps_free(s_utt); s_utt = NULL; }
    } else {
        s_sess_q = xQueueCreate(2, sizeof(int32_t));
        if (s_sess_q == NULL ||
            xTaskCreate(voice_session_task, "task_vsess", VOICE_SESS_STACK, NULL,
                        VOICE_SESS_PRIO, NULL) != pdPASS) {
            ESP_LOGW(TAG, "会话任务创建失败 → 只保留唤醒");
            if (s_sess_q) { vQueueDelete(s_sess_q); s_sess_q = NULL; }
            heap_caps_free(s_utt);
            s_utt = NULL;
        }
    }
#endif

    if (xTaskCreatePinnedToCore(voice_feed_task,  "task_vfeed", VOICE_FEED_STACK,  NULL,
                                VOICE_FEED_PRIO,  NULL, VOICE_FEED_CORE) != pdPASS ||
        xTaskCreatePinnedToCore(voice_fetch_task, "task_vfetch", VOICE_FETCH_STACK, NULL,
                                VOICE_FETCH_PRIO, NULL, VOICE_FETCH_CORE) != pdPASS ||
        xTaskCreate(voice_act_task,   "task_vact", VOICE_ACT_STACK,   NULL,
                    VOICE_ACT_PRIO,   NULL) != pdPASS) {
        ESP_LOGE(TAG, "语音任务创建失败（内存不足？）");
        s_afe->destroy(s_afe_data);
        s_afe_data = NULL;
        afe_config_free(cfg);
        app_mic_resume();
        return ESP_ERR_NO_MEM;
    }

    s_afe_ok   = true;
    s_tasks_up = true;
    s_running  = true;

    portENTER_CRITICAL(&s_lock);
    s_st.running  = true;
    s_st.afe_ok   = true;
    /* 显示"真正加载进来的"模型名（来自 model 分区），而不是配置里期望的那个 ——
       两者不一致时，一眼就能看出是"选错模型"还是"喊错词" */
    s_st.wake_model     = wn;
    s_st.mic_ch_num     = s_nch;
    s_st.wakenet_model  = cfg->wakenet_model_name;
    s_st.wakenet_init   = cfg->wakenet_init;
    s_st.aec_init       = cfg->aec_init;
    s_st.se_init        = cfg->se_init;
    s_st.ns_init        = cfg->ns_init;
    s_st.vad_init       = cfg->vad_init;
    s_st.ref_on         = bsp_audio_ref_is_enabled();
    s_st.ref_delay_ms   = bsp_audio_get_ref_delay_ms();
    s_st.afe_out_db     = -90.0f;
    s_st.last_utt_ms    = -1;      /* -1 = 还没录到过一句 */
#if APP_VOICE_SESSION_ENABLE
    s_st.session_ok     = (s_utt != NULL && s_sess_q != NULL);
#endif
    portEXIT_CRITICAL(&s_lock);

    ESP_LOGI(TAG, "语音前端已启动：唤醒词模型=%s，期望喊的是 \"%s\"",
             wn, APP_VOICE_WAKE_WORD);
#if APP_VOICE_SESSION_ENABLE
    ESP_LOGI(TAG, "会话窗口：%s（唤醒 → 应答音 → 录一句 → 结束音；"
                  "录音缓冲 %u KB 在 PSRAM）",
             s_st.session_ok ? "已启用" : "**不可用（降到只唤醒）**",
             (unsigned)(s_utt_cap * 2u / 1024u));
#endif
    ESP_LOGI(TAG, "回声消除：%s（输入 \"%s\"，参考延迟 %.1f ms）",
             s_st.aec_init ? "已启用" : "**未启用**",
             s_st.input_format, (double)s_st.ref_delay_ms);
    if (s_st.aec_init) {
        ESP_LOGI(TAG, "★验收方法：`voice echo 6` —— 播一段噪声，看"
                      "麦克风原始电平与 AFE 输出电平的差（抑制量 ≥15dB 算良好）");
    }
    ESP_LOGI(TAG, "★app_mic 已暂停（I2S1 归 AFE）。要回去看电平/DOA：voice off");
    ESP_LOGI(TAG, "★验证顺序：① `voice st` 看 feed_blocks 是否在涨（不涨就是采集问题）"
                  " ② 喊唤醒词看 wake_count ③ 转头/眨眼不对就 `voice trig` 单测动作那一半"
                  " ④ 会话窗口单独验：`voice listen`（不用喊，直接开始一轮）");
    return ESP_OK;
#endif
}
