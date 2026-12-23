/*
 * 阶段 8 · P5a：云端语音合成（阿里云 NLS 短文本合成）
 *
 * 这个文件只干两件事：
 *   ① 把一句中文包成 JSON，POST 到 /stream/v1/tts，拿回 16k 单声道 PCM
 *      （★必须是 JSON：form-urlencoded 会被网关判 "json format illegal"）
 *   ② 边收边喂 bsp_audio_write_mono()，让喇叭立刻出声
 *
 * ★为什么边收边播：
 *   60 个汉字的语音约 15~20 秒，16k/16bit 单声道就是 500KB~640KB。
 *   攒在内存里既浪费 PSRAM，也让"开口延迟"变成"整段生成完才出声"。
 *   分块播放的顺带好处：abort 时最多损失 64ms 音频。
 *
 * ★Token 复用 ASR 那一张（app_nls_token_get）：
 *   NLS 的识别与合成是同一个网关、同一套鉴权，重复换票只会多付 TLS 往返。
 *
 * ★为什么任务栈在 PSRAM：
 *   与 nls / llm 同样的理由 —— TLS 握手要几 KB，命令行任务只有 4KB。
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/idf_additions.h"   /* xTaskCreateWithCaps：指定任务栈所在的内存区 */

#include "esp_log.h"
#include "esp_err.h"
#include "esp_check.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"   /* 固定根证书失效时的兜底（第 3 次尝试用它握手） */

#include "bsp_audio.h"

#include "app_config.h"
#include "app_net.h"
#include "app_nls.h"
#include "app_text.h"     /* app_pct_encode：拼 form body 用，规则与签名一致 */
#include "app_led.h"      /* 播报时灯环转"说话"场景（非阻塞，只改状态） */
#include "app_llm.h"      /* 反向接线：DeepSeek 的回复直接在这里念出来 */
#include "app_tts.h"
#include "app_voice.h"    /* 播报期间把 AFE 让出来（APP_TTS_PAUSE_VOICE） */
#include "minimp3.h"      /* TTS 收 mp3（32kbps ≈ 4KB/s），在设备端解成 16k PCM */

static const char *TAG = "tts";

/* ★阿里云 NLS 的两条根证书（DigiCert Global Root G2 / GlobalSign Root R46），
 *   由 CMakeLists.txt 的 EMBED_TXTFILES "aliyun_ca.pem" 嵌进固件（约 3.2KB）。
 *
 * ★为什么不用 esp_crt_bundle_attach：
 *   那个 bundle 里有 100+ 条根证书，每次 TLS 握手都要把它们逐条 parse 再匹配，
 *   实测"建连+握手"稳定花 1.8 秒 —— 而一句 15 秒的播报只需要 4.4KB/s，
 *   这 1.8 秒就是"总耗时永远比音频长"的主要来源（18265 ms vs 14868 ms）。
 *   只认这两条根证书后，握手实测降到 200ms 量级。
 *
 * ★代价：阿里云换根 CA 时（不是换中间证书，中间证书由服务器随链下发，不影响）
 *   固件里的这两条会失效，表现为握手 -0x2700（证书校验失败）。
 *   届时重新抓：openssl s_client -showcert -connect <host>:443
 */
extern const char aliyun_ca_pem_start[] asm("_binary_aliyun_ca_pem_start");

#if !APP_TTS_ENABLE

esp_err_t app_tts_start(void) { return ESP_OK; }
void app_tts_get_stats(app_tts_stats_t *out) { if (out) memset(out, 0, sizeof(*out)); }
bool app_tts_speak(const char *t) { (void)t; return false; }
bool app_tts_available(void) { return false; }
void app_tts_set_rate(int hz) { (void)hz; }
int  app_tts_get_rate(void) { return 16000; }
void app_tts_set_prebuf_ms(int ms) { (void)ms; }
int  app_tts_get_prebuf_ms(void) { return 1000; }
void app_tts_set_state_cb(app_tts_state_cb_t cb) { (void)cb; }
app_tts_state_t app_tts_get_state(void) { return APP_TTS_STATE_IDLE; }
bool app_tts_is_playing(void) { return false; }
void app_tts_set_prosody(int sr, int pr) { (void)sr; (void)pr; }

#else  /* APP_TTS_ENABLE */

typedef struct {
    char     text[APP_TTS_TEXT_MAX];            /* 待合成的原文 */
    char     esc[APP_TTS_TEXT_MAX * 2 + 8];     /* JSON 转义后（最坏每个字节变两字符） */
    char     body[APP_TTS_TEXT_MAX * 2 + 560];  /* 完整 JSON 请求体（含 token 256 + 语速/语调） */
    int16_t  pcm[1024];                         /* 收流暂存：一次读最多 2KB */

    /* ---- MP3 解码（APP_TTS_FORMAT_MP3） ---- */
    mp3dec_t mp3_dec;                           /* 约 10KB，跟着 scratch 一起在 PSRAM */
    uint8_t  mp3_buf[4096];                     /* 未凑成一帧的残留字节 */
    int      mp3_len;
    int16_t  mp3_pcm[MINIMP3_MAX_SAMPLES_PER_FRAME];   /* 一帧最多 1152 样本 × 2 声道 */

    uint32_t pcm_samples;                       /* 本轮解出多少样本（算音频时长） */
    uint32_t dec_us;                            /* 本轮纯解码耗时（不含 push 等待） */
} tts_scratch_t;

static app_tts_stats_t   s_st;
static portMUX_TYPE      s_mux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_sem;
static TaskHandle_t      s_task;
static tts_scratch_t    *s_sc;     /* 唯一一份合成缓冲（收流/解码状态全在这里） */

/* ==================== 播放：收流与 I2S 解耦 ====================
 *
 * ★为什么必须解耦（"声音一卡一卡"的根因）：
 *   以前是"读到多少就写多少"，读和写串行在同一个任务里 —— 一次
 *   i2s_channel_write() 要阻塞几十毫秒，这段时间一个字节都不读；
 *   I2S 的 TX DMA 队列只有约 90ms（6 描述符 × 240 帧），只要下一包数据
 *   晚到一点点（TLS record 抖动、WiFi 抖动、被高优先级任务挤掉一次时间片），
 *   队列就放空 → 空气里出现一小段静音 → 听感就是"一卡一卡"。
 *
 * 现在：
 *   合成任务只做"收流 → 塞进环形缓冲"，收满了就等；
 *   播放任务（ttsplay）按实时节奏取 32ms 小块写 I2S。
 *   两者只通过缓冲耦合，所以数据晚到 1~2 秒也不会断音，只是缓冲变浅。
 *   代价是一块 PSRAM 缓冲和"开播前多等 1 秒"（预缓冲，吃掉第一波抖动）。
 *
 * ★全程单路串行：只有一条缓冲、一个合成任务、一个播放任务，没有任何并发。
 *
 * ★缓冲里存的永远是 16k/16bit/单声道（8k 合成时在入缓冲前就升采样好了），
 *   所以播放任务不需要知道采样率。
 */
/* ★一块 8 秒 PCM 缓冲：预缓冲最大可开到 4 秒（128000 字节），必须留出至少
 *   一倍余量，否则"等水位"会等到缓冲写满，开播前先卡死 4 秒下载。 */
#define TTS_RB_BYTES       (256 * 1024)  /* 8 秒 PCM */
#define TTS_PREBUF_BYTES   (32 * 1024)   /* 默认攒够 1.0 秒再开口（`tts prebuf` 可调） */
#define TTS_PREBUF_MIN_MS  250           /* 比这更小等于没有预缓冲 */
#define TTS_PREBUF_MAX_MS  4000          /* 4 秒 = 128000 字节，占缓冲的一半 */
#define TTS_PLAY_CHUNK     1024          /* 每次写 32ms：写小块，抖动粒度就小 */
#define TTS_PLAY_STACK     4096
#define TTS_PLAY_PRIO      4             /* 高于 UI(4)/LED(3)，低于采集(6) */
#define TTS_PLAY_CORE      1             /* ★不能放 core0：AFE 采集在那里满载（收流与播放都放这里） */

/* ★收流任务的栈：原来 10240 字节，2026-10-23 现场在"首帧 mp3 解码"那一刻
 *   报 `A stack overflow in task tts has been detected` 并复位。
 *   原因：这个任务同时扛 mbedtls 握手（水位 6~8KB）+ HTTP + 解码，
 *   10KB 只是够握手，轮不到解码。mp3 解码本身还要 3~4KB。
 *   栈在 PSRAM 里，多给 24KB 几乎不要钱，不要在栈上省。 */
#define TTS_TASK_STACK     (24 * 1024)

static uint8_t  *s_rb_mem;               /* PSRAM：唯一一条播放缓冲 */
static size_t    s_rb_cap;               /* 缓冲容量（字节） */
static volatile int s_prebuf_bytes = TTS_PREBUF_BYTES;  /* 开播前要攒多少（`tts prebuf` 可调） */
static volatile uint32_t s_rb_w;         /* 生产计数（自由递增，取模定位） */
static volatile uint32_t s_rb_r;         /* 消费计数 */
static volatile bool     s_rb_eos;       /* 生产端结束（或失败），放完就收工 */
static volatile bool     s_rb_play;      /* 播放任务还有活 */
static TaskHandle_t      s_player;

/* 本轮真正送出去的样本数（诊断"卡不卡"用：和墙钟时间一比就知道有没有掉队） */
static volatile uint32_t s_out_samples;

static void tts_rb_reset(void)
{
    s_rb_w   = 0;
    s_rb_r   = 0;
    s_rb_eos = false;
}

/* 生产端：空间不够就等（播放端在同步消耗，所以不会真等太久）。
 * ★只有一个生产者（合成任务），所以这里不需要锁。 */
static void tts_rb_push(const uint8_t *p, size_t n)
{
    while (n > 0) {
        const uint32_t used = s_rb_w - s_rb_r;
        if (used >= s_rb_cap) { vTaskDelay(pdMS_TO_TICKS(2)); continue; }

        size_t room = s_rb_cap - used;
        if (room > n) room = n;

        const size_t off   = s_rb_w % s_rb_cap;
        const size_t first = ((off + room) <= s_rb_cap) ? room : (s_rb_cap - off);
        memcpy(s_rb_mem + off, p, first);
        if (room > first) memcpy(s_rb_mem, p + first, room - first);

        s_rb_w += (uint32_t)room;
        p += room;
        n -= room;
    }
}

/* 消费端：取最多 max_samples 个样本，返回实际取到的样本数（0 = 当前没数据） */
static size_t tts_rb_pop(int16_t *dst, size_t max_samples)
{
    const uint32_t avail = s_rb_w - s_rb_r;   /* 字节 */
    if (avail < 2) return 0;

    size_t n = avail / 2;
    if (n > max_samples) n = max_samples;

    const size_t off   = s_rb_r % s_rb_cap;
    const size_t first = ((off + n * 2) <= s_rb_cap) ? n : ((s_rb_cap - off) / 2);
    memcpy(dst, s_rb_mem + off, first * 2);
    if (n > first) memcpy((uint8_t *)dst + first * 2, s_rb_mem, (n - first) * 2);

    s_rb_r += (uint32_t)(n * 2);
    return n;
}

/* 播放任务：先做预缓冲，再按实时节奏消费，生产端结束且放完就收工。
 *
 * ★预缓冲为什么是 1.0 秒：单流常比播放慢 15%，一段 3~4 秒的音频自身就带
 *   0.5~0.6 秒赤字；开播时手里只有 0.5 秒存量，段尾必断。1.0 秒正好把这部分
 *   赤字吃掉，代价是"说完话到听见第一个字"多等 0.5 秒。
 */
/* 状态机实现放在下面（要依赖 s_state_cb / s_state），播放任务先用，所以前置声明 */
static void tts_set_state(app_tts_state_t st);

static void tts_play_task(void *arg)
{
    static int16_t out[TTS_PLAY_CHUNK];
    (void)arg;

    bool sounded = false;    /* 本轮是否已经"真的出声"（PLAY 只报一次） */

    for (;;) {
        if (!s_rb_play) {
            sounded = false;                      /* 新一轮开始前复位 */
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        const uint32_t prebuf = (uint32_t)s_prebuf_bytes;
        while (!s_rb_eos && (s_rb_w - s_rb_r) < prebuf) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }

        for (;;) {
            const size_t n = tts_rb_pop(out, TTS_PLAY_CHUNK);
            if (n > 0) {
                /* ★第一帧写出去之前报 PLAY：表情/手势在这里才允许切换。
                   放在 write 之前而不是之后，是为了让"第一帧"和"变脸"同帧发生。 */
                if (!sounded) {
                    sounded = true;
                    tts_set_state(APP_TTS_STATE_PLAY);
                }
                (void)bsp_audio_write_mono(out, n, 2000);
                continue;
            }
            if (s_rb_eos) break;                  /* 收流结束且放完了 → 收工 */
            vTaskDelay(pdMS_TO_TICKS(5));         /* 缓冲干了：等下一包 */
        }

        s_rb_play = false;
    }
}

/* 在 UTF-8 字符边界上截断：阿里云对非法 UTF-8 会直接报错，
   而按字节硬切很容易把"好"切成半个字（E5 A5 BD → E5 A5）。 */
static size_t utf8_copy(char *dst, size_t cap, const char *src)
{
    if (cap == 0) return 0;

    size_t n = 0;
    while (src[n] != '\0' && n + 1 < cap) n++;

    /* 退到最后一个完整字符：n 处是"没拷进来的第一个字节" */
    if (src[n] != '\0') {                       /* 说明是被 cap 截断的 */
        size_t k = n;
        while (k > 0 && ((unsigned char)src[k - 1] & 0xC0) == 0x80) k--;  /* 退到 lead byte */
        if (k > 0) {
            const unsigned char lead = (unsigned char)src[k - 1];
            const size_t need = (lead >= 0xF0) ? 4u : (lead >= 0xE0) ? 3u : (lead >= 0xC0) ? 2u : 1u;
            if (n - (k - 1) < need) n = k - 1;  /* 尾部字符不完整 → 整个丢掉 */
        }
    }

    memcpy(dst, src, n);
    dst[n] = '\0';
    return n;
}

/* 合成失败时把响应体里的 status/message 翻成人话（TTS 的错误体与 ASR 同构） */
static void log_tts_error(const char *body, int http_code)
{
    long status = 0;
    char msg[160] = "";

    /* ★阿里云的字段大小写并不统一（ASR 是小写，TTS 的错误体见过大写），
       只认小写时就会打印出 "status=0 (无 message)" —— 等于什么都没说。 */
    if (!app_json_get_int(body, "status", &status)) {
        (void)app_json_get_int(body, "Status", &status);
    }
    if (!app_json_get_str(body, "message", msg, sizeof(msg))) {
        (void)app_json_get_str(body, "Message", msg, sizeof(msg));
    }

    ESP_LOGE(TAG, "合成被拒（HTTP %d）status=%ld %s", http_code, status,
             msg[0] ? msg : "(无 message)");

    /* ★把响应体原样打出来（截断 150 字节，非 ASCII 换 '.'）：
       解析不到 status/message 时，这是唯一能看出服务端到底回了什么的东西。
       正常音频流不会走到这里（首字节是 PCM），能出现的只有 JSON/HTML 错误页。 */
    if (body != NULL && body[0] != '\0') {
        char raw[151];
        size_t n = strlen(body);
        if (n > sizeof(raw) - 1) n = sizeof(raw) - 1;
        for (size_t i = 0; i < n; i++) {
            const unsigned char c = (unsigned char)body[i];
            raw[i] = (c >= 0x20 && c < 0x7F) ? (char)c : '.';
        }
        raw[n] = '\0';
        ESP_LOGE(TAG, "  响应体：%s", raw);
    } else {
        ESP_LOGE(TAG, "  响应体为空（服务端回了 200 但没给 body）");
    }

    if (status == 40000001 || http_code == 401) {
        ESP_LOGW(TAG, "  → Token 无效/不匹配：`nls token` 换一张（旧票可能被顶掉了）");
    } else if (status == 40000004) {
        ESP_LOGW(TAG, "  → QPS/并发超限，稍后再试");
    } else if (http_code == 403) {
        ESP_LOGW(TAG, "  → appkey 与 Token 不属于同一个项目：核对 `nls st`");
    }
}

/* 音频数据的去向：out != NULL 写文件（生成离线语音包），否则喂喇叭。
 * ★两条路径共用同一套收流/纠错逻辑：离线包和在线播报必须是同一份音频，
 *   否则"预生成"和"实时合成"听起来会不一样（音量、静音长度都可能不同）。 */
static void sink_write(FILE *out, const int16_t *pcm, size_t samples)
{
    if (out != NULL) {
        if (fwrite(pcm, sizeof(int16_t), samples, out) != samples) {
            ESP_LOGW(TAG, "写文件短写（SPIFFS 满了？）");
        }
        return;
    }
    const esp_err_t werr = bsp_audio_write_mono(pcm, samples, 2000);
    if (werr != ESP_OK) {
        /* 喇叭写失败不该中断整段：继续读完，避免连接卡在半截 */
        ESP_LOGW(TAG, "写 I2S 失败：%s（继续收流）", esp_err_to_name(werr));
    }
}

/* 收到一包 PCM 之后往哪儿送：
 *   out != NULL      → 写文件（离线包，CLI 用）
 *   s_rb_mem != NULL → 塞进环形缓冲，由播放任务按实时节奏往外写（正常路径）
 *   都没有           → 退回"直写 I2S"的老路（PSRAM 没分配成功时的兜底） */
static void out_pcm(FILE *out, const int16_t *pcm, size_t samples, tts_scratch_t *sc)
{
    if (out != NULL) { sink_write(out, pcm, samples); return; }

    /* 诊断用：真正送出去的样本数（单路，直接累加） */
    s_out_samples += (uint32_t)samples;
    if (sc != NULL) sc->pcm_samples += (uint32_t)samples;

    if (s_rb_mem != NULL) {
        tts_rb_push((const uint8_t *)pcm, samples * 2);
        return;
    }
    sink_write(NULL, pcm, samples);
}

/* ==================== MP3 码流 → PCM ====================
 *
 * ★为什么改用 mp3：
 *   阿里云 TTS 的 pcm 是 16k/16bit = 32KB/s —— 这是"喂不满就一卡一卡"的
 *   直接原因。同一句话改用 mp3 只有 32kbps ≈ 4KB/s（实测 9.8 秒音频 39KB），
 *   带宽要求降到 1/8，弱网也能喂满。
 *   代价：设备上要解一层码（minimp3，单头文件，见 minimp3_impl.c）。
 *
 * ★minimp3 是流式的：数据不够一帧时返回 0 并把 frame_bytes 置 0，
 *   剩下的字节必须留到下一包 —— 否则每个 TLS record 边界都会丢一帧。
 *
 * ★解码器只有一份（单路）：tts_mp3_begin() 在每轮开播前复位。
 */
static bool s_mp3_logged;                 /* 每次复位后只打一次解码参数，避免刷屏 */

/* 这一轮该不该要 mp3：写文件（离线包）仍用 pcm，别把离线包也变成 mp3。
 * ★可以在运行时用 `tts fmt pcm|mp3` 切，默认取 APP_TTS_FORMAT_MP3：
 *   mp3 = 4KB/s（弱网也能喂满），pcm = 32KB/s（不用解码，但吃带宽）。 */
static bool s_use_mp3 = (APP_TTS_FORMAT_MP3 != 0);

/* 合成采样率（运行时可变，`tts rate 8000|16000`）：
 *   16000 = 云端原生，mp3 ≈ 32kbps ≈ 4.4KB/s；
 *    8000 = 码率减半，mp3 ≈ 16kbps ≈ 2.2KB/s —— 这是【单路】唯一能救吞吐的旋钮：
 *           实测单流只有 2.6~4.7 KB/s 且波动极大，4.4 的需求永远踩线；
 *           需求降到 2.2 之后就再也喂不空了。
 * ★8k 的 mp3 解出来是 8kHz，而 I2S/播放链路固定 16k —— 必须在解码后
 *   把每个样本复制两遍（tts_mp3_feed 里做），否则会变成"快放 + 变调"。
 * ★服务端若不支持 8k 会照旧给 16k：日志里「mp3 解码：16000 Hz」会如实打出，
 *   那时这项设置就是无效的（但没有副作用）。 */
static int  s_rate = APP_TTS_SAMPLE_RATE;

/* ---------------- 播报状态（阶段 8 · P8） ----------------
 *
 * 三个状态之间的迁移点很关键：
 *   SYNTH  在 app_tts_speak()【入队成功】时就置位 —— 从这一刻起用户已经"说完话
 *          在等回答"，界面该给思考脸，而不是继续聆听脸。
 *   PLAY   在播放任务【第一次成功写出样本】时置位 —— 这才是"真的有声音"，
 *          表情和手势必须等这一刻，否则就比声音早 1.5~2.5 秒。
 *   IDLE   在合成任务结尾置位（含失败）。手势靠它收工，表情靠它回落。
 */
static app_tts_state_cb_t s_state_cb;
static volatile int       s_state = APP_TTS_STATE_IDLE;

/* 语速/语调：默认取 app_config.h，可按用户情绪临时改（播完自动复位） */
static volatile int s_speech_rate = APP_TTS_SPEECH_RATE;
static volatile int s_pitch_rate  = APP_TTS_PITCH_RATE;

static void tts_set_state(app_tts_state_t st)
{
    const int old = __atomic_exchange_n(&s_state, (int)st, __ATOMIC_RELAXED);
    if (old == (int)st) return;                 /* 不重复回调（播放任务会调很多次） */

    app_tts_state_cb_t cb = s_state_cb;
    if (cb != NULL) {
        cb(st);                                 /* ★回调必须几微秒内返回 */
    }
}

void app_tts_set_state_cb(app_tts_state_cb_t cb)
{
    s_state_cb = cb;
    /* 注册时补一次当前状态：注册方（app_react）可能起得比第一句播报晚 */
    cb((app_tts_state_t)__atomic_load_n(&s_state, __ATOMIC_RELAXED));
}

app_tts_state_t app_tts_get_state(void)
{
    return (app_tts_state_t)__atomic_load_n(&s_state, __ATOMIC_RELAXED);
}

bool app_tts_is_playing(void)
{
    return app_tts_get_state() == APP_TTS_STATE_PLAY;
}

void app_tts_set_prosody(int speech_rate, int pitch_rate)
{
    if (speech_rate < -500) speech_rate = -500;
    if (speech_rate >  500) speech_rate =  500;
    if (pitch_rate  < -500) pitch_rate  = -500;
    if (pitch_rate  >  500) pitch_rate  =  500;

    s_speech_rate = speech_rate;
    s_pitch_rate  = pitch_rate;
}

static bool tts_want_mp3(FILE *out)
{
    return (out == NULL) && s_use_mp3;
}

void app_tts_set_mp3(bool on)
{
    s_use_mp3 = on;
    ESP_LOGI(TAG, "TTS 音频格式：%s（mp3 4KB/s 需解码 / pcm 32KB/s 直出）",
             on ? "mp3" : "pcm");
}

bool app_tts_use_mp3(void)
{
    return s_use_mp3;
}

static void tts_mp3_begin(tts_scratch_t *sc)
{
    mp3dec_init(&sc->mp3_dec);
    sc->mp3_len = 0;
    s_mp3_logged = false;
}

static void tts_mp3_feed(tts_scratch_t *sc, const uint8_t *data, size_t n)
{
    while (n > 0) {
        size_t room = sizeof(sc->mp3_buf) - (size_t)sc->mp3_len;

        if (room == 0) {
            /* 攒满 4KB 还解不出一帧 = 码流坏了：丢掉最老的一半，别死循环 */
            const int drop = sc->mp3_len / 2;
            ESP_LOGW(TAG, "mp3 缓冲满且解不出帧 → 丢弃 %d 字节", drop);
            memmove(sc->mp3_buf, sc->mp3_buf + drop, (size_t)(sc->mp3_len - drop));
            sc->mp3_len -= drop;
            room = sizeof(sc->mp3_buf) - (size_t)sc->mp3_len;
        }

        const size_t take = (n < room) ? n : room;
        memcpy(sc->mp3_buf + sc->mp3_len, data, take);
        sc->mp3_len += (int)take;
        data += take;
        n -= take;

        int off = 0;
        for (;;) {
            mp3dec_frame_info_t info;
            /* ★只量"解码本身"，不含后面 out_pcm 里等缓冲空位的 vTaskDelay ——
               否则统计出来的"解码耗时"其实是"网络慢"，会指错方向。 */
            const int64_t t_dec = esp_timer_get_time();
            const int samples = mp3dec_decode_frame(&sc->mp3_dec, sc->mp3_buf + off,
                                                    sc->mp3_len - off,
                                                    sc->mp3_pcm, &info);
            sc->dec_us += (uint32_t)(esp_timer_get_time() - t_dec);
            if (info.frame_bytes <= 0) break;      /* 不够一帧：等下一包 */

            off += info.frame_bytes;

            if (samples > 0) {
                if (!s_mp3_logged) {
                    s_mp3_logged = true;
                    ESP_LOGI(TAG, "mp3 解码：%d Hz / %d 声道 / %d kbps / %d 样本每帧",
                             info.hz, info.channels, info.bitrate_kbps, samples);
                    if (info.hz == 8000) {
                        ESP_LOGI(TAG, "★云端给了 8k 码流 → 每个样本复制两遍升到 16k 再播"
                                      "（需求量减半，这是单路不卡的指望）");
                    } else if (info.hz != BSP_AUDIO_SAMPLE_RATE) {
                        ESP_LOGW(TAG, "★采样率既不是 8000 也不是 %d → 会变调，"
                                      "检查请求里的 sample_rate",
                                 BSP_AUDIO_SAMPLE_RATE);
                    } else if (s_rate < 16000) {
                        ESP_LOGW(TAG, "请求了 %d Hz 但云端仍给 %d Hz → 8k 没生效"
                                      "（对码率没有影响）", s_rate, info.hz);
                    }
                }

                /* ★8k 码流 → 16k：就地翻倍（从后往前，避免覆盖还没搬走的样本）。
                   不做这一步，同一段音频会以两倍速放完，听起来又快又尖。
                   一帧 8k 最多 576 样本，翻倍后 1152，mp3_pcm 装得下。 */
                if (info.hz == 8000 && info.channels == 1) {
                    int16_t *p = sc->mp3_pcm;
                    for (int i = samples - 1; i >= 0; i--) {
                        p[2 * i]     = p[i];
                        p[2 * i + 1] = p[i];
                    }
                    out_pcm(NULL, p, (size_t)samples * 2, sc);
                } else {
                    out_pcm(NULL, sc->mp3_pcm, (size_t)samples * (size_t)info.channels, sc);
                }
            }
        }

        if (off > 0) {
            memmove(sc->mp3_buf, sc->mp3_buf + off, (size_t)(sc->mp3_len - off));
            sc->mp3_len -= off;
        }
    }
}

/* 把响应体当音频流播放（或写进文件）。
 * ★先窥探第一个字节：200 也可能是 JSON 错误体（NLS 网关的常见做法），
 *   直接当 PCM 播出去就是一段刺耳噪音，而且会被误判为"播报成功"。 */
static int play_pcm_stream(tts_scratch_t *sc, esp_http_client_handle_t c, FILE *out,
                           uint32_t *bytes_out, char *errbody, size_t errcap, bool *is_json,
                           bool mp3)
{
    uint8_t *buf = (uint8_t *)sc->pcm;
    const int cap = (int)sizeof(sc->pcm);
    int fill = 0;
    uint32_t total = 0;
    bool checked = false;
    bool mp3_first = false;

    /* ★瞬时速率采样（每 2 秒一行）：只看"实测 KB/s"会骗人 ——
       实测 4.6 > 需要 4.4 也可能一卡一卡，因为那只是平均。
       真正该死的数据是"某 2 秒只有 1.5 KB/s"，播放端 1 秒的存量扛不住。
       有这几行，卡顿到底发生在第几秒就一目了然。 */
    uint32_t win_t0    = (uint32_t)(esp_timer_get_time() / 1000);
    uint32_t win_bytes = 0;
    bool     win_first = true;                 /* 第一行从首字节算，不把握手算进去 */

    if (is_json) *is_json = false;

    for (;;) {
        /* ★8k 裸 PCM 要在原缓冲里就地翻倍（8k→16k），所以每次只读一半 ——
           否则 samples*4 字节会写出缓冲边界。
           ★mp3 不解成样本、只当字节流喂解码器，所以不受这条限制
           （8k 的 mp3 在 tts_mp3_feed 里翻倍）。 */
        const bool pcm8k = (!mp3 && s_rate < 16000);
        const int  room  = (pcm8k ? cap / 2 : cap) - fill;
        if (room <= 0) break;

        const int r = esp_http_client_read(c, (char *)buf + fill, room);
        if (r < 0) return r;
        if (r == 0) break;                       /* 服务端关连接 = 音频结束 */

        fill  += r;
        total += (uint32_t)r;

        /* 首字节到达才开始计时：握手那 1.8 秒是"还没开始收"，不该混进速率里 */
        if (win_first) { win_first = false; win_t0 = (uint32_t)(esp_timer_get_time() / 1000); }
        win_bytes += (uint32_t)r;
        {
            const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
            const uint32_t span    = now_ms - win_t0;
            if (span >= 2000) {
                ESP_LOGI(TAG, "  收流 %u ms：本窗口 %.1f KB/s（累计 %u 字节）",
                         (unsigned)span,
                         (double)win_bytes / 1024.0 * 1000.0 / (double)span,
                         (unsigned)total);
                win_t0    = now_ms;
                win_bytes = 0;
            }
        }

        if (!checked) {
            checked = true;
            if (buf[0] == '{') {                 /* JSON 错误体，不是音频 */
                if (is_json) *is_json = true;

                size_t n = ((size_t)fill < errcap - 1) ? (size_t)fill : errcap - 1;
                if (errcap > 0) {
                    memcpy(errbody, buf, n);
                    errbody[n] = '\0';
                }

                /* 错误体通常一次性就到了；没到齐就再收一点，便于把 message 读全 */
                while (n + 1 < errcap) {
                    const int r2 = esp_http_client_read(c, errbody + n, (int)(errcap - 1 - n));
                    if (r2 <= 0) break;
                    n += (size_t)r2;
                    errbody[n] = '\0';
                }
                return 0;
            }
        }

        if (mp3) {
            /* ★埋一个面包屑：万一设备在这一步重启，日志能精确停在"解码前"
               还是"解码中"（2026-10-23 现场就卡在分辨这个）。 */
            if (!mp3_first) {
                mp3_first = true;
                ESP_LOGI(TAG, "首包 %d 字节（mp3）→ 开始解码", fill);
            }
            /* ★mp3 不做"按样本对齐"：直接把这一段字节喂给解码器，
               解出来的 16k PCM 由 out_pcm(NULL, …) 进本段环形缓冲。 */
            tts_mp3_feed(sc, buf, (size_t)fill);
            fill = 0;
            continue;
        }

        const int samples = fill / 2;            /* 可能剩 1 个字节（半个样本）留给下一轮 */
        if (samples > 0) {
            const int used = samples * 2;
            const bool has_tail = (used < fill);          /* 尽头那半个样本 */
            const uint8_t tail = has_tail ? buf[used] : 0; /* 先存好，翻倍会覆盖它 */

            if (pcm8k) {
                /* 云端按 8k 合成，而 I2S 固定 16k：每个样本写两遍即可。
                   就地写、从后往前，避免覆盖还没搬走的样本。
                   这样"流量减半"只发生在网络上，播放链路一行都不用改。 */
                int16_t *p = (int16_t *)buf;
                for (int i = samples - 1; i >= 0; i--) {
                    p[2 * i]     = p[i];
                    p[2 * i + 1] = p[i];
                }
                out_pcm(out, p, (size_t)samples * 2, sc);
            } else {
                /* ★进缓冲之前就已经是 16k：播放任务不看采样率 */
                out_pcm(out, (const int16_t *)buf, (size_t)samples, sc);
            }

            fill = 0;
            if (has_tail) { buf[0] = tail; fill = 1; }
        }
    }

    if (bytes_out) *bytes_out = total;
    return 0;
}

/* 合成整句并把 PCM 送进环形缓冲（同步，只能由 tts_task 调用）。
 *
 * ★全程单路：一份 scratch（sc）独占 mp3 解码器、请求体、收流暂存。
 * ★token 由 tts_task 取好传进来。
 * ★mp3 由 tts_task 快照传入：中途 `tts fmt` 改格式会让同一句话里混着 mp3/pcm，
 *   播放出来就是噪音。
 * out != NULL → 写成裸 PCM 文件（生成离线包用）。 */
static esp_err_t tts_do_request(tts_scratch_t *sc, const char *text,
                                const char *token, bool mp3, FILE *out,
                                int *http_out, uint32_t *bytes_out)
{
    if (http_out)  *http_out  = 0;
    if (bytes_out) *bytes_out = 0;

    ESP_RETURN_ON_FALSE(app_net_is_up(), ESP_ERR_INVALID_STATE, TAG,
                        "网络没通 → 先 `net st` 看连接");
    ESP_RETURN_ON_FALSE(app_net_time_synced(), ESP_ERR_INVALID_STATE, TAG,
                        "时间没同步 → TLS 校验证书会失败，等几秒再试");

    app_nls_stats_t ns;
    app_nls_get_stats(&ns);
    ESP_RETURN_ON_FALSE(ns.appkey[0] != '\0', ESP_ERR_INVALID_STATE, TAG,
                        "没有 appkey → `nls appkey <值>`");

    app_json_escape(text, sc->esc, sizeof(sc->esc));

    /* ★POST 体必须是 JSON：用 form-urlencoded 会被网关直接判
       "CLIENT_ERROR:in post data, json format illegal"（HTTP 400 / status 40000000）。 */
    /* ★format：
     *   mp3（默认）= 32kbps ≈ 4KB/s，弱网也能喂满 —— "一卡一卡"的解法；
     *   pcm        = 16k/16bit 裸流 = 32KB/s，只有在写离线文件（要能直接播的裸流）
     *                或调试解码问题时才用。
     * wav 只比 pcm 多 44 字节 RIFF 头，音质相同，播放端却要算偏移，不用。 */
    const int body_len = snprintf(sc->body, sizeof(sc->body),
        "{\"appkey\":\"%s\",\"token\":\"%s\",\"text\":\"%s\","
        "\"format\":\"%s\",\"sample_rate\":%d,\"voice\":\"%s\",\"volume\":%d,"
        "\"speech_rate\":%d,\"pitch_rate\":%d}",
        ns.appkey, token, sc->esc, mp3 ? "mp3" : "pcm", s_rate,
        APP_TTS_VOICE, APP_TTS_VOLUME, s_speech_rate, s_pitch_rate);

    if (body_len <= 0 || body_len >= (int)sizeof(sc->body)) {
        ESP_LOGE(TAG, "请求体放不下（需要 %d 字节，缓冲 %u）→ 文本太长",
                 body_len, (unsigned)sizeof(sc->body));
        return ESP_ERR_INVALID_SIZE;
    }

    /* 出问题时这几项就是全部变量：appkey 是否与本项目一致、文本多长、token 多长，
       以及【内部 RAM 还剩多少】—— ESP_ERR_HTTP_CONNECT 有时不是网络，
       而是上一张 TLS 还没释放、新建 TLS 分配不到内部 RAM。 */
    ESP_LOGI(TAG, "请求：appkey=%s voice=%s volume=%d text=%u 字节 token=%u 字节，"
                  "内部 RAM 剩余 %u / 最大块 %u",
             ns.appkey, APP_TTS_VOICE, APP_TTS_VOLUME,
             (unsigned)strlen(text), (unsigned)strlen(token),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));

    esp_http_client_config_t cfg = {
        .url               = "https://" APP_TTS_ENDPOINT "/stream/v1/tts",
        .method            = HTTP_METHOD_POST,
        .timeout_ms        = APP_TTS_HTTP_TIMEOUT_MS,
        /* ★收流缓冲 1KB → 4KB：一句 3 秒的播报约 93KB，1KB 要读 90 多次，
           每次都可能等下一个 TLS record；4KB 把系统调用降低到 1/4。 */
        .buffer_size       = 4096,
        .buffer_size_tx    = 4096,
        /* ★只认阿里云那两条根证书：握手从 1.8s 降到 ~0.2s（见文件头说明） */
        .cert_pem          = aliyun_ca_pem_start,
    };

    esp_http_client_handle_t c = NULL;
    esp_err_t err = ESP_FAIL;
    uint32_t t_conn = 0;
    uint32_t t_sent = 0;

    /* ★连接失败重试一次：
       这句常出现在"语音刚识别完、紧接着要播报"的场景 —— ASR 那张 TLS 连接
       可能还没完全释放，实测会直接 ESP_ERR_HTTP_CONNECT（几百毫秒就返回）。
       隔 800ms 再试通常就通了；WiFi 信号差时也靠这一次兜住。 */
    for (int attempt = 0; attempt < 3; attempt++) {
        /* ★第 3 次不再用固定根证书，改挂系统证书包。
         *   放在最后而不是第 2 次，是因为 bundle 要保持 100+ 条根证书的内存，
         *   更费内部 RAM —— 而 ESP_ERR_HTTP_CONNECT 更常见的原因恰恰是 RAM 不够。
         *   所以先给两次"便宜"的机会，实在握手不过才上 bundle（慢 1.6s，但能活）。
         *   触发场景只有一个：阿里云换了根 CA，固件里写死的那两条失效（-0x2700）。 */
        if (attempt == 2) {
            cfg.cert_pem          = NULL;
            cfg.crt_bundle_attach = esp_crt_bundle_attach;
            ESP_LOGW(TAG, "固定根证书两次握手都失败 → 改用系统证书包再试（慢约 1.6s）");
        }

        c = esp_http_client_init(&cfg);
        if (c == NULL) {
            ESP_LOGE(TAG, "http client 初始化失败");
            return ESP_ERR_NO_MEM;
        }
        esp_http_client_set_header(c, "Content-Type", "application/json");

        const uint32_t t_conn0 = (uint32_t)(esp_timer_get_time() / 1000);
        err = esp_http_client_open(c, body_len);
        t_conn = (uint32_t)(esp_timer_get_time() / 1000) - t_conn0;

        if (err != ESP_OK) {
            esp_http_client_cleanup(c);
            c = NULL;
            if (attempt < 2) {
                ESP_LOGW(TAG, "连接失败（%s，%u ms）→ 800ms 后重试",
                         esp_err_to_name(err), (unsigned)t_conn);
                vTaskDelay(pdMS_TO_TICKS(800));
                continue;
            }
            ESP_LOGE(TAG, "请求失败：%s"
                          "（-0x2700=证书校验失败 → 系统证书包也不认，需要更新 aliyun_ca.pem；"
                          "其它情况多半是网络差 → `net st` 看 RSSI）", esp_err_to_name(err));
            return err;
        }

        const uint32_t t0 = (uint32_t)(esp_timer_get_time() / 1000);
        int sent = 0;
        while (sent < body_len) {
            const int w = esp_http_client_write(c, sc->body + sent, body_len - sent);
            if (w <= 0) { err = ESP_FAIL; break; }
            sent += w;
        }
        t_sent = (uint32_t)(esp_timer_get_time() / 1000) - t0;

        if (err != ESP_OK) {
            esp_http_client_close(c);
            esp_http_client_cleanup(c);
            c = NULL;
            if (attempt < 2) {
                ESP_LOGW(TAG, "发送请求体失败（%s）→ 800ms 后重试", esp_err_to_name(err));
                vTaskDelay(pdMS_TO_TICKS(800));
                continue;
            }
            ESP_LOGE(TAG, "请求失败：%s", esp_err_to_name(err));
            return err;
        }
        break;                                  /* 连通并发出去了 */
    }

    int http_code = 0;

    (void)esp_http_client_fetch_headers(c);
    http_code = esp_http_client_get_status_code(c);

    if (http_out) *http_out = http_code;

    /* ★这里【绝对不能】用 esp_http_client_get_header() 判断响应类型：
       它取的是【请求头】（client->request->headers，IDF 源码 esp_http_client.c:429），
       也就是我们自己刚设的 "Content-Type: application/json" —— 于是每次成功合成
       的音频响应都会被当成 JSON 错误丢掉，日志表现为
       "合成被拒（HTTP 200）status=0 (无 message)" / "响应体为空"。
       响应头要取只能用 esp_http_client_get_response_header()（需开
       CONFIG_ESP_HTTP_CLIENT_SAVE_RESPONSE_HEADERS），而按首字节判断更省事：
       200 + JSON 错误体的情况由 play_pcm_stream() 里 buf[0]=='{' 接管。 */
    if (http_code != 200) {
        char body[512] = "";
        int total = 0;
        while (total < (int)sizeof(body) - 1) {
            const int r = esp_http_client_read(c, body + total, (int)sizeof(body) - 1 - total);
            if (r <= 0) break;
            total += r;
        }
        body[total] = '\0';

        log_tts_error(body, http_code);

        esp_http_client_close(c);
        esp_http_client_cleanup(c);
        return ESP_ERR_INVALID_RESPONSE;
    }

    /* ★解码器必须在开播前复位：上一轮的残留帧（mp3_len）和 qmf 状态会串到这
       一句里，听感就是"开头几个字糊掉"。 */
    if (mp3) {
        tts_mp3_begin(sc);
    }
    sc->pcm_samples = 0;
    sc->dec_us      = 0;

    const uint32_t t_play0 = (uint32_t)(esp_timer_get_time() / 1000);
    uint32_t bytes = 0;
    char errbody[512] = "";
    bool is_json = false;
    const int perr = play_pcm_stream(sc, c, out, &bytes, errbody, sizeof(errbody), &is_json, mp3);
    const uint32_t t_play = (uint32_t)(esp_timer_get_time() / 1000) - t_play0;

    if (is_json) {                               /* 200 + JSON：合成其实失败了 */
        log_tts_error(errbody, http_code);
        esp_http_client_close(c);
        esp_http_client_cleanup(c);
        return ESP_ERR_INVALID_RESPONSE;
    }

    esp_http_client_close(c);
    esp_http_client_cleanup(c);

    if (bytes_out) *bytes_out = bytes;

    /* ★音频时长只能按【解码后的样本数】算：
       mp3 的字节数 ≠ 播放时长（32kbps 下 4 字节 ≈ 1ms），
       以前这里按 PCM 的 32 字节/ms 折算，会把 7.7 秒的话谎报成 1.1 秒。 */
    const uint32_t audio_ms  = sc->pcm_samples * 1000u / BSP_AUDIO_SAMPLE_RATE;
    const double   recv_kbps = t_play ? ((double)bytes / 1024.0 * 1000.0 / (double)t_play) : 0.0;
    ESP_LOGI(TAG, "整句：建连+握手 %u ms / 发送 %u ms / 收流+%s %u ms"
                  "（%s %u 字节 ≈ %u ms 音频，%.1f KB/s）",
             (unsigned)t_conn, (unsigned)t_sent, out ? "存盘" : "解码",
             (unsigned)t_play,
             mp3 ? "mp3" : "pcm", (unsigned)bytes, (unsigned)audio_ms, recv_kbps);

    /* ★这一行回答"卡是不是解码造成的"：
       172 秒音频里解码只花了 3 秒（≈2%）→ 解码完全不是瓶颈，问题在数据供给；
       如果它接近 100%，才轮到怀疑 minimp3。 */
    if (mp3 && audio_ms > 0) {
        ESP_LOGI(TAG, "整句：mp3 解码 %u ms / 音频 %u ms → 播放期间单核占用 %.1f%%",
                 (unsigned)(sc->dec_us / 1000), (unsigned)audio_ms,
                 100.0 * (double)sc->dec_us / ((double)audio_ms * 1000.0));
    }

    if (perr < 0) {
        ESP_LOGE(TAG, "收流出错：%d", perr);
        return ESP_FAIL;
    }
    if (bytes == 0) {
        ESP_LOGW(TAG, "合成成功但一个字节 PCM 都没收到");
        return ESP_ERR_NOT_FOUND;
    }
    return ESP_OK;
}

static void tts_task(void *arg)
{
    (void)arg;

    for (;;) {
        if (xSemaphoreTake(s_sem, portMAX_DELAY) != pdTRUE) continue;

        /* 新一轮：等上一轮彻底放完再复位。
           ★先等再复位 —— 否则会把还在播的数据抹掉。
             （正常情况 busy 机制已经挡住了重入，这里是兜底。）
           ★缓冲没分配成功（s_rb_mem == NULL）时不做，退回直写 I2S 的老路。 */
        if (s_rb_mem != NULL) {
            while (s_rb_play) vTaskDelay(pdMS_TO_TICKS(10));
            tts_rb_reset();
        }

        /* ★播报期间把 AFE 让出来（APP_TTS_PAUSE_VOICE）。
           feed 单帧 63ms vs 预算 32ms —— 两个核都被 DSP 占着，
           收流任务只能捡剩下的时间片，实测吞吐被压到 2.9KB/s（RSSI -37dBm，
           链路本身没问题）。机器人说话这会儿本来也听不清唤醒词，
           停掉它换满速下载最划算；放完在下面立刻恢复。 */
        bool voice_paused = false;
#if APP_TTS_PAUSE_VOICE
        if (app_voice_is_running()) {
            app_voice_pause();
            voice_paused = true;
        }
#endif

        __atomic_store_n(&s_out_samples, 0, __ATOMIC_RELAXED);
        const uint32_t t0 = (uint32_t)(esp_timer_get_time() / 1000);

        /* ---- 单路串行：整句一次请求，没有分段、没有并发 ----
           ★本硬件跑两路 HTTPS 需要两张 mbedTLS 会话（各自在内部 RAM），
             实测最大块长期不足，第二路必然失败。这里固定单路。 */
        ESP_LOGI(TAG, "单路：整句一次请求（%u 字节）", (unsigned)strlen(s_sc->text));

        /* 播放任务开始干活：必须在 eos 清零之后、数据进来之前置位 */
        if (s_rb_mem != NULL) {
            s_rb_play = true;
        }

        char token[256] = "";
        esp_err_t err = app_nls_token_get(token, sizeof(token));

        int      http_code = 0;
        uint32_t bytes     = 0;

        if (err == ESP_OK) {
            err = tts_do_request(s_sc, s_sc->text, token, tts_want_mp3(NULL), NULL,
                                 &http_code, &bytes);
        } else {
            ESP_LOGE(TAG, "取 Token 失败：%s（`nls st` 看状态）", esp_err_to_name(err));
        }

        /* ★无论成败都要置 eos：否则播放任务会一直等数据，整句卡死 */
        s_rb_eos = true;

        /* 收流结束（成功/失败都一样）：等播放任务把缓冲剩下的放完 ——
           这样 dt 才是"真的听到最后一个字"。 */
        const uint32_t t_recv = (uint32_t)(esp_timer_get_time() / 1000) - t0;
        if (s_rb_mem != NULL) {
            while (s_rb_play) vTaskDelay(pdMS_TO_TICKS(10));
        }

#if APP_TTS_PAUSE_VOICE
        /* ★恢复要放在"最后一块放完"之后：提前恢复的话，AFE 会立刻抢走 CPU，
           DMA 里那 90ms 尾巴就没人喂了。 */
        if (voice_paused) {
            app_voice_resume();
        }
#endif

        const uint32_t dt = (uint32_t)(esp_timer_get_time() / 1000) - t0;

        portENTER_CRITICAL(&s_mux);
        s_st.reqs++;
        s_st.last_http  = http_code;
        s_st.last_ms    = dt;
        s_st.last_bytes = bytes;
        if (err == ESP_OK) {
            s_st.ok++;
            strncpy(s_st.last_text, s_sc->text, sizeof(s_st.last_text) - 1);
            s_st.last_text[sizeof(s_st.last_text) - 1] = '\0';
        } else {
            s_st.err++;
        }
        s_st.busy = false;
        portEXIT_CRITICAL(&s_mux);

        /* ★播完（含失败）先报 IDLE：
             ① 手势引擎靠它收工并回位；
             ② 表情从"说话"回落到状态/基础表情；
             ③ 语速语调复位，别把这一句的情绪带到下一句（天气/电量播报）。
           ★放在"恢复 AFE"之后、"开续听窗口"之前 —— 手势必须先停，
             否则续听时舵机还在动，齿轮声会被当成有人说话。 */
        tts_set_state(APP_TTS_STATE_IDLE);
        s_speech_rate = APP_TTS_SPEECH_RATE;
        s_pitch_rate  = APP_TTS_PITCH_RATE;

        /* 播完（成功或失败）回待机。先确认灯效还停在"说话"上，免得把
           这期间刚开始的下一轮对话 / 低电提示刷掉。 */
        if (app_led_scene_get() == APP_LED_SCENE_SPEAK) {
            app_led_scene_set(APP_LED_SCENE_IDLE);
        }

        if (err == ESP_OK) {
            /* ★P5 的验收点：喇叭真的出声了
               ★这一行的格式被 PC 调试台用作正则锚点，不要改。 */
            ESP_LOGI(TAG, "播报完成（%u ms）：%s", (unsigned)dt, s_sc->text);

            /* ★"一卡一卡"的三段账：
                 audio_ms —— 实际送出去的音频时长（按解码后的样本算，mp3 也准）
                 t_recv   —— 收流（含解码）花了多久 → 换算出的就是链路吞吐
                 dt       —— 到最后一个字放完的总墙钟
               正常关系：t_recv ≤ audio_ms（数据来得比播得快），dt ≈ audio_ms + 预缓冲。
               若 t_recv 明显大于 audio_ms、吞吐又低于"需要"，就是链路喂不满 ——
               缓冲只能把断续变成偶尔的长停顿，得降码率或改善 WiFi。 */
            const uint32_t audio_ms  = __atomic_load_n(&s_out_samples, __ATOMIC_RELAXED)
                                     * 1000u / BSP_AUDIO_SAMPLE_RATE;
            const uint32_t recv_safe = t_recv ? t_recv : 1;
            const double   got_kbps  = (double)bytes / 1024.0 * 1000.0 / (double)recv_safe;
            const double   need_kbps = audio_ms
                                     ? (double)bytes * 1000.0 / (double)audio_ms / 1024.0
                                     : 0.0;
            /* ★把 RSSI 一起打出来：这是"卡"到底怪谁的分水岭 ——
               实测远低于需要 + RSSI < -75 → WiFi 环境；两者都还好就是链路/服务端。 */
            app_net_stats_t n;
            app_net_get_stats(&n);
            ESP_LOGI(TAG, "收流 %u ms / 总计 %u ms：%u 字节 ≈ %u ms 音频（实测 %.1f KB/s，需要 %.1f KB/s，RSSI %d dBm）",
                     (unsigned)t_recv, (unsigned)dt, (unsigned)bytes, (unsigned)audio_ms,
                     got_kbps, need_kbps, (int)n.rssi);

            /* ★栈水位：mp3 版曾经在首帧解码时栈溢出（10240 字节不够 TLS+解码），
               这行留着就是为了下次不用猜 —— 见 TTS_TASK_STACK。 */
            ESP_LOGI(TAG, "栈余量 %u 字节（%s）",
                     (unsigned)uxTaskGetStackHighWaterMark(NULL),
                     app_tts_use_mp3() ? "含 mp3 解码" : "仅 TLS");
        }

#if APP_VOICE_FOLLOWUP_ENABLE
        /* ★连续对话（阶段 8 · P6）：这一句念完后再开一个"免唤醒续听"窗口。
           用户在这段时间里直接说话就能接着聊，不用每次都喊唤醒词。
           ★只在成功播报后开：失败时喇叭没出声，用户不知道能接什么。
           ★放在最后：APP_TTS_PAUSE_VOICE 分支里已经把 AFE 恢复了，
             这里只投一个队列命令（立即返回），不会拖住本任务。 */
        if (err == ESP_OK) {
            (void)app_voice_followup_begin();
        }
#endif
    }
}

/* ==================== 大模型回复 → 设备端出声 ====================
 *
 * 装喇叭之前，这条链路的最后一跳在 PC 上（voice_console.py 读串口那行
 * 「AI 回复」→ 阿里云 TTS → PC 音箱）。现在设备自己就能念，没必要再绕。
 *
 * ★清洗：模型爱用 markdown 和表情（"**多云** 🌤"），直接喂 TTS 会出现
 *   "星号星号"之类，表情还会拖慢合成。
 * ★只用固定栈上缓冲（320B）+ app_tts_speak() 入队，全部在微秒级返回 ——
 *   回调跑在 llm 任务里，那里绝不能等网络。
 */

/* 把回复收拾成"能念"的文本：去装饰符、丢 4 字节 UTF-8（emoji）、
   换行折成全角逗号、连续空白压成一个空格。
   返回写进 dst 的字节数（不含结尾 NUL）。 */
static size_t tts_sanitize(char *dst, size_t cap, const char *src)
{
    size_t o = 0;
    bool   last_space = true;      /* 行首不补空格 */

    /* 预留 3 字节：换行要写一个"。"大小的全角逗号，还要留 NUL */
    for (const unsigned char *p = (const unsigned char *)src; *p != 0 && o + 4 < cap; ) {
        const unsigned char c = *p;

        /* emoji：全部在 U+1F300 以上，即 4 字节 UTF-8（0xF0 开头） */
        if (c == 0xF0 && p[1] != 0 && p[2] != 0 && p[3] != 0) {
            p += 4;
            continue;
        }
        /* U+FE0F（变体选择符，常跟在 emoji / 数字后面） */
        if (c == 0xEF && p[1] == 0xB8 && p[2] == 0x8F) {
            p += 3;
            continue;
        }

        /* 装饰符：本身没有读音，留着只会被念成"星号/井号" */
        if (c == '*' || c == '`' || c == '#' || c == '~' || c == '>' || c == '_') {
            p++;
            continue;
        }

        if (c == '\r') { p++; continue; }

        if (c == '\n') {
            memcpy(dst + o, "，", 3);          /* UTF-8 全角逗号 */
            o += 3;
            last_space = false;
            p++;
            continue;
        }

        if (c == ' ' || c == '\t') {
            if (!last_space) { dst[o++] = ' '; last_space = true; }
            p++;
            continue;
        }

        dst[o++] = (char)c;
        last_space = false;
        p++;
    }

    while (o > 0 && dst[o - 1] == ' ') o--;     /* 尾部空格 */
    dst[o] = '\0';
    return o;
}

/* app_llm 的回复回调：在 llm 任务里跑，只做清洗 + 入队 */
static void tts_on_llm_reply(const char *reply)
{
    if (reply == NULL || reply[0] == '\0') return;

    char text[APP_TTS_TEXT_MAX];
    const size_t n = tts_sanitize(text, sizeof(text), reply);
    if (n == 0) {
        ESP_LOGW(TAG, "回复里没有可念的文字（全是符号/表情？）→ 这句不播");
        return;
    }

    if (!app_tts_speak(text)) {
        ESP_LOGW(TAG, "喇叭忙 / 上游还没配好 → 这句只打日志：%s", text);
    }
}

/* ---------------- 对外接口 ---------------- */

esp_err_t app_tts_start(void)
{
    if (s_st.started) return ESP_OK;

    memset(&s_st, 0, sizeof(s_st));

    s_sc = heap_caps_malloc(sizeof(tts_scratch_t), MALLOC_CAP_SPIRAM);
    if (s_sc == NULL) {
        ESP_LOGW(TAG, "PSRAM 分配失败（%u 字节）→ 退回内部 RAM",
                 (unsigned)sizeof(tts_scratch_t));
        s_sc = malloc(sizeof(tts_scratch_t));
    }
    ESP_RETURN_ON_FALSE(s_sc != NULL, ESP_ERR_NO_MEM, TAG, "合成缓冲分配失败");
    s_sc->mp3_len = 0;

    s_sem = xSemaphoreCreateBinary();
    ESP_RETURN_ON_FALSE(s_sem != NULL, ESP_ERR_NO_MEM, TAG, "创建信号量失败");

    /* 一条环形缓冲 + 播放任务（见文件上方"收流与 I2S 解耦"）。
       ★分配失败不算致命：s_rb_mem == NULL 时 out_pcm() 会退回直写 I2S 的老路
         （只是又会"一卡一卡"，所以这里一定要打日志说明）。 */
    s_rb_mem = (uint8_t *)heap_caps_malloc(TTS_RB_BYTES, MALLOC_CAP_SPIRAM);

    if (s_rb_mem != NULL) {
        s_rb_cap = TTS_RB_BYTES;
        tts_rb_reset();
        if (xTaskCreatePinnedToCore(tts_play_task, "ttsplay", TTS_PLAY_STACK, NULL,
                                    TTS_PLAY_PRIO, &s_player, TTS_PLAY_CORE) != pdPASS) {
            ESP_LOGW(TAG, "播放任务创建失败 → 退回直写 I2S");
            heap_caps_free(s_rb_mem);
            s_rb_mem = NULL;
            s_rb_cap = 0;
        }
    } else {
        ESP_LOGW(TAG, "播放缓冲分配失败 → 退回直写 I2S（声音可能一卡一卡）");
    }

    /* ★收流任务固定到 core1、优先级 3（原来是"不指定核 + 优先级 2"）：
       core0 被 AFE 采集（feed，优先级 6，实测单帧能吃到 90ms 量级）占着，
       一个优先级 2 的任务万一被调度到 core0，就基本抢不到 CPU ——
       现象正是"收流速率只有几 KB/s、播出来一卡一卡"。
       core1 上是取数(6)/输入(5)/UI(4)，都大量阻塞，留给收流的时间是够的。 */
    const BaseType_t ok = xTaskCreatePinnedToCoreWithCaps(
        tts_task, "tts", TTS_TASK_STACK, NULL, 3, &s_task, TTS_PLAY_CORE, MALLOC_CAP_SPIRAM);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "创建合成任务失败");

    s_st.started = true;

#if APP_TTS_AUTO_FROM_LLM
    /* ★接线：DeepSeek 的回复从此直接在这里念出来。
       注册放在"模块已就绪"之后 —— 回调一来就要能入队，不能撞上没起来的 TTS。 */
    app_llm_set_reply_cb(tts_on_llm_reply);
#endif

    ESP_LOGI(TAG, "语音合成就绪（阿里云 NLS / %s / voice=%s）—— %s",
             APP_NLS_REGION, APP_TTS_VOICE,
#if APP_TTS_AUTO_FROM_LLM
             "AI 回复自动在设备端播报"
#else
             "`tts ai` 念上一次 AI 回复"
#endif
             );

    ESP_LOGI(TAG, "播放：%s（预缓冲 %u ms，缓冲 %uKB，播放任务 core%d）",
             (s_rb_mem != NULL) ? "独立播放任务（抗抖动）" : "直写 I2S（无抖动缓冲）",
             (unsigned)app_tts_get_prebuf_ms(),
             (unsigned)(TTS_RB_BYTES / 1024), TTS_PLAY_CORE);

    ESP_LOGI(TAG, "格式：%s（%s）@ %d Hz，收流任务栈 %uKB",
             s_use_mp3 ? "mp3" : "pcm",
             s_use_mp3 ? "32kbps≈4KB/s，设备端解码" : "16k/16bit=32KB/s，直出",
             s_rate, (unsigned)(TTS_TASK_STACK / 1024));

    ESP_LOGI(TAG, "并发：关闭（单路串行，整句一次请求）");
    return ESP_OK;
}

void app_tts_set_rate(int hz)
{
    if (hz != 8000 && hz != 16000) {
        ESP_LOGW(TAG, "只支持 8000 / 16000 Hz（收到 %d）", hz);
        return;
    }
    s_rate = hz;
    ESP_LOGI(TAG, "合成采样率：%d Hz（%s）", hz,
             (hz == 8000) ? "mp3≈16kbps≈2.2KB/s，设备端升到 16k 再播"
                          : "mp3≈32kbps≈4.4KB/s，云端原生");
}

int app_tts_get_rate(void)
{
    return s_rate;
}

void app_tts_set_prebuf_ms(int ms)
{
    if (ms < TTS_PREBUF_MIN_MS) ms = TTS_PREBUF_MIN_MS;
    if (ms > TTS_PREBUF_MAX_MS) ms = TTS_PREBUF_MAX_MS;

    /* 缓冲里存的是 16k/16bit/单声道 PCM：1 ms = 32 字节 */
    int bytes = ms * (BSP_AUDIO_SAMPLE_RATE * 2) / 1000;

    /* ★不能超过每段缓冲的一半：预缓冲就是"开播前攒到多少"，
       攒到接近写满的话，开播前得先等一整段下载完（4 秒音频要 4.7 秒），
       那就不是预缓冲、是"整段下完才开口"了。 */
    const int half = (s_rb_cap > 0) ? (int)(s_rb_cap / 2) : bytes;
    if (bytes > half) bytes = half;

    s_prebuf_bytes = bytes;
    ESP_LOGI(TAG, "预缓冲：%d ms（%d 字节，缓冲 %uKB 的 %u%%）—— 下次播报生效",
             bytes * 1000 / (BSP_AUDIO_SAMPLE_RATE * 2), bytes,
             (unsigned)(s_rb_cap / 1024),
             (unsigned)(s_rb_cap ? (uint32_t)bytes * 100 / (uint32_t)s_rb_cap : 0));
}

int app_tts_get_prebuf_ms(void)
{
    return s_prebuf_bytes * 1000 / (BSP_AUDIO_SAMPLE_RATE * 2);
}

void app_tts_get_stats(app_tts_stats_t *out)
{
    if (out == NULL) return;
    portENTER_CRITICAL(&s_mux);
    *out = s_st;
    portEXIT_CRITICAL(&s_mux);
}

bool app_tts_available(void)
{
    app_nls_stats_t ns;
    app_nls_get_stats(&ns);
    return s_st.started && (ns.appkey[0] != '\0') && ns.has_sk;
}

bool app_tts_speak(const char *text)
{
    if (text == NULL || text[0] == '\0') return false;
    if (!s_st.started) return false;

    portENTER_CRITICAL(&s_mux);
    if (s_st.busy) {
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGW(TAG, "上一句还在播，这次播报丢弃（播报不排队）");
        return false;
    }
    s_st.busy = true;
    portEXIT_CRITICAL(&s_mux);

    /* 按 UTF-8 边界截断：硬切半个汉字会被服务端当成非法编码 */
    const size_t n = utf8_copy(s_sc->text, sizeof(s_sc->text), text);
    if (n == 0) {
        portENTER_CRITICAL(&s_mux);
        s_st.busy = false;
        portEXIT_CRITICAL(&s_mux);
        return false;
    }

    if (xSemaphoreGive(s_sem) != pdTRUE) {
        portENTER_CRITICAL(&s_mux);
        s_st.busy = false;
        portEXIT_CRITICAL(&s_mux);
        return false;
    }

    /* ★状态先切到 SYNTH：从这一刻起是"正在合成"，界面该给思考脸。
       真正的"出声"由播放任务报 PLAY（见 tts_play_task）。 */
    tts_set_state(APP_TTS_STATE_SYNTH);

    /* 灯环：进入"说话"场景。放在入队之后 —— 被拒绝的播报不该点亮绿灯。 */
    app_led_scene_set(APP_LED_SCENE_SPEAK);

    ESP_LOGI(TAG, "开始播报：%s", s_sc->text);
    return true;
}

#endif  /* APP_TTS_ENABLE */
