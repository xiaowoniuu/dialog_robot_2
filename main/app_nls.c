/*
 * 阶段 8 · P2/P3：阿里云 NLS 一句话识别（PCM → 文字）
 *
 * 这个文件只干三件事：
 *   ① 用 AK/SK 签一个 CreateToken 请求，把 Token 换成"能用 24 小时的门票"
 *   ② 拿门票把一段 16k/单声道/int16 的 PCM 传上去，换回一行文字
 *   ③ 把上面两件事包成"丢一句录音进去、文字从串口出来"的异步接口
 *
 * ★为什么签名要自己算：
 *   阿里云的 POP 签名是 HMAC-SHA1 + Base64 + 百分号编码，规则固定但很绕
 *   （空格要编成 %20 不能是 +，待签串还要"再编码一次"）。
 *   本工程用 IDF 6.0.3 自带的 mbedtls 4.1.1 —— 4.x 已经把老的 mbedtls/md.h
 *   整层删掉了，`mbedtls_md_hmac()` 不存在，只剩 PSA（psa_mac_*）那条路。
 *   为了不被 mbedtls 的版本与 Kconfig 牵着走，这里带一份自足的 SHA1+HMAC。
 *   ★它只用于请求签名，不参与任何数据加密，也不接触传输内容。
 *
 * ★为什么密钥在 NVS 不在固件：
 *   AK/SK 是账号级凭证（能开机器、能删数据、能产生费用），
 *   写进固件等于随 bin 一起泄露。所以只存 NVS，靠 `nls ak/sk` 敲一次。
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/idf_additions.h"   /* xTaskCreateWithCaps：指定任务栈所在的内存区 */

#include "esp_log.h"
#include "esp_err.h"
#include "esp_check.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "nvs.h"

#include "app_config.h"
#include "app_anim.h"     /* 语音触发词 → 直接播放动画（app_anim_play_by_text） */
#include "app_net.h"
#include "app_nls.h"
#include "app_text.h"     /* app_json_get_str / app_pct_encode（与 LLM、TTS 共用） */
#include "app_led.h"      /* 等云端时灯环转"思考"（非阻塞，只改状态） */
#include "app_llm.h"      /* 识别完把文字交给本机 DeepSeek（异步，立刻返回） */
#include "app_weather.h"  /* 天气类问题本地直答：缓存命中就直接念 */
#include "app_tts.h"      /* 装喇叭后直答由设备自己念（APP_WEATHER_VOICE_ANSWER） */
#include "app_react.h"    /* ★P8：命令/直答/上云都要先告诉编排层（表情+动作+声音） */
#include "app_voice.h"    /* 停止口令：中止这一轮聆听 + 拒绝下一次续听 */
#include "app_say.h"      /* 停止口令的应答音用本地预烘 PCM：几毫秒出声，不走网络 */

static const char *TAG = "nls";

/* ★阿里云 NLS 的两条根证书：nls-gateway → DigiCert Global Root G2，
 *   nls-meta → GlobalSign Root R46。由 main/CMakeLists.txt 的
 *   EMBED_TXTFILES "aliyun_ca.pem" 嵌进固件。
 *
 * ★为什么甩掉 esp_crt_bundle_attach：bundle 里 100+ 条根证书，每次握手都要
 *   逐条 parse + 匹配，实测 1.8 秒（识别和合成各付一次）。只认这两条后
 *   降到 200ms 量级 —— 对"说完话要立刻应答"的对话链路，这是整秒级的收益。
 * ★`nls tls <host>` 的探测仍用 bundle：它是诊断任意域名的，不该被固定证书限制。 */
extern const char aliyun_ca_pem_start[] asm("_binary_aliyun_ca_pem_start");

/* ==================== 停止口令 ====================
 *
 * 为什么要有：连续对话（APP_VOICE_FOLLOWUP_ENABLE）在每次回答念完后会自动开
 * 6 秒免唤醒窗口。安静时很好用；但环境噪音一旦被 VAD 判成"有人接话"，
 * 就会一轮接一轮地识别下去，用户手里没有刹车，只能等它自己超时。
 *
 * 命中后做四件事（见下面的分派处）：
 *   ① 当场停掉这一轮聆听（录音丢弃，不上传）
 *   ② 拒绝下一次自动续听（念完也不再开窗）
 *   ③ 播一声本地应答（app_say，几毫秒出声）
 *   ④ 本句不送大模型
 *
 * ★匹配是"包含即命中"，所以词不能太短太常见 ——
 *   "好""行""嗯""可以"这类一句话里到处都有的词绝对不要放进来。
 * ★优先级最高：排在动画触发词、天气、电量直答之前。刹车不能被别的分支吃掉。
 */
#if APP_VOICE_STOP_PHRASE_ENABLE && APP_NLS_ENABLE
static const char *const s_stop_phrases[] = {
    "不用了",   "不用啦",   "不用聊了", "不聊了",
    "别聊了",   "别说了",   "不要说了", "停一下",
    "停止对话", "结束对话", "结束吧",   "退下",
    "休息吧",   "睡觉吧",   "再见",     "拜拜",
};

static bool stop_phrase_hit(const char *text)
{
    if (text == NULL || text[0] == '\0') return false;

    for (size_t i = 0; i < sizeof(s_stop_phrases) / sizeof(s_stop_phrases[0]); i++) {
        if (strstr(text, s_stop_phrases[i]) != NULL) {
            ESP_LOGI(TAG, "命中停止口令「%s」", s_stop_phrases[i]);
            return true;
        }
    }
    return false;
}
#endif

#if !APP_NLS_ENABLE
/* ------------------------------------------------------------------ */
/* 关掉时：保留同名空实现，让调用方（app_voice / app_cli / main）不用改 */
/* ------------------------------------------------------------------ */
esp_err_t app_nls_start(void) { return ESP_OK; }
void app_nls_get_stats(app_nls_stats_t *out) { if (out) memset(out, 0, sizeof(*out)); }
esp_err_t app_nls_set_appkey(const char *v) { (void)v; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_nls_set_ak(const char *v) { (void)v; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_nls_set_sk(const char *v) { (void)v; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_nls_clear_secret(void) { return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_nls_token_refresh(bool force) { (void)force; return ESP_ERR_NOT_SUPPORTED; }
bool app_nls_token_begin(bool force) { (void)force; return false; }
bool app_nls_tls_probe(const char *host) { (void)host; return false; }
esp_err_t app_nls_asr(const int16_t *pcm, uint32_t n, char *out, size_t out_n)
{ (void)pcm; (void)n; (void)out; (void)out_n; return ESP_ERR_NOT_SUPPORTED; }
bool app_nls_submit(const int16_t *pcm, uint32_t n) { (void)pcm; (void)n; return false; }
esp_err_t app_nls_token_get(char *out, size_t n) { (void)out; (void)n; return ESP_ERR_NOT_SUPPORTED; }

#else  /* APP_NLS_ENABLE */

/* ===================================================================== */
/* ① 自足 SHA1 + HMAC + Base64（只用于算签名）                            */
/* ===================================================================== */

typedef struct {
    uint32_t h[5];
    uint64_t total;             /* 已喂进来的字节数 */
    uint8_t  blk[64];
    size_t   used;
} sha1_t;

static inline uint32_t rol32(uint32_t x, int n)
{
    return (x << n) | (x >> (32 - n));
}

static void sha1_block(sha1_t *c, const uint8_t *p)
{
    uint32_t w[80];

    for (int i = 0; i < 16; i++) {
        w[i] = ((uint32_t)p[i * 4] << 24) | ((uint32_t)p[i * 4 + 1] << 16) |
               ((uint32_t)p[i * 4 + 2] << 8) | (uint32_t)p[i * 4 + 3];
    }
    for (int i = 16; i < 80; i++) {
        w[i] = rol32(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
    }

    uint32_t a = c->h[0], b = c->h[1], cc = c->h[2], d = c->h[3], e = c->h[4];

    for (int i = 0; i < 80; i++) {
        uint32_t f, k;
        if (i < 20)      { f = (b & cc) | ((~b) & d);          k = 0x5A827999u; }
        else if (i < 40) { f = b ^ cc ^ d;                     k = 0x6ED9EBA1u; }
        else if (i < 60) { f = (b & cc) | (b & d) | (cc & d);  k = 0x8F1BBCDCu; }
        else             { f = b ^ cc ^ d;                     k = 0xCA62C1D6u; }

        const uint32_t t = rol32(a, 5) + f + e + k + w[i];
        e = d; d = cc; cc = rol32(b, 30); b = a; a = t;
    }

    c->h[0] += a; c->h[1] += b; c->h[2] += cc; c->h[3] += d; c->h[4] += e;
}

static void sha1_init(sha1_t *c)
{
    c->h[0] = 0x67452301u; c->h[1] = 0xEFCDAB89u; c->h[2] = 0x98BADCFEu;
    c->h[3] = 0x10325476u; c->h[4] = 0xC3D2E1F0u;
    c->total = 0;
    c->used  = 0;
}

static void sha1_update(sha1_t *c, const uint8_t *p, size_t n)
{
    c->total += n;

    while (n > 0) {
        const size_t take = (64 - c->used < n) ? (64 - c->used) : n;
        memcpy(&c->blk[c->used], p, take);
        c->used += take;
        p += take;
        n -= take;

        if (c->used == 64) {
            sha1_block(c, c->blk);
            c->used = 0;
        }
    }
}

static void sha1_final(sha1_t *c, uint8_t out[20])
{
    const uint64_t bits = c->total * 8u;

    /* 补 0x80，再补 0 到 56 字节，最后 8 字节放大端 bit 数 */
    const uint8_t pad0 = 0x80;
    sha1_update(c, &pad0, 1);

    const uint8_t zero = 0;
    while (c->used != 56) sha1_update(c, &zero, 1);

    uint8_t lenb[8];
    for (int i = 0; i < 8; i++) lenb[i] = (uint8_t)(bits >> (56 - 8 * i));
    sha1_update(c, lenb, 8);

    for (int i = 0; i < 5; i++) {
        out[i * 4 + 0] = (uint8_t)(c->h[i] >> 24);
        out[i * 4 + 1] = (uint8_t)(c->h[i] >> 16);
        out[i * 4 + 2] = (uint8_t)(c->h[i] >> 8);
        out[i * 4 + 3] = (uint8_t)(c->h[i]);
    }
}

/* key 长度任意（>64 先哈希），输出 20 字节 */
static void hmac_sha1(const uint8_t *key, size_t key_len,
                      const uint8_t *msg, size_t msg_len, uint8_t out[20])
{
    uint8_t k[64] = {0};
    uint8_t ipad[64], opad[64];

    if (key_len > sizeof(k)) {
        sha1_t t;
        sha1_init(&t);
        sha1_update(&t, key, key_len);
        sha1_final(&t, k);
    } else {
        memcpy(k, key, key_len);
    }

    for (int i = 0; i < 64; i++) {
        ipad[i] = (uint8_t)(k[i] ^ 0x36);
        opad[i] = (uint8_t)(k[i] ^ 0x5C);
    }

    uint8_t inner[20];
    sha1_t s;
    sha1_init(&s);
    sha1_update(&s, ipad, sizeof(ipad));
    sha1_update(&s, msg, msg_len);
    sha1_final(&s, inner);

    sha1_init(&s);
    sha1_update(&s, opad, sizeof(opad));
    sha1_update(&s, inner, sizeof(inner));
    sha1_final(&s, out);
}

static void base64_encode(const uint8_t *in, size_t n, char *out)
{
    static const char T[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t i = 0, o = 0;

    while (i + 2 < n) {
        const uint32_t v = ((uint32_t)in[i] << 16) | ((uint32_t)in[i + 1] << 8) | in[i + 2];
        out[o++] = T[(v >> 18) & 0x3F];
        out[o++] = T[(v >> 12) & 0x3F];
        out[o++] = T[(v >> 6) & 0x3F];
        out[o++] = T[v & 0x3F];
        i += 3;
    }

    if (n - i == 1) {
        const uint32_t v = (uint32_t)in[i] << 16;
        out[o++] = T[(v >> 18) & 0x3F];
        out[o++] = T[(v >> 12) & 0x3F];
        out[o++] = '=';
        out[o++] = '=';
    } else if (n - i == 2) {
        const uint32_t v = ((uint32_t)in[i] << 16) | ((uint32_t)in[i + 1] << 8);
        out[o++] = T[(v >> 18) & 0x3F];
        out[o++] = T[(v >> 12) & 0x3F];
        out[o++] = T[(v >> 6) & 0x3F];
        out[o++] = '=';
    }

    out[o] = '\0';
}

/* 阿里云规定的百分号编码（含"空格必须是 %20、十六进制大写"这些规则）
 * 已抽到 app_text.c 的 app_app_pct_encode()，TTS 拼 URL 时也要用同一份。 */

/* ===================================================================== */
/* ② 极简 JSON 取值 → 已抽到 app_text.c                                  */
/*   app_app_json_get_str() / app_app_json_get_int()                              */
/* ★不要在本文件里再写一份：UTF-8 被当成码点二次编码的坑就是在旧副本里踩的。 */
/* ===================================================================== */


/* ===================================================================== */
/* ③ 状态与存储                                                          */
/* ===================================================================== */

#define NLS_NVS_NS   "nls"
#define NLS_K_APPKEY "appkey"
#define NLS_K_AK     "ak"
#define NLS_K_SK     "sk"

/* 录音缓冲上限：APP_VOICE_MAX_UTT_MS 毫秒 @16k = 样本数 */
#define NLS_MAX_SAMPLES  ((uint32_t)(APP_VOICE_MAX_UTT_MS * 16))

static app_nls_stats_t s_st;
static portMUX_TYPE    s_st_mux = portMUX_INITIALIZER_UNLOCKED;

static char     s_appkey[48];
static char     s_ak[64];
static char     s_sk[64];

static char     s_token[256];
static int64_t  s_token_expire;         /* Unix 秒；0 = 没有 */

static SemaphoreHandle_t s_api_mux;     /* 串行化"取 token"这条读改写路径 */
static SemaphoreHandle_t s_job_sem;     /* 有新任务（识别 / 换 token） */
static portMUX_TYPE      s_job_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool     s_job_busy;

/* 任务类型：同一个任务、同一个信号量，两类活儿串行做。
 * ★为什么换 Token 也要排队进这个任务：TLS 握手要几 KB 栈，而命令行任务的栈
 *   只有 4KB —— 在那边握手指令一敲就爆栈重启（本工程踩过）。 */
enum { NLS_JOB_ASR = 0, NLS_JOB_TOKEN = 1, NLS_JOB_TLS = 2 };
static volatile int  s_job_kind;
static volatile bool s_job_force;
static TaskHandle_t  s_task;            /* 识别任务句柄：用来判断"我是不是在识别任务里" */
static char          s_probe_host[80];  /* `nls tls <host>` 用 */

static int16_t *s_pcm;                  /* PSRAM，NLS_MAX_SAMPLES 个样本（16k，录音原样） */
static uint32_t s_pcm_n;

/* 16k → 8k 下采样后的上传缓冲（PSRAM，s_pcm 的一半）。
 * ★为什么单独一块：上传量直接决定 ASR 耗时（实测 160KB 要 22 秒），
 *   降到 8k 后同一句话只有 80KB；而"关舵机/点点头"这种短句对 8k 完全不敏感
 *   （电话语音就是 8k，ASR 模型本来就是按这个频带训练的）。
 * ★不做原地转换：录音缓冲里那一句还要留给 `nls asr`/调试台复听。 */
static int16_t *s_pcm8;
static uint32_t s_pcm8_cap;

/* 签名用的中间缓冲（约 8KB）。
 * ★不能放 .bss：内部 RAM 本来就紧（WiFi 的 DMA 缓冲、语音任务栈都在抢），
 *   8KB 静态占位实测直接把 esp_wifi_init 的 malloc 挤失败
 *   （"malloc buffer fail / Expected to init 10 rx buffer, actual is 7"）。
 * ★也不能放栈：CLI 任务栈 8KB，TLS 握手本身还要吃几 KB。
 *   所以启动时从 PSRAM 拿一块，只在换 Token 期间用（外面有 s_api_mux 串行化）。 */
typedef struct {
    char canon[768];        /* 规范化查询串 */
    char enc_canon[2400];   /* 再编码一次给 StringToSign */
    char to_sign[2432];     /* GET&%2F&... */
    char url[2600];         /* 带签名的完整 URL */
} nls_scratch_t;

static nls_scratch_t *s_scratch;

static void stats_sync_from_state(void)
{
    portENTER_CRITICAL(&s_st_mux);
    s_st.configured  = (s_appkey[0] && s_ak[0] && s_sk[0]);
    s_st.token_valid = (s_token_expire > (int64_t)time(NULL) + APP_NLS_TOKEN_MARGIN_S);
    s_st.token_expire = s_token_expire;
    s_st.has_sk      = (s_sk[0] != '\0');
    s_st.busy        = s_job_busy;
    strncpy(s_st.appkey, s_appkey, sizeof(s_st.appkey) - 1);
    s_st.appkey[sizeof(s_st.appkey) - 1] = '\0';
    snprintf(s_st.ak_mask, sizeof(s_st.ak_mask), "%.4s****%.4s",
             s_ak[0] ? s_ak : "----",
             s_ak[0] ? s_ak + (strlen(s_ak) > 4 ? strlen(s_ak) - 4 : 0) : "----");
    portEXIT_CRITICAL(&s_st_mux);
}

/* ---------------- NVS ---------------- */

static esp_err_t nvs_read_str(const char *key, char *out, size_t n)
{
    out[0] = '\0';

    nvs_handle_t h;
    esp_err_t err = nvs_open(NLS_NVS_NS, NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) return ESP_OK;
    if (err != ESP_OK) return err;

    size_t len = n;
    err = nvs_get_str(h, key, out, &len);
    nvs_close(h);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        out[0] = '\0';
        return ESP_OK;
    }
    return err;
}

static esp_err_t nvs_write_str(const char *key, const char *val)
{
    nvs_handle_t h;
    ESP_RETURN_ON_ERROR(nvs_open(NLS_NVS_NS, NVS_READWRITE, &h), TAG, "打开 NVS 失败");

    esp_err_t err;
    if (val == NULL || val[0] == '\0') {
        err = nvs_erase_key(h, key);
        if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
    } else {
        err = nvs_set_str(h, key, val);
    }

    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

/* ===================================================================== */
/* ④ Token：签名 + 请求                                                   */
/* ===================================================================== */

/* 追加一个 "&k=v"（k/v 都做百分号编码）。first 为真时不加 & */
static void kv_append(char *buf, size_t cap, bool *first, const char *k, const char *v)
{
    char ek[64], ev[512];
    app_pct_encode(k, ek, sizeof(ek));
    app_pct_encode(v, ev, sizeof(ev));

    const size_t used = strlen(buf);
    if (used + 1 >= cap) return;

    snprintf(buf + used, cap - used, "%s%s=%s", *first ? "" : "&", ek, ev);
    *first = false;
}

/* 把 CreateToken 的完整 URL 拼出来（含签名）。
 * 待签名的规范化串必须"参数名按字典序"——下面 9 个参数的顺序就是 ASCII 序，
 * 加参数时务必插到正确位置，否则签名会静默算错（服务器只回一个 InvalidSignature）。 */
static esp_err_t nls_sign_url(void)
{
    if (!s_ak[0] || !s_sk[0]) return ESP_ERR_INVALID_STATE;

    nls_scratch_t *sc = s_scratch;
    if (sc == NULL) return ESP_ERR_NO_MEM;

    /* Timestamp 是签名字段 → 没对时必然失败，这里直接拒绝，不发那个注定失败的请求 */
    const time_t now = time(NULL);
    if (now < 1700000000) return ESP_ERR_INVALID_STATE;

    struct tm tm_utc;
    gmtime_r(&now, &tm_utc);
    char ts[32];
    strftime(ts, sizeof(ts), "%Y-%m-%dT%H:%M:%SZ", &tm_utc);

    char nonce[40];
    snprintf(nonce, sizeof(nonce), "%08x%08x%08x",
             (unsigned)esp_random(), (unsigned)esp_random(), (unsigned)esp_random());

    /* --- 规范化查询串（除 Signature 外的全部参数，字典序） --- */
    bool first = true;
    sc->canon[0] = '\0';
    kv_append(sc->canon, sizeof(sc->canon), &first, "AccessKeyId",      s_ak);
    kv_append(sc->canon, sizeof(sc->canon), &first, "Action",           "CreateToken");
    kv_append(sc->canon, sizeof(sc->canon), &first, "Format",           "JSON");
    kv_append(sc->canon, sizeof(sc->canon), &first, "RegionId",         APP_NLS_REGION);
    kv_append(sc->canon, sizeof(sc->canon), &first, "SignatureMethod",  "HMAC-SHA1");
    kv_append(sc->canon, sizeof(sc->canon), &first, "SignatureNonce",   nonce);
    kv_append(sc->canon, sizeof(sc->canon), &first, "SignatureVersion", "1.0");
    kv_append(sc->canon, sizeof(sc->canon), &first, "Timestamp",        ts);
    kv_append(sc->canon, sizeof(sc->canon), &first, "Version",          "2019-02-28");

    /* --- StringToSign = GET & %2F & (再编码一次的规范化串) --- */
    app_pct_encode(sc->canon, sc->enc_canon, sizeof(sc->enc_canon));
    snprintf(sc->to_sign, sizeof(sc->to_sign), "GET&%%2F&%s", sc->enc_canon);

    /* --- HMAC-SHA1(key = SK + "&", msg = StringToSign) → Base64 → 再编码 --- */
    char key[80];
    snprintf(key, sizeof(key), "%s&", s_sk);

    uint8_t mac[20];
    hmac_sha1((const uint8_t *)key, strlen(key),
              (const uint8_t *)sc->to_sign, strlen(sc->to_sign), mac);

    char b64[40];
    base64_encode(mac, sizeof(mac), b64);

    char enc_sig[80];
    app_pct_encode(b64, enc_sig, sizeof(enc_sig));

    snprintf(sc->url, sizeof(sc->url), "https://%s/?%s&Signature=%s",
             APP_NLS_META_ENDPOINT, sc->canon, enc_sig);
    return ESP_OK;
}

/* 读 HTTP 响应体（最多 cap-1 字节），返回实际读到多少 */
static int http_read_body(esp_http_client_handle_t c, char *buf, int cap)
{
    int total = 0;

    while (total < cap - 1) {
        const int r = esp_http_client_read(c, buf + total, cap - 1 - total);
        if (r <= 0) break;
        total += r;
    }

    buf[total] = '\0';
    return total;
}

static esp_err_t nls_token_fetch(void)
{
    /* 先记一次"尝试"：命令行靠这个计数判断本轮是否跑完，
       所以必须放在所有提前返回【之前】，否则前置条件不满足时命令行只会看到"超时"。 */
    portENTER_CRITICAL(&s_st_mux);
    s_st.token_attempts++;
    portEXIT_CRITICAL(&s_st_mux);

    ESP_RETURN_ON_FALSE(s_ak[0] && s_sk[0], ESP_ERR_INVALID_STATE, TAG,
                        "还没有 AK/SK → `nls ak <id>` + `nls sk <secret>`");
    ESP_RETURN_ON_FALSE(app_net_is_up(), ESP_ERR_INVALID_STATE, TAG,
                        "网络没通 → 先 `net st` 看连接");
    ESP_RETURN_ON_FALSE(app_net_time_synced(), ESP_ERR_INVALID_STATE, TAG,
                        "时间没同步（Timestamp 是签名字段）→ 等几秒或 `net st` 看");

    esp_err_t err = nls_sign_url();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "拼签名失败（多半是还没对时）");
        return err;
    }

    /* ★和 ASR 一样走"先固定根证书、失败再退 bundle"两次尝试。
     *   Token 这条更需要它：换不到 Token 的话，识别和合成全都不能用，
     *   而根证书是写死在固件里的 —— 阿里云一换 CA 就永久失效。 */
    char body[512] = {0};
    int  http_code = 0;
    const char *trust = "fixed";

    for (int attempt = 0; attempt < 2; attempt++) {
        esp_http_client_config_t cfg = {
            .url               = s_scratch->url,
            .method            = HTTP_METHOD_GET,
            .timeout_ms        = APP_NLS_HTTP_TIMEOUT_MS,
            .buffer_size       = 1024,
        };
        if (attempt == 0) {
            cfg.cert_pem = aliyun_ca_pem_start;      /* 固定根证书：握手 ~0.2s */
        } else {
            cfg.crt_bundle_attach = esp_crt_bundle_attach;
            trust = "bundle";
        }

        esp_http_client_handle_t c = esp_http_client_init(&cfg);
        ESP_RETURN_ON_FALSE(c != NULL, ESP_ERR_NO_MEM, TAG, "http client 初始化失败");

        http_code = 0;
        body[0] = '\0';

        err = esp_http_client_open(c, 0);
        if (err == ESP_OK) {
            (void)esp_http_client_fetch_headers(c);
            http_code = esp_http_client_get_status_code(c);
            http_read_body(c, body, sizeof(body));
            esp_http_client_close(c);
        }
        esp_http_client_cleanup(c);

        if (err == ESP_OK) break;

        if (attempt == 0 && err == ESP_ERR_HTTP_CONNECT) {
            ESP_LOGW(TAG, "换 Token：固定根证书握手失败 → 换系统证书包再试一次");
            continue;
        }
        break;
    }

    if (err != ESP_OK) {
        /* ★ESP_ERR_HTTP_CONNECT 有两种完全不同的原因，别混着猜：
             ① TLS 握手时内部 RAM 不够（mbedtls_ssl_setup returned -0x008D = ALLOC_FAILED）；
             ② 证书校验失败（mbedtls_ssl_handshake returned -0x2700 = CERT_VERIFY_FAILED）。
           把内存数字和时间一并打出来，两种都能一眼区分。 */
        char when[48] = "?";
        const time_t now = time(NULL);
        struct tm tmv;
        if (localtime_r(&now, &tmv) != NULL) {
            strftime(when, sizeof(when), "%Y-%m-%d %H:%M:%S", &tmv);
        }

        ESP_LOGE(TAG, "换 Token 失败：%s（信任链 %s，设备时间 %s%s）",
                 esp_err_to_name(err), trust, when,
                 app_net_time_synced() ? "" : " 未同步");
        ESP_LOGE(TAG, "  内部 RAM 空闲 %u B / 最大块 %u B，PSRAM 空闲 %u B",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
        portENTER_CRITICAL(&s_st_mux);
        s_st.token_err = (int)err;
        portEXIT_CRITICAL(&s_st_mux);
        return err;
    }

    char tok[256];
    long expire = 0;

    if (http_code != 200 || !app_json_get_str(body, "Id", tok, sizeof(tok)) || tok[0] == '\0') {
        char code[48] = "", msg[96] = "";
        app_json_get_str(body, "Code", code, sizeof(code));
        app_json_get_str(body, "Message", msg, sizeof(msg));

        ESP_LOGE(TAG, "换 Token 被拒（HTTP %d）%s %s", http_code, code, msg);
        if (strcmp(code, "InvalidAccessKeyId.NotFound") == 0 ||
            strcmp(code, "SignatureDoesNotMatch") == 0) {
            ESP_LOGE(TAG, "  → AK 或 SK 不对：`nls st` 看 ak_mask 是不是你期望的那个账号");
        }
        portENTER_CRITICAL(&s_st_mux);
        s_st.token_err = http_code;
        portEXIT_CRITICAL(&s_st_mux);
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (!app_json_get_int(body, "ExpireTime", &expire)) expire = (long)time(NULL) + 3600;

    portENTER_CRITICAL(&s_st_mux);
    strncpy(s_token, tok, sizeof(s_token) - 1);
    s_token[sizeof(s_token) - 1] = '\0';
    s_token_expire = (int64_t)expire;
    s_st.token_reqs++;
    s_st.token_err = 0;
    s_st.token_valid = true;
    s_st.token_expire = s_token_expire;
    portEXIT_CRITICAL(&s_st_mux);

    const long left = (long)(s_token_expire - (int64_t)time(NULL));
    ESP_LOGI(TAG, "Token 已刷新：有效期约 %ld 分钟（到期时刻 %ld）", left / 60, (long)s_token_expire);
    return ESP_OK;
}

esp_err_t app_nls_token_refresh(bool force)
{
    if (s_api_mux == NULL) return ESP_ERR_INVALID_STATE;

    /* ★只在识别任务里做真正的网络往返：它的栈在 PSRAM（10KB），装得下 TLS 握手。
     *   其它任务（命令行 4KB / main）只能投递，否则一敲 `nls token` 就爆栈重启。 */
    if (s_task == NULL || xTaskGetCurrentTaskHandle() != s_task) {
        return app_nls_token_begin(force) ? ESP_OK : ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_api_mux, portMAX_DELAY);

    esp_err_t err = ESP_OK;
    const bool still_ok = (s_token[0] != '\0') &&
                          (s_token_expire > (int64_t)time(NULL) + APP_NLS_TOKEN_MARGIN_S);

    if (!force && still_ok) {
        ESP_LOGI(TAG, "Token 还有效（剩 %d 分钟），不重复换",
                 (int)((s_token_expire - (int64_t)time(NULL)) / 60));
    } else {
        err = nls_token_fetch();
    }

    xSemaphoreGive(s_api_mux);
    stats_sync_from_state();
    return err;
}

esp_err_t app_nls_token_get(char *out, size_t n)
{
    if (out == NULL || n == 0) return ESP_ERR_INVALID_ARG;
    out[0] = '\0';

    /* 1) 手里这张还没到期：直接给。TTS 每播一句都要用一次 Token，
          绝不能每次都重新换票（那等于每句话多付一次 TLS 往返）。 */
    portENTER_CRITICAL(&s_st_mux);
    const bool ok = (s_token[0] != '\0') &&
                    (s_token_expire > (int64_t)time(NULL) + APP_NLS_TOKEN_MARGIN_S);
    if (ok) {
        strncpy(out, s_token, n - 1);
        out[n - 1] = '\0';
    }
    portEXIT_CRITICAL(&s_st_mux);
    if (ok) return ESP_OK;

    /* 2) 没有/快过期：投递给识别任务换一张，然后在这里等。
       ★不能在调用者（TTS 任务之外的命令行 4KB 栈）里直接做 TLS。 */
    if (s_task != NULL && xTaskGetCurrentTaskHandle() == s_task) {
        return app_nls_token_refresh(true);      /* 已经在识别任务里：同步做完就行 */
    }

    if (!app_nls_token_begin(true)) return ESP_ERR_INVALID_STATE;

    for (int i = 0; i < 150; i++) {              /* 最多等 15 秒 */
        vTaskDelay(pdMS_TO_TICKS(100));

        portENTER_CRITICAL(&s_st_mux);
        const bool got = (s_token[0] != '\0') &&
                         (s_token_expire > (int64_t)time(NULL) + APP_NLS_TOKEN_MARGIN_S);
        if (got) {
            strncpy(out, s_token, n - 1);
            out[n - 1] = '\0';
        }
        portEXIT_CRITICAL(&s_st_mux);

        if (got) return ESP_OK;
        if (!s_job_busy) break;                  /* 任务跑完了还是没票 → 失败 */
    }
    return ESP_ERR_TIMEOUT;
}

bool app_nls_token_begin(bool force)
{
    if (!s_st.started || s_job_sem == NULL) return false;

    portENTER_CRITICAL(&s_job_mux);
    if (s_job_busy) {                       /* 正在识别/换 token：不排队 */
        portEXIT_CRITICAL(&s_job_mux);
        return false;
    }
    s_job_busy  = true;
    s_job_kind  = NLS_JOB_TOKEN;
    s_job_force = force;
    portEXIT_CRITICAL(&s_job_mux);

    portENTER_CRITICAL(&s_st_mux);
    s_st.busy = true;
    portEXIT_CRITICAL(&s_st_mux);

    xSemaphoreGive(s_job_sem);
    return true;
}

bool app_nls_tls_probe(const char *host)
{
    if (s_st.started == false || s_job_sem == NULL || host == NULL || host[0] == '\0') {
        return false;
    }

    portENTER_CRITICAL(&s_job_mux);
    if (s_job_busy) {
        portEXIT_CRITICAL(&s_job_mux);
        return false;
    }
    s_job_busy = true;
    s_job_kind = NLS_JOB_TLS;
    portEXIT_CRITICAL(&s_job_mux);

    strncpy(s_probe_host, host, sizeof(s_probe_host) - 1);
    s_probe_host[sizeof(s_probe_host) - 1] = '\0';

    portENTER_CRITICAL(&s_st_mux);
    s_st.busy = true;
    portEXIT_CRITICAL(&s_st_mux);

    xSemaphoreGive(s_job_sem);
    return true;
}

static esp_err_t nls_asr_once(const int16_t *pcm, uint32_t samples,
                              char *text, size_t text_n,
                              int *http_out, int *status_out)
{
    ESP_RETURN_ON_FALSE(pcm != NULL && samples > 0, ESP_ERR_INVALID_ARG, TAG, "没有音频");
    ESP_RETURN_ON_FALSE(app_net_is_up(), ESP_ERR_INVALID_STATE, TAG,
                        "网络没通 → 先 `net st` 看连接");

    if (http_out)   *http_out = 0;
    if (status_out) *status_out = 0;
    if (text && text_n) text[0] = '\0';

    /* Token 快到期就先换，省掉"第一句必失败一次再重试"的那种偶发问题 */
    if (s_token[0] == '\0' ||
        s_token_expire <= (int64_t)time(NULL) + APP_NLS_TOKEN_MARGIN_S) {
        const esp_err_t terr = app_nls_token_refresh(false);
        if (terr != ESP_OK) return terr;
    }

    /* ---- 16k → 8k：上传量直接减半 ----
     * ASR 是"整段一次性 POST"，耗时几乎正比于字节数（实测 160KB / 22 秒）。
     * 相邻两样本取平均再抽取 = 一阶低通 + 2:1 抽取，对语音完全够用
     * （电话语音就是 8k，ASR 模型也按这个频带训练）。 */
    uint32_t rate = 16000;
    if (s_pcm8 != NULL && s_pcm8_cap > 0 && samples >= 2) {
        uint32_t n8 = samples / 2;
        if (n8 > s_pcm8_cap) n8 = s_pcm8_cap;
        for (uint32_t i = 0; i < n8; i++) {
            const int32_t a = pcm[2 * i];
            const int32_t b = pcm[2 * i + 1];
            s_pcm8[i] = (int16_t)((a + b) / 2);
        }
        pcm     = s_pcm8;
        samples = n8;
        rate    = 8000;
    }

    char url[384];
    snprintf(url, sizeof(url),
             "https://%s/stream/v1/asr?appkey=%s&format=pcm&sample_rate=%u"
             "&enable_punctuation_prediction=true&enable_inverse_text_normalization=true",
             APP_NLS_ENDPOINT, s_appkey, (unsigned)rate);

    char token[256];
    portENTER_CRITICAL(&s_st_mux);
    strncpy(token, s_token, sizeof(token) - 1);
    token[sizeof(token) - 1] = '\0';
    portEXIT_CRITICAL(&s_st_mux);

    ESP_RETURN_ON_FALSE(token[0] != '\0', ESP_ERR_INVALID_STATE, TAG, "没有 Token");

    /* ★时间没同步 = 证书有效期校验必然失败（时钟停在 1970 时，任何证书都
       "还没生效"），而 mbedtls 只会回一个 -0x2700，完全看不出是时钟问题。
       Token 那条路径早就有这道检查，ASR 这条以前漏了 —— 补上，
       免得"证书验证失败"这种吓人的日志其实只是还没对时。 */
    ESP_RETURN_ON_FALSE(app_net_time_synced(), ESP_ERR_INVALID_STATE, TAG,
                        "时间没同步（证书有效期校验会失败）→ 等几秒或 `net st` 看");

    /* ★两次尝试：
     *   第 1 次只认阿里云那两条根证书（握手 ~0.2s，正常路径）；
     *   第 2 次退到 esp_crt_bundle（100+ 条根，握手 ~1.8s）。
     *
     * 为什么要退：根证书是【写死在固件里】的，阿里云哪天把网关证书换成
     * 另一条 CA 签发（或中间证书链变了），第 1 次就会以 -0x2700
     * （MBEDTLS_ERR_X509_CERT_VERIFY_FAILED）失败，而设备端没有联网
     * 更新根证书的能力 —— 表现为"昨天好好的，今天每次都说没听清"。
     * 退到 bundle 只慢 1.6 秒，但把这件事从"彻底不能用"降级成"偶尔慢一点"。 */
    esp_err_t err = ESP_FAIL;
    const int bytes = (int)(samples * sizeof(int16_t));

    uint32_t t_conn = 0, t_sent = 0, t_wait = 0;
    int  http_code = 0;
    char body[512] = {0};
    const char *trust = "fixed";
    bool conn_failed = false;

    for (int attempt = 0; attempt < 2; attempt++) {
        esp_http_client_config_t cfg = {
            .url               = url,
            .method            = HTTP_METHOD_POST,
            .timeout_ms        = APP_NLS_HTTP_TIMEOUT_MS,
            /* ★buffer_size_tx 就是单个 TLS record 的上限：
               1024 时 160KB 要拆成 160 个 record，每个都要走一次
               "加密 + TCP 发送 + 等对端窗口推进"，实测只有 7 KB/s；
               提到 4096 后 record 数降到 1/4，上传耗时按比例下降。 */
            .buffer_size       = 4096,
            .buffer_size_tx    = 4096,
        };
        if (attempt == 0) {
            cfg.cert_pem = aliyun_ca_pem_start;   /* 固定根证书：握手 ~0.2s */
        } else {
            cfg.crt_bundle_attach = esp_crt_bundle_attach;
            trust = "bundle";
        }

        esp_http_client_handle_t c = esp_http_client_init(&cfg);
        ESP_RETURN_ON_FALSE(c != NULL, ESP_ERR_NO_MEM, TAG, "http client 初始化失败");

        esp_http_client_set_header(c, "X-NLS-Token", token);
        esp_http_client_set_header(c, "Content-Type", "application/octet-stream");

        /* 三段耗时分开量：握手 / 上传 / 等服务端出结果。
           合成一个总数时"11 秒"没法判断该优化哪里（握手慢 = 该复用连接；
           上传慢 = 网络；等待慢 = 服务端或音频太长）。 */
        const uint32_t t_open = (uint32_t)(esp_timer_get_time() / 1000);
        err = esp_http_client_open(c, bytes);
        t_conn = (uint32_t)(esp_timer_get_time() / 1000) - t_open;
        t_sent = 0;
        t_wait = 0;
        http_code = 0;
        body[0] = '\0';

        if (err == ESP_OK) {
            /* 分块写：8 秒录音约 256KB，一次写会要求底层 buffer 装得下整块 */
            int sent = 0;
            const uint32_t t_up = (uint32_t)(esp_timer_get_time() / 1000);
            while (sent < bytes) {
                const int chunk = (bytes - sent > 4096) ? 4096 : (bytes - sent);
                const int w = esp_http_client_write(c, (const char *)pcm + sent, chunk);
                if (w <= 0) { err = ESP_FAIL; break; }
                sent += w;
            }
            t_sent = (uint32_t)(esp_timer_get_time() / 1000) - t_up;
        }

        if (err == ESP_OK) {
            const uint32_t t_rsp = (uint32_t)(esp_timer_get_time() / 1000);
            (void)esp_http_client_fetch_headers(c);
            http_code = esp_http_client_get_status_code(c);
            http_read_body(c, body, sizeof(body));
            t_wait = (uint32_t)(esp_timer_get_time() / 1000) - t_rsp;
        }

        esp_http_client_close(c);
        esp_http_client_cleanup(c);

        if (err == ESP_OK) break;                 /* 通了，不用退 bundle */

        /* 只有"建连/握手"这一层失败才值得换证书包再试一次：
           传到一半断了、等响应超时，换根证书也救不回来。 */
        conn_failed = (err == ESP_ERR_HTTP_CONNECT);
        if (attempt == 0 && conn_failed) {
            ESP_LOGW(TAG, "固定根证书握手失败（%s）→ 换系统证书包再试一次",
                     esp_err_to_name(err));
            continue;
        }
        break;
    }

    if (http_out) *http_out = http_code;

    /* 音频本身才 2~3 秒，总耗时却有 11 秒时，看这一行就知道该改哪儿 */
    ESP_LOGI(TAG, "耗时分解：建连+握手 %u ms / 上传 %u ms / 等服务端 %u ms"
                  "（音频 %u ms @%u Hz，上传 %u 字节，信任链 %s）",
             (unsigned)t_conn, (unsigned)t_sent, (unsigned)t_wait,
             (unsigned)(samples / (rate / 1000)), (unsigned)rate,
             (unsigned)(samples * 2), trust);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "上传失败：%s", esp_err_to_name(err));

        if (conn_failed) {
            /* 把"证书类失败"和"网络类失败"分开说清楚，省得下次又靠猜 */
            char when[48] = "未知";
            const time_t now = time(NULL);
            struct tm tmv;
            if (localtime_r(&now, &tmv) != NULL) {
                strftime(when, sizeof(when), "%Y-%m-%d %H:%M:%S", &tmv);
            }
            ESP_LOGE(TAG, "  → 建连/握手失败。设备时间 %s（%s）。"
                          "若连续复现：`nls tls %s` 会用系统证书包探测并打出 mbedtls 逐步日志；"
                          "`net st` 看时间是否同步。",
                     when, app_net_time_synced() ? "已同步" : "未同步", APP_NLS_ENDPOINT);

            /* ★把内部 RAM 一起打出来（和换 Token 那条分支对齐）。
               -0x2700 / -0x3000 这两种"证书类"错误，在内部 RAM 见底时
               同样会出现：PSA 的签名校验、crt_bundle 的 CA 回调都要现分配，
               分配不出来就变成"校验不通过"或"致命错误"——只看错误码
               分不清是"证书真的不对"还是"内存不够"。 */
            ESP_LOGE(TAG, "  内部 RAM 空闲 %u B / 最大块 %u B，PSRAM 空闲 %u B（信任链 %s）",
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                     (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM), trust);
        }
        return err;
    }

    long status = 0;
    app_json_get_int(body, "status", &status);
    if (status_out) *status_out = (int)status;

    char msg[96] = "";
    app_json_get_str(body, "message", msg, sizeof(msg));

    if (status != 20000000) {
        ESP_LOGE(TAG, "识别被拒：status=%ld %s（HTTP %d）", status, msg, http_code);

        /* 40000001 = Token 无效/过期：作废缓存，下次自动换 */
        if (status == 40000001) {
            portENTER_CRITICAL(&s_st_mux);
            s_token[0]      = '\0';
            s_token_expire  = 0;
            portEXIT_CRITICAL(&s_st_mux);
            ESP_LOGW(TAG, "  → Token 失效，已作废（下次自动重新获取）");
        } else if (status == 40000005) {
            ESP_LOGW(TAG, "  → 触发 QPS/并发上限，稍后再试");
        }
        return ESP_ERR_INVALID_RESPONSE;
    }

    char result[APP_NLS_TEXT_MAX] = "";
    app_json_get_str(body, "result", result, sizeof(result));

    if (text && text_n) {
        snprintf(text, text_n, "%s", result);
    }

    if (result[0] == '\0') {
        ESP_LOGW(TAG, "识别成功但结果是空的（可能是纯静音/太轻）");
        return ESP_ERR_NOT_FOUND;
    }

    return ESP_OK;
}

esp_err_t app_nls_asr(const int16_t *pcm, uint32_t samples, char *out, size_t out_n)
{
    char text[APP_NLS_TEXT_MAX] = "";
    int  http_code = 0, status = 0;
    const uint32_t t0 = (uint32_t)(esp_timer_get_time() / 1000);

    portENTER_CRITICAL(&s_st_mux);
    s_st.asr_reqs++;
    s_st.busy = true;
    portEXIT_CRITICAL(&s_st_mux);

    /* 灯环：上传 + 等阿里云这段时间是"思考"。★放在临界区外：
       场景接口自己拿互斥量，在 portENTER_CRITICAL 里调会违反调度规则。 */
    app_led_scene_set(APP_LED_SCENE_THINK);

    const esp_err_t err = nls_asr_once(pcm, samples, text, sizeof(text), &http_code, &status);
    const uint32_t dt = (uint32_t)(esp_timer_get_time() / 1000) - t0;

    portENTER_CRITICAL(&s_st_mux);
    s_st.busy       = false;
    s_st.last_http  = http_code;
    s_st.last_status = status;
    s_st.last_ms    = dt;
    s_st.last_samples = samples;
    if (err == ESP_OK) {
        s_st.asr_ok++;
        strncpy(s_st.last_text, text, sizeof(s_st.last_text) - 1);
        s_st.last_text[sizeof(s_st.last_text) - 1] = '\0';
    } else {
        s_st.asr_err++;
    }
    portEXIT_CRITICAL(&s_st_mux);

    if (err == ESP_OK) {
        /* ★验收点：识别文字从串口出来（PC 调试台靠这一行决定要不要问云端）。
           离线语音包绑定、本地意图的播报分支都已删除 —— 设备不再自己答，
           也不再播任何本地语音。 */
        ESP_LOGI(TAG, "识别结果（%u ms / %.1f 秒音频）：%s",
                 (unsigned)dt, (double)samples / 16000.0, text);
    }

    /* 没有谁在这里抢播报了（TTS 走自己的任务）→ 灯环直接回待机 */
    app_led_scene_set(APP_LED_SCENE_IDLE);

    if (out && out_n) {
        snprintf(out, out_n, "%s", text);
    }
    return err;
}

/* ===================================================================== */
/* ⑥ 异步：语音会话录完一句就丢进来                                        */
/* ===================================================================== */

/* 通用 HTTPS 自检：只为了回答"到底是证书/握手的问题，还是阿里云这个域名的问题"。
 * ★必须跑在识别任务里（栈 12KB，内部 RAM）：命令行任务栈只有 4KB，握手会爆栈。 */
static void nls_tls_probe(const char *host)
{
    char url[128];
    snprintf(url, sizeof(url), "https://%s/", host);

    /* 打开 mbedtls 调试：握手每一步都会打出来，失败时能直接看出卡在哪个消息上 */
    esp_log_level_set("mbedtls", ESP_LOG_DEBUG);
    esp_log_level_set("esp-tls-mbedtls", ESP_LOG_DEBUG);

    ESP_LOGI(TAG, "TLS 探测开始：%s", url);

    esp_http_client_config_t cfg = {
        .url                   = url,
        .method                = HTTP_METHOD_GET,
        .timeout_ms            = 12000,
        .buffer_size           = 1024,
        .crt_bundle_attach     = esp_crt_bundle_attach,
        .disable_auto_redirect = true,
    };

    const uint32_t t0 = (uint32_t)(esp_timer_get_time() / 1000);
    esp_http_client_handle_t c = esp_http_client_init(&cfg);

    if (c == NULL) {
        ESP_LOGE(TAG, "TLS 探测：client 初始化失败（内存不够）");
    } else {
        const esp_err_t err = esp_http_client_open(c, 0);
        const uint32_t  dt  = (uint32_t)(esp_timer_get_time() / 1000) - t0;

        if (err == ESP_OK) {
            (void)esp_http_client_fetch_headers(c);
            const int code = esp_http_client_get_status_code(c);
            esp_http_client_close(c);
            ESP_LOGI(TAG, "TLS 探测成功：%s → HTTP %d（%u ms）", host, code, (unsigned)dt);
        } else {
            ESP_LOGE(TAG, "TLS 探测失败：%s → %s（%u ms）", host, esp_err_to_name(err),
                     (unsigned)dt);
        }
        esp_http_client_cleanup(c);
    }

    esp_log_level_set("mbedtls", ESP_LOG_WARN);
    esp_log_level_set("esp-tls-mbedtls", ESP_LOG_WARN);
}

static void nls_task(void *arg)
{
    (void)arg;

    while (1) {
        if (xSemaphoreTake(s_job_sem, portMAX_DELAY) != pdTRUE) continue;

        if (s_job_kind == NLS_JOB_TLS) {
            nls_tls_probe(s_probe_host);
        } else if (s_job_kind == NLS_JOB_TOKEN) {
            /* 这里就是"能安全做 TLS"的地方：本任务栈在内部 RAM 且比 CLI 任务大得多 */
            (void)app_nls_token_refresh(s_job_force);
        } else {
            const uint32_t n = s_pcm_n;
            if (n > 0 && s_pcm != NULL) {
                char text[APP_NLS_TEXT_MAX];
                const esp_err_t aerr = app_nls_asr(s_pcm, n, text, sizeof(text));

#if APP_LLM_AUTO_FROM_ASR
                /* ★移植点（阶段 8 P4/P5 语义）：识别成功就把这句话交给本机 DeepSeek。
                   app_llm_ask() 是【异步】的：只把问题拷进它自己的缓冲就返回，
                   结果由 llm 任务打一行「AI 回复（… ms）：…」，并在同一任务里
                   回调 TTS 念出来（APP_TTS_AUTO_FROM_LLM=1，见 app_tts.c）。
                   所以这里不需要任何 TTS 调用，也不该在这里等回复（会卡住识别任务）。
                   返回 false 的两种正常情况：没配 key / 上一问还没回 —— 丢弃即可。 */
                if (aerr == ESP_OK && text[0] != '\0') {
                    /* ★动画触发词优先：`svo anim bind 挥手 招招手` 绑过的词，
                       说到就直接播动画，本句不再送 LLM。
                       ★2026-10-21 之前 app_anim_play_by_text() 没有任何调用者 ——
                         词存进了 NVS 却永远不响，是一段死代码。这里补上唯一入口。
                       放在最前面：动画是"动作类命令"，不该被后面的问答分支吃掉。

                       ★P8 起不再直接调 app_anim_play_by_text()：
                         先"匹配"拿到 动作 + 表情 + 应答话术，再交给 app_react
                         一次性做齐三件事（以前只有舵机在动，脸和嘴没反应）。 */
                    app_anim_hit_t hit;

#if APP_VOICE_STOP_PHRASE_ENABLE
                    /* ★刹车放最前面：不能被动画触发词、天气直答或大模型吃掉。
                       命中后就地收尾，不再往下走任何一条回答路径。 */
                    if (stop_phrase_hit(text)) {
                        app_voice_session_abort();            /* 当场停掉这一轮录音 */
                        app_voice_followup_cancel();          /* 念完也别再自动开听 */
                        app_react_set_state(APP_REACT_IDLE);  /* 脸回好感度基础表情、灯回待机 */
                        (void)app_say_play(APP_SAY_NOD);      /* 本地"嗯嗯"，不走网络 */
                        ESP_LOGI(TAG, "→ 已结束这轮对话（本句不送 LLM、不再续听）");
                    } else
#endif
                    if (app_anim_find_by_text(text, &hit)) {
                        app_react_on_cmd(&hit);
                        ESP_LOGI(TAG, "命中动画触发词 → 表情 + 应答 + 动作（本句不送 LLM）");
                    }
                    /* ★本地直答：问天气这类「设备自己就知道」的事实，
                       绕一次大模型只会更慢、还可能被答成"我看不到"。
                       命中关键词就直接拼好一句话，【不再发 LLM 请求】。
                       ★P8：进播放前先切"思考"状态 —— 否则本地直答这条路
                         完全没有表情（这也是以前"天气回答时脸是呆的"的原因）。
                       ★v2：电量直答随 INA226/app_batt 一起去掉。 */
                    else if (app_weather_asked(text) && app_weather_available()) {
                        /* 天气：缓存新鲜就立刻念（0 次网络）；过期就先抓，抓完自动念。
                           没配 key 时不走这里，退回去交给大模型。 */
                        app_react_on_query();
                        (void)app_weather_answer(text);
                    } else if (app_llm_available()) {
                        app_react_on_query();
                        if (!app_llm_ask(text)) {
                            ESP_LOGW(TAG, "对话任务忙或未就绪 → 这句不回答");
                            app_react_set_state(APP_REACT_IDLE);
                        }
                    } else {
                        ESP_LOGD(TAG, "没有 DeepSeek Key → 只识别不回答");
                        app_react_set_state(APP_REACT_IDLE);
                    }
                } else {
                    /* 没识别出文字 / 上传失败：把"聆听/思考"状态收掉 */
                    app_react_set_state(APP_REACT_IDLE);
                }
#else
                (void)aerr;     /* APP_LLM_AUTO_FROM_ASR=0：只识别不回答 */
#endif
                /* ★栈余量：本任务跑的是 TLS 握手 + 证书链校验，栈给少了会直接爆栈重启，
                   串口上只看到"刚说完话就从头启动"。留着这行，调栈大小时有实测依据。 */
                ESP_LOGI(TAG, "nls 任务栈余量 %u 字节",
                         (unsigned)uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t));
            }
        }

        portENTER_CRITICAL(&s_job_mux);
        s_job_busy = false;
        portEXIT_CRITICAL(&s_job_mux);

        portENTER_CRITICAL(&s_st_mux);
        s_st.busy = false;
        portEXIT_CRITICAL(&s_st_mux);
    }
}

bool app_nls_submit(const int16_t *pcm, uint32_t samples)
{
    if (!s_st.started || s_pcm == NULL || pcm == NULL || samples == 0) return false;

    portENTER_CRITICAL(&s_job_mux);
    if (s_job_busy) {                       /* 上一句还在传：丢掉这一句，不排队 */
        portEXIT_CRITICAL(&s_job_mux);
        ESP_LOGW(TAG, "上一句还在识别，这一句丢弃");
        return false;
    }
    s_job_busy = true;
    s_job_kind = NLS_JOB_ASR;
    portEXIT_CRITICAL(&s_job_mux);

    portENTER_CRITICAL(&s_st_mux);
    s_st.busy = true;
    portEXIT_CRITICAL(&s_st_mux);

    const uint32_t n = (samples > NLS_MAX_SAMPLES) ? NLS_MAX_SAMPLES : samples;

    /* 拷贝在临界区外做：256KB 在关中断的状态下搬要好几毫秒 */
    memcpy(s_pcm, pcm, (size_t)n * sizeof(int16_t));
    s_pcm_n = n;

    xSemaphoreGive(s_job_sem);
    return true;
}

/* ===================================================================== */
/* ⑦ 配置与启动                                                          */
/* ===================================================================== */

static esp_err_t store_and_reload(const char *key, const char *val,
                                  char *dst, size_t dst_n)
{
    ESP_RETURN_ON_ERROR(nvs_write_str(key, val), TAG, "写 NVS 失败");

    if (val && val[0]) {
        strncpy(dst, val, dst_n - 1);
        dst[dst_n - 1] = '\0';
    } else {
        dst[0] = '\0';
    }
    return ESP_OK;
}

esp_err_t app_nls_set_appkey(const char *appkey)
{
    const char *v = (appkey && appkey[0]) ? appkey : "";
    if (strlen(v) >= sizeof(s_appkey)) {
        ESP_LOGE(TAG, "appkey 太长（%u 字节，上限 %u）", (unsigned)strlen(v),
                 (unsigned)sizeof(s_appkey) - 1);
        return ESP_ERR_INVALID_SIZE;
    }
    ESP_RETURN_ON_ERROR(store_and_reload(NLS_K_APPKEY, v, s_appkey, sizeof(s_appkey)),
                        TAG, "保存 appkey 失败");
    stats_sync_from_state();
    ESP_LOGI(TAG, "appkey 已保存：%s", s_appkey[0] ? s_appkey : "（已清除）");
    return ESP_OK;
}

esp_err_t app_nls_set_ak(const char *ak)
{
    const char *v = (ak && ak[0]) ? ak : "";
    if (strlen(v) >= sizeof(s_ak)) return ESP_ERR_INVALID_SIZE;

    ESP_RETURN_ON_ERROR(store_and_reload(NLS_K_AK, v, s_ak, sizeof(s_ak)),
                        TAG, "保存 AK 失败");

    /* 换了账号 → 旧 Token 是别人的，必须作废 */
    portENTER_CRITICAL(&s_st_mux);
    s_token[0]     = '\0';
    s_token_expire = 0;
    portEXIT_CRITICAL(&s_st_mux);

    stats_sync_from_state();
    ESP_LOGI(TAG, "AccessKeyId 已保存：%s（旧 Token 已作废）",
             s_ak[0] ? s_st.ak_mask : "（已清除）");
    return ESP_OK;
}

esp_err_t app_nls_set_sk(const char *sk)
{
    const char *v = (sk && sk[0]) ? sk : "";
    if (strlen(v) >= sizeof(s_sk)) return ESP_ERR_INVALID_SIZE;

    ESP_RETURN_ON_ERROR(store_and_reload(NLS_K_SK, v, s_sk, sizeof(s_sk)),
                        TAG, "保存 SK 失败");

    portENTER_CRITICAL(&s_st_mux);
    s_token[0]     = '\0';
    s_token_expire = 0;
    portEXIT_CRITICAL(&s_st_mux);

    stats_sync_from_state();
    /* ★SK 永不回显，连长度都不报——长度也是信息 */
    ESP_LOGI(TAG, "AccessKeySecret 已%s（旧 Token 已作废）", s_sk[0] ? "保存" : "清除");
    return ESP_OK;
}

esp_err_t app_nls_clear_secret(void)
{
    portENTER_CRITICAL(&s_st_mux);
    s_ak[0] = '\0';
    s_sk[0] = '\0';
    s_token[0] = '\0';
    s_token_expire = 0;
    portEXIT_CRITICAL(&s_st_mux);

    esp_err_t err = nvs_write_str(NLS_K_AK, NULL);
    if (err == ESP_OK) err = nvs_write_str(NLS_K_SK, NULL);

    stats_sync_from_state();
    ESP_LOGI(TAG, "AK/SK 已清除（appkey 保留）");
    return err;
}

void app_nls_get_stats(app_nls_stats_t *out)
{
    if (out == NULL) return;

    portENTER_CRITICAL(&s_st_mux);
    *out = s_st;
    portEXIT_CRITICAL(&s_st_mux);

    out->configured  = (s_appkey[0] && s_ak[0] && s_sk[0]);
    out->token_valid = (s_token_expire > (int64_t)time(NULL) + APP_NLS_TOKEN_MARGIN_S);
    out->token_expire = s_token_expire;
    out->busy        = s_job_busy;
}

esp_err_t app_nls_start(void)
{
    if (s_st.started) return ESP_OK;

    memset(&s_st, 0, sizeof(s_st));

    /* ★把 mbedTLS 的调试输出默认压掉。
       开了 CONFIG_MBEDTLS_DEBUG（或调过 `nls tls`）之后，ssl_msg.c 会把每个
       TLS 记录都按 INFO 打出来（"=> fetch input / in_left / f_recv returned …"）。
       这些是【正常收发】，不是错误（后面那个 (-0x…) 只是把字节数当错误码一起打）。
       但它们每秒几十行 × 每行 ~80 字节，115200 的串口会被打满 ——
       所有要打日志的任务（含语音链路）都跟着排队，反过来拖慢音频。
       需要看握手细节时用 `nls tls`，它会临时把这两个 tag 抬到 DEBUG。 */
    esp_log_level_set("mbedtls", ESP_LOG_WARN);
    esp_log_level_set("esp-tls-mbedtls", ESP_LOG_WARN);

    s_api_mux = xSemaphoreCreateMutex();
    s_job_sem = xSemaphoreCreateBinary();
    ESP_RETURN_ON_FALSE(s_api_mux && s_job_sem, ESP_ERR_NO_MEM, TAG, "创建同步对象失败");

    /* 录音缓冲放 PSRAM：256KB 从内部 RAM 拿会把 WiFi/TLS 挤爆 */
    s_pcm = heap_caps_malloc((size_t)NLS_MAX_SAMPLES * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    if (s_pcm == NULL) {
        ESP_LOGW(TAG, "PSRAM 分配失败（%u 字节）→ 自动识别不可用，只剩 `nls asr` 手动验证",
                 (unsigned)(NLS_MAX_SAMPLES * sizeof(int16_t)));
    }

    /* 8k 上采样缓冲：拿不到就退回 16k 上传（功能不变，只是慢一倍） */
    s_pcm8_cap = NLS_MAX_SAMPLES / 2;
    s_pcm8 = heap_caps_malloc((size_t)s_pcm8_cap * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    if (s_pcm8 == NULL) {
        s_pcm8_cap = 0;
        ESP_LOGW(TAG, "PSRAM 分配失败（8k 上传缓冲）→ 仍按 16k 上传，上传耗时翻倍");
    }

    /* 签名缓冲也放 PSRAM（约 8KB）：放 .bss 会把 WiFi 的 DMA 缓冲挤掉 */
    s_scratch = heap_caps_malloc(sizeof(nls_scratch_t), MALLOC_CAP_SPIRAM);
    if (s_scratch == NULL) {
        ESP_LOGW(TAG, "PSRAM 分配失败（签名缓冲）→ 只能用 `nls st` 看状态，换不了 Token");
    }

    s_appkey[0] = '\0';
    s_ak[0]     = '\0';
    s_sk[0]     = '\0';
    (void)nvs_read_str(NLS_K_APPKEY, s_appkey, sizeof(s_appkey));
    (void)nvs_read_str(NLS_K_AK,     s_ak,     sizeof(s_ak));
    (void)nvs_read_str(NLS_K_SK,     s_sk,     sizeof(s_sk));

    /* NVS 里没有就用固件里的默认 appkey（它不是密钥，写死无妨） */
    if (s_appkey[0] == '\0' && APP_NLS_APPKEY[0] != '\0') {
        strncpy(s_appkey, APP_NLS_APPKEY, sizeof(s_appkey) - 1);
        s_appkey[sizeof(s_appkey) - 1] = '\0';
    }

    s_token[0]     = '\0';
    s_token_expire = 0;
    s_job_busy     = false;

    /* ★优先级 2：低于语音采集(5)/取数(4)/会话(3)。
     *   TLS 握手 + 传 256KB 要占几秒 CPU 片段，绝不能和采集任务同优先级去抢时间片
     *   —— 采集有硬期限（I2S DMA 只有约 90ms 缓冲），掉帧直接表现为唤醒率下降。
     *   网络任务慢几毫秒没人感知，音频抢不到帧的代价却很明显。 */
    /* ★栈放【内部 RAM】，12KB。
       这里要跑 TLS 握手 + 证书链校验（crt_bundle），再加 asr 自己的
       url/token/body/result 约 1.8KB 局部量。压到 8KB 会爆栈 ——
       现象就是"说完话、还没出识别结果就从头启动"。
       （离线语音包/绑定表/本地意图都已删除，这条链路不再读 flash；
        留在内部 RAM 只是因为它比 PSRAM 快，且 WiFi 的 rx buffer 此时已分配完。）
       改动后看日志里的"nls 任务栈余量"，余量小于 2KB 就别再往下压。 */
    const BaseType_t ok = xTaskCreateWithCaps(nls_task, "nls", 12288, NULL, 2, &s_task,
                                              MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "创建识别任务失败");

    s_st.started = true;
    stats_sync_from_state();

    if (s_st.configured) {
        ESP_LOGI(TAG, "云端识别就绪（阿里云 NLS / %s / appkey=%s）—— 唤醒说一句就会自动上传",
                 APP_NLS_REGION, s_appkey);
        if (app_net_is_up() && app_net_time_synced()) {
            /* 开机先把 Token 换好：省掉第一句话多等一次 HTTPS 往返 */
            (void)app_nls_token_refresh(false);
        }
    } else {
        ESP_LOGW(TAG, "云端识别未配置 → `nls appkey <appkey>` + `nls ak <id>` + `nls sk <secret>`");
    }

    return ESP_OK;
}

#endif /* APP_NLS_ENABLE */
