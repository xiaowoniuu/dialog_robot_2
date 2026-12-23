/*
 * 天气（和风天气 QWeather）：抓一次 → 缓存 1 小时 → 直接念出来
 *
 * 链路：
 *   识别文本 → app_weather_asked() 判定
 *       命中 → 缓存新鲜？ 是 → 拼句子 → 云端 TTS → 喇叭
 *                        否 → 触发本任务的抓取 → 抓完 → 拼句子 → TTS
 *
 * 城市与 Key 都存在 NVS：
 *   weather key   <key>          → `weather key abc123`
 *   weather city  嘉兴 / 101210401 → 走 GeoAPI 查出标准名 + LocationID 再存
 *
 * ★为什么不放识别任务里同步抓：TLS 握手要 1 秒以上、栈要 12KB，
 *   放在 nls 任务里会把"识别完到出结果"整段卡住。
 * ★为什么缓存 1 小时：免费版按调用量计费，问一次抓一次既慢又费配额；
 *   24 次/天的量基本不会触发限流。
 * ★密钥只在 NVS：URL 里带 key（和风就是这么设计的），所以【绝不能打印 URL】。
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/idf_additions.h"   /* xTaskCreateWithCaps：栈放 PSRAM */

#include "esp_log.h"
#include "esp_err.h"
#include "esp_check.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "nvs.h"

#include "app_config.h"
#include "app_net.h"
#include "app_text.h"      /* app_json_get_str / app_pct_encode */
#include "app_tts.h"
#include "app_weather.h"

static const char *TAG = "weather";

#define WS_NVS_NS   "weather"
#define WS_K_KEY    "key"
#define WS_K_LOC    "loc"      /* LocationID */
#define WS_K_CITY   "city"     /* 显示用的城市名 */

typedef struct {
    bool   valid;
    time_t ts;           /* 抓取时刻（SNTP 对过时的时间） */
    int    temp_c;
    int    humi;
    char   text[32];

    /* ★预报与空气质量来自另一个接口（t.weather.itboy.net），刷新周期更长，
       所以单独计时：实况过期不代表预报过期，反之亦然。抓不到就保持旧值。 */
    bool   fc_valid;
    time_t fc_ts;
    int    high, low;      /* 今天最高 / 最低 */
    int    aqi;
    char   quality[16];    /* "优" / "良" */
    char   tm_text[24];    /* 明天天气现象 */
    int    tm_high, tm_low;
    char   d2_text[24];    /* 后天（forecast[2]） */
    int    d2_high, d2_low;
} ws_cache_t;

typedef struct {
    char url[384];       /* ★里有 key，任何日志都不要打印这个字段 */
    char enc[96];        /* URL 编码后的城市参数 */
    /* 4KB：预报接口一次回 15 天 × 约 190 字节，2KB 会在第 8 天附近被截断 */
    char resp[4096];
} ws_scratch_t;

enum { WS_JOB_FETCH = 0, WS_JOB_CITY = 1 };

static ws_cache_t        s_c;                    /* 缓存（整体拷贝进出临界区） */
static app_weather_stats_t s_st;
static portMUX_TYPE      s_mux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_sem;
static TaskHandle_t      s_task;
static ws_scratch_t     *s_sc;
static char              s_key[80];
static char              s_loc[16];              /* LocationID，NVS 可改 */
static char              s_city[40];             /* 念出来的城市名，NVS 可改 */
static volatile int      s_job = WS_JOB_FETCH;
static char              s_pending_city[40];     /* weather city 的待查参数 */
static bool              s_busy;                 /* 正在抓取/查城市 */
static volatile bool     s_want_fc;              /* 抓完念预报而不是实况 */
static volatile bool     s_want_d2;              /* 而且要的是后天 */

/* ---------------- NVS ---------------- */

static esp_err_t ws_nvs_read(const char *key, char *out, size_t n)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(WS_NVS_NS, NVS_READONLY, &h);
    if (err != ESP_OK) return err;
    size_t len = n;
    err = nvs_get_str(h, key, out, &len);
    nvs_close(h);
    return err;
}

static esp_err_t ws_nvs_write(const char *key, const char *val)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(WS_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_str(h, key, val ? val : "");
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

/* ---------------- 缓存 ---------------- */

static void ws_cache_get(ws_cache_t *out)
{
    portENTER_CRITICAL(&s_mux);
    *out = s_c;
    portEXIT_CRITICAL(&s_mux);
}

static void ws_cache_put(const ws_cache_t *in)
{
    portENTER_CRITICAL(&s_mux);
    s_c = *in;
    portEXIT_CRITICAL(&s_mux);
}

static void ws_cache_clear(void)
{
    ws_cache_t empty = { 0 };
    ws_cache_put(&empty);
}

/* 先解析到局部结构，再一次性写进缓存：避免"写了一半"被别的任务读到 */
typedef struct {
    int  high, low, aqi;
    char quality[16];
    char tm_text[24];
    int  tm_high, tm_low;
    char d2_text[24];
    int  d2_high, d2_low;
} ws_fc_t;

/* 只更新预报/空气质量：不碰实况字段，也不重置实况时间戳 */
static void ws_cache_put_fc(const ws_fc_t *f)
{
    portENTER_CRITICAL(&s_mux);
    s_c.fc_valid = true;
    s_c.fc_ts    = time(NULL);
    s_c.high     = f->high;
    s_c.low      = f->low;
    s_c.aqi      = f->aqi;
    s_c.tm_high  = f->tm_high;
    s_c.tm_low   = f->tm_low;
    s_c.d2_high  = f->d2_high;
    s_c.d2_low   = f->d2_low;
    snprintf(s_c.quality, sizeof(s_c.quality), "%s", f->quality);
    snprintf(s_c.tm_text, sizeof(s_c.tm_text), "%s", f->tm_text);
    snprintf(s_c.d2_text, sizeof(s_c.d2_text), "%s", f->d2_text);
    portEXIT_CRITICAL(&s_mux);
}

/* 预报部分是否还在 TTL 内（与实况各自独立过期） */
static bool ws_fc_fresh(void)
{
    ws_cache_t c;
    ws_cache_get(&c);
    if (!c.fc_valid || c.fc_ts == 0) return false;

    const time_t now = time(NULL);
    if (now <= c.fc_ts) return true;
    return (uint32_t)(now - c.fc_ts) <= (uint32_t)APP_WEATHER_FC_TTL_S;
}

/* 从 "高温 22℃" / "低温 -5℃" 这种串里取第一个整数 */
static int ws_first_int(const char *s)
{
    if (s == NULL) return 0;

    const char *p = s;
    int sign = 1;
    while (*p && !isdigit((unsigned char)*p)) {
        if (*p == '-' && isdigit((unsigned char)p[1])) {
            sign = -1;
            p++;
            break;
        }
        p++;
    }
    if (*p == '\0') return 0;
    return sign * atoi(p);
}

/* 取第 nth 个 "key":"value"。
 * ★预报数组里 high/low/type 每天重复，第 0 个 = 今天，第 1 个 = 明天。 */
static bool ws_json_nth(const char *js, const char *key, int nth, char *out, size_t n)
{
    if (out == NULL || n == 0) return false;
    out[0] = '\0';

    char pat[24];
    snprintf(pat, sizeof(pat), "\"%s\"", key);

    const char *p = js;
    for (int i = 0; i <= nth; i++) {
        p = strstr(p, pat);
        if (p == NULL) return false;
        if (i < nth) p += strlen(pat);
    }
    return app_json_get_str(p, key, out, n);
}

static uint32_t ws_age_s(void)
{
    ws_cache_t c;
    ws_cache_get(&c);
    if (!c.valid) return UINT32_MAX;

    const time_t now = time(NULL);
    if (now <= c.ts) return 0;              /* 时钟回退/未同步：当作刚抓到 */
    return (uint32_t)(now - c.ts);
}

bool app_weather_fresh(void)
{
    const uint32_t age = ws_age_s();
    return age <= (uint32_t)APP_WEATHER_TTL_S;
}

bool app_weather_phrase(char *out, size_t out_n)
{
    if (out == NULL || out_n == 0) return false;
    out[0] = '\0';

    ws_cache_t c;
    ws_cache_get(&c);
    if (!c.valid || c.text[0] == '\0') return false;

    /* 城市名如果只是一串数字（`weather city 101210301` 只给了代码），
       念出来毫无意义 → 干脆省掉，只说"现在阴，20 摄氏度" */
    const char *where = s_city;
    if (where[0] != '\0') {
        for (const char *p = where; *p; p++) {
            if (!isdigit((unsigned char)*p)) break;
            if (p[1] == '\0') where = "";
        }
    }

    /* 逐段追加：每一段都先检查剩余空间，避免 snprintf 截断出半句 */
    int n = snprintf(out, out_n, "%s现在%s，%d 摄氏度", where, c.text, c.temp_c);
    if (n < 0 || (size_t)n >= out_n) return true;

    if (c.humi > 0) {
        n += snprintf(out + n, out_n - n, "，湿度 %d%%", c.humi);
        if ((size_t)n >= out_n) return true;
    }
    if (c.fc_valid && (c.high != 0 || c.low != 0)) {
        n += snprintf(out + n, out_n - n, "，今天 %d 到 %d 度", c.low, c.high);
        if ((size_t)n >= out_n) return true;
    }
    if (c.fc_valid && c.quality[0] != '\0') {
        n += snprintf(out + n, out_n - n, "，空气质量%s", c.quality);
        if ((size_t)n >= out_n) return true;
    }
    snprintf(out + n, out_n - n, "。");
    return true;
}

bool app_weather_forecast_phrase(const char *text, char *out, size_t out_n)
{
    if (out == NULL || out_n == 0) return false;
    out[0] = '\0';

    ws_cache_t c;
    ws_cache_get(&c);
    if (!c.fc_valid) return false;

    /* 问"后天"就用第三天的数据；其余（明天/带伞/几度）按明天算 */
    const bool d2 = (text != NULL && strstr(text, "后天") != NULL);
    const char *what = d2 ? c.d2_text : c.tm_text;
    const int   hi   = d2 ? c.d2_high : c.tm_high;
    const int   lo   = d2 ? c.d2_low  : c.tm_low;
    if (what[0] == '\0') return false;

    /* 下雨下雪提醒带伞，其余说不用带 —— 完全不经过大模型 */
    const bool wet = (strstr(what, "雨") != NULL) || (strstr(what, "雪") != NULL);
    const char *day = d2 ? "后天" : "明天";

    if (hi != 0 || lo != 0) {
        snprintf(out, out_n, "%s%s，%d 到 %d 度，%s。",
                 day, what, lo, hi, wet ? "记得带伞" : "不用带伞");
    } else {
        snprintf(out, out_n, "%s%s，%s。", day, what, wet ? "记得带伞" : "不用带伞");
    }
    return true;
}

/* ---------------- HTTP 小工具 ---------------- */

/* GET 一个 URL，把响应读进 s_sc->resp。返回 HTTP 状态码，<0 表示连不上。
 *
 * ★referer 非空时必须带上：中国天气网的 d1 接口没有 Referer 一律 403/空响应。
 * ★Accept-Encoding 固定 identity：esp_http_client 不解压 gzip，
 *   部分站点见不到这条会回压缩体，读出来就是乱码。 */
static int ws_http_get(const char *url, const char *referer, uint32_t *ms_out)
{
    esp_http_client_config_t cfg = {
        .url               = url,
        .method            = HTTP_METHOD_GET,
        .timeout_ms        = APP_WEATHER_HTTP_TIMEOUT_MS,
        .buffer_size       = 1024,
        .buffer_size_tx    = 512,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };

    const uint32_t t0 = (uint32_t)(esp_timer_get_time() / 1000);
    esp_http_client_handle_t h = esp_http_client_init(&cfg);
    if (h == NULL) {
        ESP_LOGE(TAG, "http client 初始化失败（内存不够）");
        return -1;
    }

    /* 这三条在 open 之前设，缺一条就可能是 403 / 乱码 */
    esp_http_client_set_header(h, "User-Agent", "Mozilla/5.0 (Windows NT 10.0; Win64; x64)");
    esp_http_client_set_header(h, "Accept-Encoding", "identity");
    if (referer != NULL) {
        esp_http_client_set_header(h, "Referer", referer);
    }

    int code = -1;
    esp_err_t err = esp_http_client_open(h, 0);
    if (err == ESP_OK) {
        (void)esp_http_client_fetch_headers(h);
        code = esp_http_client_get_status_code(h);

        int total = 0;
        while (total < (int)sizeof(s_sc->resp) - 1) {
            const int r = esp_http_client_read(h, s_sc->resp + total,
                                               (int)sizeof(s_sc->resp) - 1 - total);
            if (r <= 0) break;
            total += r;
        }
        s_sc->resp[total] = '\0';
        esp_http_client_close(h);
    } else {
        ESP_LOGE(TAG, "连接失败：%s", esp_err_to_name(err));
    }
    esp_http_client_cleanup(h);

    if (ms_out) *ms_out = (uint32_t)(esp_timer_get_time() / 1000) - t0;

    portENTER_CRITICAL(&s_mux);
    s_st.last_http = code;
    portEXIT_CRITICAL(&s_mux);
    return code;
}

/* ---------------- 抓天气 ---------------- */

static void ws_stat_done(bool got, uint32_t ms)
{
    portENTER_CRITICAL(&s_mux);
    s_st.fetches++;
    s_st.last_ms = ms;
    if (got) s_st.ok++; else s_st.err++;
    portEXIT_CRITICAL(&s_mux);
}

#if APP_WEATHER_SOURCE == 1
/* ---------- 中国天气网实况（免 Key，纯 HTTP） ----------
 * 返回只有几百字节：
 *   var dataSK = {"cityname":"嘉兴","temp":"20","SD":"89%","WD":"北风",
 *                 "WS":"3级","weather":"阴","time":"10:20",...}
 * ★前面有 `var dataSK =`，不是纯 JSON；但 app_json_get_str 就是按 "key": 找值，
 *   当普通文本用完全够，没必要引入 JSON 库。
 * ★没有 Referer 会被直接拒（403/空），所以 referer 必传。 */
static bool ws_fetch_cn(void)
{
    if (!app_net_is_up()) {
        ESP_LOGW(TAG, "网络没通 → 先 `net st` 看连接");
        return false;
    }
    if (s_loc[0] == '\0') {
        ESP_LOGW(TAG, "没有城市代码 → `weather city 101210301`");
        return false;
    }

    /* 纯 http：不用 TLS，也就没有"必须等 SNTP 对时"这个前置条件 */
    snprintf(s_sc->url, sizeof(s_sc->url),
             "http://d1.weather.com.cn/sk_2d/%s.html", s_loc);

    uint32_t ms = 0;
    const int code = ws_http_get(s_sc->url, APP_WEATHER_CN_REFERER, &ms);
    if (code != 200) {
        ESP_LOGE(TAG, "HTTP %d（403 先查 Referer；再确认城市代码 %s 有效）", code, s_loc);
        ws_stat_done(false, ms);
        return false;
    }

    char tmp[16] = "", hum[16] = "", txt[32] = "", upd[16] = "";
    if (!app_json_get_str(s_sc->resp, "temp", tmp, sizeof(tmp)) || tmp[0] == '\0') {
        /* ★结构变了 / 编码不对：打响应开头便于定位（这里不含密钥，可以打） */
        ESP_LOGW(TAG, "没解析到 temp，响应开头：%.160s", s_sc->resp);
        ws_stat_done(false, ms);
        return false;
    }
    app_json_get_str(s_sc->resp, "weather", txt, sizeof(txt));
    app_json_get_str(s_sc->resp, "SD", hum, sizeof(hum));
    app_json_get_str(s_sc->resp, "time", upd, sizeof(upd));

    ws_cache_t c = { 0 };
    c.valid  = true;
    c.ts     = time(NULL);
    c.temp_c = atoi(tmp);
    c.humi   = atoi(hum);                    /* "89%" → 89 */
    snprintf(c.text, sizeof(c.text), "%s", txt[0] ? txt : "未知");
    ws_cache_put(&c);

    ws_stat_done(true, ms);

    ESP_LOGI(TAG, "抓取成功（%u ms，%s 更新）：%s %d°C 湿度 %d%%",
             (unsigned)ms, upd[0] ? upd : "?", c.text, c.temp_c, c.humi);
    return true;
}

#else   /* ---------------- 和风天气（HTTPS + Key） ---------------- */

static bool ws_fetch_qw(void)
{
    ws_cache_t c = { 0 };
    bool got = false;

    if (!app_net_is_up()) {
        ESP_LOGW(TAG, "网络没通 → 先 `net st` 看连接");
        return false;
    }
    /* TLS 校验证书要拿当前时间比对有效期，没对时一定握手失败 */
    if (!app_net_time_synced()) {
        ESP_LOGW(TAG, "时间没同步 → 等几秒（SNTP 完成后自动好）");
        return false;
    }
    if (s_key[0] == '\0') {
        ESP_LOGW(TAG, "没有天气 Key → `weather key <key>` 配一个（只存 NVS）");
        return false;
    }

    /* ★URL 里有 key，日志里只打城市 ID，绝不打 URL */
    snprintf(s_sc->url, sizeof(s_sc->url),
             "https://%s/v7/weather/now?location=%s&key=%s&lang=zh&unit=m",
             APP_WEATHER_HOST, s_loc, s_key);

    uint32_t ms = 0;
    const int code = ws_http_get(s_sc->url, NULL, &ms);

    if (code != 200) {
        /* 403 通常是 Host 不对（新账号要专属域名）或 key 无效 */
        ESP_LOGE(TAG, "HTTP %d（403 优先查 API Host / key；401/402 查配额）", code);
    } else {
        char scode[8] = "";
        if (!app_json_get_str(s_sc->resp, "code", scode, sizeof(scode))
                || strcmp(scode, "200") != 0) {
            ESP_LOGW(TAG, "接口返回 code=%s（见和风文档的状态码表）", scode);
        } else {
            char tmp[16] = "", hum[16] = "", txt[32] = "";   /* 和风的数值都是字符串 */
            app_json_get_str(s_sc->resp, "temp", tmp, sizeof(tmp));
            app_json_get_str(s_sc->resp, "humidity", hum, sizeof(hum));
            app_json_get_str(s_sc->resp, "text", txt, sizeof(txt));

            c.valid  = true;
            c.ts     = time(NULL);
            c.temp_c = atoi(tmp);
            c.humi   = atoi(hum);
            snprintf(c.text, sizeof(c.text), "%s", txt);
            ws_cache_put(&c);
            got = true;
        }
    }

    ws_stat_done(got, ms);

    if (got) {
        ESP_LOGI(TAG, "抓取成功（%u ms）：%s %d°C 湿度 %d%%",
                 (unsigned)ms, c.text, c.temp_c, c.humi);
    }
    return got;
}

#endif  /* APP_WEATHER_SOURCE */

#if APP_WEATHER_SOURCE == 1
/* ---------- 预报 + 空气质量（第三方 JSON 镜像，免 Key，纯 HTTP） ----------
 * 返回：{"data":{"shidu":"93%","quality":"优","pm25":3.0,"wendu":"18.7",
 *        "forecast":[{"high":"高温 22℃","low":"低温 17℃","type":"多云","aqi":24},…]}}
 * ★只取今天/明天的温区、天气现象和今天 AQI；实况仍用 d1（更快更准）。
 * ★失败只影响"今天温区/明天/空气质量"，实况播报不受影响。 */
static bool ws_fetch_fc(void)
{
    if (!app_net_is_up() || s_loc[0] == '\0') return false;

    snprintf(s_sc->url, sizeof(s_sc->url),
             "http://%s/api/weather/city/%s", APP_WEATHER_FC_HOST, s_loc);

    uint32_t ms = 0;
    const int code = ws_http_get(s_sc->url, NULL, &ms);
    if (code != 200) {
        ESP_LOGW(TAG, "预报接口 HTTP %d（不影响实况播报）", code);
        return false;
    }

    char hi[24] = "";
    if (!ws_json_nth(s_sc->resp, "high", 0, hi, sizeof(hi)) || hi[0] == '\0') {
        ESP_LOGW(TAG, "预报里没有 high，响应开头：%.160s", s_sc->resp);
        return false;
    }

    ws_fc_t f = { 0 };
    char buf[24] = "";

    f.high = ws_first_int(hi);
    ws_json_nth(s_sc->resp, "low", 0, buf, sizeof(buf));
    f.low = ws_first_int(buf);

    ws_json_nth(s_sc->resp, "quality", 0, f.quality, sizeof(f.quality));
    ws_json_nth(s_sc->resp, "aqi", 0, buf, sizeof(buf));
    f.aqi = atoi(buf);

    /* forecast[1] = 明天 */
    ws_json_nth(s_sc->resp, "high", 1, buf, sizeof(buf));
    f.tm_high = ws_first_int(buf);
    ws_json_nth(s_sc->resp, "low", 1, buf, sizeof(buf));
    f.tm_low = ws_first_int(buf);
    ws_json_nth(s_sc->resp, "type", 1, f.tm_text, sizeof(f.tm_text));

    /* forecast[2] = 后天 */
    ws_json_nth(s_sc->resp, "high", 2, buf, sizeof(buf));
    f.d2_high = ws_first_int(buf);
    ws_json_nth(s_sc->resp, "low", 2, buf, sizeof(buf));
    f.d2_low = ws_first_int(buf);
    ws_json_nth(s_sc->resp, "type", 2, f.d2_text, sizeof(f.d2_text));

    ws_cache_put_fc(&f);

    ESP_LOGI(TAG, "预报更新（%u ms）：今天 %d~%d°C，空气质量 %s（AQI %d），明天 %s %d~%d°C，后天 %s",
             (unsigned)ms, f.low, f.high, f.quality[0] ? f.quality : "?", f.aqi,
             f.tm_text[0] ? f.tm_text : "?", f.tm_low, f.tm_high,
             f.d2_text[0] ? f.d2_text : "?");
    return true;
}
#endif

static bool ws_fetch(void)
{
#if APP_WEATHER_SOURCE == 1
    const bool cur = ws_fetch_cn();
    /* 预报 3 小时才刷一次，绝大多数提问不会走到这里 */
    if (!ws_fc_fresh()) {
        if (ws_fetch_fc()) {
            ESP_LOGI(TAG, "预报/空气质量已刷新");
        } else {
            ESP_LOGW(TAG, "预报/空气质量没拿到（实况照常播报）");
        }
    }
    return cur;
#else
    return ws_fetch_qw();
#endif
}

/* ---------------- 查城市 ---------------- */

#if APP_WEATHER_SOURCE == 1
/* 中国天气网：城市标识是 9 位代码（如 101210301 = 嘉兴）。
 * ★纯数字直接存，完全不联网；
 * ★中文名走 toy1 搜索，只取 ref 里的数字段；显示名用【你输入的原文】，
 *   所以即使那个接口回 GBK，也不影响我们（不解码、不显示它的中文）。
 * ★查不到时兜底提示直接填代码，这条路永远可用。 */
static bool ws_lookup_city(const char *name_or_id)
{
    if (name_or_id == NULL || name_or_id[0] == '\0') return false;

    bool digits = true;
    for (const char *p = name_or_id; *p; p++) {
        if (!isdigit((unsigned char)*p)) { digits = false; break; }
    }

    if (!digits) {
        if (!app_net_is_up()) {
            ESP_LOGW(TAG, "网络没通，查不了城市代码 → 直接填：`weather city 101210301`");
            return false;
        }

        app_pct_encode(name_or_id, s_sc->enc, sizeof(s_sc->enc));
        snprintf(s_sc->url, sizeof(s_sc->url),
                 "http://toy1.weather.com.cn/search?cityname=%s", s_sc->enc);

        uint32_t ms = 0;
        const int code = ws_http_get(s_sc->url, APP_WEATHER_CN_REFERER, &ms);
        if (code != 200) {
            ESP_LOGE(TAG, "查城市失败：HTTP %d（可直接填数字代码）", code);
            return false;
        }

        char ref[128] = "";
        if (!app_json_get_str(s_sc->resp, "ref", ref, sizeof(ref)) || ref[0] == '\0') {
            ESP_LOGW(TAG, "没查到「%s」，响应开头：%.120s", name_or_id, s_sc->resp);
            return false;
        }
        /* ref = "101210301|嘉兴|Jiaxing|中国|浙江|嘉兴|..." → 只留第一段 */
        char *bar = strchr(ref, '|');
        if (bar != NULL) *bar = '\0';
        const size_t n = strlen(ref);
        if (n < 6 || n >= sizeof(s_loc)) {
            ESP_LOGW(TAG, "返回的城市代码不合法（长度 %u）", (unsigned)n);
            return false;
        }
        /* 已确认放得下：直接拷贝，避免 -Wformat-truncation 告警 */
        memcpy(s_loc, ref, n + 1);
        snprintf(s_city, sizeof(s_city), "%s", name_or_id);   /* 显示名用输入原文 */
    } else {
        if (strlen(name_or_id) >= sizeof(s_loc)) {
            ESP_LOGW(TAG, "城市代码太长（最多 %u 位）", (unsigned)sizeof(s_loc) - 1);
            return false;
        }
        snprintf(s_loc, sizeof(s_loc), "%s", name_or_id);
        snprintf(s_city, sizeof(s_city), "%s", name_or_id);   /* 只有代码时先显示代码 */
    }

    (void)ws_nvs_write(WS_K_LOC, s_loc);
    (void)ws_nvs_write(WS_K_CITY, s_city);
    ws_cache_clear();               /* 城市变了，旧缓存必须作废 */

    ESP_LOGI(TAG, "城市已设置：%s（代码 %s）→ 下次问天气会重新抓", s_city, s_loc);
    return true;
}

#else   /* ---------------- 和风 GeoAPI ---------------- */

static bool ws_lookup_city(const char *name_or_id)
{
    if (s_key[0] == '\0') {
        ESP_LOGW(TAG, "没有天气 Key → `weather key <key>`");
        return false;
    }

    app_pct_encode(name_or_id, s_sc->enc, sizeof(s_sc->enc));

    /* GeoAPI 既认中文名也认 LocationID，所以两条输入走同一段代码 */
    snprintf(s_sc->url, sizeof(s_sc->url),
             "https://%s/geo/v2/city/lookup?location=%s&key=%s&number=1&lang=zh",
             APP_WEATHER_HOST, s_sc->enc, s_key);

    uint32_t ms = 0;
    const int code = ws_http_get(s_sc->url, NULL, &ms);
    if (code != 200) {
        ESP_LOGE(TAG, "查城市失败：HTTP %d", code);
        return false;
    }

    char scode[8] = "";
    if (!app_json_get_str(s_sc->resp, "code", scode, sizeof(scode))
            || strcmp(scode, "200") != 0) {
        ESP_LOGW(TAG, "查城市返回 code=%s（没找到这个城市？）", scode);
        return false;
    }

    char id[16] = "", name[40] = "";
    if (!app_json_get_str(s_sc->resp, "id", id, sizeof(id)) || id[0] == '\0') {
        ESP_LOGW(TAG, "响应里没有 LocationID");
        return false;
    }
    app_json_get_str(s_sc->resp, "name", name, sizeof(name));

    snprintf(s_loc, sizeof(s_loc), "%s", id);
    snprintf(s_city, sizeof(s_city), "%s", name[0] ? name : name_or_id);

    (void)ws_nvs_write(WS_K_LOC, s_loc);
    (void)ws_nvs_write(WS_K_CITY, s_city);
    ws_cache_clear();               /* 城市变了，旧缓存必须作废 */

    ESP_LOGI(TAG, "城市已设置：%s（%s，%u ms）→ 下次问天气会重新抓",
             s_city, s_loc, (unsigned)ms);
    return true;
}

#endif  /* APP_WEATHER_SOURCE */

/* ---------------- 直答 ---------------- */

static void ws_speak_phrase(const char *phrase)
{
    ESP_LOGI(TAG, "本地直答（天气）：%s", phrase);
#if APP_WEATHER_VOICE_ANSWER
    if (!app_tts_speak(phrase)) {
        ESP_LOGW(TAG, "喇叭忙/未使能 → 这句只打日志");
    }
#endif
}

/* 这句话问的是明天/后天吗（本地有预报缓存就能直接答） */
static bool ws_asks_forecast(const char *text)
{
    if (text == NULL) return false;

    /* ★"今天要带伞吗"问的是现在，不是预报：不能拿明天去答。
       这类走实况路径（句子里有今天温区，天气现象就是此刻的）。 */
    if (strstr(text, "今天") != NULL || strstr(text, "今日") != NULL) {
        return false;
    }
    return (strstr(text, "明天") != NULL) || (strstr(text, "明日") != NULL)
        || (strstr(text, "后天") != NULL) || (strstr(text, "带伞") != NULL);
}

bool app_weather_asked(const char *text)
{
    if (text == NULL || text[0] == '\0') return false;

    const size_t n = strlen(text);
    if (n > 45) return false;           /* 只接短句，长句交给大模型 */

    /* "伞"单独列一条："明天要带伞吗"里没有天气/温度之类字眼 */
    if (strstr(text, "天气") == NULL && strstr(text, "气温") == NULL
            && strstr(text, "温度") == NULL && strstr(text, "多少度") == NULL
            && strstr(text, "几度") == NULL && strstr(text, "下雨") == NULL
            && strstr(text, "下雪") == NULL && strstr(text, "伞") == NULL) {
        return false;
    }

    /* 要解释/要建议的仍然交给大模型：本地只有"现象 + 温区"，
       回答"穿什么""为什么这么热""周末适不适合出游"会答得很空。 */
    if (strstr(text, "周末") || strstr(text, "穿") || strstr(text, "适合")
            || strstr(text, "建议") || strstr(text, "为什么")) {
        return false;
    }
    /* 明天 / 后天 / 带伞：预报缓存（3 小时）里有答案，0 延迟直接答 */
    return true;
}

static bool ws_submit(int job)
{
    if (!s_st.started) return false;

    portENTER_CRITICAL(&s_mux);
    const bool busy = s_busy;
    if (!busy) {
        s_busy = true;
        s_job = job;
    }
    portEXIT_CRITICAL(&s_mux);
    if (busy) {
        ESP_LOGW(TAG, "上一次任务还没结束，这次不排队");
        return false;
    }

    if (xSemaphoreGive(s_sem) != pdTRUE) {
        portENTER_CRITICAL(&s_mux);
        s_busy = false;
        portEXIT_CRITICAL(&s_mux);
        return false;
    }
    return true;
}

bool app_weather_refresh(void)
{
    return ws_submit(WS_JOB_FETCH);
}

esp_err_t app_weather_set_city(const char *name_or_id)
{
    if (!s_st.started) return ESP_ERR_INVALID_STATE;

    if (name_or_id == NULL || name_or_id[0] == '\0') {
        /* 恢复固件里的默认城市 */
        (void)ws_nvs_write(WS_K_LOC, "");
        (void)ws_nvs_write(WS_K_CITY, "");
        snprintf(s_loc, sizeof(s_loc), "%s", APP_WEATHER_LOCATION);
        snprintf(s_city, sizeof(s_city), "%s", APP_WEATHER_CITY_NAME);
        ws_cache_clear();
        ESP_LOGI(TAG, "城市已恢复默认：%s（%s）", s_city, s_loc);
        return ESP_OK;
    }

    snprintf(s_pending_city, sizeof(s_pending_city), "%s", name_or_id);
    if (!ws_submit(WS_JOB_CITY)) return ESP_ERR_INVALID_STATE;
    return ESP_OK;
}

bool app_weather_answer(const char *text)
{
    if (!s_st.started) return false;

    char phrase[192];   /* 含今天温区 + 空气质量，128 会截断 */

    /* ★问明天/后天/带伞：预报新鲜就直接答（0 次网络、0 延迟）；
       过期就先抓，抓完由任务念预报 —— 不再绕到大模型去听"我看不到"。 */
    if (ws_asks_forecast(text)) {
        if (ws_fc_fresh()
                && app_weather_forecast_phrase(text, phrase, sizeof(phrase))) {
            ws_speak_phrase(phrase);
            return true;
        }
        s_want_fc = true;
        s_want_d2 = (strstr(text, "后天") != NULL);
        if (!app_weather_refresh()) {
            ws_speak_phrase("天气我没查到，等会儿再问我。");
        } else {
            ESP_LOGI(TAG, "预报过期/为空 → 已开始抓取，抓完播报");
        }
        return true;
    }

    s_want_fc = false;

    if (app_weather_fresh() && app_weather_phrase(phrase, sizeof(phrase))) {
        ws_speak_phrase(phrase);        /* 缓存命中：0 次网络往返 */
        return true;
    }

    if (!app_weather_refresh()) {
        /* 抓不动（没 key/没网/正在抓）时也要给个反馈，否则用户只听到静音 */
        ws_speak_phrase("天气我没查到，等会儿再问我。");
        return true;
    }
    ESP_LOGI(TAG, "缓存过期或为空 → 已开始抓取，抓完自动播报");
    return true;
}

/* ---------------- 任务 ---------------- */

static void ws_task(void *arg)
{
    (void)arg;

    for (;;) {
        if (xSemaphoreTake(s_sem, portMAX_DELAY) != pdTRUE) continue;

        const int job = s_job;
        bool ok;

        if (job == WS_JOB_CITY) {
            ok = ws_lookup_city(s_pending_city);
        } else {
            const bool want_fc = s_want_fc;
            const bool want_d2 = s_want_d2;
            s_want_fc = false;
            s_want_d2 = false;

            ok = ws_fetch();
            if (ok) {
                char phrase[192];
                bool said = false;
                /* 问的是明天/后天：抓完优先念预报；预报没拿到再退回实况 */
                if (want_fc) {
                    said = app_weather_forecast_phrase(want_d2 ? "后天" : NULL,
                                                       phrase, sizeof(phrase));
                }
                if (!said) said = app_weather_phrase(phrase, sizeof(phrase));
                if (said) ws_speak_phrase(phrase);
            } else {
                ws_speak_phrase("天气我没查到，等会儿再问我。");
            }
        }

        portENTER_CRITICAL(&s_mux);
        s_busy = false;
        if (job == WS_JOB_CITY) s_job = WS_JOB_FETCH;
        portEXIT_CRITICAL(&s_mux);

        (void)ok;
    }
}

/* ---------------- 对外接口 ---------------- */

esp_err_t app_weather_start(void)
{
    if (s_st.started) return ESP_OK;

    memset(&s_st, 0, sizeof(s_st));
    memset(&s_c, 0, sizeof(s_c));
    s_key[0] = '\0';
    (void)ws_nvs_read(WS_K_KEY, s_key, sizeof(s_key));

    /* 城市：NVS 优先，没有就用固件里的默认值 */
    s_loc[0] = '\0';
    s_city[0] = '\0';
    if (ws_nvs_read(WS_K_LOC, s_loc, sizeof(s_loc)) != ESP_OK || s_loc[0] == '\0') {
        snprintf(s_loc, sizeof(s_loc), "%s", APP_WEATHER_LOCATION);
    }
    if (ws_nvs_read(WS_K_CITY, s_city, sizeof(s_city)) != ESP_OK || s_city[0] == '\0') {
        snprintf(s_city, sizeof(s_city), "%s", APP_WEATHER_CITY_NAME);
    }

    s_sc = heap_caps_malloc(sizeof(ws_scratch_t), MALLOC_CAP_SPIRAM);
    if (s_sc == NULL) {
        ESP_LOGW(TAG, "PSRAM 分配失败（%u 字节）→ 退回内部 RAM",
                 (unsigned)sizeof(ws_scratch_t));
        s_sc = malloc(sizeof(ws_scratch_t));
    }
    ESP_RETURN_ON_FALSE(s_sc != NULL, ESP_ERR_NO_MEM, TAG, "缓冲分配失败");

    s_sem = xSemaphoreCreateBinary();
    ESP_RETURN_ON_FALSE(s_sem != NULL, ESP_ERR_NO_MEM, TAG, "创建信号量失败");

    /* 优先级 2：与 llm/nls 同级，低于语音采集，别和 I2S 抢时间片 */
    const BaseType_t ok = xTaskCreateWithCaps(ws_task, "weather", 12288, NULL, 2,
                                              &s_task, MALLOC_CAP_SPIRAM);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "创建天气任务失败");

    s_st.started = true;
    s_st.has_key = (s_key[0] != '\0');
    s_st.need_key = (APP_WEATHER_SOURCE == 0);   /* 中国天气网免 Key */

#if APP_WEATHER_SOURCE == 1
    ESP_LOGI(TAG, "天气就绪（中国天气网 / %s %s / 免 Key / 缓存 %d 秒）—— `weather now` 试一次",
             s_city, s_loc, APP_WEATHER_TTL_S);
#else
    if (s_st.has_key) {
        ESP_LOGI(TAG, "天气就绪（和风 %s / %s %s / 缓存 %d 秒）—— `weather now` 试一次",
                 APP_WEATHER_HOST, s_city, s_loc, APP_WEATHER_TTL_S);
    } else {
        ESP_LOGW(TAG, "没有和风天气 Key → `weather key <key>` 配一个（只存 NVS）");
    }
#endif
    return ESP_OK;
}

void app_weather_get_stats(app_weather_stats_t *out)
{
    if (out == NULL) return;

    portENTER_CRITICAL(&s_mux);
    *out = s_st;
    portEXIT_CRITICAL(&s_mux);

    ws_cache_t c;
    ws_cache_get(&c);
    out->has_data = c.valid;
    out->fresh    = c.valid && (ws_age_s() <= (uint32_t)APP_WEATHER_TTL_S);
    out->age_s    = ws_age_s();
    out->temp_c   = c.temp_c;
    out->humi     = c.humi;
    snprintf(out->text, sizeof(out->text), "%s", c.text);
    snprintf(out->city, sizeof(out->city), "%s", s_city);
    snprintf(out->loc, sizeof(out->loc), "%s", s_loc);

    out->fc_has = c.fc_valid;
    out->high   = c.high;
    out->low    = c.low;
    out->aqi    = c.aqi;
    snprintf(out->quality, sizeof(out->quality), "%s", c.quality);
    snprintf(out->tm_text, sizeof(out->tm_text), "%s", c.tm_text);
    out->tm_high = c.tm_high;
    out->tm_low  = c.tm_low;
}

esp_err_t app_weather_set_key(const char *key)
{
    if (key == NULL || key[0] == '\0') return app_weather_clear_key();

    ESP_RETURN_ON_ERROR(ws_nvs_write(WS_K_KEY, key), TAG, "保存天气 Key 失败");

    strncpy(s_key, key, sizeof(s_key) - 1);
    s_key[sizeof(s_key) - 1] = '\0';

    portENTER_CRITICAL(&s_mux);
    s_st.has_key = true;
    portEXIT_CRITICAL(&s_mux);

    /* ★不回显、不报长度：长度也是信息 */
    ESP_LOGI(TAG, "和风天气 Key 已保存（不回显）");
    return ESP_OK;
}

esp_err_t app_weather_clear_key(void)
{
    (void)ws_nvs_write(WS_K_KEY, "");

    s_key[0] = '\0';
    portENTER_CRITICAL(&s_mux);
    s_st.has_key = false;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "和风天气 Key 已清除");
    return ESP_OK;
}

bool app_weather_available(void)
{
#if APP_WEATHER_SOURCE == 1
    /* 中国天气网免 Key：模块起来就能直答（不再退回大模型） */
    return s_st.started;
#else
    return s_st.started && (s_key[0] != '\0');
#endif
}
