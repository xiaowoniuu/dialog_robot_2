/*
 * 阶段 7：联网（WiFi STA + SNTP）
 *
 * 这一层只做三件事，但三件都是"云端对话"的硬前提：
 *   ① 拿到 IP        —— 没 IP 什么都发不出去
 *   ② 时间同步(SNTP) —— ★TLS 校验证书要用当前时间；没对时的话时间是 1970，
 *                       握手必失败，而报错长得像"证书不对"，非常容易查错方向
 *   ③ 断线自动重连   —— 路由器重启/信号抖动后自愈，不用人去按复位
 *
 * ★凭据存 NVS、不写死在固件里：换 WiFi 只要敲两条命令，不用重新编译烧写。
 * ★ESP32-S3 只有 2.4G：连 5G 的热点会一直 disconnected（reason=201 NO_AP_FOUND）。
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_check.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "app_config.h"
#include "app_net.h"

static const char *TAG = "net";

#define NVS_NS     "netcfg"
#define NVS_SSID   "ssid"
#define NVS_PASS   "pass"

/* 2000-01-01 之后的时间才算"对过时"。没对时的时候 time() 是 1970 附近。 */
#define TIME_SANE  (946684800L)

static bool                 s_started;
static volatile bool        s_want;        /* 希望保持连接（自动重连开关） */
static volatile bool        s_connected;
static volatile bool        s_time_started;
static volatile uint32_t    s_retries;
static esp_netif_t         *s_sta;
static esp_timer_handle_t   s_retry_timer;
static SemaphoreHandle_t    s_lock;
static app_net_stats_t      s_st;

/* ------------------------------------------------------------------ 小工具 */

static void copy_str(char *dst, size_t n, const char *src)
{
    if (n == 0) return;
    size_t i = 0;
    while (src && src[i] && (i + 1) < n) { dst[i] = src[i]; i++; }
    dst[i] = '\0';
}

static esp_err_t nvs_read_str(const char *key, char *out, size_t n)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READONLY, &h);
    if (err != ESP_OK) return err;
    size_t len = n;
    err = nvs_get_str(h, key, out, &len);
    nvs_close(h);
    return err;
}

static esp_err_t nvs_write_str(const char *key, const char *val)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_str(h, key, val ? val : "");
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

static void stats_set_ssid(const char *ssid)
{
    if (!s_lock) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    copy_str(s_st.ssid, sizeof(s_st.ssid), ssid);
    xSemaphoreGive(s_lock);
}

/* ------------------------------------------------------------------ 时间 */

bool app_net_time_synced(void)
{
    return time(NULL) > (time_t)TIME_SANE;
}

static void start_sntp_once(void)
{
    if (s_time_started) return;
    s_time_started = true;

    /* ★类型是 esp_sntp_config_t（不是 esp_netif_sntp_config_t）：
       IDF 6 里这个宏初始化的是 esp_netif_sntp.h 里的 esp_sntp_config_t。
       宏里已经带 .start = true，所以 init 之后就在跑了，不需要再手动 start。 */
    esp_sntp_config_t cfg = ESP_NETIF_SNTP_DEFAULT_CONFIG(APP_NET_NTP_SERVER);
    esp_err_t err = esp_netif_sntp_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SNTP 启动失败（%s）→ HTTPS 会因证书时间校验失败", esp_err_to_name(err));
        s_time_started = false;
        return;
    }
    ESP_LOGI(TAG, "SNTP 已启动（%s）——★TLS 依赖它，没对时的话 HTTPS 一定失败",
             APP_NET_NTP_SERVER);
}

/* ------------------------------------------------------------------ 事件 */

static void retry_cb(void *arg)
{
    (void)arg;
    if (!s_want) return;
    esp_err_t err = esp_wifi_connect();
    if (err != ESP_OK && err != ESP_ERR_WIFI_CONN) {
        ESP_LOGD(TAG, "重连请求返回 %s", esp_err_to_name(err));
    }
}

static void on_wifi(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)base;

    switch (id) {
    case WIFI_EVENT_STA_START:
        ESP_LOGD(TAG, "STA 已启动");
        if (s_want) (void)esp_wifi_connect();
        break;

    case WIFI_EVENT_STA_CONNECTED:
        ESP_LOGI(TAG, "已关联 AP，等 DHCP 分配 IP…");
        break;

    case WIFI_EVENT_STA_DISCONNECTED: {
        const wifi_event_sta_disconnected_t *d = (const wifi_event_sta_disconnected_t *)data;
        const int reason = d ? d->reason : -1;
        s_connected = false;
        s_retries++;

        if (s_lock) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_st.connected = false;
            s_st.ip_str[0] = '\0';
            s_st.retries   = s_retries;
            xSemaphoreGive(s_lock);
        }

        /* 只在前几次和每 10 次打一条，避免掉线时刷屏 */
        if (s_retries <= 3 || (s_retries % 10) == 0) {
            ESP_LOGW(TAG, "断开（reason=%d）第 %u 次，%d ms 后重试%s",
                     reason, (unsigned)s_retries, APP_NET_RETRY_MS,
                     (reason == 201) ? "  ← reason=201 通常是【找不到这个 SSID】："
                                       "名字拼错 / 只有 5G / 距离太远" : "");
        }

        if (s_want && s_retry_timer) {
            esp_timer_stop(s_retry_timer);      /* 已经在跑就别叠加 */
            esp_timer_start_once(s_retry_timer, (uint64_t)APP_NET_RETRY_MS * 1000);
        }
        break;
    }

    default:
        break;
    }
}

static void on_ip(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)base;

    if (id != IP_EVENT_STA_GOT_IP) return;

    const ip_event_got_ip_t *e = (const ip_event_got_ip_t *)data;
    char ip[16];
    snprintf(ip, sizeof(ip), IPSTR, IP2STR(&e->ip_info.ip));

    int8_t rssi = 0;
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) rssi = ap.rssi;

    s_connected = true;
    s_retries   = 0;

    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.connected = true;
        copy_str(s_st.ip_str, sizeof(s_st.ip_str), ip);
        s_st.rssi    = rssi;
        s_st.retries = 0;

        /* ★这里记的是【真正连上的那个 AP】，不是 NVS 里"想要连的"。
           以前 s_st.ssid 只在写凭据时更新，于是 `net ssid 新名字` 之后
           `net st` 立刻显示新名字，实际还挂在旧 AP 上 —— 看起来像连上了，
           其实没切（2026-10-23 现场就是这么被误导的）。 */
        wifi_ap_record_t conn_ap;
        if (esp_wifi_sta_get_ap_info(&conn_ap) == ESP_OK) {
            copy_str(s_st.ssid, sizeof(s_st.ssid), (const char *)conn_ap.ssid);
        }
        xSemaphoreGive(s_lock);
    }

    ESP_LOGI(TAG, "拿到 IP：%s（RSSI %d dBm）", ip, (int)rssi);
    start_sntp_once();
}

/* ------------------------------------------------------------------ 配置 */

static esp_err_t apply_sta_cfg(const char *ssid, const char *pass)
{
    wifi_config_t wc = {0};
    copy_str((char *)wc.sta.ssid, sizeof(wc.sta.ssid), ssid);
    copy_str((char *)wc.sta.password, sizeof(wc.sta.password), pass ? pass : "");

    /* 不设最低加密要求：开放/WPA/WPA2/WPA3 都试一遍，省得用户为加密方式折腾 */
    wc.sta.threshold.authmode = WIFI_AUTH_OPEN;
    wc.sta.pmf_cfg.capable    = true;    /* WPA3 过渡模式的 AP 也能连 */
    wc.sta.pmf_cfg.required   = false;

    stats_set_ssid(ssid);
    return esp_wifi_set_config(WIFI_IF_STA, &wc);
}

esp_err_t app_net_set_credentials(const char *ssid, const char *pass)
{
    if (!ssid || !ssid[0]) return ESP_ERR_INVALID_ARG;

    ESP_RETURN_ON_ERROR(nvs_write_str(NVS_SSID, ssid), TAG, "保存 SSID 失败");
    if (pass) ESP_RETURN_ON_ERROR(nvs_write_str(NVS_PASS, pass), TAG, "保存密码失败");

    stats_set_ssid(ssid);
    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.configured = true;
        xSemaphoreGive(s_lock);
    }
    ESP_LOGI(TAG, "凭据已存入 NVS（SSID=\"%s\"，密码长度 %u）→ 敲 `net conn` 连接",
             ssid, (unsigned)(pass ? strlen(pass) : 0));
    return ESP_OK;
}

esp_err_t app_net_clear_credentials(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    nvs_erase_key(h, NVS_SSID);
    nvs_erase_key(h, NVS_PASS);
    err = nvs_commit(h);
    nvs_close(h);

    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.configured = false;
        s_st.ssid[0] = '\0';
        xSemaphoreGive(s_lock);
    }
    ESP_LOGI(TAG, "凭据已清除");
    return err;
}

esp_err_t app_net_connect(void)
{
    ESP_RETURN_ON_FALSE(s_started, ESP_ERR_INVALID_STATE, TAG, "网络栈未启动");

    char ssid[33] = {0};
    char pass[65] = {0};
    ESP_RETURN_ON_FALSE(nvs_read_str(NVS_SSID, ssid, sizeof(ssid)) == ESP_OK && ssid[0],
                        ESP_ERR_NOT_FOUND, TAG,
                        "还没有 WiFi 名字 → 先 `net ssid <名字>` 和 `net pass <密码>`");
    (void)nvs_read_str(NVS_PASS, pass, sizeof(pass));

    /* ★换网络必须先断开 —— 这是"改了 SSID 却还连旧网络"的真正原因：
       esp_wifi_set_config() 只是把新配置写进驱动，已经连着的 STA 不会因此切走；
       紧接着的 esp_wifi_connect() 会返回 ESP_ERR_WIFI_CONN（已在连接/已连接），
       而下面又把这个错误当成"不算错"放过去了 → 结果就是配置改了、
       显示的 SSID 也变了，但链路还在旧 AP 上。
       ★另外 NVS 里只存一份凭据，驱动不会自己"记住另一个网络"。 */
    if (s_connected || s_want) {
        char old_ssid[33] = "(正在连接)";
        wifi_ap_record_t ap;
        if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
            copy_str(old_ssid, sizeof(old_ssid), (const char *)ap.ssid);
        }
        ESP_LOGW(TAG, "当前在 \"%s\" → 先断开再连 \"%s\"", old_ssid, ssid);

        /* 用 app_net_disconnect() 而不是裸 esp_wifi_disconnect()：
           它还会把 s_want 清掉、停掉重连定时器 —— 否则那 300ms 里定时器
           可能用【旧配置】再发起一次连接，把刚做的一切覆盖掉。 */
        app_net_disconnect();

        /* 给驱动一点时间把 STA 状态清干净（不做这件事时，紧接着的 set_config
           偶尔会报 ESP_ERR_WIFI_STATE，或者直接沿用旧连接） */
        vTaskDelay(pdMS_TO_TICKS(300));
    }

    ESP_RETURN_ON_ERROR(apply_sta_cfg(ssid, pass), TAG, "写入 STA 配置失败");

    s_want = true;
    esp_err_t err = esp_wifi_connect();
    if (err == ESP_ERR_WIFI_NOT_STARTED || err == ESP_ERR_WIFI_CONN) {
        /* 还没 start（STA_START 事件里会自动连）或已经在连 —— 都不算错 */
        err = ESP_OK;
    }
    ESP_LOGI(TAG, "开始连接 \"%s\"（2.4G；ESP32-S3 不支持 5G）", ssid);
    return err;
}

void app_net_disconnect(void)
{
    s_want = false;
    if (s_retry_timer) esp_timer_stop(s_retry_timer);
    esp_wifi_disconnect();
    s_connected = false;
    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.connected = false;
        s_st.ip_str[0] = '\0';
        xSemaphoreGive(s_lock);
    }
    ESP_LOGI(TAG, "已断开（自动重连已关闭）");
}

/* ------------------------------------------------------------------ 启动 */

esp_err_t app_net_start(void)
{
    if (s_started) return ESP_OK;

    s_lock = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_lock != NULL, ESP_ERR_NO_MEM, TAG, "创建锁失败");

    const uint32_t heap_before = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);

    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "esp_netif_init 失败");

    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "事件循环创建失败：%s", esp_err_to_name(err));
        return err;
    }

    s_sta = esp_netif_create_default_wifi_sta();
    ESP_RETURN_ON_FALSE(s_sta != NULL, ESP_FAIL, TAG, "创建 STA netif 失败");

    wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&ic), TAG, "esp_wifi_init 失败");

    /* ★凭据由我们自己管（NVS），不让驱动再存一份：
       否则 `net clear` 之后驱动里还留着旧密码，表现是"改了却还连旧的"。 */
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG, "set_storage 失败");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "set_mode 失败");

    /* 省电关掉：语音要低延迟，DTIM 睡眠会让上行卡顿、甚至丢包 */
    (void)esp_wifi_set_ps(WIFI_PS_NONE);

    ESP_RETURN_ON_ERROR(esp_event_handler_instance_register(
                            WIFI_EVENT, ESP_EVENT_ANY_ID, &on_wifi, NULL, NULL),
                        TAG, "注册 WIFI_EVENT 失败");
    ESP_RETURN_ON_ERROR(esp_event_handler_instance_register(
                            IP_EVENT, IP_EVENT_STA_GOT_IP, &on_ip, NULL, NULL),
                        TAG, "注册 IP_EVENT 失败");

    const esp_timer_create_args_t ta = {
        .callback = &retry_cb,
        .name     = "net_retry",
    };
    ESP_RETURN_ON_ERROR(esp_timer_create(&ta, &s_retry_timer), TAG, "创建重连定时器失败");

    /* 日志时间戳用北京时间（WiFi 起来之前显示的是 1970，正常） */
    setenv("TZ", "CST-8", 1);
    tzset();

    s_started = true;

    /* 读 NVS 凭据：有就直接连（掉电重启后自动恢复），没有就等命令 */
    char ssid[33] = {0};
    char pass[65] = {0};
    const bool cfg_ok = (nvs_read_str(NVS_SSID, ssid, sizeof(ssid)) == ESP_OK && ssid[0]);
    if (cfg_ok) (void)nvs_read_str(NVS_PASS, pass, sizeof(pass));

    if (cfg_ok) (void)apply_sta_cfg(ssid, pass);

    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "esp_wifi_start 失败");

    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.started    = true;
        s_st.configured = cfg_ok;
        xSemaphoreGive(s_lock);
    }

    if (cfg_ok) {
        s_want = true;
        /* STA_START 事件里也会尝试连；这里再叫一次是为了覆盖"事件已经过去"的情况 */
        esp_err_t e = esp_wifi_connect();
        if (e != ESP_OK && e != ESP_ERR_WIFI_CONN && e != ESP_ERR_WIFI_NOT_STARTED) {
            ESP_LOGW(TAG, "连接请求返回 %s", esp_err_to_name(e));
        }
        ESP_LOGI(TAG, "网络栈已启动，用 NVS 里的 \"%s\" 连接中…（内存 %u → %u 字节）",
                 ssid, (unsigned)heap_before,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    } else {
        ESP_LOGW(TAG, "网络栈已启动，但【没有 WiFi 凭据】→ 敲：");
        ESP_LOGW(TAG, "    net ssid 你的WiFi名");
        ESP_LOGW(TAG, "    net pass 你的密码");
        ESP_LOGW(TAG, "    net conn");
        ESP_LOGW(TAG, "  （ESP32-S3 只支持 2.4G；密码会存进 NVS，不会写进固件）");
        ESP_LOGI(TAG, "内存 %u → %u 字节（内部 RAM）",
                 (unsigned)heap_before,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    }
    return ESP_OK;
}

bool app_net_is_up(void)
{
    return s_connected;
}

void app_net_get_stats(app_net_stats_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));

    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        *out = s_st;
        xSemaphoreGive(s_lock);
    }

    out->started     = s_started;
    out->connected   = s_connected;
    out->retries     = s_retries;
    out->time_synced = app_net_time_synced();
    out->heap_free   = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);

    if (out->time_synced) {
        time_t now = time(NULL);
        struct tm tmv;
        localtime_r(&now, &tmv);
        strftime(out->time_str, sizeof(out->time_str), "%Y-%m-%d %H:%M:%S", &tmv);
    } else {
        copy_str(out->time_str, sizeof(out->time_str), "未同步");
    }
}
