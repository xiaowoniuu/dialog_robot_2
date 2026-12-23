#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 阶段 7：联网（WiFi STA）—— 云端对话的地基
 * ============================================================================
 * 为什么先做这一层：后面的"上传 PCM 做 ASR / 播 TTS"全部依赖三件事，
 * 而这三件事都在这里一次解决：
 *   ① 拿到 IP（DHCP）
 *   ② 时间正确 —— ★TLS 握手要用当前时间去校验证书，没对时一定失败，
 *      而且报错通常是 mbedtls 的 "certificate verify failed"，很容易误判成"证书不对"
 *   ③ 断线自动重连 —— 家里路由器重启/信号抖动时不至于要重新上电
 *
 * 凭据存 NVS（不是写死在固件里），用命令行配一次即可：
 *     net ssid <名字>
 *     net pass <密码>
 *     net conn
 * 掉电重启后会自动用 NVS 里的凭据连接，不用再敲。
 *
 * ★ESP32-S3 只支持 2.4GHz：5G 的 SSID 连不上（表现为反复 disconnected，reason=201）。
 * ========================================================================== */

typedef struct {
    bool     started;        /* 网络栈是否已初始化 */
    bool     configured;     /* NVS 里是否已有 SSID */
    bool     connected;      /* 是否已拿到 IP */
    char     ssid[33];       /* 当前使用的 SSID */
    char     ip_str[16];     /* "192.168.1.23"，未连接时为空串 */
    int8_t   rssi;           /* 信号强度 dBm（-30 很好 / -80 很差） */
    uint32_t retries;        /* 累计重连次数（一直涨说明连不上） */
    bool     time_synced;    /* 时间是否已同步（TLS 前提） */
    char     time_str[24];   /* "2026-10-17 21:03:11" */
    uint32_t heap_free;      /* 当前内部 RAM 剩余（WiFi+TLS 前先看一眼有个基线） */
} app_net_stats_t;

/* 启动网络栈（幂等）。有 NVS 凭据就自动连；没有就只初始化，等 `net conn`。
 * 缺件容错：初始化失败只告警，绝不影响语音/舵机等本地功能。 */
esp_err_t app_net_start(void);

/* 是否已拿到 IP（可上网） */
bool app_net_is_up(void);

/* 保存凭据到 NVS（不立即连接；`net conn` 才连）。
 * ★密码只在内存里过一下，落盘在 NVS —— 固件里没有任何硬编码凭据。 */
esp_err_t app_net_set_credentials(const char *ssid, const char *pass);

/* 用 NVS 里的凭据连接（并打开自动重连） */
esp_err_t app_net_connect(void);

/* 断开并关闭自动重连（调试/省电用） */
void app_net_disconnect(void);

/* 清除 NVS 里的凭据（换 WiFi / 交接设备时用） */
esp_err_t app_net_clear_credentials(void);

/* 时间是否已同步（没同步 → HTTPS 一定失败，先查这个） */
bool app_net_time_synced(void);

/* 取状态快照（线程安全） */
void app_net_get_stats(app_net_stats_t *out);

#ifdef __cplusplus
}
#endif
