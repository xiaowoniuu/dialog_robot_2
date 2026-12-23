#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 阶段 8 · P2/P3：云端语音识别（阿里云智能语音交互 NLS · 一句话识别）
 * ============================================================================
 * 链路：
 *   语音会话录到一句（app_voice） → 这里上传 PCM → 得到文字 → 串口打印
 *
 * ★为什么是阿里云而不是华为云：
 *   两家的"参数"根本不是一套东西 ——
 *     华为云：AK + SK + project_id + region（4 个）
 *     阿里云：appkey + AccessKeyId + AccessKeySecret（3 个，没有 project_id）
 *   appkey 是【项目标识】，不是凭证，单靠它调不通任何接口。
 *
 * ★鉴权是两跳（这是本模块最容易出错的地方）：
 *   ┌ AccessKeyId/AccessKeySecret
 *   │    ↓ HMAC-SHA1 签名（POP/RPC 风格，见 nls_sign_url）
 *   ├ POST https://nls-meta.cn-shanghai.aliyuncs.com/?Action=CreateToken
 *   │    ↓ 拿到 Token.Id（有效期约 24h，ExpireTime 是"到期时刻"不是"时长"）
 *   └ POST https://nls-gateway-cn-shanghai.aliyuncs.com/stream/v1/asr?appkey=...
 *        Header: X-NLS-Token     Body: 裸 PCM
 *
 * ★两个坑：
 *   ① Timestamp 是签名字段 → 必须先 SNTP 对时（app_net 已做），
 *      否则签名校验不过。这里对时没完成会直接拒绝，不去发那个必然失败的请求。
 *   ② HTTP 200 不等于识别成功 —— 必须看响应体里的 status == 20000000。
 *
 * ★密钥不进固件：
 *   AK/SK 只存 NVS（和 WiFi 凭据同一套机制），用串口配一次：
 *       nls appkey <appkey>
 *       nls ak     <AccessKeyId>
 *       nls sk     <AccessKeySecret>
 *       nls token
 *   ★建议用 RAM 子用户（只给 AliyunNLSFullAccess）的 AK，不要用主账号的。
 *
 * ★音频格式：AFE 输出就是 16kHz / 单声道 / int16 → 与接口要求完全一致，
 *   不需要重采样也不需要转码，直接把录音缓冲当 body 发出去。
 * ========================================================================== */

#define APP_NLS_TEXT_MAX 192

typedef struct {
    bool     started;         /* 模块是否起来了（内部任务/缓冲是否就绪） */
    bool     configured;      /* appkey + AK + SK 三件是否齐 */

    char     appkey[48];
    char     ak_mask[16];     /* "LTAI****3f2a"——只露首尾，用于核对是不是同一个 AK */
    bool     has_sk;          /* SK 只报"有没有"，永不回显 */

    /* ---- Token ---- */
    bool     token_valid;
    int64_t  token_expire;    /* Unix 秒（到期时刻）；0 = 还没换过 */
    uint32_t token_reqs;      /* 成功换到 token 的次数 */
    uint32_t token_attempts;  /* 尝试次数（含失败）—— 命令行靠它判断"这一轮跑完了" */
    int      token_err;       /* 上次换 token 的错误码（0 = 没出错） */

    /* ---- 识别 ---- */
    bool     busy;            /* 正在识别（此时新来的录音会被丢弃） */
    uint32_t asr_reqs;
    uint32_t asr_ok;
    uint32_t asr_err;
    int      last_http;       /* 上次 HTTP 状态码（200 = 只是"服务器回话了"，看 status） */
    int      last_status;     /* 阿里云 status：20000000 = 成功 */
    uint32_t last_ms;         /* 上次识别耗时（ms） */
    uint32_t last_samples;    /* 上次识别的样本数（16000 样本 ≈ 1 秒） */
    char     last_text[APP_NLS_TEXT_MAX];  /* 最后一次识别出的文字 */
} app_nls_stats_t;

/* 启动（幂等）。缺件容错：
 *   · 没有 AK/SK → 只告警，模块照样起来（`nls st` 会告诉你缺哪个）
 *   · PSRAM 分配失败 → 降级为"只能手动 `nls asr`"，不影响唤醒与本地命令词 */
esp_err_t app_nls_start(void);

/* 取状态快照（任意任务可调） */
void app_nls_get_stats(app_nls_stats_t *out);

/* 配置（都写 NVS，掉电不丢；传空串 = 清除该项）。
 * ★改完 AK/SK 内部会把缓存里的 Token 作废（旧 Token 是旧账号的，继续用会 40000001）。 */
esp_err_t app_nls_set_appkey(const char *appkey);
esp_err_t app_nls_set_ak(const char *ak);
esp_err_t app_nls_set_sk(const char *sk);

/* 清除 AK/SK（换账号 / 交接设备时用；appkey 保留） */
esp_err_t app_nls_clear_secret(void);

/* 换 Token（同步版）。force=false 时"还有效就不换"。
 * ★只在【识别任务自己】里用（比如识别前发现 token 快过期）。
 *   其它任务调用会退化成"投递给识别任务"，不会在调用者栈上做 TLS ——
 *   命令行任务栈只有 4KB，在这里握手必爆栈。 */
esp_err_t app_nls_token_refresh(bool force);

/* 投递一次换 Token（异步）。返回 false = 识别任务正忙。
 * ★命令行走这个：TLS 握手放在栈在 PSRAM 的识别任务里做。 */
bool app_nls_token_begin(bool force);

/* 取一张可用的 Token（TTS 用，任意任务可调）。
 *   有效 → 直接拷贝到 out（不重复换票，TTS 每次播报都要用它）；
 *   没有/快过期 → 投递给识别任务换一张，然后在这里等结果。
 * 返回 ESP_OK 表示 out 里可用；ESP_ERR_INVALID_STATE = 识别任务正忙；ESP_ERR_TIMEOUT = 15 秒没换到。 */
esp_err_t app_nls_token_get(char *out, size_t n);

/* 通用 HTTPS 握手自检（异步，跑在识别任务里，会打开 mbedtls 调试日志）。
 * 用来区分"证书/握手本身坏了"和"阿里云这个域名的问题"：
 *   nls tls www.baidu.com     通 → 本机 TLS 栈没问题，问题在阿里云侧配置
 *   不通（同样的 -0x0087）      → 是本工程 mbedtls 配置的问题 */
bool app_nls_tls_probe(const char *host);

/* 同步识别：阻塞直到出结果（命令行 / 单步验证用）。
 *   pcm     : 16kHz 单声道 int16
 *   out     : 可为 NULL（只要返回值）
 *   返回 ESP_OK 仅代表"status==20000000 且有文字" */
esp_err_t app_nls_asr(const int16_t *pcm, uint32_t samples, char *out, size_t out_n);

/* 异步识别：把 PCM 拷进内部缓冲后立刻返回，由内部任务上传（语音会话用）。
 * ★返回 false 的两种正常情况：已在识别中 / 模块没起来 —— 丢弃这一句，不排队。
 *   不排队的理由：对话是"说完就答"，攒着一堆过期的句子没有任何意义。 */
bool app_nls_submit(const int16_t *pcm, uint32_t samples);

#ifdef __cplusplus
}
#endif
