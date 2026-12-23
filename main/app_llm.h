#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 阶段 8 · P4：云端对话（DeepSeek，OpenAI 兼容接口）
 * ============================================================================
 * 位置：ASR 出文字之后、TTS 播报之前。
 *
 *   "今天天气怎么样"（NLS 识别结果）
 *        ↓  app_llm_ask()
 *   POST https://api.deepseek.com/chat/completions
 *        Authorization: Bearer sk-xxxx
 *        {"model":"deepseek-chat","messages":[...],"stream":false}
 *        ↓
 *   "今天多云，最高 26 度。"（回复文字）
 *
 * ★Key 只存 NVS，永不回显、永不进固件：串口 `llm key sk-xxxx` 配一次。
 * ★所有网络往返跑在【独立任务】里（栈在 PSRAM）：
 *   命令行任务只有 4KB 栈，在这里做 TLS 握手必爆栈（nls 模块踩过这个坑）。
 * ★非流式：一次收完 JSON 再解析。流式能降首字延迟，但要写增量解析器，暂不做。
 * ========================================================================== */

#define APP_LLM_TEXT_MAX 512        /* 回复文字上限（100 汉字 ≈ 300 字节，留余量） */
#define APP_LLM_Q_MAX    192        /* 提问上限（ASR 一句话通常几十个汉字） */

/* 多轮记忆保留几轮（问 + 答）：4 轮 ≈ 2.8KB PSRAM。 */
#define APP_LLM_HIST_TURNS 4

typedef struct {
    bool     started;               /* 模块是否起来了（任务/缓冲就绪） */
    bool     has_key;               /* 是否已保存 API Key（只报有无，永不回显） */
    bool     busy;                  /* 正在等模型回复（此时新提问会被拒绝） */

    uint32_t reqs;                  /* 提问次数（含失败） */
    uint32_t ok;                    /* 成功次数 */
    uint32_t err;                   /* 失败次数 */
    int      last_http;             /* 上次 HTTP 状态码（200 = 服务器回话了，再看 content） */
    uint32_t last_ms;               /* 上次耗时（ms） */

    char     last_q[128];           /* 上次提问（截断后，便于核对"它听成了什么"） */
    char     last_reply[APP_LLM_TEXT_MAX];  /* 上次回复 */
} app_llm_stats_t;

/* 启动（幂等）。没有 key 也只告警，模块照样起来（`llm st` 会告诉你去配）。 */
esp_err_t app_llm_start(void);

/* 取状态快照（任意任务可调） */
void app_llm_get_stats(app_llm_stats_t *out);

/* 保存 / 清除 API Key（写 NVS，掉电不丢）。传空串等于清除。 */
esp_err_t app_llm_set_key(const char *key);
esp_err_t app_llm_clear_key(void);

/* 有没有可用的配置（起来了 且 有 key）——上层决定要不要走对话链路 */
bool app_llm_available(void);

/* 异步提问：把问题拷进内部缓冲后立刻返回，结果进 stats.last_reply。
 * ★返回 false 的两种正常情况：上一问还没回 / 没配 key —— 直接丢弃，不排队
 *   （对话是"问完就答"，攒一堆过期问题没有意义）。 */
bool app_llm_ask(const char *text);

/* ---------------- 多轮对话记忆（自动生效，调用方不用管） ----------------
 *
 * 最近 4 轮「问 + 答」留在 PSRAM（≈2.8KB），下一次 app_llm_ask() 会把它们
 * 一起放进 messages 数组，模型因此能接上"刚才说的那个"。
 * ★超过 2 分钟没说话就自动忘掉：上一轮的电量/天气答案对现在没意义。
 * ★只记成功的轮次（失败的回答是空的，带进上下文只会误导模型）。
 */
int  app_llm_history_turns(void);      /* 当前记了几轮（0..4） */
/* 取第 i 轮（0 = 最旧）；i 越界返回 false。q / a 可为 NULL（只要其中一份）。 */
bool app_llm_history_get(int i, char *q, size_t qcap, char *a, size_t acap);
void app_llm_clear_history(void);      /* 清空（`llm reset`） */

/* ---------------- 回复回调（设备端出声的唯一入口） ----------------
 *
 * 拿到 content 之后立刻回调一次，参数是【本次回复原文】。
 * 典型用法：app_tts_start() 把自己注册进来 → 回复自动合成并播出来。
 *
 * ★以前没有它：回复只打一行「AI 回复（…）：…」，靠 PC 调试台读串口再合成播放
 *   （voice_console.py 的 tts_target=pc）。装上喇叭之后这条路就绕远了 ——
 *   设备明明能自己出声。
 *
 * ⚠️ 回调在【llm 任务】里执行，必须几微秒内返回（拷进队列可以，做网络请求不行）；
 *    reply 指向的缓冲在本函数返回后即失效，要留就自己拷走。
 * ⚠️ 与 APP_TTS_ENABLE 无关：不注册回调时行为与以前完全一样。 */
typedef void (*app_llm_reply_cb_t)(const char *reply);
void app_llm_set_reply_cb(app_llm_reply_cb_t cb);

#ifdef __cplusplus
}
#endif
