/*
 * 阶段 8 · P4：云端对话（DeepSeek）
 *
 * 这个文件只干两件事：
 *   ① 把一句中文提问包成 OpenAI 兼容的 JSON，POST 到 api.deepseek.com
 *   ② 从回复 JSON 里取出 choices[0].message.content，交给上层（TTS 播报）
 *
 * ★为什么跑在独立任务里：
 *   TLS 握手要几 KB 栈，而命令行任务只有 4KB —— 在那边直接调用会栈溢出重启
 *   （nls 模块踩过这个坑）。这里沿用同一套做法：任务栈 10KB 且放在 PSRAM，
 *   请求/响应缓冲也放 PSRAM，内部 RAM 一个字节都不多占。
 *
 * ★Key 与固件分离：
 *   API Key 是计费凭证，写进固件等于随 bin 泄露。只存 NVS（namespace "llm"），
 *   串口 `llm key sk-xxxx` 配一次；`llm st` 只报"有没有"，不报内容。
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/idf_additions.h"   /* xTaskCreateWithCaps：把任务栈放 PSRAM */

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
#include "app_weather.h"  /* 天气：同样属于"模型看不见的现场事实" */
#include "app_llm.h"
#include "app_text.h"     /* app_json_get_str：UTF-8 原样透传（别自己再写一份） */
#include "mood.h"         /* 回答配表情：统一从 mood_feel() 进（唯一表情出口） */
#include "app_react.h"    /* ★P8：表情挂起到"出声那一刻"再切，同时驱动手势/语速 */

static const char *TAG = "llm";

#if !APP_LLM_ENABLE

/* 关掉时给空实现：上层代码不用改，`llm st` 会显示未启动 */
esp_err_t app_llm_start(void) { return ESP_OK; }
void app_llm_get_stats(app_llm_stats_t *out) { if (out) memset(out, 0, sizeof(*out)); }
esp_err_t app_llm_set_key(const char *k) { (void)k; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_llm_clear_key(void) { return ESP_ERR_NOT_SUPPORTED; }
bool app_llm_available(void) { return false; }
bool app_llm_ask(const char *t) { (void)t; return false; }
void app_llm_set_reply_cb(app_llm_reply_cb_t cb) { (void)cb; }
int  app_llm_history_turns(void) { return 0; }
bool app_llm_history_get(int i, char *q, size_t qc, char *a, size_t ac)
{ (void)i; (void)q; (void)qc; (void)a; (void)ac; return false; }
void app_llm_clear_history(void) { }

#else  /* APP_LLM_ENABLE */

#define LLM_NVS_NS   "llm"
#define LLM_K_KEY    "key"

/* 拼好的 system 文本（原提示词 + 当前时间 + 电量 + 天气 + 表情要求 + 触发词表）。
 *
 * ★2560。别再往下压：实测各段加起来
 *     原提示词 225 + 时间 35 + 电量 45 + 天气 255 + 固定约束 180
 *     + 双标记说明 560 + 触发词表 ~290  ≈ 1590 字节
 *   之前给 1536 就已经在截断了，而 snprintf 是按【字节】切的 ——
 *   中文被切成半个字符，整条 JSON 就成了非法 UTF-8，
 *   DeepSeek 直接回 HTTP 400，而且错误体里看不出任何线索。
 *   现在除了加大缓冲，还会在 UTF-8 边界收尾（见 utf8_trim_tail）。 */
#define LLM_SYS_MAX  2560

/* 表情标记的使用说明，拼在 system 末尾。关掉时是空串（行为回到改动前）。
 *
 * ★双标记（APP_LLM_EXPR_TAG2 = 1）：
 *     [用户情绪|回答情绪] 正文
 *   前一半给设备判断"他现在的情绪"，后一半决定"我摆什么脸"。
 *   两半都必须在，缺一个设备端会按旧格式/关键词兜底 —— 不会崩，但不准。
 * ★措辞上强调"第一个字符""不要空格""不要解释"，因为 reasoner 模型很爱
 *   在正文前面加一句"好的，"，那会让标记不在开头（虽然设备端扫全文也能捡到，
 *   但 TTS 已经先念了半句就不好看了）。 */
#if APP_LLM_EXPR_TAG && APP_LLM_EXPR_TAG2
#define LLM_EXPR_RULE \
    "回答格式（强制，不得省略、不得加空格、不得解释）：" \
    "正文的第一个字符必须是情绪标记，形状是方括号里用竖线分开的两段：[用户情绪|回答情绪]，" \
    "例如 [sad|smile]。前一段是【用户这句话的情绪】，取值只有：" \
    "neutral happy sad angry anxious tired excited；" \
    "后一段是【你要表达的情绪】，取值只有：" \
    "neutral happy smile love sad angry confused surprised proud shy think sleepy sparkle；" \
    "两段都必须填，写完之后直接接正文。不要写“好的，”，不要重复这个标记。"
#elif APP_LLM_EXPR_TAG
#define LLM_EXPR_RULE \
    "每次回答的第一个字符必须是情绪标记（形如[happy]），紧接着才是正文；" \
    "可用标记：neutral happy smile love sad angry confused surprised proud shy think sleepy sparkle；" \
    "sparkle 是星星眼，只在特别惊喜、期待、夸奖时用。"
#else
#define LLM_EXPR_RULE ""
#endif

/* ---------------- 多轮对话记忆 ----------------
 *
 * ★为什么只保留最近几轮、而且会超时忘掉：
 *   每轮都要随请求体一起发给模型（按 token 计费），保留太多既费钱又拖慢
 *   首字延迟；而隔了很久才喊一次唤醒词时，上一轮的电量/天气答案对现在
 *   已经没有意义，继续带着只会让模型答非所问。
 *
 * ★内存代价（PSRAM）：一轮 = 问 192B + 答 512B ≈ 700B，
 *   4 轮 ≈ 2.8KB —— 相对 8MB PSRAM 可以忽略。
 */
#define LLM_HIST_TURNS    APP_LLM_HIST_TURNS   /* 保留最近几轮（问 + 答） */
#define LLM_HIST_IDLE_MS  120000         /* 超过 2 分钟没说话 → 当新话题，忘掉上文 */

typedef struct {
    char user[APP_LLM_Q_MAX];            /* 当时问的原话（已按 UTF-8 边界截断） */
    char asst[APP_LLM_TEXT_MAX];         /* 当时的回答（content，不含思考） */
} llm_turn_t;

/* 请求 / 响应缓冲。★全部放 PSRAM：
 *   内部 RAM 要留给 WiFi 的 DMA 缓冲、语音任务栈和 I2S，挤掉它们的代价远大于
 *   这里多花几十微秒的 PSRAM 访问。 */
typedef struct {
    char q[APP_LLM_Q_MAX];       /* 待处理的提问 */
    /* 转义暂存：提问和每条历史都过这里（逐条复用，不需要每轮一份）。
       最坏每个字节变两个，按回复上限（512）算比按提问上限更安全。 */
    char esc[APP_LLM_TEXT_MAX * 2 + 8];
    /* ★8KB：system（≤768B）+ 4 轮历史（4 × (192+512) ≈ 2.8KB）+ 当前问题，
       再加 JSON 字段开销，6KB 上下 —— 留一倍余量。 */
    char req[8192];          /* 完整请求体 */
    /* ★reasoner 的 reasoning_content 也在这份 JSON 里：思考 1400 汉字 ≈ 4.2KB，
       再加 content 和字段名，4KB 缓冲必被静默截断（现象是"回复里没有 content"）。
       16KB 够 5 千汉字的思考；真超了也只会丢这一段，不影响下次提问。 */
    char resp[16384];        /* 响应体（思考 + 回答的完整 JSON） */
} llm_scratch_t;

static app_llm_stats_t   s_st;
static portMUX_TYPE      s_mux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_sem;
static TaskHandle_t      s_task;
static llm_scratch_t    *s_sc;
static char              s_key[96];

/* 多轮记忆：s_hist[0] 是最旧的一轮。全部放 PSRAM。
 * ★分配失败只降级成"单轮问答"，不影响主链路。 */
static llm_turn_t       *s_hist;
static int               s_hist_n;         /* 已经存了几轮（0..LLM_HIST_TURNS） */
static int64_t           s_hist_last_us;   /* 最近一次对话结束的时间（判断"隔太久"） */
static SemaphoreHandle_t s_hist_lock;      /* 保护 s_hist / s_hist_n（CLI 清空 vs 问答任务） */

/* 回复回调：设备端 TTS 靠它接上（见 app_llm.h）。未注册时保持旧行为。 */
static app_llm_reply_cb_t s_reply_cb;

/* 记一轮问答（只在 llm 任务里、拿到回复后调用） */
static void hist_push(const char *user, const char *reply)
{
    if (s_hist == NULL || s_hist_lock == NULL) return;
    if (xSemaphoreTake(s_hist_lock, portMAX_DELAY) != pdTRUE) return;

    if (s_hist_n >= LLM_HIST_TURNS) {
        /* 满了：整体左移一格，丢掉最旧的一轮（4 条 memmove 很便宜） */
        memmove(&s_hist[0], &s_hist[1], sizeof(llm_turn_t) * (LLM_HIST_TURNS - 1));
        s_hist_n = LLM_HIST_TURNS - 1;
    }

    llm_turn_t *t = &s_hist[s_hist_n];
    snprintf(t->user, sizeof(t->user), "%s", user);
    snprintf(t->asst, sizeof(t->asst), "%s", reply);
    s_hist_n++;
    s_hist_last_us = esp_timer_get_time();

    xSemaphoreGive(s_hist_lock);

    ESP_LOGI(TAG, "对话记忆：%d/%d 轮（%d 分钟没说话会自动忘掉）",
             s_hist_n, LLM_HIST_TURNS, LLM_HIST_IDLE_MS / 60000);
}

/* ---------------- NVS ---------------- */

static esp_err_t nvs_read_str(const char *key, char *out, size_t n)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(LLM_NVS_NS, NVS_READONLY, &h);
    if (err != ESP_OK) return err;
    size_t len = n;
    err = nvs_get_str(h, key, out, &len);
    nvs_close(h);
    return err;
}

static esp_err_t nvs_write_str(const char *key, const char *val)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(LLM_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_str(h, key, val ? val : "");
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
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

/* ==================== 回答配表情（阶段 8 · P7） ====================
 *
 * ★为什么让模型给标记，而不是设备端纯猜：
 *   关键词只能覆盖"太好了 / 对不起"这种直白句子；遇到"明天多云，最高 26 度"
 *   就只剩面无表情。让模型在开头写一个 [happy]，语义匹配准确得多，而且
 *   不产生任何额外网络往返 —— 只是回答里的几个字节。
 *
 * ★标记必须在 TTS 之前剥掉：否则喇叭会把 "[happy]" 一个字母一个字母念出来。
 *   剥离之后 `llm st` / `llm hist` 看到的也都是干净正文。
 *
 * ★为什么走 mood_feel()：表情页每帧都跑 mood_update()，直接 face_set_expression()
 *   会被下一帧冲掉（见 mood.c 顶部说明）。
 */
typedef struct { const char *name; face_expr_t e; } expr_map_t;

/* 允许模型使用的 12 种标记 → 18 种表情里的 12 种。
 * ★没暴露的 6 种（BLISS/SUSPICIOUS/SHOCKED/SLEEP/GRIT/DIZZY）留给触摸、
 *   空闲打瞌睡等系统状态 —— 让模型自由选 18 种会明显提高选错的概率。 */
static const expr_map_t s_expr_map[] = {
    { "neutral",   FACE_NEUTRAL    },   /* 平静：椭圆眼 + 平嘴 */
    { "happy",     FACE_HAPPY      },   /* 大笑：弯月眼 + 张嘴 */
    { "smile",     FACE_ENJOY      },   /* 微笑：弯月眼 + 浅笑 */
    { "love",      FACE_LOVE       },   /* 喜欢：爱心眼 + 微笑 */
    { "sad",       FACE_SAD        },   /* 难过：垂眼 + 撇嘴 */
    { "angry",     FACE_ANGRY      },   /* 生气：八字眉 + 撇嘴 */
    { "confused",  FACE_CONFUSED   },   /* 困惑：圆眼 + 波浪嘴 */
    { "surprised", FACE_SURPRISED  },   /* 惊讶：大圆眼 + 小圆嘴 */
    { "proud",     FACE_SMUG       },   /* 得意：一眯一睁 + 坏笑 */
    { "shy",       FACE_POUT       },   /* 害羞：圆眼 + "3" 字嘴 */
    { "think",     FACE_IDEA       },   /* 有主意：弯月眼 + 灯泡 */
    { "sleepy",    FACE_SLEEPY     },   /* 困倦：半闭眼 + 小微笑 */
    { "sparkle",   FACE_SPARKLE    },   /* 星星眼：位图帧动画（惊喜、期待、夸奖） */
};

static int expr_from_name(const char *name, size_t n)
{
    char buf[16];
    if (n == 0 || n >= sizeof(buf)) return -1;

    for (size_t i = 0; i < n; i++) {
        const char c = name[i];
        buf[i] = (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c;
    }
    buf[n] = '\0';

    for (size_t i = 0; i < sizeof(s_expr_map) / sizeof(s_expr_map[0]); i++) {
        if (strcmp(buf, s_expr_map[i].name) == 0) return (int)s_expr_map[i].e;
    }
    return -1;
}

static const char *expr_name(int e)
{
    for (size_t i = 0; i < sizeof(s_expr_map) / sizeof(s_expr_map[0]); i++) {
        if ((int)s_expr_map[i].e == e) return s_expr_map[i].name;
    }
    return "neutral";
}

/* ---------------- 双标记：[用户情绪|回答情绪]（阶段 8 · P8） ----------------
 *
 * ★为什么要"用户情绪"这一半：
 *   只有回答情绪时，设备只能决定"我摆什么脸"；拿到用户情绪之后，
 *   语速（难过时放慢）、手势幅度（生气时收敛）、共情表情都有了依据，
 *   而且不需要多发一次请求 —— 还是同一个 chat/completions。
 *
 * ★兼容：模型没按新格式写、只写了 [happy] 时，按旧的"回答情绪"处理；
 *   一个标记都没有时退回关键词兜底（expr_guess）。
 */
typedef struct { const char *name; app_react_user_mood_t m; } umood_map_t;

static const umood_map_t s_umood_map[] = {
    { "neutral", APP_USER_MOOD_NEUTRAL },
    { "calm",    APP_USER_MOOD_NEUTRAL },
    { "happy",   APP_USER_MOOD_HAPPY   },
    { "joy",     APP_USER_MOOD_HAPPY   },
    { "sad",     APP_USER_MOOD_SAD     },
    { "angry",   APP_USER_MOOD_ANGRY   },
    { "anxious", APP_USER_MOOD_ANXIOUS },
    { "worried", APP_USER_MOOD_ANXIOUS },
    { "tired",   APP_USER_MOOD_TIRED   },
    { "excited", APP_USER_MOOD_EXCITED },
};

static int umood_from_name(const char *name, size_t n)
{
    char buf[16];
    if (n == 0 || n >= sizeof(buf)) return -1;

    for (size_t i = 0; i < n; i++) {
        const char c = name[i];
        buf[i] = (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c;
    }
    buf[n] = '\0';

    for (size_t i = 0; i < sizeof(s_umood_map) / sizeof(s_umood_map[0]); i++) {
        if (strcmp(buf, s_umood_map[i].name) == 0) return (int)s_umood_map[i].m;
    }
    return -1;
}

/* 把 buf 收到最后一个【完整 UTF-8 字符】的边界上。
 *
 * ★snprintf 按字节截断，而中文一个字 3 字节 —— 正好切在中间的话，
 *   末尾就留下一个非法序列。system 文本是直接拼进 JSON 字符串的，
 *   一个非法字节就能让整条请求变成"400 Bad Request"，且服务端
 *   什么都不告诉你（实测就是这个坑）。
 * ★只在尾部处理：正常情况一次就 return，成本可忽略。 */
static void utf8_trim_tail(char *buf)
{
    const size_t n = strlen(buf);
    if (n == 0) return;

    size_t i = n;
    for (int back = 1; back <= 4 && i > 0; back++) {
        const unsigned char c = (unsigned char)buf[i - 1];

        if ((c & 0xC0) == 0x80) { i--; continue; }      /* 续字节：继续往前找 */

        /* 到了 lead byte：这个字符本该占几个字节？ */
        size_t need = 1;
        if ((c & 0xE0) == 0xC0)      need = 2;
        else if ((c & 0xF0) == 0xE0) need = 3;
        else if ((c & 0xF8) == 0xF0) need = 4;

        if ((size_t)back < need) buf[i - 1] = '\0';     /* 不完整 → 从这里砍掉 */
        return;
    }
}

/* 把整条请求体里的非法 UTF-8 就地修掉（坏字节换 '?'），返回修了多少处。
 *
 * ★为什么需要这道"最后一道闸"：
 *   请求体是手拼的 JSON，任何一处被按字节截断的中文都会让服务端回
 *   400（invalid unicode code point），而那种错误对设备端来说毫无线索。
 *   这里用一种极便宜的扫描把请求体规整成合法 UTF-8 —— 就算哪个缓冲
 *   又被估小了，也只是少个字，不会整句发不出去。
 * ★同时把第一处坏字节的偏移和上下文打出来，方便回头收拾根因。 */
static int utf8_repair(char *s)
{
    if (s == NULL) return 0;

    unsigned char *p = (unsigned char *)s;
    const size_t n = strlen(s);
    size_t i = 0, o = 0;
    int fixed = 0;

    while (i < n) {
        const unsigned char c = p[i];
        size_t need = 0;

        if (c < 0x80)                        need = 1;
        else if ((c & 0xE0) == 0xC0)         need = 2;
        else if ((c & 0xF0) == 0xE0)         need = 3;
        else if ((c & 0xF8) == 0xF0)         need = 4;

        bool ok = (need > 0) && (i + need <= n);
        if (ok) {
            for (size_t k = 1; k < need; k++) {
                if ((p[i + k] & 0xC0) != 0x80) { ok = false; break; }
            }
        }

        if (ok) {
            for (size_t k = 0; k < need; k++) p[o++] = p[i + k];
            i += need;
        } else {
            if (fixed == 0) {
                const size_t from = (i > 12) ? (i - 12) : 0;
                ESP_LOGW(TAG, "请求体在偏移 %u 处有非法 UTF-8 → 已替换为 '?'，上下文：%.28s",
                         (unsigned)i, (const char *)p + from);
            }
            p[o++] = '?';
            i += 1;
            fixed++;
        }
    }
    p[o] = '\0';
    return fixed;
}

/* 去掉首尾空白（原地，返回新的起点） */
static char *trim_inplace(char *s)
{
    while (*s == ' ' || *s == '\t') s++;
    char *e = s + strlen(s);
    while (e > s && (e[-1] == ' ' || e[-1] == '\t')) e--;
    *e = '\0';
    return s;
}

/* ★中文模型很爱把记号写成【】或全角［］，一旦没剥掉，TTS 会把
 *   "sad 竖线 smile" 原样念出来 —— 比不切表情难看得多。
 *   所以三种括号都认。返回最早出现的那个开括号，并给出它的字节长度。 */
static char *tag_open(char *p, size_t *olen)
{
    char *best = strchr(p, '[');
    size_t len = 1;

    char *b = strstr(p, "\xE3\x80\x90");        /* 【 U+3010 */
    if (b != NULL && (best == NULL || b < best)) { best = b; len = 3; }

    char *c = strstr(p, "\xEF\xBC\xBB");        /* ［ U+FF3B */
    if (c != NULL && (best == NULL || c < best)) { best = c; len = 3; }

    if (olen) *olen = len;
    return best;
}

/* 与之配对的闭括号：] 【的】 ［的］，取最早出现的那个 */
static char *tag_close(char *p, size_t *clen)
{
    char *best = strchr(p, ']');
    size_t len = 1;

    char *b = strstr(p, "\xE3\x80\x91");        /* 】 U+3011 */
    if (b != NULL && (best == NULL || b < best)) { best = b; len = 3; }

    char *c = strstr(p, "\xEF\xBC\xBD");        /* ］ U+FF3D */
    if (c != NULL && (best == NULL || c < best)) { best = c; len = 3; }

    if (clen) *clen = len;
    return best;
}

/* 剥离正文里所有已知情绪标记；返回第一个标记对应的【回答情绪】（-1 = 没有）。
 * *um_out：第一个标记里的【用户情绪】（-1 = 没给）。
 *
 * ★为什么扫全文而不是只看开头：提示词要求标记在开头，但模型偶尔会漏到
 *   句尾或第二行；漏掉一个就会让 TTS 把 "happy" 念出来。
 * ★只认白名单里的名字：模型偶尔会写 [1] / [注] 之类，那些原样保留，
 *   不能把正文吃掉了。
 * ★deepseek-reasoner 的思考在 reasoning_content 里，content 是干净正文；
 *   万一它把标记写进了思考（正文没有），这里自然找不到，走 expr_guess 兜底。
 */
static int expr_parse(char *text, int *um_out)
{
    if (um_out != NULL) *um_out = -1;
    if (text == NULL) return -1;

    int   found = -1;
    char *p = text;

    size_t olen = 1;
    while ((p = tag_open(p, &olen)) != NULL) {
        size_t clen = 1;
        char *end = tag_close(p + olen, &clen);
        if (end == NULL) break;

        const size_t inner = (size_t)(end - p - olen);
        if (inner == 0 || inner >= 24) { p += olen; continue; }  /* 太长肯定不是标记 */

        char name[24];
        memcpy(name, p + olen, inner);
        name[inner] = '\0';

        char *bar = strchr(name, '|');
        int   e   = -1;

        if (bar != NULL) {
            *bar = '\0';
            char *left  = trim_inplace(name);
            char *right = trim_inplace(bar + 1);

            const int um = umood_from_name(left, strlen(left));
            e = expr_from_name(right, strlen(right));
            /* ★P9：ASCII 名字不认识时再查一遍"对话触发词"表
               （表达式测试台里给每个表情绑的中文词，如 sparkle ← "哇"） */
            if (e < 0) e = (int)face_expr_from_word(right, strlen(right));

            /* 两边都不认识 → 这不是我们的标记，原样保留 */
            if (um < 0 && e < 0) { p++; continue; }
            if (um >= 0 && um_out != NULL && *um_out < 0) *um_out = um;
        } else {
            char *one = trim_inplace(name);
            e = expr_from_name(one, strlen(one));
            if (e < 0) e = (int)face_expr_from_word(one, strlen(one));
            if (e < 0) { p++; continue; }    /* 不是白名单标签：保留原文 */
        }

        if (found < 0 && e >= 0) found = e;

        char *rest = end + clen;
        while (*rest == ' ' || *rest == '\t' || *rest == '\r' || *rest == '\n') rest++;
        memmove(p, rest, strlen(rest) + 1);
        /* 不前进 p：删掉一个后，同一位置可能紧跟着另一个标记 */
    }

    /* 开头残留的空白压掉，否则 TTS 播报前会先停顿一下 */
    p = text;
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    if (p != text) memmove(text, p, strlen(p) + 1);

    return found;
}

/* 兜底：模型没给标记时按关键词猜一个（只覆盖最直白的几类，顺序 = 优先级） */
static int expr_guess(const char *t)
{
    if (t == NULL) return FACE_NEUTRAL;

    if (strstr(t, "对不起") || strstr(t, "抱歉") || strstr(t, "遗憾") || strstr(t, "难过")) {
        return FACE_SAD;
    }
    if (strstr(t, "生气") || strstr(t, "讨厌") || strstr(t, "别烦")) return FACE_ANGRY;
    if (strstr(t, "不知道") || strstr(t, "不确定") || strstr(t, "也许")) return FACE_CONFUSED;
    if (strstr(t, "哇") || strstr(t, "居然") || strstr(t, "竟然")) return FACE_SURPRISED;
    if (strstr(t, "晚安") || strstr(t, "困") || strstr(t, "睡觉")) return FACE_SLEEPY;
    if (strstr(t, "喜欢") || strstr(t, "爱你") || strstr(t, "想你")) return FACE_LOVE;
    if (strstr(t, "哈哈") || strstr(t, "太好了") || strstr(t, "真棒") ||
        strstr(t, "开心") || strstr(t, "高兴")) return FACE_HAPPY;

    return FACE_NEUTRAL;
}

/* ★表情保持时长已移到 app_react.c（hold_for_text）：
 *   P8 起不再由 llm 直接决定表情，而是"挂起到出声"，保持时长跟着挂起一起走。 */

/* ---------------- 一次问答（同步，只能在 llm 任务里调用） ---------------- */

static esp_err_t llm_do_ask(const char *q, char *reply, size_t reply_n, int *http_out)
{
    if (http_out) *http_out = 0;
    if (reply && reply_n) reply[0] = '\0';

    ESP_RETURN_ON_FALSE(app_net_is_up(), ESP_ERR_INVALID_STATE, TAG,
                        "网络没通 → 先 `net st` 看连接");
    /* ★TLS 校验证书要用当前时间：没对时会报 "certificate is not yet valid"，
       那种报错看起来像证书问题，其实是时钟问题，所以在这里先拦住。 */
    ESP_RETURN_ON_FALSE(app_net_time_synced(), ESP_ERR_INVALID_STATE, TAG,
                        "时间没同步 → 等几秒（SNTP 完成后再试）");
    ESP_RETURN_ON_FALSE(s_key[0] != '\0', ESP_ERR_INVALID_STATE, TAG,
                        "没有 API Key → `llm key sk-xxxx`");

    /* ★模型不知道"现在几点"：它的训练数据停在过去，问日期/时间会一本正经地编。
       设备 SNTP 已经对时（时区在 app_net.c 里设成 CST-8），把真实时间塞进
       system 让它有据可依 —— PC 端 voice_console.py 是同样的做法。 */
    char sys[LLM_SYS_MAX];
    {
        static const char *const wd[] = {"日", "一", "二", "三", "四", "五", "六"};
        const time_t now = time(NULL);
        struct tm tmv;
        localtime_r(&now, &tmv);
        char stamp[64];
        snprintf(stamp, sizeof(stamp), "%04d年%02d月%02d日 %02d:%02d 星期%s",
                 tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                 tmv.tm_hour, tmv.tm_min, wd[tmv.tm_wday % 7]);
        /* ★v2：设备遥测里的"电量/电压"整段删除（DC 供电、无 INA226）。
           模型被问到电量时应当如实说"我是插电工作的，没有电池"。 */
        /* 天气缓存有效时也塞进去：问"明天要带伞吗"这类要推理的问题，
           模型有真实天气才答得靠谱（缓存过期就不提，免得说错天）。 */
        char wx[256] = "";
        if (app_weather_fresh() && app_weather_phrase(wx, sizeof(wx))) {
            /* 后面再追加明天的预报（"明天小雨，15 到 20 度，记得带伞。"）。
               预报缓存没有就留空，模型会照实说查不到，不会硬编。 */
            const size_t n = strlen(wx);
            if (n + 1 < sizeof(wx)) {
                /* 带上原句：问"后天"就喂后天的数据，别拿明天的糊弄 */
                (void)app_weather_forecast_phrase(q, wx + n, sizeof(wx) - n);
            }
        }
        /* ★P9：把表情测试台里配的【对话触发词】动态塞进提示词。
           模型必须知道有哪些词可用，否则只会用 ASCII 表情名 —— 而用户
           想要的是"惊讶/崇拜就说哇、然后星星眼"这种自然表达。
           词表跟着固件走（main/expr_keywords.h），所以两边永远一致。 */
        /* ★尺寸是算过的，不要往下改：
             模板 149B + 词表 228B（25 个中文词 + 24 个顿号）+ "。" 3B = 380B。
           之前 kws 给 176、kw_hint 给 256，两处都在【中文中间】被截断 ——
           snprintf 按字节切，末尾留下半个汉字，整条 JSON 变成非法 UTF-8，
           DeepSeek 回 400：
             "messages[0].content: invalid unicode code point at line 1 column 1462"
           （列号正好落在 system 文本的最后十来个字节上，这就是线索。）
           加词表以后这两个数跟着涨，留够一倍余量。 */
        char kw_hint[640] = "";
#if APP_LLM_EXPR_TAG && APP_LLM_EXPR_TAG2
        {
            char kws[384] = "";
            if (face_keyword_list(kws, sizeof(kws)) > 0) {
                utf8_trim_tail(kws);      /* 词表万一再变长，也只在字符边界上收尾 */
                snprintf(kw_hint, sizeof(kw_hint),
                         "后一段也可以直接写下面这些词（用了哪个词，正文里就自然地带上它，"
                         "例如 [neutral|哇]哇，这也太厉害了吧）：%s。", kws);
                utf8_trim_tail(kw_hint);
            }
        }
#endif

        const int sys_len = snprintf(sys, sizeof(sys),
                 "%s当前真实时间：%s。%s"
                 "回答日期、星期、时间类问题必须以此为准，不要用你记忆里的日期；"
                 "问天气时以上面的现场数据为准；你是插电工作的，没有电池，"
                 "被问电量/电压就说明这一点，不要编造数字；"
                 "上面没给出的信息（比如后天、下周、穿衣指数）就说看不到，不要编造具体温度。"
                 LLM_EXPR_RULE "%s",
                 APP_LLM_SYSTEM_PROMPT, stamp, wx, kw_hint);

        if (sys_len < 0 || (size_t)sys_len >= sizeof(sys)) {
            /* 截断本身不可怕，切在半个汉字上才可怕：那会让整条 JSON 变成
               非法 UTF-8，服务端只回一个没头没脑的 400。 */
            ESP_LOGW(TAG, "system 文本超出缓冲（需 %d 字节 / 有 %u）→ 按 UTF-8 边界收尾",
                     sys_len, (unsigned)sizeof(sys));
            utf8_trim_tail(sys);
        }

        /* ★system 是直接拼进 JSON 字符串的（没有转义步骤）。
           剩下的内容全是我们自己的，只有天气那一段来自网络 ——
           把两个会破坏 JSON 的字符就地换掉，比再开一份转义缓冲便宜得多。 */
        for (char *t = sys; *t; t++) {
            if (*t == '"') *t = '\'';        /* 双引号会把 JSON 提前闭合 */
            else if (*t == '\\') *t = '/';   /* 反斜杠会被当成转义符 */
        }
    }

    /* ---- 拼 messages：system + 最近几轮 + 当前问题 ----
       ★逐条转义后立刻写进 req，所以一份 esc 暂存就够（不需要每轮一份）。
       ★历史是"纯净原文"，转义在拼的时候做：这样历史里存的东西可以直接
         拿去打印/给 CLI 看，不会被反斜杠污染。 */
    const size_t cap = sizeof(s_sc->req);
    size_t o = 0;
    int w = snprintf(s_sc->req, cap,
                     "{\"model\":\"%s\",\"messages\":["
                     "{\"role\":\"system\",\"content\":\"%s\"}",
                     APP_LLM_MODEL, sys);
    if (w < 0 || (size_t)w >= cap) {
        ESP_LOGE(TAG, "请求体放不下（system 太长）");
        return ESP_ERR_INVALID_SIZE;
    }
    o = (size_t)w;

    if (s_hist != NULL && s_hist_lock != NULL
        && xSemaphoreTake(s_hist_lock, portMAX_DELAY) == pdTRUE) {
        /* ★隔太久才开口 → 上一轮的内容已经不相关，清掉当新话题。
           不做这一步的话，早上问过天气、晚上再说话，模型还会扯到天气。 */
        if (s_hist_n > 0
            && (esp_timer_get_time() - s_hist_last_us) > (int64_t)LLM_HIST_IDLE_MS * 1000) {
            ESP_LOGI(TAG, "距离上次对话超过 %d 分钟 → 忘掉上文，重新开始",
                     LLM_HIST_IDLE_MS / 60000);
            s_hist_n = 0;
        }

        for (int i = 0; i < s_hist_n; i++) {
            app_json_escape(s_hist[i].user, s_sc->esc, sizeof(s_sc->esc));
            w = snprintf(s_sc->req + o, cap - o,
                         ",{\"role\":\"user\",\"content\":\"%s\"}", s_sc->esc);
            if (w < 0 || (size_t)w >= cap - o) { o = cap; break; }
            o += (size_t)w;

            app_json_escape(s_hist[i].asst, s_sc->esc, sizeof(s_sc->esc));
            w = snprintf(s_sc->req + o, cap - o,
                         ",{\"role\":\"assistant\",\"content\":\"%s\"}", s_sc->esc);
            if (w < 0 || (size_t)w >= cap - o) { o = cap; break; }
            o += (size_t)w;
        }
        xSemaphoreGive(s_hist_lock);

        if (s_hist_n > 0) {
            ESP_LOGI(TAG, "带上最近 %d 轮对话 → 请求体 %u 字节", s_hist_n, (unsigned)o);
        }
    }

    if (o < cap) {
        app_json_escape(q, s_sc->esc, sizeof(s_sc->esc));
        w = snprintf(s_sc->req + o, cap - o,
                     ",{\"role\":\"user\",\"content\":\"%s\"}],"
                     "\"max_tokens\":%d,\"stream\":false}",
                     s_sc->esc, APP_LLM_MAX_TOKENS);
        if (w > 0 && (size_t)w < cap - o) o += (size_t)w;
        else                              o = cap;
    }

    if (o >= cap) {
        ESP_LOGE(TAG, "请求体放不下（缓冲 %u 字节）→ 问题太长或历史太多",
                 (unsigned)cap);
        return ESP_ERR_INVALID_SIZE;
    }
    /* ★最后一道闸：把请求体规整成合法 UTF-8 再发。
       任何一处被按字节截断的中文都会让服务端只回一个
       "invalid unicode code point" 的 400，设备端毫无线索。
       这里修掉它，并且把坏字节的偏移打出来（方便回头收拾根因）。 */
    {
        const int bad = utf8_repair(s_sc->req);
        if (bad > 0) {
            ESP_LOGW(TAG, "请求体共修正 %d 处非法 UTF-8（正常应该永远为 0，"
                          "出现了说明某段文字被按字节截断了）", bad);
        }
    }

    const int body_len = (int)strlen(s_sc->req);

    esp_http_client_config_t cfg = {
        .url               = "https://" APP_LLM_HOST APP_LLM_PATH,
        .method            = HTTP_METHOD_POST,
        .timeout_ms        = APP_LLM_HTTP_TIMEOUT_MS,
        .buffer_size       = 1024,
        .buffer_size_tx    = 1024,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };

    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    ESP_RETURN_ON_FALSE(c != NULL, ESP_ERR_NO_MEM, TAG, "http client 初始化失败");

    char auth[128];
    snprintf(auth, sizeof(auth), "Bearer %s", s_key);
    esp_http_client_set_header(c, "Authorization", auth);
    esp_http_client_set_header(c, "Content-Type", "application/json");

    const uint32_t t_conn0 = (uint32_t)(esp_timer_get_time() / 1000);
    esp_err_t err = esp_http_client_open(c, body_len);
    const uint32_t t_conn = (uint32_t)(esp_timer_get_time() / 1000) - t_conn0;

    uint32_t t_sent = 0;
    if (err == ESP_OK) {
        const uint32_t t0 = (uint32_t)(esp_timer_get_time() / 1000);
        int sent = 0;
        while (sent < body_len) {
            const int w = esp_http_client_write(c, s_sc->req + sent, body_len - sent);
            if (w <= 0) { err = ESP_FAIL; break; }
            sent += w;
        }
        t_sent = (uint32_t)(esp_timer_get_time() / 1000) - t0;
    }

    int http_code = 0;
    uint32_t t_wait = 0;
    if (err == ESP_OK) {
        const uint32_t t0 = (uint32_t)(esp_timer_get_time() / 1000);
        (void)esp_http_client_fetch_headers(c);
        http_code = esp_http_client_get_status_code(c);
        http_read_body(c, s_sc->resp, sizeof(s_sc->resp));
        t_wait = (uint32_t)(esp_timer_get_time() / 1000) - t0;
    }

    esp_http_client_close(c);
    esp_http_client_cleanup(c);

    if (http_out) *http_out = http_code;

    ESP_LOGI(TAG, "耗时分解：建连+握手 %u ms / 发送 %u ms / 等模型 %u ms",
             (unsigned)t_conn, (unsigned)t_sent, (unsigned)t_wait);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "请求失败：%s", esp_err_to_name(err));
        return err;
    }

    if (http_code != 200) {
        char msg[192] = "";
        app_json_get_str(s_sc->resp, "message", msg, sizeof(msg));   /* 错误体是 {"error":{"message":...}} */
        ESP_LOGE(TAG, "被拒（HTTP %d）%s", http_code, msg[0] ? msg : "(无 message)");

        /* ★不管有没有 message，都把原文前 240 字节打出来。
           400 的成因太多了（非法 UTF-8 / 字段名不对 / 模型名不认识 /
           请求被网关拦下），只报一个"400"等于什么都没说 ——
           上一次就是靠"响应原文是空的"才排除掉服务端 JSON 的可能性。 */
        ESP_LOGE(TAG, "  请求体 %d 字节；响应原文（前 240 字节）：%.240s",
                 body_len, s_sc->resp);

        if (http_code == 400) {
            ESP_LOGE(TAG, "  → 400 通常是【请求体本身有问题】：中文被切成半个字"
                          "（system 太长被 snprintf 截断）、JSON 里有未转义的引号、"
                          "或模型名/字段不被接受。");
        } else if (http_code == 401) {
            ESP_LOGE(TAG, "  → API Key 无效/被撤销：`llm key sk-xxxx` 重新配一个");
        } else if (http_code == 402) {
            ESP_LOGE(TAG, "  → 余额不足：去 platform.deepseek.com 充值");
        } else if (http_code == 429) {
            ESP_LOGW(TAG, "  → 触发限流，等几秒再问");
        }
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (!app_json_get_str(s_sc->resp, "content", reply, reply_n) || reply[0] == '\0') {
        ESP_LOGW(TAG, "回复里没有 content（空回答或被截断）→ 原样打一段便于排查：%.160s",
                 s_sc->resp);
        return ESP_ERR_INVALID_RESPONSE;
    }
    return ESP_OK;
}

/* ---------------- 任务 ---------------- */

static void llm_task(void *arg)
{
    (void)arg;

    for (;;) {
        if (xSemaphoreTake(s_sem, portMAX_DELAY) != pdTRUE) continue;

        const uint32_t t0 = (uint32_t)(esp_timer_get_time() / 1000);

        char reply[APP_LLM_TEXT_MAX] = "";
        int  http_code = 0;
        const esp_err_t err = llm_do_ask(s_sc->q, reply, sizeof(reply), &http_code);

        const uint32_t dt = (uint32_t)(esp_timer_get_time() / 1000) - t0;

        /* ★栈余量：TLS 握手 + 2.5KB 的 system 缓冲叠在同一个任务栈上，
           余量掉到 2KB 以下就得把 LLM_SYS_MAX 或这块栈再加回去。 */
        ESP_LOGI(TAG, "llm 任务栈余量 %u 字节", (unsigned)uxTaskGetStackHighWaterMark(NULL));

        portENTER_CRITICAL(&s_mux);
        s_st.reqs++;
        s_st.last_http = http_code;
        s_st.last_ms   = dt;
        strncpy(s_st.last_q, s_sc->q, sizeof(s_st.last_q) - 1);
        s_st.last_q[sizeof(s_st.last_q) - 1] = '\0';
        if (err == ESP_OK) {
            s_st.ok++;
            strncpy(s_st.last_reply, reply, sizeof(s_st.last_reply) - 1);
            s_st.last_reply[sizeof(s_st.last_reply) - 1] = '\0';
        } else {
            s_st.err++;
        }
        s_st.busy = false;
        portEXIT_CRITICAL(&s_mux);

        if (err == ESP_OK) {
            /* ★先把情绪标记剥掉，再干别的：
               标记不能进日志（会污染 PC 调试台的正则）、不能进历史、更不能被念出来。
               ★P8 起标记是 [用户情绪|回答情绪]，前一半用来决定语速/共情。 */
            int um = -1;
            int expr = expr_parse(reply, &um);
            const bool tagged = (expr >= 0);
            if (!tagged) expr = expr_guess(reply);      /* 模型没给标记时的兜底 */
            if (um < 0) um = (int)APP_USER_MOOD_NEUTRAL; /* 没给用户情绪就按平静处理 */

            /* ★P4 的验收点：模型回复从串口出来
               ★这一行的格式被 PC 调试台用作正则锚点，不要改。 */
            ESP_LOGI(TAG, "AI 回复（%u ms）：%s", (unsigned)dt, reply);
            ESP_LOGI(TAG, "回答表情：%s（%s）｜用户情绪：%s",
                     expr_name(expr), tagged ? "模型标记" : "关键词兜底",
                     app_react_mood_name((app_react_user_mood_t)um));

            /* ★记进多轮记忆：下一句提问会把这一问一答一起带上。
               只存成功的轮次 —— 失败的回答是空的/错的，带进上下文只会误导模型。 */
            hist_push(s_sc->q, reply);

            /* ★P8 接线（关键改动）：这里【只挂起表情】，不立刻切。
               TTS 还要合成 + 预缓冲 1.5~2.5 秒才出声，提前变脸就是"割裂感"本身。
               app_react 会在 TTS 真正写出第一帧时把这张脸放出来，并同时启动手势。
               ★语速/语调也在里面按用户情绪设好 —— 必须在下面的 s_reply_cb
                 （它内部会 app_tts_speak 拼请求体）之前。 */
            app_react_on_reply((face_expr_t)expr, (app_react_user_mood_t)um, reply);

            /* ★P5 的接线：交给设备端 TTS 念出来（app_tts_start 注册的回调）。
               放在日志之后、且只做"拷进队列"，所以绝不会拖住本任务。
               ★必须在 s_st.busy 清零之后调：TTS 里要查 stats 的话不该看到"还在忙"。 */
            if (s_reply_cb != NULL) {
                s_reply_cb(reply);
            }
        } else {
            /* 失败（没网 / 没 key / 被限流）：把"思考"状态收掉，否则会永远停在思考脸 */
            app_react_set_state(APP_REACT_IDLE);
        }
    }
}

/* ---------------- 对外接口 ---------------- */

esp_err_t app_llm_start(void)
{
    if (s_st.started) return ESP_OK;

    memset(&s_st, 0, sizeof(s_st));
    s_key[0] = '\0';
    (void)nvs_read_str(LLM_K_KEY, s_key, sizeof(s_key));

    s_sc = heap_caps_malloc(sizeof(llm_scratch_t), MALLOC_CAP_SPIRAM);
    if (s_sc == NULL) {
        ESP_LOGW(TAG, "PSRAM 分配失败（%u 字节）→ 退回内部 RAM",
                 (unsigned)sizeof(llm_scratch_t));
        s_sc = malloc(sizeof(llm_scratch_t));
    }
    ESP_RETURN_ON_FALSE(s_sc != NULL, ESP_ERR_NO_MEM, TAG, "请求/响应缓冲分配失败");

    s_sem = xSemaphoreCreateBinary();
    ESP_RETURN_ON_FALSE(s_sem != NULL, ESP_ERR_NO_MEM, TAG, "创建信号量失败");

    /* 多轮记忆：4 轮 ≈ 2.8KB，放 PSRAM。
       ★分配失败只降级成"单轮问答"，不能因为它把整个对话模块拖垮。 */
    s_hist_n       = 0;
    s_hist_last_us = 0;
    s_hist = heap_caps_malloc(sizeof(llm_turn_t) * LLM_HIST_TURNS, MALLOC_CAP_SPIRAM);
    if (s_hist != NULL) {
        s_hist_lock = xSemaphoreCreateMutex();
        if (s_hist_lock == NULL) {
            heap_caps_free(s_hist);
            s_hist = NULL;
        }
    }
    if (s_hist == NULL) {
        ESP_LOGW(TAG, "对话记忆分配失败（%u 字节 PSRAM）→ 只做单轮问答",
                 (unsigned)(sizeof(llm_turn_t) * LLM_HIST_TURNS));
    } else {
        ESP_LOGI(TAG, "对话记忆：最近 %d 轮，%d 分钟没说话自动清空（PSRAM %u 字节）",
                 LLM_HIST_TURNS, LLM_HIST_IDLE_MS / 60000,
                 (unsigned)(sizeof(llm_turn_t) * LLM_HIST_TURNS));
    }

    /* 优先级 2：与 nls 任务同级，低于语音采集(5)/取数(4)/会话(3)。
       TLS + 等模型要占几秒 CPU 片段，绝不能和采集抢时间片。
       ★栈 10240 → 13312：P9 之后 llm_do_ask 的栈帧里多了 sys[2560] +
         触发词提示（原来 sys 只有 1536）。TLS 握手本身要 6~8KB，
         两者叠在一起 10240 已经贴着红线，爆栈的表现是"问一句直接重启"。
         放在 PSRAM 里，多给 3KB 不值钱。 */
    const BaseType_t ok = xTaskCreateWithCaps(llm_task, "llm", 16384, NULL, 2, &s_task,
                                              MALLOC_CAP_SPIRAM);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "创建对话任务失败");

    s_st.started = true;
    s_st.has_key = (s_key[0] != '\0');

    if (s_st.has_key) {
        ESP_LOGI(TAG, "云端对话就绪（DeepSeek / %s）—— `llm ask 你好` 试一句",
                 APP_LLM_MODEL);
    } else {
        ESP_LOGW(TAG, "没有 DeepSeek API Key → `llm key sk-xxxx` 配一个（只存 NVS）");
    }
    return ESP_OK;
}

void app_llm_get_stats(app_llm_stats_t *out)
{
    if (out == NULL) return;
    portENTER_CRITICAL(&s_mux);
    *out = s_st;
    portEXIT_CRITICAL(&s_mux);
}

esp_err_t app_llm_set_key(const char *key)
{
    if (key == NULL || key[0] == '\0') return app_llm_clear_key();

    if (strncmp(key, "sk-", 3) != 0) {
        ESP_LOGW(TAG, "这个 key 不是 sk- 开头 —— 确认一下是不是 DeepSeek 的 API Key");
    }

    ESP_RETURN_ON_ERROR(nvs_write_str(LLM_K_KEY, key), TAG, "保存 API Key 失败");

    strncpy(s_key, key, sizeof(s_key) - 1);
    s_key[sizeof(s_key) - 1] = '\0';

    portENTER_CRITICAL(&s_mux);
    s_st.has_key = true;
    portEXIT_CRITICAL(&s_mux);

    /* ★不回显、不报长度：长度也是信息 */
    ESP_LOGI(TAG, "DeepSeek API Key 已保存（不回显）");
    return ESP_OK;
}

esp_err_t app_llm_clear_key(void)
{
    (void)nvs_write_str(LLM_K_KEY, "");

    s_key[0] = '\0';
    portENTER_CRITICAL(&s_mux);
    s_st.has_key = false;
    portEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "DeepSeek API Key 已清除");
    return ESP_OK;
}

bool app_llm_available(void)
{
    return s_st.started && (s_key[0] != '\0');
}

int app_llm_history_turns(void)
{
    int n = 0;
    if (s_hist != NULL && s_hist_lock != NULL
        && xSemaphoreTake(s_hist_lock, portMAX_DELAY) == pdTRUE) {
        n = s_hist_n;
        xSemaphoreGive(s_hist_lock);
    }
    return n;
}

bool app_llm_history_get(int i, char *q, size_t qcap, char *a, size_t acap)
{
    bool ok = false;
    if (s_hist == NULL || s_hist_lock == NULL || i < 0) return false;

    if (xSemaphoreTake(s_hist_lock, portMAX_DELAY) == pdTRUE) {
        if (i < s_hist_n) {
            if (q != NULL && qcap > 0) snprintf(q, qcap, "%s", s_hist[i].user);
            if (a != NULL && acap > 0) snprintf(a, acap, "%s", s_hist[i].asst);
            ok = true;
        }
        xSemaphoreGive(s_hist_lock);
    }
    return ok;
}

void app_llm_clear_history(void)
{
    if (s_hist == NULL || s_hist_lock == NULL) {
        ESP_LOGW(TAG, "对话记忆不可用（分配失败）");
        return;
    }

    if (xSemaphoreTake(s_hist_lock, portMAX_DELAY) == pdTRUE) {
        s_hist_n       = 0;
        s_hist_last_us = 0;
        xSemaphoreGive(s_hist_lock);
    }

    ESP_LOGI(TAG, "对话记忆已清空 → 下一句从新话题开始");
}

bool app_llm_ask(const char *text)
{
    if (text == NULL || text[0] == '\0') return false;
    if (!s_st.started || s_key[0] == '\0') return false;

    portENTER_CRITICAL(&s_mux);
    if (s_st.busy) {
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGW(TAG, "上一问还没回，这次提问丢弃（对话不排队）");
        return false;
    }
    s_st.busy = true;
    portEXIT_CRITICAL(&s_mux);

    /* ★别用 strncpy 硬切：ASR 的句子和这里的缓冲都是 192 字节，一句话说满了
       就会把一个汉字的 3 字节切成 1~2 字节，拼进 JSON 变成非法 UTF-8
       （现象是接口报 400 或回答乱码）。退到 UTF-8 起始字节再截。 */
    size_t n = strlen(text);
    if (n >= sizeof(s_sc->q)) {
        n = sizeof(s_sc->q) - 1;
        while (n > 0 && ((unsigned char)text[n] & 0xC0) == 0x80) n--;
        ESP_LOGW(TAG, "提问超过 %u 字节 → 截到 %u 字节（在汉字边界）",
                 (unsigned)sizeof(s_sc->q), (unsigned)n);
    }
    memcpy(s_sc->q, text, n);
    s_sc->q[n] = '\0';

    if (xSemaphoreGive(s_sem) != pdTRUE) {
        portENTER_CRITICAL(&s_mux);
        s_st.busy = false;
        portEXIT_CRITICAL(&s_mux);
        return false;
    }

    ESP_LOGI(TAG, "提问：%s", s_sc->q);
    return true;
}

void app_llm_set_reply_cb(app_llm_reply_cb_t cb)
{
    /* 单字指针，写入是原子的；只在启动阶段注册一次，不需要临界区 */
    s_reply_cb = cb;
    ESP_LOGI(TAG, "回复回调：%s", (cb != NULL) ? "已注册" : "无");
}

#endif /* APP_LLM_ENABLE */
