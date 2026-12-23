#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 天气（两个数据源，由 app_config.h 的 APP_WEATHER_SOURCE 选）
 *   1 = 中国天气网实况（默认）：HTTP、几百字节、免 Key，需 Referer
 *   0 = 和风天气 QWeather：HTTPS、需 Key（NVS）
 * ============================================================================
 * 为什么单独一个模块：
 *   ① 抓天气要走 HTTPS + TLS 握手，必须跑在【独立任务】里（栈要 12KB），
 *      在识别任务里同步抓会把 ASR 流程卡住一秒以上。
 *   ② 结果要缓存 1 小时 —— 免费额度按调用量算，问一次抓一次既慢又费配额。
 *   ③ 天气是"已知事实"，问"现在几度"不需要绕大模型：直接拼一句话念出来。
 *
 * 密钥和城市都存 NVS（和 DeepSeek Key 一样，绝不写进固件）：
 *     weather key  <你的和风key>
 *     weather city 嘉兴              ← 中文名，自动查 LocationID 并存下来
 *     weather city 101210401         ← 也可以直接给 LocationID
 * 掉电重启后沿用 NVS 里的值；想换城市再敲一次即可，不用重新烧固件。
 *
 * ★和风 2024 年之后新账号会分配专属 API Host（形如 abcdefg.re.qweatherapi.com），
 *   如果日志里出现 HTTP 403，把 app_config.h 里的 APP_WEATHER_HOST 换成自己的域名。
 * ========================================================================== */

typedef struct {
    bool     started;        /* 模块是否起来了 */
    bool     need_key;       /* 当前数据源是否需要 Key（中国天气网为 false） */
    bool     has_key;        /* NVS 里有没有 key（只报有无，不回显） */
    bool     has_data;       /* 缓存里有没有数据 */
    bool     fresh;          /* 缓存是否在 TTL 内 */
    uint32_t age_s;          /* 数据陈旧多少秒 */

    uint32_t fetches;        /* 抓取次数（含失败） */
    uint32_t ok;             /* 成功次数 */
    uint32_t err;            /* 失败次数 */
    int      last_http;      /* 上次 HTTP 状态码 */
    uint32_t last_ms;        /* 上次耗时（ms） */

    int      temp_c;         /* 温度 */
    int      humi;           /* 湿度 % */
    char     text[32];       /* "多云" / "小雨" */
    char     city[40];       /* 当前城市名 */
    char     loc[16];        /* 当前 LocationID / 城市代码 */

    /* 预报 + 空气质量（独立缓存，抓不到不影响上面的实况） */
    bool     fc_has;         /* 预报缓存是否有效 */
    int      high, low;      /* 今天最高/最低 */
    int      aqi;            /* 今天 AQI */
    char     quality[16];    /* "优" / "良" */
    char     tm_text[24];    /* 明天天气现象 */
    int      tm_high, tm_low;
} app_weather_stats_t;

/* 启动（幂等）。没有 key 也只告警，模块照样起来。 */
esp_err_t app_weather_start(void);

/* 取状态快照（任意任务可调） */
void app_weather_get_stats(app_weather_stats_t *out);

/* 保存 / 清除 API Key（写 NVS，掉电不丢）。传空串等于清除。 */
esp_err_t app_weather_set_key(const char *key);
esp_err_t app_weather_clear_key(void);

/* 设置城市：传中文名或 LocationID 都行（走和风 GeoAPI 查出 ID 与标准名）。
 * ★异步：成功后会打一行「城市已设置：<名称>（<ID>）」，同时清掉旧缓存。
 * 传 NULL/空串 = 恢复 app_config.h 里的默认城市。 */
esp_err_t app_weather_set_city(const char *name_or_id);

/* 模块可用（起来了 且 有 key） */
bool app_weather_available(void);

/* 缓存是否还在 TTL 内 */
bool app_weather_fresh(void);

/* 把缓存里的天气拼成一句能念的话（不发声）。返回 false = 没有缓存。
 * ★已包含今天温区与空气质量（有预报时），缓冲建议给 160 字节以上。 */
bool app_weather_phrase(char *out, size_t out_n);

/* 预报句（"明天多云，15 到 22 度，不用带伞。"）。
 * text 含"后天"就答后天，其余按明天；传 NULL = 明天。
 * 返回 false = 没有预报缓存（此时调用方应退回大模型）。 */
bool app_weather_forecast_phrase(const char *text, char *out, size_t out_n);

/* 这句话是不是在问"现在的天气"（本地直答的关键词判定）。
 * 问"明天/要不要带伞/穿什么"这类需要推理的返回 false，交给大模型。 */
bool app_weather_asked(const char *text);

/* 异步抓取一次（不阻塞调用者）。已有抓取在跑时返回 false。 */
bool app_weather_refresh(void);

/* 直答入口（text = 识别到的原句）。
 *   问"现在"      → 实况新鲜就直接念，过期先抓、抓完再念；
 *   问"明天/后天" → 用预报缓存直接答（"明天小雨，15 到 20 度，记得带伞"）。
 * 返回 true = 这件事由本模块负责到底（调用方不要再问大模型）。 */
bool app_weather_answer(const char *text);

#ifdef __cplusplus
}
#endif
