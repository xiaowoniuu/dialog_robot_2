#pragma once

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 纯文本小工具：极简 JSON 取值 + 阿里云规定的百分号编码
 * ============================================================================
 * 这两个东西原来分别是 app_nls.c 里的静态函数。P4 接 DeepSeek / TTS 时又要用
 * 同一套规则，所以抽出来共用 —— ★共享的真正理由是"同一份正确实现只能有一份"：
 * JSON 取值那个函数踩过 UTF-8 双重编码的坑（中文变成 "ç¹ç¹å¤´ã"），
 * 复制粘贴一份新的，下次还会再踩一次。
 * ========================================================================== */

/* 在 js 里找 "key" 后的字符串值，反转义后拷进 out（out 始终以 '\0' 结尾）。
 *
 * ★关键规则：非转义字节【原样透传】。
 *   接口返回的中文已经是 UTF-8 多字节序列（"点" = E7 82 B9），
 *   如果把它当成 Unicode 码点再编码一次（0xE7 → U+00E7 → C3 A7），
 *   就会得到 "ç¹ç¹å¤´ã" 这种双重编码的乱码。只有 \uXXXX 才需要转成 UTF-8。
 *   返回 false = 没找到这个 key（out 被置空）。 */
bool app_json_get_str(const char *js, const char *key, char *out, size_t out_n);

/* 取一个整数字段（如 {"status":20000000}）。找到返回 true。 */
bool app_json_get_int(const char *js, const char *key, long *out);

/* 把一段文本转义成可以安全放进 JSON 字符串里的形式。
 * 只处理会破坏 JSON 的字符：`"` `\` 和 < 0x20 的控制字符；UTF-8 多字节原样保留
 * （中文不需要 \u 转义，DeepSeek / 阿里云都收 UTF-8）。 */
void app_json_escape(const char *src, char *dst, size_t cap);

/* 阿里云规定的百分号编码：只有 A-Z a-z 0-9 - _ . ~ 不编码；
 * 空格必须是 %20（不是 +），十六进制必须大写，其余按 UTF-8 字节 %XX。
 * ★同一个字符串编码两次就是签名里的 "%253A"（冒号），这是正确行为，别"优化"掉。 */
void app_pct_encode(const char *src, char *dst, size_t cap);

#ifdef __cplusplus
}
#endif
