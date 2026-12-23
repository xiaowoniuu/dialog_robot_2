#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_text.h"

/* 把被按字节截断的多字节 UTF-8 尾巴砍掉（原地）。
 *
 * ★为什么必须有：out_n 是按【字节】算的，而中文一个字 3 字节 ——
 *   正好切在中间时，末尾就留下半个汉字。这段文字接着会被塞进
 *   TTS 请求体、或者记进多轮记忆随下一句再发给大模型，两处都会变成
 *   "invalid unicode code point" 的 400，而现场只看到一句"被拒"。
 *   完整的字符串不受影响：合法字符串的最后一个字节一定不是续字节，
 *   也不是"本该更长的 lead byte"。 */
static void no_cut_utf8(char *s)
{
    size_t i = strlen(s);

    for (int back = 1; back <= 4 && i > 0; back++) {
        const unsigned char c = (unsigned char)s[i - 1];

        if ((c & 0xC0) == 0x80) { i--; continue; }      /* 续字节：继续往前找 */

        size_t need = 1;                                /* 到了 lead byte */
        if ((c & 0xE0) == 0xC0)      need = 2;
        else if ((c & 0xF0) == 0xE0) need = 3;
        else if ((c & 0xF8) == 0xF0) need = 4;

        if ((size_t)back < need) s[i - 1] = '\0';        /* 不完整 → 从这里砍掉 */
        return;
    }
}

bool app_json_get_str(const char *js, const char *key, char *out, size_t out_n)
{
    if (js == NULL || key == NULL || out == NULL || out_n == 0) return false;
    out[0] = '\0';

    char pat[32];
    snprintf(pat, sizeof(pat), "\"%s\"", key);

    const char *p = strstr(js, pat);
    if (p == NULL) return false;
    p += strlen(pat);

    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    if (*p != ':') return false;
    p++;
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    if (*p != '"') return false;
    p++;

    size_t o = 0;
    while (*p && *p != '"') {
        unsigned cp = 0;

        /* ★非转义字节必须【原样透传】：中文已经是 UTF-8 多字节序列，
           当成码点再编码一次就会变成 "ç¹ç¹å¤´ã"。 */
        if (*p != '\\') {
            if (o + 1 < out_n) out[o++] = *p;
            p++;
            continue;
        }
        if (p[1]) {
            p++;
            switch (*p) {
            case 'n': cp = '\n'; p++; break;
            case 't': cp = '\t'; p++; break;
            case 'r': cp = '\r'; p++; break;
            case 'b': cp = '\b'; p++; break;
            case 'f': cp = '\f'; p++; break;
            case 'u': {
                unsigned v = 0;
                p++;
                for (int i = 0; i < 4 && p[i]; i++) {
                    const char h = p[i];
                    v <<= 4;
                    if (h >= '0' && h <= '9')      v |= (unsigned)(h - '0');
                    else if (h >= 'a' && h <= 'f') v |= (unsigned)(h - 'a' + 10);
                    else if (h >= 'A' && h <= 'F') v |= (unsigned)(h - 'A' + 10);
                }
                p += 4;
                cp = v;
                break;
            }
            default: cp = (unsigned char)*p++; break;   /* \" \\ \/ 都走这里 */
            }
        } else {
            cp = (unsigned char)*p++;                   /* 结尾孤立的反斜杠 */
        }

        /* 码点 → UTF-8（只对 \uXXXX 有意义） */
        if (cp < 0x80) {
            if (o + 1 < out_n) out[o++] = (char)cp;
        } else if (cp < 0x800) {
            if (o + 2 < out_n) {
                out[o++] = (char)(0xC0 | (cp >> 6));
                out[o++] = (char)(0x80 | (cp & 0x3F));
            }
        } else if (cp < 0x10000) {
            if (o + 3 < out_n) {
                out[o++] = (char)(0xE0 | (cp >> 12));
                out[o++] = (char)(0x80 | ((cp >> 6) & 0x3F));
                out[o++] = (char)(0x80 | (cp & 0x3F));
            }
        } else {
            if (o + 4 < out_n) {
                out[o++] = (char)(0xF0 | (cp >> 18));
                out[o++] = (char)(0x80 | ((cp >> 12) & 0x3F));
                out[o++] = (char)(0x80 | ((cp >> 6) & 0x3F));
                out[o++] = (char)(0x80 | (cp & 0x3F));
            }
        }
    }

    out[o] = '\0';
    no_cut_utf8(out);        /* 缓冲刚好切在汉字中间时，砍掉那半个字 */
    return true;
}

bool app_json_get_int(const char *js, const char *key, long *out)
{
    if (js == NULL || key == NULL || out == NULL) return false;

    char pat[32];
    snprintf(pat, sizeof(pat), "\"%s\"", key);

    const char *p = strstr(js, pat);
    if (p == NULL) return false;
    p += strlen(pat);

    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
    if (*p != ':') return false;
    p++;
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;

    char *end = NULL;
    const long v = strtol(p, &end, 10);
    if (end == p) return false;

    *out = v;
    return true;
}

void app_json_escape(const char *src, char *dst, size_t cap)
{
    size_t o = 0;
    if (cap == 0) return;

    for (const unsigned char *p = (const unsigned char *)src; *p && o + 8 < cap; p++) {
        const unsigned char c = *p;
        switch (c) {
        case '"':  dst[o++] = '\\'; dst[o++] = '"';  break;
        case '\\': dst[o++] = '\\'; dst[o++] = '\\'; break;
        case '\n': dst[o++] = '\\'; dst[o++] = 'n';  break;
        case '\r': dst[o++] = '\\'; dst[o++] = 'r';  break;
        case '\t': dst[o++] = '\\'; dst[o++] = 't';  break;
        default:
            if (c < 0x20) break;              /* 其它控制字符直接丢掉 */
            dst[o++] = (char)c;               /* UTF-8 字节原样透传 */
            break;
        }
    }
    dst[o] = '\0';
}

void app_pct_encode(const char *src, char *dst, size_t cap)
{
    static const char HEX[] = "0123456789ABCDEF";
    size_t o = 0;

    if (cap == 0) return;

    for (const unsigned char *p = (const unsigned char *)src; *p && o + 4 < cap; p++) {
        const unsigned char c = *p;
        const bool plain = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
                           (c >= '0' && c <= '9') || c == '-' || c == '_' ||
                           c == '.' || c == '~';
        if (plain) {
            dst[o++] = (char)c;
        } else {
            dst[o++] = '%';
            dst[o++] = HEX[c >> 4];
            dst[o++] = HEX[c & 0x0F];
        }
    }

    dst[o] = '\0';
}
