#include <math.h>
#include <stdlib.h>
#include <stdbool.h>
#include "esp_log.h"
#include <stdio.h>
#include <string.h>

#include "esp_random.h"
#include "st7789.h"
#include "gfx.h"
#include "face.h"
#include "anim_store.h"    /* 各表情的帧动画：存在独立的 anim 分区里，mmap 读，不占 app */

/* 对话触发词表（同样是 expression_studio.py 生成）。
 * ★用 __has_include 兜住"文件还没生成"的情况：第一次 clone 下来没跑过
 *   测试台时也能编过，只是没有中文触发词可用。 */
#if __has_include("expr_keywords.h")
#include "expr_keywords.h"
#else
typedef struct { face_expr_t expr; const char *const *words; int n; } expr_kw_t;
static const expr_kw_t EXPR_KWS[1] = { { FACE_NEUTRAL, NULL, 0 } };
#define EXPR_KW_COUNT 0
#endif

static const char *TAG = "face";

/* 单色霓虹白主题
 *
 * ★从"亮青"换成"白"时只动这两行：所有几何表情（19 个里的 13 个）都用
 *   COL_MAIN 画主体、COL_GLOW 画外扩的光晕，改这里就整机统一。
 *   帧动画那 6 个表情的颜色在 main/anim/<表情>.h 的 xxx_pal[] 里，是另一处，
 *   已经同步改成同一组值 —— 漏改会看到"动画表情还是青的"。
 *
 * ★GLOW 必须留暗：它给每条线外扩 3~4px 打底。要是也调成白色，
 *   眼睛和嘴会糊成一团（对比度没了），这也是当初不直接用纯白的原因。 */
#define COL_BG    st7789_rgb565(4, 8, 12)
#define COL_MAIN  st7789_rgb565(235, 250, 250) /* 主体亮白 */
#define COL_GLOW  st7789_rgb565(38, 42, 46)    /* 光晕暗灰（中性，不再带青） */
#define COL_WHITE st7789_rgb565(235, 250, 250)

/* ---------------- 基础图形（无 glow 版） ---------------- */

static uint16_t isqrt_u32(uint32_t n)
{
    uint32_t res = 0, bit = 1UL << 30;
    while (bit > n) bit >>= 2;
    while (bit) {
        if (n >= res + bit) { n -= res + bit; res = (res >> 1) + bit; }
        else res >>= 1;
        bit >>= 2;
    }
    return (uint16_t)res;
}

static void fill_circle_raw(int16_t cx, int16_t cy, int16_t r, uint16_t c)
{
    if (r <= 0) return;
    for (int16_t dy = -r; dy <= r; dy++) {
        int16_t dx = (int16_t)isqrt_u32((uint32_t)(r * r - dy * dy));
        gfx_fill_rect(cx - dx, cy + dy, (uint16_t)(dx * 2 + 1), 1, c);
    }
}

static void fill_round_rect_raw(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r, uint16_t c)
{
    if (w <= 0 || h <= 0) return;
    if (r > w / 2) r = w / 2;
    if (r > h / 2) r = h / 2;
    if (r <= 0) { gfx_fill_rect(x, y, (uint16_t)w, (uint16_t)h, c); return; }

    gfx_fill_rect(x, y + r, (uint16_t)w, (uint16_t)(h - 2 * r), c);
    for (int16_t i = 0; i < r; i++) {
        int16_t dy = r - i;
        int16_t dx = r - (int16_t)isqrt_u32((uint32_t)(r * r - dy * dy));
        gfx_fill_rect(x + dx, y + i, (uint16_t)(w - 2 * dx), 1, c);
        gfx_fill_rect(x + dx, y + h - 1 - i, (uint16_t)(w - 2 * dx), 1, c);
    }
}

/* smile=true 画 ∪（笑），false 画 ∩（撇嘴/弯月眼） */
static void stroke_arc_raw(int16_t cx, int16_t cy, int16_t w, int16_t depth,
                           int16_t t, uint16_t c, bool smile)
{
    int16_t half = w / 2;
    for (int16_t x = -half; x <= half; x += 2) {
        float nx = (float)x / (float)half;
        int16_t off = (int16_t)((1.0f - nx * nx) * depth);
        int16_t yy = smile ? (cy + off) : (cy - off);
        gfx_fill_rect(cx + x, yy, 2, (uint16_t)t, c);
    }
}

static void slant_line_raw(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                           int16_t t, uint16_t c)
{
    int16_t dx = x1 - x0, dy = y1 - y0;
    int16_t steps = (abs(dx) > abs(dy)) ? abs(dx) : abs(dy);
    if (steps == 0) return;
    for (int16_t i = 0; i <= steps; i += 2) {
        int16_t x = x0 + dx * i / steps;
        int16_t y = y0 + dy * i / steps;
        gfx_fill_rect(x, y, 3, (uint16_t)t, c);
    }
}

static void draw_arc_pts(int16_t cx, int16_t cy, int16_t r,
                         float a0, float a1, int16_t t, uint16_t c)
{
    for (float a = a0; a <= a1; a += 0.07f) {
        int16_t x = cx + (int16_t)(r * cosf(a));
        int16_t y = cy + (int16_t)(r * sinf(a));
        gfx_fill_rect(x - t / 2, y - t / 2, (uint16_t)t, (uint16_t)t, c);
    }
}

/* ---------------- 带光晕版（先画暗青放大层，再画亮青主体） ---------------- */

static void glow_round_rect(int16_t x, int16_t y, int16_t w, int16_t h, int16_t r, uint16_t c)
{
    fill_round_rect_raw(x - 4, y - 4, w + 8, h + 8, r + 4, COL_GLOW);
    fill_round_rect_raw(x, y, w, h, r, c);
}

static void glow_circle(int16_t cx, int16_t cy, int16_t r, uint16_t c)
{
    fill_circle_raw(cx, cy, r + 3, COL_GLOW);
    fill_circle_raw(cx, cy, r, c);
}

static void glow_arc(int16_t cx, int16_t cy, int16_t w, int16_t depth,
                     int16_t t, uint16_t c, bool smile)
{
    stroke_arc_raw(cx, cy, w, depth, t + 4, COL_GLOW, smile);
    stroke_arc_raw(cx, cy, w, depth, t, c, smile);
}

static void glow_slant(int16_t x0, int16_t y0, int16_t x1, int16_t y1,
                       int16_t t, uint16_t c)
{
    slant_line_raw(x0, y0, x1, y1, t + 4, COL_GLOW);
    slant_line_raw(x0, y0, x1, y1, t, c);
}

static void fill_heart(int16_t cx, int16_t cy, int16_t s, uint16_t c)
{
    int16_t r = s / 2;
    fill_circle_raw(cx - r / 2 - 1, cy - r / 2, r / 2 + 2, COL_GLOW);
    fill_circle_raw(cx + r / 2 + 1, cy - r / 2, r / 2 + 2, COL_GLOW);
    fill_circle_raw(cx - r / 2 - 1, cy - r / 2, r / 2, c);
    fill_circle_raw(cx + r / 2 + 1, cy - r / 2, r / 2, c);
    int16_t tri_h = s - r / 2;
    for (int16_t i = 0; i < tri_h; i++) {
        int16_t ww = (int16_t)((float)(tri_h - i) / tri_h * s);
        gfx_fill_rect(cx - ww / 2, cy - r / 2 + i, (uint16_t)ww, 1, c);
    }
}

static uint32_t s_time;        /* 动画时钟（ms）：呼吸浮动、眨眼共用同一个时基 */
static uint32_t s_anim_t0;     /* 帧动画本轮起点（切入/重播时重置） */

/* 这个表情有没有自己的帧动画。
 * ★数据来源从"编进固件的 static const 数组"换成了 anim 分区（anim_store）。
 *   分区没烧 / 素材损坏时返回 NULL，这里会自然退回下面的几何绘制 —— 表情照常能看，
 *   只是没有位图动画，不会因为素材问题黑屏或开不了机。 */
static const anim_slot_t *anim_for(face_expr_t e)
{
    return anim_store_find(e);
}

/* 该表情是否由帧数据整段绘制（不画眼睛/嘴，也不插入眨眼） */
bool face_expression_is_animated(face_expr_t e)
{
    return anim_for(e) != NULL;
}

/* ---------------- 对话触发词 ---------------- */
face_expr_t face_expr_from_word(const char *word, size_t n)
{
    if (word == NULL || n == 0) return FACE_COUNT;

    /* 拷成 C 字符串再比：调用方给的是"标记里的那一段"，不一定以 '\0' 结尾 */
    char tmp[32];
    if (n >= sizeof(tmp)) n = sizeof(tmp) - 1;
    memcpy(tmp, word, n);
    tmp[n] = '\0';

    /* ① 精确匹配：最可靠，优先（"哇" 只匹配 "哇"） */
    for (int i = 0; i < EXPR_KW_COUNT; i++) {
        for (int k = 0; k < EXPR_KWS[i].n; k++) {
            if (strcmp(tmp, EXPR_KWS[i].words[k]) == 0) return EXPR_KWS[i].expr;
        }
    }

    /* ② 包含匹配：模型偶尔会写成"哇！""好喜欢""有点生气吧"，
       这些都应该算数 —— 反正标记里的内容本来就不该进正文。 */
    for (int i = 0; i < EXPR_KW_COUNT; i++) {
        for (int k = 0; k < EXPR_KWS[i].n; k++) {
            const char *w = EXPR_KWS[i].words[k];
            if (w[0] != '\0' && strstr(tmp, w) != NULL) return EXPR_KWS[i].expr;
        }
    }

    return FACE_COUNT;
}

int face_keyword_list(char *buf, size_t cap)
{
    if (buf == NULL || cap == 0) return 0;
    buf[0] = '\0';

    size_t o = 0;
    for (int i = 0; i < EXPR_KW_COUNT; i++) {
        for (int k = 0; k < EXPR_KWS[i].n; k++) {
            const char *w = EXPR_KWS[i].words[k];
            const int need = snprintf(buf + o, cap - o, "%s%s",
                                      (o > 0) ? "、" : "", w);
            if (need < 0 || (size_t)need >= cap - o) {   /* 放不下就截断，别溢出 */
                buf[o] = '\0';
                return (int)o;
            }
            o += (size_t)need;
        }
    }
    return (int)o;
}

/* ---------------- 眼睛绘制 ---------------- */

/* 椭圆眼：open 连续开合度 0..1，带光晕 */
static void eye_oval(int16_t cx, int16_t cy, int16_t w, int16_t h, float open)
{
    if (open < 0.12f) {
        /* 闭上：中间一条线 */
        gfx_fill_rect(cx - w / 2 - 3, cy - 5, (uint16_t)(w + 6), 10, COL_GLOW);
        gfx_fill_rect(cx - w / 2, cy - 2, (uint16_t)w, 5, COL_MAIN);
        return;
    }
    int16_t ey = cy - h / 2 + (int16_t)(h * (1.0f - open));
    int16_t eh = (int16_t)(h * open);
    int16_t r = w / 2;
    if (r > eh / 2) r = eh / 2;
    glow_round_rect(cx - w / 2, ey, w, eh, r, COL_MAIN);
}

/* 弯月眼（开心 ∩） */
static void eye_arc(int16_t cx, int16_t cy, int16_t w, int16_t depth, int16_t t)
{
    glow_arc(cx, cy, w, depth, t, COL_MAIN, false);
}

/* 挤眼：左眼 ">"、右眼 "<" */
static void eye_chevron(int16_t cx, int16_t cy, int16_t w, int16_t h, bool tip_left)
{
    int16_t outx = tip_left ? (cx + w / 2) : (cx - w / 2);
    int16_t tipx = tip_left ? (cx - w / 2) : (cx + w / 2);
    glow_slant(outx, cy - h / 2, tipx, cy, 6, COL_MAIN);
    glow_slant(outx, cy + h / 2, tipx, cy, 6, COL_MAIN);
}

/* 螺旋眼（头晕） */
static void eye_spiral(int16_t cx, int16_t cy, int16_t max_r)
{
    float steps = 6.0f * 3.14159f;
    for (float a = 0; a < steps; a += 0.10f) {
        int16_t r = (int16_t)(a / steps * max_r);
        int16_t x = cx + (int16_t)(r * cosf(a));
        int16_t y = cy + (int16_t)(r * sinf(a));
        gfx_fill_rect(x - 2, y - 2, 5, 5, COL_MAIN);
    }
}

/* ---------------- 嘴巴绘制 ---------------- */

static void mouth_flat(int16_t cx, int16_t cy, int16_t w)
{
    gfx_fill_rect(cx - w / 2 - 3, cy - 4, (uint16_t)(w + 6), 10, COL_GLOW);
    gfx_fill_rect(cx - w / 2, cy - 2, (uint16_t)w, 5, COL_MAIN);
}

static void mouth_smile(int16_t cx, int16_t cy, int16_t w, int16_t depth)
{
    glow_arc(cx, cy, w, depth, 7, COL_MAIN, true);
}

static void mouth_frown(int16_t cx, int16_t cy, int16_t w, int16_t depth)
{
    glow_arc(cx, cy, w, depth, 7, COL_MAIN, false);
}

static void mouth_open(int16_t cx, int16_t cy, int16_t w, int16_t h)
{
    int16_t r = h / 2 - 2;
    if (r > w / 2) r = w / 2;
    if (r < 4) r = 4;
    glow_round_rect(cx - w / 2, cy - h / 2, w, h, r, COL_MAIN);
}

/* “3”字噘嘴 */
static void mouth_3(int16_t cx, int16_t cy)
{
    draw_arc_pts(cx - 5, cy - 6, 7, -1.5f, 1.5f, 5, COL_MAIN);
    draw_arc_pts(cx - 5, cy + 7, 9, -1.5f, 1.5f, 5, COL_MAIN);
}

/* 咬牙：一排竖条 */
static void mouth_grit(int16_t cx, int16_t cy)
{
    int16_t n = 7, bw = 4, gap = 3;
    int16_t total = n * bw + (n - 1) * gap;
    for (int16_t i = 0; i < n; i++) {
        int16_t x = cx - total / 2 + i * (bw + gap);
        gfx_fill_rect(x, cy - 7, (uint16_t)bw, 14, COL_MAIN);
    }
}

/* 波浪嘴 */
static void mouth_squiggle(int16_t cx, int16_t cy, int16_t w)
{
    int16_t half = w / 2;
    for (int16_t x = -half; x <= half; x += 2) {
        int16_t yy = cy + (int16_t)(sinf((float)x / half * 6.2832f) * 4.0f);
        gfx_fill_rect(cx + x, yy, 2, 6, COL_MAIN);
    }
}

/* 灯泡（有主意） */
static void icon_bulb(int16_t cx, int16_t cy)
{
    glow_circle(cx, cy - 4, 12, COL_MAIN);
    gfx_fill_rect(cx - 5, cy + 8, 10, 4, COL_MAIN);
    gfx_fill_rect(cx - 4, cy + 13, 8, 3, COL_MAIN);
    glow_slant(cx - 18, cy - 12, cx - 13, cy - 9, 3, COL_MAIN);
    glow_slant(cx + 13, cy - 9,  cx + 18, cy - 12, 3, COL_MAIN);
    glow_slant(cx, cy - 20, cx, cy - 15, 3, COL_MAIN);
    glow_slant(cx - 22, cy, cx - 16, cy, 3, COL_MAIN);
    glow_slant(cx + 16, cy, cx + 22, cy, 3, COL_MAIN);
}

/* ---------------- 表情参数表 ---------------- */

/* 各表情的“静息开合度”（椭圆眼类才有意义；弧线/挤眼类返回 0） */
static float expr_base_open(face_expr_t e)
{
    if (face_expression_is_animated(e)) return 1.00f;  /* 帧动画自带表情，不需要开合 */
    switch (e) {
    case FACE_SUSPICIOUS: return 0.35f;
    case FACE_SLEEPY:     return 0.45f;
    case FACE_SLEEP:      return 0.03f;
    case FACE_ANGRY:      return 0.50f;
    case FACE_SAD:        return 0.60f;
    case FACE_POUT:       return 0.60f;
    case FACE_SMUG:       return 0.50f;
    case FACE_SPARKLE:    return 1.00f;
    case FACE_NEUTRAL:
    case FACE_CONFUSED:
    case FACE_SURPRISED:
    case FACE_SHOCKED:
    default:              return 1.00f;
    }
}

static bool expr_blinkable(face_expr_t e)
{
    if (face_expression_is_animated(e)) return false;  /* 帧动画自带眨眼，再插一次会打架 */
    return expr_base_open(e) > 0.20f;
}

/* ---------------- 表情绘制分派 ---------------- */

static void draw_eyes(face_expr_t e, int16_t lx, int16_t rx, int16_t ey,
                      int16_t lookX, int16_t lookY, float open)
{
    const anim_slot_t *a = anim_for(e);
    if (a) {
        /* 整段表情（眼睛 + 嘴）都在位图帧里，这里只按时间贴一张，
         * 不再画任何几何图形。 */
        if (a->bpp == 2 && a->frame_count && a->frame_ms && a->frames && a->pal) {
            const uint32_t t = s_time - s_anim_t0;
            const uint32_t f = (t / a->frame_ms) % a->frame_count;
            gfx_blit_2bpp(a->x, a->y, a->w, a->h,
                          a->frames + f * a->frame_bytes, a->pal);
        }
        return;
    }

    switch (e) {
    case FACE_HAPPY:
    case FACE_ENJOY:
        eye_arc(lx, ey, 52, 15, 8);
        eye_arc(rx, ey, 52, 15, 8);
        break;
    case FACE_BLISS:
        eye_arc(lx, ey, 54, 16, 9);
        eye_arc(rx, ey, 54, 16, 9);
        break;
    case FACE_SMUG:
        eye_arc(lx, ey, 40, 12, 7);
        eye_oval(rx, ey + lookY, 44, 50, open);
        break;
    case FACE_CONFUSED:
        eye_oval(lx + lookX, ey + lookY, 46, 50, open);
        eye_oval(rx + lookX, ey + lookY, 46, 50, open);
        break;
    case FACE_SUSPICIOUS:
        eye_oval(lx + lookX + 6, ey, 50, 56, open);
        eye_oval(rx + lookX + 6, ey, 50, 56, open);
        break;
    case FACE_SURPRISED:
        eye_oval(lx + lookX, ey + lookY, 54, 60, open);
        eye_oval(rx + lookX, ey + lookY, 54, 60, open);
        break;
    case FACE_SHOCKED:
        eye_oval(lx + lookX, ey + lookY, 30, 34, open);
        eye_oval(rx + lookX, ey + lookY, 30, 34, open);
        break;
    case FACE_SLEEPY:
        eye_oval(lx + lookX, ey, 52, 58, open);
        eye_oval(rx + lookX, ey, 52, 58, open);
        break;
    case FACE_SLEEP:
        /* 一条横线横贯双眼 */
        gfx_fill_rect(lx - 30, ey - 4, (uint16_t)(rx - lx + 60), 10, COL_GLOW);
        gfx_fill_rect(lx - 28, ey - 2, (uint16_t)(rx - lx + 56), 5, COL_MAIN);
        break;
    case FACE_ANGRY:
        glow_slant(lx - 32, ey - 48, lx + 24, ey - 30, 8, COL_MAIN);  /* 左眉 */
        glow_slant(rx - 24, ey - 30, rx + 32, ey - 48, 8, COL_MAIN);  /* 右眉 */
        eye_oval(lx + lookX, ey + 4, 46, 50, open);
        eye_oval(rx + lookX, ey + 4, 46, 50, open);
        break;
    case FACE_SAD:
        eye_oval(lx + lookX, ey + 6, 50, 56, open);
        eye_oval(rx + lookX, ey + 6, 50, 56, open);
        break;
    case FACE_POUT:
        eye_oval(lx + lookX, ey, 50, 56, open);
        eye_oval(rx + lookX, ey, 50, 56, open);
        break;
    case FACE_GRIT:
        eye_chevron(lx, ey, 44, 42, false);   /* 左眼 ">" */
        eye_chevron(rx, ey, 44, 42, true);    /* 右眼 "<" */
        break;
    case FACE_IDEA:
        eye_arc(lx, ey, 44, 12, 7);
        eye_arc(rx, ey, 44, 12, 7);
        break;
    case FACE_DIZZY:
        eye_spiral(lx, ey, 18);
        eye_spiral(rx, ey, 18);
        break;
    case FACE_LOVE:
        fill_heart(lx, ey, 46, COL_MAIN);
        fill_heart(rx, ey, 46, COL_MAIN);
        break;
    case FACE_SPARKLE:
        /* 帧动画槽被别的表情占走时的兜底：至少还是一对"闪"的弯眼 */
        eye_arc(lx, ey, 46, 12, 7);
        eye_arc(rx, ey, 46, 12, 7);
        break;
    case FACE_NEUTRAL:
    default:
        eye_oval(lx + lookX, ey + lookY, 52, 58, open);
        eye_oval(rx + lookX, ey + lookY, 52, 58, open);
        break;
    }
}

static void draw_mouth(face_expr_t e, int16_t cx, int16_t mY)
{
    if (face_expression_is_animated(e)) return;   /* 嘴已经画在帧动画里，这里不能再画一遍 */

    switch (e) {
    case FACE_SPARKLE:    mouth_smile(cx, mY, 60, 14); break;  /* 帧动画槽被占走时的兜底 */
    case FACE_NEUTRAL:    mouth_flat(cx, mY, 40); break;
    case FACE_HAPPY:      mouth_open(cx, mY, 52, 24); break;
    case FACE_BLISS:      mouth_open(cx, mY, 68, 32); break;
    case FACE_SMUG:       mouth_squiggle(cx, mY, 44); break;
    case FACE_CONFUSED:   mouth_squiggle(cx, mY, 48); break;
    case FACE_SUSPICIOUS: mouth_flat(cx, mY, 36); break;
    case FACE_SURPRISED:  glow_circle(cx, mY, 10, COL_MAIN); break;
    case FACE_SHOCKED:    glow_round_rect(cx - 20, mY - 17, 40, 34, 6, COL_MAIN); break;
    case FACE_SLEEPY:     mouth_smile(cx, mY, 32, 8); break;
    case FACE_SLEEP:      glow_arc(cx, mY, 20, 6, 5, COL_MAIN, false); break;
    case FACE_ANGRY:      mouth_frown(cx, mY, 46, 10); break;
    case FACE_SAD:        mouth_frown(cx, mY, 58, 13); break;
    case FACE_POUT:       mouth_3(cx, mY); break;
    case FACE_GRIT:       mouth_grit(cx, mY); break;
    case FACE_IDEA:       icon_bulb(cx, mY - 4); break;
    case FACE_DIZZY:      mouth_squiggle(cx, mY, 46); break;
    case FACE_LOVE:       mouth_smile(cx, mY, 66, 15); break;
    case FACE_ENJOY:      mouth_smile(cx, mY, 66, 15); break;
    default:              mouth_flat(cx, mY, 40); break;
    }
}

/* ---------------- 状态 ---------------- */

static uint16_t  s_w = 320, s_h = 170;
static face_expr_t s_expr = FACE_NEUTRAL;
static bool    s_autocycle = true;

static float   s_open = 1.0f;                  /* 当前眼睛开合度（连续） */
static bool    s_blinking = false;
static int32_t s_blinkT = 0;
static int32_t s_nextBlink = 2500;

static float   s_lookX = 0.0f, s_lookY = 0.0f;
static float   s_lookTX = 0.0f, s_lookTY = 0.0f;
static int32_t s_nextLook = 1200;

static bool    s_transition = false;           /* 眨眼换形过渡 */
static face_expr_t s_trans_target = FACE_NEUTRAL;
static uint8_t s_tr_phase = 0;                 /* 0 空闲, 1 合眼, 2 睁眼 */
static int32_t s_tr_t = 0;
static float   s_tr_open_from = 1.0f;          /* 合眼前的开合度 */
#define TRANS_CLOSE 90
#define TRANS_OPEN  140

static int32_t s_nextExpr = 5000;
/* s_time 定义在文件前部（draw_eyes 的星星动画要用） */

static int rnd(int min, int max)
{
    return min + (int)(esp_random() % (uint32_t)(max - min + 1));
}

/* ---------------- 对外接口 ---------------- */

void face_init(uint16_t w, uint16_t h)
{
    s_w = w; s_h = h;
    s_expr = FACE_NEUTRAL;
    s_open = 1.0f;
    s_blinking = false; s_blinkT = 0;
    s_lookX = s_lookY = s_lookTX = s_lookTY = 0.0f;
    s_nextBlink = 2500;
    s_nextLook = 1200;
    s_nextExpr = 5000;
    s_transition = false;
    s_tr_phase = 0;
    s_tr_t = 0;
    s_tr_open_from = 1.0f;
    s_time = 0;
    s_anim_t0 = 0;

    /* 打开帧动画分区（幂等）。放在这里而不是 main：face 是唯一使用帧数据的人，
     * 失败也只是没有位图动画，几何绘制照旧，不会影响开机。 */
    (void)anim_store_init();
}

void face_set_expression(face_expr_t e)
{
    if (e >= FACE_COUNT) return;

    if (e == s_expr && !s_transition) return;

    if (s_transition) {          /* 过渡中：更新目标（会在下一次闭眼时生效） */
        s_trans_target = e;
        return;
    }
    s_trans_target = e;
    s_transition = true;
    s_tr_phase = 1;              /* 合眼阶段 */
    s_tr_t = 0;
    s_tr_open_from = s_open;
}

face_expr_t face_get_expression(void)
{
    return s_expr;
}

void face_replay_anim(void)
{
    /* 只有帧动画槽里的那个表情才有时间轴；同表情再次触发时从头播一遍。
       ★必须由外部情绪输入（mood_feel）调用，不能挂在每帧的 face_set_expression 上。 */
    if (face_expression_is_animated(s_expr)) s_anim_t0 = s_time;
}

void face_look_at(int16_t sx, int16_t sy)
{
    int16_t cx = s_w / 2;
    int16_t cy = (int16_t)(s_h * 0.42f);
    float scale = 12.0f / (float)(s_w / 2);

    float tx = (sx - cx) * scale;
    float ty = (sy - cy) * scale * 1.6f;
    if (tx >  12.0f) tx =  12.0f;
    if (tx < -12.0f) tx = -12.0f;
    if (ty >   7.0f) ty =   7.0f;
    if (ty <  -7.0f) ty =  -7.0f;

    s_lookTX = tx;
    s_lookTY = ty;
    s_nextLook = 1500;
}

void face_trigger_blink(void)
{
    if (!s_blinking && expr_blinkable(s_expr)) {
        s_blinking = true;
        s_blinkT = 0;
    }
}

void face_set_autocycle(bool en)
{
    s_autocycle = en;
}

/* ---------------- 动画推进 ---------------- */

void face_update(uint32_t dt_ms)
{
    s_time += dt_ms;

    /* ---------- 表情过渡（眨眼换形，显式状态机，任何 dt 都能完成换形） ---------- */
    if (s_transition) {
        s_tr_t += (int32_t)dt_ms;

        /* 睁眼阶段若目标又变了（快速连按），回到合眼重新过渡 */
        if (s_tr_phase == 2 && s_trans_target != s_expr) {
            s_tr_phase = 1;
            s_tr_t = 0;
            s_tr_open_from = s_open;
        }

        float to = expr_base_open(s_trans_target);

        if (s_tr_phase == 1) {                         /* 合眼 */
            if (s_tr_t >= TRANS_CLOSE) {
                s_open = 0.0f;
                s_expr = s_trans_target;               /* 最闭瞬间换形 */
                /* 帧动画：从"睁开眼"这一刻开始播，合眼阶段不抢跑 */
                if (face_expression_is_animated(s_expr)) s_anim_t0 = s_time;
                s_tr_phase = 2;
                s_tr_t = 0;
            } else {
                s_open = s_tr_open_from * (1.0f - (float)s_tr_t / TRANS_CLOSE);
            }
        } else if (s_tr_phase == 2) {                  /* 睁眼 */
            if (s_tr_t >= TRANS_OPEN) {
                s_open = to;
                s_transition = false;
                s_tr_phase = 0;
            } else {
                s_open = to * ((float)s_tr_t / TRANS_OPEN);
            }
        }
    }
    /* ---------- 普通眨眼 ---------- */
    else if (s_blinking) {
        s_blinkT += (int32_t)dt_ms;
        float base = expr_base_open(s_expr);
        if (s_blinkT < 70) {
            s_open = base * (1.0f - s_blinkT / 70.0f);
        } else if (s_blinkT < 160) {
            s_open = base * ((s_blinkT - 70) / 90.0f);
        } else {
            s_blinking = false;
            s_blinkT = 0;
            s_open = base;
            s_nextBlink = rnd(1800, 5500);
        }
    }
    /* ---------- 静息：向基础开合度平滑逼近 ---------- */
    else {
        float target = expr_base_open(s_expr);
        float k = dt_ms * 0.02f;
        if (k > 1.0f) k = 1.0f;
        s_open += (target - s_open) * k;
    }

    /* ---------- 眨眼调度 ---------- */
    if (!s_blinking && !s_transition && expr_blinkable(s_expr)) {
        s_nextBlink -= (int32_t)dt_ms;
        if (s_nextBlink <= 0) { s_blinking = true; s_blinkT = 0; }
    }

    /* ---------- 视线随机游移 ---------- */
    s_nextLook -= (int32_t)dt_ms;
    if (s_nextLook <= 0) {
        s_lookTX = (float)rnd(-11, 11);
        s_lookTY = (float)rnd(-6, 6);
        s_nextLook = rnd(900, 2600);
    }
    s_lookX += (s_lookTX - s_lookX) * 0.2f;
    s_lookY += (s_lookTY - s_lookY) * 0.2f;

    /* ---------- 待机自动切换表情 ---------- */
    if (s_autocycle) {
        s_nextExpr -= (int32_t)dt_ms;
        if (s_nextExpr <= 0) {
            face_expr_t e = (face_expr_t)rnd(0, FACE_COUNT - 1);
            if (e == s_expr) e = FACE_NEUTRAL;
            face_set_expression(e);
            s_nextExpr = rnd(4500, 9000);
            ESP_LOGD(TAG, "expr -> %d", (int)s_expr);
        }
    }
}

/* ---------------- 绘制 ---------------- */

void face_draw(void)
{
    gfx_clear(COL_BG);

    int16_t cx  = s_w / 2;
    int16_t gap = (int16_t)(s_w * 0.215f);
    int16_t ey  = (int16_t)(s_h * 0.40f);
    int16_t mY  = (int16_t)(s_h * 0.74f);

    /* 轻微呼吸浮动 */
    int16_t dy = (int16_t)(sinf((float)s_time * 0.0015f) * 2.0f);
    ey += dy;
    mY += dy;

    int16_t lx = cx - gap, rx = cx + gap;
    int16_t lookX = (int16_t)s_lookX, lookY = (int16_t)s_lookY;

    draw_eyes(s_expr, lx, rx, ey, lookX, lookY, s_open);
    draw_mouth(s_expr, cx, mY);
}
