#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "st7789.h"
#include "gfx.h"

static const char *TAG = "gfx";

static uint16_t *s_fb = NULL;     /* 显存：w*h*2 字节 */
static uint16_t  s_w = 0, s_h = 0;
static uint16_t  s_rr = 0;        /* 圆角半径 */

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

/* 第 y 行在圆角矩形内的可见范围 [xa, xb] */
static void rr_span(int16_t y, int16_t *xa, int16_t *xb)
{
    int16_t w = (int16_t)s_w, h = (int16_t)s_h;
    int16_t r = (int16_t)s_rr;

    if (r <= 0) { *xa = 0; *xb = w - 1; return; }
    if (y < 0 || y >= h) { *xa = 1; *xb = 0; return; }
    if (r > w / 2) r = w / 2;
    if (r > h / 2) r = h / 2;

    int16_t dy = 0;
    if (y < r)           dy = r - y;
    else if (y >= h - r) dy = y - (h - 1 - r);

    int16_t dx = 0;
    if (dy > 0) {
        uint32_t v = (uint32_t)r * r - (uint32_t)dy * dy;
        dx = r - (int16_t)isqrt_u32(v);
    }
    *xa = dx;
    *xb = w - 1 - dx;
}

/* ---------------- 圆角几何（对外，见 gfx.h） ---------------- */

void gfx_visible_span(int16_t y, int16_t *xa, int16_t *xb)
{
    if (!xa || !xb) return;
    rr_span(y, xa, xb);
}

bool gfx_point_visible(int16_t x, int16_t y)
{
    int16_t xa, xb;
    rr_span(y, &xa, &xb);
    return (x >= xa) && (x <= xb);
}

int16_t gfx_safe_margin(int16_t y0, int16_t y1)
{
    int16_t xa0, xb0, xa1, xb1;

    if (y0 > y1) { int16_t t = y0; y0 = y1; y1 = t; }

    rr_span(y0, &xa0, &xb0);
    rr_span(y1, &xa1, &xb1);
    (void)xb0; (void)xb1;          /* 只需左右内缩量，右边界由对称性得到 */

    /* xa(y) 是"中间为 0、越靠上下两端越大"的谷形，
       所以区间内的最大值一定落在两端之一 —— 取一次即可，不必逐行扫。 */
    return (xa1 > xa0) ? xa1 : xa0;
}

esp_err_t gfx_init(uint16_t w, uint16_t h, uint16_t corner_r)
{
    s_w = w; s_h = h; s_rr = corner_r;

    size_t bytes = (size_t)w * h * 2;
    /* ★★ 显存必须放 PSRAM，不要放内部 RAM（踩过的坑）★★
     *   320×170×2 = 108800 字节，占可用内部堆将近一半。放内部 RAM 的后果实测：
     *     · 语音前端的采集缓冲（12KB）分配失败 → 整个语音前端被销毁 → 唤不醒
     *     · 语音 4 个任务的栈（14KB）分配失败
     *     · WiFi 的 rx 缓冲拿不满 → esp_wifi_init 失败
     *     · REPL 任务 8KB 栈拿不到 → UART 驱动被删 → 日志递归爆栈重启
     *   症状看起来五花八门，根因都是这一块显存把内部 RAM 吃干了。
     *
     * ★为什么放 PSRAM 安全：真正喂 SPI 的不是这块内存 ——
     *   st7789 的 write_pixels_raw() 会把它【逐块拷进内部的 s_buf】再 DMA 出去，
     *   所以 framebuffer 只被 CPU 读，不参与 DMA，不要求 DMA 能力。 */
    s_fb = (uint16_t *)heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM);
    if (!s_fb) {
        s_fb = (uint16_t *)heap_caps_malloc(bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        if (s_fb) {
            ESP_LOGW(TAG, "PSRAM 不够 → 显存退回内部 RAM（会挤占语音/WiFi 的堆，"
                          "大概率唤醒会挂）");
        }
    }
    if (!s_fb) {
        ESP_LOGE(TAG, "显存分配失败，需要 %u 字节", (unsigned)bytes);
        return ESP_ERR_NO_MEM;
    }

    memset(s_fb, 0, bytes);   /* 全黑：圆角外区域保持黑 */
    ESP_LOGI(TAG, "framebuffer %ux%u = %u bytes, corner r=%u（内存余量：内部 %u / PSRAM %u）",
             w, h, (unsigned)bytes, corner_r,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    return ESP_OK;
}

void gfx_clear(uint16_t color)
{
    if (!s_fb) return;
    for (uint16_t y = 0; y < s_h; y++) {
        int16_t xa, xb;
        rr_span((int16_t)y, &xa, &xb);
        if (xa > xb) continue;
        uint16_t *row = s_fb + (uint32_t)y * s_w;
        for (int16_t x = xa; x <= xb; x++) row[x] = color;
    }
}

void gfx_fill_rect(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    if (!s_fb || w == 0 || h == 0) return;

    int16_t y0 = y, y1 = y + (int16_t)h - 1;
    if (y0 < 0) y0 = 0;
    if (y1 >= (int16_t)s_h) y1 = (int16_t)s_h - 1;

    for (int16_t yy = y0; yy <= y1; yy++) {
        int16_t xa, xb;
        rr_span(yy, &xa, &xb);
        int16_t x0 = x, x1 = x + (int16_t)w - 1;
        if (x0 < xa) x0 = xa;
        if (x1 > xb) x1 = xb;
        if (x0 > x1) continue;
        uint16_t *row = s_fb + (uint32_t)yy * s_w;
        for (int16_t xx = x0; xx <= x1; xx++) row[xx] = color;
    }
}

void gfx_flush(void)
{
    if (!s_fb) return;
    st7789_blit_rect(0, 0, s_w, s_h, (const uint16_t *)s_fb);
}

void gfx_blit_2bpp(int16_t dx, int16_t dy, uint16_t w, uint16_t h,
                   const uint8_t *src, const uint16_t pal[4])
{
    if (!s_fb || !src || !pal || w == 0 || h == 0) return;
    if (w > GFX_BLIT_MAX_W) return;               /* 行缓冲只有这么宽 */

    static uint16_t row[GFX_BLIT_MAX_W];
    const uint16_t stride = (uint16_t)((w + 3) >> 2);   /* 每行字节数 */

    for (uint16_t y = 0; y < h; y++) {
        const int16_t yy = (int16_t)(dy + y);
        if (yy < 0 || yy >= (int16_t)s_h) continue;

        int16_t xa, xb;
        rr_span(yy, &xa, &xb);                    /* 圆角可见范围 */
        int16_t x0 = dx, x1 = (int16_t)(dx + w - 1);
        if (x0 < xa) x0 = xa;
        if (x1 > xb) x1 = xb;
        if (x0 > x1) continue;

        const uint8_t *s = src + (size_t)y * stride;
        for (int16_t x = x0; x <= x1; x++) {
            const int16_t sx = (int16_t)(x - dx);
            const uint8_t byte = s[sx >> 2];
            row[x - x0] = pal[(byte >> ((3 - (sx & 3)) * 2)) & 0x03];
        }

        /* 整行顺序写：PSRAM 上比逐像素写快一个数量级 */
        memcpy(&s_fb[(size_t)yy * s_w + x0], row, (size_t)(x1 - x0 + 1) * 2);
    }
}

void gfx_blit_image(int16_t dx, int16_t dy, uint16_t dw, uint16_t dh,
                    const uint8_t *src, uint16_t stride, uint16_t sw, uint16_t sh,
                    bool src_be)
{
    if (!s_fb || !src || dw == 0 || dh == 0 || sw == 0 || sh == 0) return;
    if (stride < sw) stride = sw;

    int16_t y0 = dy, y1 = dy + (int16_t)dh - 1;
    if (y0 < 0) y0 = 0;
    if (y1 >= (int16_t)s_h) y1 = (int16_t)s_h - 1;

    /* 行内取样步长（16.16 定点）：sx = acc >> 16 */
    const uint32_t xstep = ((uint32_t)sw << 16) / dw;

    for (int16_t yy = y0; yy <= y1; yy++) {
        int16_t xa, xb;
        rr_span(yy, &xa, &xb);                 /* 本行圆角可见范围 */

        int16_t x0 = dx, x1 = dx + (int16_t)dw - 1;
        if (x0 < xa) x0 = xa;
        if (x1 > xb) x1 = xb;
        if (x0 > x1) continue;

        uint32_t sy = (uint32_t)(yy - dy) * sh / dh;
        if (sy >= sh) sy = sh - 1;
        const uint8_t *srow = src + (size_t)sy * stride * 2;
        uint16_t      *drow = s_fb + (uint32_t)yy * s_w;

        uint32_t acc = (uint32_t)(x0 - dx) * xstep;
        for (int16_t xx = x0; xx <= x1; xx++) {
            uint32_t sx = acc >> 16;
            if (sx >= sw) sx = sw - 1;
            const uint8_t *p = srow + (size_t)sx * 2;
            uint16_t v = (uint16_t)(p[0] | (p[1] << 8));   /* 先按小端读入 */
            if (src_be) v = (uint16_t)((v >> 8) | (v << 8)); /* 大端源 → 转成本机小端 */
            drow[xx] = v;
            acc += xstep;
        }
    }
}
