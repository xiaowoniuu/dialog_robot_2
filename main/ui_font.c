#include "gfx.h"
#include "ui_font.h"

/*
 * 把 8x16 点阵画进显存。
 *
 * 性能取舍：一行里连续的亮位合并成一次 gfx_fill_rect —— 一个字符最多 16 行 ×
 * 少数几次调用，比逐像素调用少一两个数量级。scale=2 时整行也只需一次填充。
 */
void ui_font_draw_char(int16_t x, int16_t y, char c, uint16_t color, uint8_t scale)
{
    if (scale == 0) scale = 1;

    uint8_t uc = (uint8_t)c;
    if (uc < 0x20 || uc > 0x7E) uc = (uint8_t)'?';     /* 不可打印 → '?' */

    const uint8_t *g = ui_font8x16 + (size_t)(uc - 0x20) * UI_FONT8X16_H;

    for (int row = 0; row < UI_FONT8X16_H; row++) {
        uint8_t bits = g[row];
        if (!bits) continue;                            /* 空行直接跳过 */

        int col = 0;
        while (col < UI_FONT8X16_W) {
            if (bits & (uint8_t)(0x80u >> col)) {
                int run = 1;
                while (col + run < UI_FONT8X16_W &&
                       (bits & (uint8_t)(0x80u >> (col + run)))) {
                    run++;
                }
                gfx_fill_rect(x + (int16_t)(col * scale),
                              y + (int16_t)(row * scale),
                              (uint16_t)(run * scale), scale, color);
                col += run;
            } else {
                col++;
            }
        }
    }
}

void ui_font_draw_text(int16_t x, int16_t y, const char *s, uint16_t color, uint8_t scale)
{
    if (!s) return;
    if (scale == 0) scale = 1;

    int16_t cx = x;
    for (; *s; s++) {
        if (*s != ' ') {                                /* 空格没必要画 */
            ui_font_draw_char(cx, y, *s, color, scale);
        }
        cx += UI_FONT8X16_W * scale;
    }
}

int16_t ui_font_text_w(const char *s, uint8_t scale)
{
    if (!s) return 0;
    if (scale == 0) scale = 1;

    size_t n = 0;
    while (s[n]) n++;
    return (int16_t)(n * UI_FONT8X16_W * scale);
}
