#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 显存层：所有绘制先在内存完成，gfx_flush() 一次性推送到屏幕。
   圆角裁剪在显存层做（几乎零成本），因此驱动层的裁剪保持关闭。 */
esp_err_t gfx_init(uint16_t w, uint16_t h, uint16_t corner_r);

void gfx_clear(uint16_t color);
void gfx_fill_rect(int16_t x, int16_t y, uint16_t w, uint16_t h, uint16_t color);
void gfx_flush(void);          /* 把整帧推送到 LCD（一次大块 DMA） */

/*
 * ---------------- 圆角几何（版面与命中检测共用同一套判据） ----------------
 *
 * 屏幕是圆角矩形，四个角被遮罩切成黑的 —— 于是 UI 层必须做两件事，
 * 否则会出现"内容被切掉一半"和"看不见的地方反而能点中"：
 *   ① 排版：给贴边/贴角的元素留出内缩（用 gfx_safe_margin()）
 *   ② 命中：把落在遮罩外的点排除（用 gfx_point_visible()，"可见才可点击"）
 * 两者都以内部的 rr_span() 为唯一真源，所以改 APP_CORNER_RADIUS 不用动 UI。
 */

/* 第 y 行在圆角可视区内的 x 范围 [xa, xb]（含端点）；y 越界时返回空区间 xa > xb */
void gfx_visible_span(int16_t y, int16_t *xa, int16_t *xb);

/* 该屏幕坐标是否落在圆角可视区内（命中检测用） */
bool gfx_point_visible(int16_t x, int16_t y);

/* 纵向覆盖 [y0, y1] 的元素，左右两侧各至少要空出多少像素才不会被圆角切到。
   圆角遮罩左右对称，所以左右用同一个返回值即可。 */
int16_t gfx_safe_margin(int16_t y0, int16_t y1);

/*
 * 把一张 RGB565 图像缩放/裁剪进显存（圆角裁剪自动生效，圆角外保持黑）。
 *   dx,dy,dw,dh : 目标矩形（显示坐标）
 *   src         : 源区域首字节（可指向大图的某个像素偏移，用于裁剪）
 *   stride      : 源每行像素数（＝大图宽度；按 sw 连续时取 sw）
 *   sw,sh       : 源区域宽高（像素）
 *   src_be      : true = 源数据按【大端】存放（OV2640 相机原始输出就是这个格式）
 *                 false = 本机小端 uint16 数组
 * 说明：行内用 16.16 定点取样，1:1 与任意缩放共用同一条路径，
 *       无逐像素除法与浮点，可跑到几十 fps。
 */
void gfx_blit_image(int16_t dx, int16_t dy, uint16_t dw, uint16_t dh,
                    const uint8_t *src, uint16_t stride, uint16_t sw, uint16_t sh,
                    bool src_be);

/*
 * 贴一张 2bpp 索引图（表情帧动画用，见 tools/anim2frames.py 生成的 frames.h）。
 *   dx,dy,w,h : 目标位置/尺寸，1:1 不缩放
 *   src       : 帧数据，每字节 4 像素、高 2 位是最左像素
 *   pal       : 4 项 RGB565 调色板；pal[0] 通常是背景色
 * 说明：逐行解包到一条内部行缓冲，再整行 memcpy 进显存 —— 顺序写 PSRAM
 *       比逐像素写快得多；圆角裁剪照常生效。
 *       尺寸上限 GFX_BLIT_MAX_W；超出请自行缩放或加大该宏。
 */
#define GFX_BLIT_MAX_W 320
void gfx_blit_2bpp(int16_t dx, int16_t dy, uint16_t w, uint16_t h,
                   const uint8_t *src, const uint16_t pal[4]);

#ifdef __cplusplus
}
#endif
