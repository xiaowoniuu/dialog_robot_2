#pragma once

#include <stdint.h>
#include "face.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 一组帧动画（一个表情一份）。
 *
 * 数据来源：tools/expression_studio.py 把 tools/out/<表情>/frames.h
 * 装成 main/anim/<表情>.h，构建时 tools/anim_pack.py 把它打包成 anim.bin，
 * 烧进独立的 anim 分区；设备端 anim_store.c 用 esp_partition_mmap 映射读取，
 * 所以下面的 frames / pal 指针指向 flash 映射区，而不是 .rodata。
 *
 * 有帧数据的表情，整段由位图帧绘制（不画几何眼睛/嘴，也不插入眨眼）；
 * 没有的照旧走 face.c 的几何绘制。
 */
typedef struct {
    face_expr_t     expr;         /* 这份帧数据属于哪个表情 */
    uint16_t        w, h;         /* 区域尺寸（像素） */
    uint16_t        x, y;         /* 画布内左上角 */
    uint8_t         bpp;          /* 位深，目前固件只实现了 2 */
    uint32_t        frame_bytes;  /* 每帧字节数 = stride * h */
    uint32_t        frame_count;
    uint32_t        frame_ms;     /* 帧间隔 */
    const uint8_t  *frames;       /* frame_count × frame_bytes 紧凑排列 */
    const uint16_t *pal;          /* 4 项 RGB565 调色板 */
} anim_slot_t;

#ifdef __cplusplus
}
#endif
