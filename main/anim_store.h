#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "face.h"
#include "anim_slot.h"      /* 复用 anim_slot_t：字段和以前一模一样，face.c 不用改 */

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 帧动画仓储（anim 分区）
 * ============================================================================
 *
 * 为什么要从 app 分区里搬出来：
 *   以前帧数据是 `static const` 数组，由 face.c include 一堆 anim 目录下的头文件，
 *   直接编进 .rodata。
 *   后果有三个，都真实发生过：
 *     ① 8 个表情的像素吃掉 1.7MB，app 涨到 4.67MB 把 factory 分区撑爆，
 *        只能靠扩分区续命；
 *     ② 改一个表情要重编整个固件 —— face.c 一个编译单元要吃 18MB 头文件文本，
 *        汇编器还崩过：`BFD internal error at xtensa_load_config`；
 *     ③ 调试台改完必须重烧全量固件，一轮好几分钟。
 *
 * 现在：
 *   像素打包成 anim.bin 烧进独立的 `anim` 分区（partitions.csv），
 *   这里用 esp_partition_mmap 把它映射进地址空间 —— 读取方式和普通 flash const
 *   数组一样，但**不占 app 分区**，改表情也只需重烧这一个小分区。
 *
 * 数据格式见 tools/anim_pack.py 的头部注释（与这里严格一致）。
 *
 * ★降级行为：分区不存在 / 数据损坏 / mmap 失败 → 初始化返回错误，
 *   所有表情自动退回 face.c 的几何绘制（和"没装过帧动画"完全一样），
 *   绝不会因为素材问题开不了机。
 * ========================================================================== */

#define ANIM_STORE_MAX_SLOTS   24       /* 最多记多少个表情的帧数据（够用且省 RAM） */

/* 打开 anim 分区并解析索引。幂等；失败只影响帧动画，不影响其它功能。 */
esp_err_t anim_store_init(void);

/* 按表情查一份帧动画描述；没有就返回 NULL（调用方退回几何绘制）。
 * ★返回的指针指向静态缓存，里面的 frames/pal 已换算成可直接解引用的地址。 */
const anim_slot_t *anim_store_find(face_expr_t e);

/* 一共装了几个表情（0 = 分区为空 / 打不开） */
int anim_store_count(void);

/* 第 i 个槽位的表情名（日志用；超出范围返回 NULL） */
const char *anim_store_key(int i);

/* 诊断：把已装载的槽位打一行一行日志（启动时调用一次） */
void anim_store_dump(void);

#ifdef __cplusplus
}
#endif
