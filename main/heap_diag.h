#pragma once

/*
 * heap_diag.h —— 启动链"堆哨兵"（只在排查堆损坏时打开）
 *
 * 背景：TLSF 的 `block_trim_free` 断言（block must be free）不是"谁崩了谁有罪"，
 * 它是【第一个发现堆元数据已被写坏的人】—— 真正的元凶通常在更早的位置
 * 越界写了一块内部 RAM，然后某个无辜的 malloc 踩到残骸。
 *
 * 用法：在每个初始化阶段后面插一行
 *     HP_DIAG(TAG, "阶段名");
 * 日志里第一个变成"★★★ 损坏 ★★★"的位置，就是元凶所在的那一段：
 * 前一条还是"完整 OK"，说明破坏发生在这两条之间。
 *
 * 开销：一次 check_integrity_all 会把所有堆（含 8MB PSRAM）走一遍，
 *       单次大约十几毫秒 —— 只在启动期调用十几次，可以接受。
 * 开关：app_config.h 的 APP_DIAG_HEAP_TRACE（默认 1；定位完可改 0）。
 */

#include <stdbool.h>
#include <stddef.h>

#include "esp_heap_caps.h"
#include "esp_log.h"

#include "app_config.h"

#if APP_DIAG_HEAP_TRACE

static inline void heap_diag(const char *tag, const char *stage)
{
    size_t fin  = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    size_t fmin = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
    size_t fps  = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);

    /* 参数 true：损坏时把"哪个堆、哪块、前后元数据"都打出来 */
    bool ok = heap_caps_check_integrity_all(true);

    ESP_LOGI(tag, "[HP] %-14s 内部 free=%6u min=%6u | PSRAM=%7u | %s",
             stage, (unsigned)fin, (unsigned)fmin, (unsigned)fps,
             ok ? "完整 OK" : "★★★ 损坏 ★★★");
}

#define HP_DIAG(tag, stage)   heap_diag((tag), (stage))

#else

#define HP_DIAG(tag, stage)   ((void)0)

#endif
