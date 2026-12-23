/*
 * 帧动画仓储：把 anim 分区映射进地址空间，按表情查一份帧动画描述。
 *
 * 数据由 tools/anim_pack.py 从 main/anim 目录下的头文件打包生成，
 * 格式见该脚本的头部注释。
 * 这里只做三件事：找分区 → mmap → 把 desc 表解析成 anim_slot_t（字段和以前的
 * static const 数组完全一样，所以 face.c 的绘制代码一行都不用改）。
 *
 * ★为什么要 memcpy 而不是直接强转指针：
 *   desc 是 36 字节、从偏移 16 开始，都是 4 字节对齐的，理论上可以直接读；
 *   但 flash mmap 区在某些配置下不允许非对齐/宽窄混合访问，用 memcpy 交给编译器
 *   展开成逐字段读，既不会踩 -Wcast-align，也不依赖对齐假设。
 */

#include <string.h>

#include "esp_log.h"
#include "esp_partition.h"

#include "anim_store.h"

static const char *TAG = "anim";

/* 与 tools/anim_pack.py 严格一致（小端） */
#define ANIM_MAGIC          "ANM1"
#define ANIM_VERSION        1u

typedef struct __attribute__((packed)) {
    char     magic[4];
    uint16_t version;
    uint16_t count;
    uint32_t total_bytes;
    uint32_t reserved;
} anim_hdr_t;                       /* 16 字节 */

typedef struct __attribute__((packed)) {
    uint32_t expr;
    uint16_t w, h;
    int16_t  x, y;
    uint16_t bpp;
    uint16_t pad;
    uint32_t frame_bytes;
    uint32_t frame_count;
    uint32_t frame_ms;
    uint32_t pal_off;
    uint32_t frames_off;
} anim_desc_t;                      /* 36 字节 */

static const uint8_t *s_base;                              /* mmap 基址 */
static esp_partition_mmap_handle_t s_map;
static anim_slot_t s_slots[ANIM_STORE_MAX_SLOTS];
static const char  *s_keys[ANIM_STORE_MAX_SLOTS];
static int s_n;
static bool s_inited;
static esp_err_t s_last;

/* 表情名（只给日志看，和 app_cli.c 的 `face` 命令表保持一致） */
static const char *const s_expr_name[FACE_COUNT] = {
    [FACE_NEUTRAL] = "neutral", [FACE_HAPPY] = "happy",   [FACE_BLISS] = "bliss",
    [FACE_SMUG] = "smug",       [FACE_CONFUSED] = "confused",
    [FACE_SUSPICIOUS] = "suspicious", [FACE_SURPRISED] = "surprised",
    [FACE_SHOCKED] = "shocked", [FACE_SLEEPY] = "sleepy", [FACE_SLEEP] = "sleep",
    [FACE_ANGRY] = "angry",     [FACE_SAD] = "sad",       [FACE_POUT] = "pout",
    [FACE_GRIT] = "grit",       [FACE_IDEA] = "idea",     [FACE_DIZZY] = "dizzy",
    [FACE_LOVE] = "love",       [FACE_ENJOY] = "enjoy",   [FACE_SPARKLE] = "sparkle",
};

esp_err_t anim_store_init(void)
{
    if (s_inited) return s_last;
    s_inited = true;

    const esp_partition_t *part = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "anim");
    if (part == NULL) {
        ESP_LOGW(TAG, "没有 anim 分区 → 全部表情走几何绘制"
                      "（partitions.csv 里加一行就行，见该文件注释）");
        s_last = ESP_ERR_NOT_FOUND;
        return s_last;
    }

    const void *ptr = NULL;
    esp_err_t err = esp_partition_mmap(part, 0, part->size,
                                      ESP_PARTITION_MMAP_DATA, &ptr, &s_map);
    if (err != ESP_OK || ptr == NULL) {
        ESP_LOGW(TAG, "mmap 失败（%s）→ 退回几何绘制", esp_err_to_name(err));
        s_last = (err != ESP_OK) ? err : ESP_FAIL;
        return s_last;
    }
    s_base = (const uint8_t *)ptr;

    anim_hdr_t hdr;
    memcpy(&hdr, s_base, sizeof(hdr));
    if (memcmp(hdr.magic, ANIM_MAGIC, 4) != 0) {
        /* 分区存在但还没烧过 anim.bin：`idf.py flash` 会写，手动烧见 README */
        ESP_LOGW(TAG, "anim 分区里没有数据（magic 不对）→ 先烧一次 anim.bin");
        s_base = NULL;
        s_last = ESP_ERR_INVALID_STATE;
        return s_last;
    }
    if (hdr.version != ANIM_VERSION) {
        ESP_LOGW(TAG, "anim.bin 版本 %u != %u → 重新跑一遍 anim_pack.py 并烧录",
                 (unsigned)hdr.version, (unsigned)ANIM_VERSION);
        s_last = ESP_ERR_INVALID_VERSION;
        return s_last;
    }

    int n = hdr.count;
    if (n > ANIM_STORE_MAX_SLOTS) {
        ESP_LOGW(TAG, "anim.bin 里有 %d 个表情，超过上限 %d，只载入前面的",
                 n, ANIM_STORE_MAX_SLOTS);
        n = ANIM_STORE_MAX_SLOTS;
    }

    /* 有效范围用镜像自称的大小，而不是整个分区：分区尾部的 0xFF 填充
       不该被当成合法帧数据读出去。 */
    if (hdr.total_bytes < sizeof(anim_hdr_t) || hdr.total_bytes > part->size) {
        ESP_LOGW(TAG, "anim.bin 头部声明大小 %u 不合理（分区 %u）→ 忽略",
                 (unsigned)hdr.total_bytes, (unsigned)part->size);
        s_last = ESP_ERR_INVALID_SIZE;
        return s_last;
    }
    const uint32_t total = hdr.total_bytes;
    s_n = 0;
    for (int i = 0; i < n; i++) {
        anim_desc_t d;
        memcpy(&d, s_base + sizeof(anim_hdr_t) + (size_t)i * sizeof(anim_desc_t), sizeof(d));

        /* 偏移合法性：素材坏了宁可少一个表情，也不能读越界 */
        if (d.pal_off + 8u > total ||
            d.frames_off + (uint64_t)d.frame_bytes * d.frame_count > total ||
            d.frame_bytes == 0 || d.frame_count == 0) {
            ESP_LOGW(TAG, "第 %d 项越界（pal=%u frames=%u+%u×%u）→ 跳过",
                     i, (unsigned)d.pal_off, (unsigned)d.frames_off,
                     (unsigned)d.frame_bytes, (unsigned)d.frame_count);
            continue;
        }

        anim_slot_t *s = &s_slots[s_n];
        s->expr        = (face_expr_t)d.expr;
        s->w           = d.w;
        s->h           = d.h;
        s->x           = d.x;
        s->y           = d.y;
        s->bpp         = (uint8_t)d.bpp;
        s->frame_bytes = d.frame_bytes;
        s->frame_count = d.frame_count;
        s->frame_ms    = d.frame_ms;
        s->pal         = (const uint16_t *)(s_base + d.pal_off);
        s->frames      = s_base + d.frames_off;
        s_keys[s_n]    = (d.expr < FACE_COUNT) ? s_expr_name[d.expr] : "?";
        s_n++;
    }

    s_last = ESP_OK;
    ESP_LOGI(TAG, "anim 分区就绪：%d 个表情 / %u KB（分区 %u KB）",
             s_n, (unsigned)(hdr.total_bytes / 1024), (unsigned)(part->size / 1024));
    return s_last;
}

const anim_slot_t *anim_store_find(face_expr_t e)
{
    if (!s_inited || s_base == NULL) return NULL;
    for (int i = 0; i < s_n; i++) {
        if (s_slots[i].expr == e) return &s_slots[i];
    }
    return NULL;
}

int anim_store_count(void)
{
    return s_inited ? s_n : 0;
}

const char *anim_store_key(int i)
{
    return (i >= 0 && i < s_n) ? s_keys[i] : NULL;
}

void anim_store_dump(void)
{
    if (s_n == 0) {
        ESP_LOGI(TAG, "没有装载任何帧动画（全部表情走几何绘制）");
        return;
    }
    for (int i = 0; i < s_n; i++) {
        const anim_slot_t *s = &s_slots[i];
        ESP_LOGI(TAG, "  %-10s %3ux%-3u @(%d,%d) %3u 帧 × %5uB / %ums",
                 s_keys[i], s->w, s->h, s->x, s->y,
                 (unsigned)s->frame_count, (unsigned)s->frame_bytes,
                 (unsigned)s->frame_ms);
    }
}
