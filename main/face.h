#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>     /* size_t：face_expr_from_word() 用 */

#ifdef __cplusplus
extern "C" {
#endif

/* 表情列表（EMO 单色霓虹风） */
typedef enum {
    FACE_NEUTRAL = 0,   /* 平静：椭圆眼 + 平嘴 */
    FACE_HAPPY,         /* 大笑：弯月眼 + 张嘴笑 */
    FACE_BLISS,         /* 陶醉：弯月眼 + 超大张嘴 */
    FACE_SMUG,          /* 得意：一眯一睁 + 坏笑 */
    FACE_CONFUSED,      /* 困惑：圆眼 + 波浪嘴 */
    FACE_SUSPICIOUS,    /* 鄙视：半睁眼侧看 + 平嘴 */
    FACE_SURPRISED,     /* 惊讶：睁大眼 + 小圆嘴 */
    FACE_SHOCKED,       /* 震惊：小圆眼 + 大方嘴 */
    FACE_SLEEPY,        /* 困倦：半闭眼 + 小微笑 */
    FACE_SLEEP,         /* 睡着：一条横线 + 小 ^ */
    FACE_ANGRY,         /* 生气：倒八字眉 + 撇嘴 */
    FACE_SAD,           /* 难过：垂眼 + 撇嘴 */
    FACE_POUT,          /* 噘嘴："3" 字嘴 */
    FACE_GRIT,          /* 咬牙/假笑：挤眼 >< + 牙齿 */
    FACE_IDEA,          /* 有主意：弯月眼 + 灯泡 */
    FACE_DIZZY,         /* 头晕：螺旋眼 + 波浪嘴 */
    FACE_LOVE,          /* 喜欢：爱心眼 + 微笑（情绪系统保留） */
    FACE_ENJOY,         /* 享受：弯月眼 + 微笑（情绪系统保留） */
    FACE_SPARKLE,       /* 星星眼：默认占用位图帧动画槽 */
    FACE_COUNT
} face_expr_t;

/* 该表情是否整段由位图帧绘制：看 anim 分区里有没有它的一份帧数据。
 * （在 StartExpressionStudio 里给某个表情做动画 = 往 main/anim/<表情>.h 装一份，
 *   构建时由 tools/anim_pack.py 打包进 anim.bin） */
bool face_expression_is_animated(face_expr_t e);

/* ---------------- 对话触发词（阶段 8 · P9） ----------------
 *
 * 词表在 main/expr_keywords.h 里（由 tools/expression_studio.py 的
 * 「对话触发词」那一行生成），这里只负责查表和拼提示词。
 *
 * 目的：让模型可以用自然的中文词指定表情，而不是背 ASCII 名字。
 *      sparkle（星星眼）绑了"哇"之后，模型写 [neutral|哇] 就等于 [neutral|sparkle]。
 */

/* 词 → 表情。先精确匹配，再按"包含"匹配（容忍"哇！""好喜欢"这类带语气词的写法）。
 * 返回 FACE_COUNT = 不认识。word 不需要以 '\0' 结尾。 */
face_expr_t face_expr_from_word(const char *word, size_t n);

/* 把当前所有触发词拼成"哇、崇拜、惊喜…"（给 system 提示词用）。
 * 返回写入的字节数；没有词表时返回 0 且 buf 为空串。 */
int face_keyword_list(char *buf, size_t cap);

/* w/h 为当前屏幕逻辑分辨率（横屏时 320x170） */
void face_init(uint16_t w, uint16_t h);

/* 切换表情：自带“眨眼换形”平滑过渡（先合眼→换形→睁眼） */
void          face_set_expression(face_expr_t e);
face_expr_t   face_get_expression(void);

/* 重播当前表情的内置时间轴动画（只有 ANIM_EXPR 指定的那个表情有帧序列）：
 * 同一个表情再次触发时调用，让它从头播一遍。
 * ★不要挂在每帧的 face_set_expression 上（那样动画永远停在第一帧）。 */
void face_replay_anim(void);

/* 眼球看向屏幕上的某点（触摸拖动时用） */
void face_look_at(int16_t sx, int16_t sy);
/* 立即眨一次眼 */
void face_trigger_blink(void);
/* 关闭内置待机轮播，改由情绪系统驱动表情 */
void face_set_autocycle(bool en);

/* dt_ms 为距上一帧的毫秒数；内部驱动眨眼、视线游移、表情过渡 */
void face_update(uint32_t dt_ms);

/* 绘制一帧（画进显存，由调用方 flush） */
void face_draw(void);

#ifdef __cplusplus
}
#endif
