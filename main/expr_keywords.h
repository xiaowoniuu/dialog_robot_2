/*
 * expr_keywords.h —— 对话触发词（自动生成，请勿手改）
 *
 * 生成：tools/expression_studio.py 里的「对话触发词」那一行，点保存即可。
 *
 * 设备端用法（main/app_llm.c）：
 *   模型回答的首字符是 [用户情绪|回答情绪]。后一段除了 ASCII 表情名
 *   （happy / love / angry …），也可以直接写中文触发词：
 *       [neutral|哇]哇，你也太厉害了吧
 *     → 念出"哇，你也太厉害了吧"，屏幕切到 sparkle。
 *
 * ★表是空的也能编：设备端会退回 ASCII 表情名 + 关键词兜底。
 */
#pragma once

typedef struct {
    face_expr_t         expr;
    const char *const  *words;
    int                 n;
} expr_kw_t;

static const char *const EKW_sparkle[] = { "哇", "崇拜", "惊喜", "惊叹", "佩服" };
static const char *const EKW_love[] = { "喜欢", "心动", "比心", "最爱" };
static const char *const EKW_angry[] = { "生气", "哼", "气死", "不服" };
static const char *const EKW_happy[] = { "哈哈", "开心", "太好了" };
static const char *const EKW_sad[] = { "难过", "委屈", "可惜" };
static const char *const EKW_confused[] = { "疑惑", "不懂", "纳闷" };
static const char *const EKW_surprised[] = { "惊讶", "没想到", "真的假的" };

static const expr_kw_t EXPR_KWS[] = {
    { FACE_SPARKLE, EKW_sparkle, 5 },
    { FACE_LOVE, EKW_love, 4 },
    { FACE_ANGRY, EKW_angry, 4 },
    { FACE_HAPPY, EKW_happy, 3 },
    { FACE_SAD, EKW_sad, 3 },
    { FACE_CONFUSED, EKW_confused, 3 },
    { FACE_SURPRISED, EKW_surprised, 3 },
};
#define EXPR_KW_COUNT ((int)(sizeof(EXPR_KWS) / sizeof(EXPR_KWS[0])))
