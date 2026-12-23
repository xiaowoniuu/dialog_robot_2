#pragma once

#include <stdint.h>
#include <stdbool.h>

#include "face.h"   /* mood_feel() 要用 face_expr_t */

#ifdef __cplusplus
extern "C" {
#endif

/* 情绪系统：好感度 0..100（默认 50），
   手势 → 好感度变化 + 临时表情；空闲 8s 打瞌睡；好感度缓慢回归 50。 */
void mood_init(void);
void mood_update(uint32_t dt_ms);

/* down=是否按下，(sx,sy)=已校准的屏幕坐标 */
void mood_feed_touch(bool down, int16_t sx, int16_t sy, uint32_t dt_ms);

/* 外部情绪输入：让表情临时切到 e、保持 hold_ms，并把空闲计时清零。
   ★所有【非触摸】的情绪来源（语音唤醒、PIR、摇一摇…）都必须走这个口子 ——
     mood_update() 每帧都会覆盖表情，绕过它直接 face_set_expression() 是无效的。
   ★本函数只决定"表情"，不碰好感度值。 */
void mood_feel(face_expr_t e, uint32_t hold_ms);

/* ★会话状态表情（阶段 8 · P8）：由 app_react 设置，代表"当前在干什么"——
 *   聆听 → 专注、思考 → 有主意、说话 → 微笑。
 *
 *   与 mood_feel() 的区别：
 *     · **不自己过期**：状态机切走时用 mood_state_clear() 清；
 *     · 优先级低于临时表情：mood_feel 期间被压住，临时表情到期后自动回到它。
 *
 *   为什么需要它：mood_feel 一到期就掉回"好感度基础表情"（多半是 NEUTRAL），
 *   于是"一句话说完脸立刻变呆" —— 这就是对话看起来割裂的根源之一。 */
void mood_state(face_expr_t e);
void mood_state_clear(void);
/* 当前状态表情（没有则返回 FACE_NEUTRAL）；调试/`react st` 用 */
face_expr_t mood_state_get(void);

/* 手动锁定表情（表情页单击切换用）：
 *   一直保持到下一次 mood_hold()，或对话/唤醒的临时表情覆盖（覆盖结束后回到它）。
 *   与 mood_feel() 的区别：mood_feel 是"临时表情"，到期回好感度基础表情；
 *   mood_hold 是"用户选的表情"，不自己过期。 */
void mood_hold(face_expr_t e);

/* 解除 mood_hold() 的锁定，回到"好感度基础表情 / 打瞌睡"的正常逻辑。
 * ★给表情调试台用的：`face <名字> hold` 锁住表情后，断开联动时要能还回去，
 *   否则设备会一直停在调试时选的那张脸上。 */
void mood_hold_clear(void);

int  mood_value(void);

#ifdef __cplusplus
}
#endif
