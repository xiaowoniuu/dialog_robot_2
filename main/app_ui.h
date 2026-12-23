#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 界面任务（task_ui）：唯一有权写屏幕的任务。
 *   · 消费事件队列（触摸/语音/传感器）
 *   · 驱动 face.c 的表情渲染 + 触摸校准界面
 *   · 以固定帧率 flush 显存（默认 50fps）
 *
 * 多任务铁律（改代码前务必遵守）：
 *   · gfx_* / st7789_* 只有本任务能调用；
 *   · 触摸采样只有 task_input 做；
 *   · 任务之间只通过 app_events 通信，不直接互相调函数。
 */
esp_err_t app_ui_start(uint16_t disp_w, uint16_t disp_h);

/* 强制回到表情界面。
 * 用途：省电唤醒后不应停在休眠前那个子页（舵机调试/信息页/5V 页…），
 *       统一回到默认表情页 —— 与开机落点一致。
 * 例外：触摸校准进行中不生效，校准必须由用户走完，不能被半路切走。
 * ★只写几个标量字段，不碰 gfx/st7789，所以从别的任务调用是安全的。 */
void app_ui_reset_to_face(void);

#ifdef __cplusplus
}
#endif
