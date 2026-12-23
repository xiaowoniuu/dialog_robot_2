#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 触摸输入任务（task_input）：
 *   轮询 FT5426 → 过滤无效读数 → 映射成屏幕坐标 → 发事件到 app_events。
 *
 * 它【不画任何东西】，也【不决定界面逻辑】——只做"采样 + 坐标映射 + 事件发布"。
 * 这样将来换触摸芯片 / 加虚拟按键，都只动这一个文件。
 */
esp_err_t app_input_start(uint16_t disp_w, uint16_t disp_h);

#ifdef __cplusplus
}
#endif
