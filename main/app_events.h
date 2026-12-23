#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 事件总线：任务之间【只通过事件通信】，不直接互相调函数。
 *
 * 规则：
 *   1. 生产者只调 app_evt_send*()，消费者只调 app_evt_receive()。
 *   2. 消费者目前是 UI 任务（task_ui）；后续 task_voice / task_sensor 会同时
 *      扮演生产者与消费者（例如 voice 发 EV_CMD，sensor 发 EV_PIR_WAKE）。
 *   3. 发送一律用 0 超时：宁可丢一个事件，也不能阻塞关键路径。
 *   4. 事件里的 x/y 是【已校准的屏幕坐标】；校准流程要用原始坐标时看 rx/ry。
 */
typedef enum {
    /* ---- 触摸（生产者：task_input）---- */
    EV_TOUCH_DOWN = 0,      /* 按下 */
    EV_TOUCH_MOVE,          /* 拖动（位移 > 3px 才发） */
    EV_TOUCH_UP,            /* 抬起，arg = 按住毫秒数 */
    EV_TOUCH_HOLD,          /* 稳定按住超过 3 秒（用于请求重新校准） */
    EV_CAL_REQUEST,         /* 请求进入校准（谁都可以发；UI 决定是否受理） */

    /* ---- 预留：由后续任务产生，UI 现在就能接 ---- */
    EV_VOICE_WAKE,          /* 语音：唤醒词命中 */
    EV_VOICE_END,           /* 语音：一轮对话结束 */
    EV_PIR_WAKE,            /* 传感器：PIR 检测到人 */
    EV_SHAKE,               /* ★已停用：v2 实板无 SW-420，IO41 改为从机 NRST 复位线 */
    EV_MOTION_DONE,         /* 运动：动作执行完毕 */
    /* ★v2 删除了 EV_BATTERY_LOW / EV_BATTERY_LEVEL：适配器供电，没有电池可测 */
} app_evt_type_t;

typedef struct {
    app_evt_type_t type;
    int16_t  x, y;          /* 已校准的屏幕坐标（触摸事件用） */
    uint16_t rx, ry;        /* 原始触摸坐标（校准流程需要） */
    uint32_t arg;           /* 附加参数：按住时长 / 命令 id */
    uint8_t  id;            /* 触点编号，多点触摸预留 */
} app_evt_t;

/* 创建事件队列（必须在启动任务之前调用） */
esp_err_t app_evt_init(void);

/* 发送事件（timeout_ms=0 表示不等待，队列满就丢弃并打警告） */
bool app_evt_send(const app_evt_t *e, uint32_t timeout_ms);
bool app_evt_send_simple(app_evt_type_t type, uint32_t arg, uint32_t timeout_ms);

/* 接收事件（timeout_ms=0 表示立即返回）；收到返回 true */
bool app_evt_receive(app_evt_t *e, uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif
