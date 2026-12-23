#pragma once

/*
 * USB 2:1 通路（TS3USB221A）+ 摄像头 5V（MT9700）+ UVC 取流
 *
 * 硬件：
 *   ESP32-S3 GPIO19/20 ── TS3USB221A ─┬─ 1D± → Type-C ②（PC，设备模式 / USB-Serial-JTAG）
 *                                     └─ 2D± → USB-A（相机，主机模式 / USB Host）
 *                                      S(pin9) ← IO1 (BSP_USB_MUX_SEL)
 *   摄像头 VBUS：+5V_DC → MT9700 → +5V_USB_A，EN ← IO1 (BSP_CAM_PWR_EN)
 *                 ★EN 与 2:1 的 S 共用 IO1：切到相机 = 同时上电（拆不开）
 *
 * ★两套 PHY 互斥：debug 模式下 IO19/20 归 USB-Serial-JTAG（烧录 + 串口日志），
 *   此时不能同时跑 OTG。切换必须先卸掉一套、再切 SEL、再上/下相机电。
 *
 * ★camera 模式的完整动作（都在本模块里，别在别处复制）：
 *   切 SEL → 10ms → 相机上电 → 150ms → 装 USB Host → 装 UVC → 开流 → 收帧
 *   回 debug：停流 → 关流 → 卸 UVC → 卸 USB Host → 断电 → 50ms → 切 SEL
 */

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    APP_USB_MODE_OFF = 0,   /* 两套都不工作（未启用 / 切换失败） */
    APP_USB_MODE_DEBUG,     /* SEL=0、CAM 断电：IO19/20 归 USB-Serial-JTAG */
    APP_USB_MODE_CAMERA,    /* SEL=1、CAM 上电：IO19/20 归 USB Host（相机） */
} app_usb_mode_t;

/* 摄像头通路状态（`usb status` 直接打印这些字段，现场排查靠它） */
typedef struct {
    app_usb_mode_t mode;
    bool     sel_camera;      /* IO1 真实电平：true = 相机侧 2D± */
    bool     cam_power;       /* MT9700 状态：true = +5V_USB_A 已上电
                                 ★与 sel_camera 同源（IO1 一根线驱动 S 与 EN），
                                   正常情况下两者必然一致；不一致 = 代码有人绕过
                                   app_usb 单独写了这根脚 */
    bool     host_installed;  /* usb_host_install() 成功 */
    bool     uvc_installed;   /* uvc_host_install() 成功 */
    bool     streaming;       /* 已经 uvc_host_stream_start() */
    bool     switching;       /* 正在切模式（相机任务还在跑） */
    uint32_t frames;          /* 累计收到的帧数 */
    uint32_t errors;          /* 传输错误 / 缓冲溢出次数 */
    uint32_t last_ms;         /* 最后一帧的时刻（esp_timer ms） */
    uint32_t last_bytes;      /* 最后一帧的字节数 */
    uint16_t h_res, v_res;    /* 协商出来的分辨率 */
    uint8_t  fps;             /* 请求的帧率 */
} app_usb_stats_t;

/* 上电默认进 debug 模式（SEL=0 + CAM 断电）。
 * 硬件上两只脚都有下拉，这里再显式设一次，避免"复位期间悬空"这种偶发。 */
esp_err_t app_usb_start(void);

app_usb_mode_t app_usb_get_mode(void);
const char *app_usb_mode_name(app_usb_mode_t m);
void app_usb_get_stats(app_usb_stats_t *out);

/* 切到 PC 侧（SEL=0，相机断电）。会等相机任务把 Host/UVC 卸干净再返回，
 * 因此返回时 USB-Serial-JTAG 已经可用（日志/烧录恢复）。 */
esp_err_t app_usb_set_debug(void);

/* 切到相机侧（SEL=1，相机上电）并异步启动取流任务。
 * 返回 ESP_OK 只代表"切换动作已开始"；真正的枚举/出流结果看 app_usb_get_stats()。
 * ★这一步之后 Type-C ② 的日志/烧录会断，回退只能靠 UART0 的 `usb debug` 或 RESET。 */
esp_err_t app_usb_set_camera(void);

/* SEL 脚的真实电平（true = 相机侧 2D±）。用来在换板/改线后核对。 */
bool app_usb_sel_is_camera(void);

#ifdef __cplusplus
}
#endif
