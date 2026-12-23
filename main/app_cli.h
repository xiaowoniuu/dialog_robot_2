#pragma once

/*
 * 调试命令行（UART0 REPL）
 *
 * 为什么会有这个文件：
 *   触摸屏（FT5426）偶尔失灵时，舵机调试页完全没法用 —— 而"标定方向 / 标定 ADC /
 *   开环测试"这些事恰恰必须在现场反复试。所以把同一套能力搬到串口上：
 *   UART0 = IO43(TXD)/IO44(RXD)，也就是你烧录和看日志的那根线，
 *   不需要额外引脚、不需要额外 USB-TTL。
 *
 * 与日志共存：REPL 与 ESP_LOG 共用 UART0，日志会插进命令行中间，
 *   这是 IDF 的标准开发形态；想干净一点就把日志级别调到 WARN。
 *
 * 命令清单（进串口后打 `svo` 或 `svo help`）：
 *   svo                      状态一览 + 帮助
 *   svo st                   从机状态 + 5 路 T/P/ADC/堵转/占空比
 *   svo t  <j> <deg>         绝对角度（可小数，范围 0~360，如 175.5）
 *   svo rel <j> <ddeg>       相对当前目标增量
 *   svo tall <d1>..<d5>      一次下发 5 个关节
 *   svo relax                全部松开（目标=当前位置）
 *   svo dir [0x1F | <j> flip]  运行期方向标定（寄存器 0x04）
 *   svo ol <j> <duty>        开环测试（寄存器 0x50，±2399）
 *   svo olms <n>             开环时长 ×100ms（0=从机默认 2s）
 *   svo olclear              结束全部开环测试
 *   svo duty                 整块读 5 路【实际输出】占空比
 *   svo stall                堵转位 + 累计次数
 *   svo clr <j|all>          清堵转
 *   svo cal <j>              读该关节标定（ADC 段 / 角度段 / 软限位）
 *   svo cal <j> <amin> <amax> <dmin> <dmax> [lmin lmax]
 *                            写标定：ADC 原始码 0..4095，角度用度（0~360）
 *   svo calflags [0x1F]      读/写 CAL_FLAGS（bit0..4 → J1..J5）
 *   svo calreset             恢复出厂默认标定并清 CAL_FLAGS
 *   svo resync               位置重读 + 目标同步为当前位置
 *   svo sync                 目标=当前位置（等同 relax）
 *   svo sleep                命令从机进 STOP
 *   svo pwr <0|1>            舵机 +5V 通断
 *   bus                      I2C 扫描（区分"总线坏"与"某器件不在"）
 *
 * 关掉整个功能：app_config.h 里把 APP_CLI_ENABLE 置 0。
 */

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 启动命令行 REPL。内部会创建自己的任务；失败不影响其他功能，
   调用方只告警即可（和触摸初始化失败的约定一致）。 */
esp_err_t app_cli_start(void);

#ifdef __cplusplus
}
#endif
