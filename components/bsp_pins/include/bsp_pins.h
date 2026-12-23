#pragma once

/*
 * 桌面对话机器人 M1 核心板（ESP32-S3-WROOM-1-N16R8）—— 引脚唯一真源
 *
 * 依据：技术方案 v9.15 §2.2 引脚分配总表（已与原理图逐脚核对通过）
 * 规则：任何驱动/应用代码禁止硬编码 GPIO 号，一律包含本头文件。
 *
 * ⚠️ 三条硬约束（改动引脚前务必先读）：
 *   1. LCD_MOSI(11) / LCD_SCLK(12) 是 FSPI 的 IO_MUX 专用脚 —— 只有它们才能跑 80MHz，
 *      且 spi_bus_config_t 里 miso/quadwp/quadhd 必须为 -1，否则整套回落 GPIO 矩阵(≤40MHz)；
 *   2. 深睡唤醒源必须落在 RTC 域（IO0–21）：TP_INT(9) / PIR_OUT(4) / BOOT(0)；
 *      （v2 起没有软开关，也就不再需要"深睡保持电平"的那只脚）
 *   3. 禁用区域：IO3 / IO45 / IO46（strapping）、IO26–37（Octal PSRAM 禁区）、IO19/20（USB）。
 *      注意 IO19/20 是真正的 USB D-/D+；IO1 是 USB 2:1 选择 + 相机 5V 使能（同一根线），
 *      IO2 空置。
 */

#include "driver/gpio.h"

/* ==================== 显示：ST7789V2 170x320 @ SPI2 80MHz ==================== */
#define BSP_LCD_DC          GPIO_NUM_10     /* DC（命令/数据） */
#define BSP_LCD_MOSI        GPIO_NUM_11     /* FSPID  —— IO_MUX 专用脚，不可改 */
#define BSP_LCD_SCLK        GPIO_NUM_12     /* FSPICLK —— IO_MUX 专用脚，不可改 */
#define BSP_LCD_CS          GPIO_NUM_13     /* 走 GPIO 矩阵（CS 不在 bus_config 里，不破坏 IO_MUX 判定） */
#define BSP_LCD_RST         GPIO_NUM_14
#define BSP_LCD_BL          GPIO_NUM_6      /* 背光：LEDC 低频 PWM（放普通脚，避免失效黑屏风险） */

/* ★2026-10-18 实测确认：IO6 → R8(1K) → AO3401A 栅极，栅极另经 R9(10K) 上拉到 VCC，
 *   源极接 VCC、漏极接 BL+。P-MOS ⇒【低电平导通】：
 *     低电平 → Vgs ≈ -VCC → 导通 → 背光亮
 *     高电平 → 栅极被 R9 拉到 VCC → Vgs ≈ 0 → 关断 → 背光全黑
 *   写成 0 的话 backlight_set(0) 会输出低电平 → 背光反而常亮（休眠时 ~20mA、屏幕发灰）。
 *   1 = 低电平点亮（本板的 P-MOS 驱动方式）。
 *   （中途疑似的"触屏失灵"已确认是舵机板排线没插好，与本行无关。） */
#define BSP_LCD_BL_ACTIVE_LOW 1

#define BSP_LCD_H_RES       170
#define BSP_LCD_V_RES       320
#define BSP_LCD_X_GAP       35              /* 170 宽在 240 列 GRAM 中居中： (240-170)/2 */
#define BSP_LCD_Y_GAP       0
/* ★2026-10-19 由 80MHz 降到 40MHz（定位"开机偶发灰屏/卡死"）。
 *
 *   现象：开机时偶尔停在整屏灰色、UI 不再刷新（日志里 ui alive 也停）。
 *   机理：st7789.c 的 lcd_write() 对 spi_device_polling_transmit() 的失败
 *         只打一条日志就返回，不重试 —— 80MHz 下若某次 DMA 传输超时，
 *         面板初始化序列会停在中途，GRAM 保留上电随机值 = 一片灰。
 *   40MHz 下整屏 108800 字节约 21.8ms/帧，表情 50fps(20ms) 会掉到 ~45fps，
 *   肉眼几乎无差。稳定之后可以再试着改回 80MHz。
 *   若 40MHz 下灰屏仍然出现，就不是信号完整性问题，优先查 5V/背光供电。 */
#define BSP_LCD_PIXEL_CLK_HZ (40 * 1000 * 1000)

/* ==================== 触摸：FT5426（与 INA226/BH1750/PY32 共用 I2C0） ==================== */
#define BSP_TP_SCL          GPIO_NUM_17
#define BSP_TP_SDA          GPIO_NUM_18
#define BSP_TP_RST          GPIO_NUM_8
#define BSP_TP_INT          GPIO_NUM_9      /* RTC GPIO：EXT0 唤醒源（低有效） */

/* ==================== 音频：两个独立 I2S 端口（无 codec，裸 i2s_std） ==================== */
/* I2S0 → MAX98357A 功放 */
#define BSP_I2S0_WS         GPIO_NUM_15
#define BSP_I2S0_BCLK       GPIO_NUM_16
#define BSP_I2S0_DOUT       GPIO_NUM_21
#define BSP_AUDIO_AMP_EN    GPIO_NUM_7      /* MAX98357A 的 SD（高=工作）；外部 10k↓GND → 默认静音 */

/* I2S1 ← ZTS6672（钰太 I2S/TDM 数字 MEMS 麦）
   ★协议与 INMP441 等价（24bit 左对齐、-26dBFS），但【脚位只保证 pin-to-pin 兼容
     ICS-43434，不等于兼容 INMP441】—— 换麦后若全静音，先核对底板焊盘与 datasheet
     的 1~6 脚定义（SCK/SD/WS/LR/GND/VDD），别默认能直接替换。
   L/R（LR）脚必须接固定电平：GND=左声道，VDDO=右声道；悬空会导致 SD 不驱动。 */
#define BSP_I2S1_WS         GPIO_NUM_38
#define BSP_I2S1_BCLK       GPIO_NUM_47
#define BSP_I2S1_DIN        GPIO_NUM_48

/* ==================== 灯光：WS2812 幻彩灯（RMT） ==================== */
#define BSP_LED_DATA        GPIO_NUM_39     /* ⚠️ JTAG 区：失效只损失灯效 */
#define BSP_LED_PWR_EN      GPIO_NUM_5      /* → M2 的 U11（灯带 P-MOS）；★实测【高电平=通电】（见 bsp_power.c 极性宏） */

/* ==================== 执行器：PY32F030 舵机板（I2C 从机 @0x10） ==================== */
#define BSP_SERVO_PWR_EN    GPIO_NUM_42     /* → M2 的 U10 栅极（切 +5V_SERVO）；不引到 M4 */

/* ★v2（DC 供电）删掉了 BSP_EN_5V(IO40)：没有 TPS61088，5V 由适配器直供，
 *   固件侧根本不存在"5V 总开关"这一路。功放/背光/舵机/灯带全部直接挂 DC 5V。 */

/* ★事件中断线：从机 PY32 的 PA5 → 本机 IO40（原 BSP_EN_5V，v2 起空闲，正好复用）。
 *
 * 电气：从机侧【开漏 + 低有效】，本板【没有外部上拉】—— 靠 IO40 的【内部上拉】
 *   （典型 45kΩ）拉高。拉低电流 ≈73µA，上升沿 ≈45k×线容(10~30pF) ≈0.5~1.5µs，
 *   对 ms 级事件（堵转 500ms/2s、到位 2ms 节拍、5V 去抖 40ms）完全够用。
 * 注意：IO40 = MTDO（默认引脚 JTAG 的 TDO）。本工程用 USB-Serial-JTAG(IO19/20)，
 *   不受影响；若改回引脚 JTAG 需先挪走这根线。它不是 strapping 脚，不影响启动。
 * 从机没上电/复位期间该脚是【高阻】，只有本机内部上拉 → 读高，不会误报。 */
#define BSP_SERVO_INT       GPIO_NUM_40     /* ← PY32 PA5：事件中断（低有效，开漏） */

/* ★从机硬复位：IO41 → PY32 的 NRST(PF2)，直连（2026-11-10 用户确认）。
 *
 * 本机侧【开漏输出】，只负责拉低；高电平由 NRST 自带的上拉（PY32 内部）提供。
 * 用途：从机把 SDA 钳死 / 0x10 不应答时，这是"按驱动板复位键"的电气等价 ——
 *   而且它【不是 I2C 事务】，不会像 probe / 9 个恢复脉冲那样把钳制拖得更久，
 *   也不用断 5V（断 5V 反而会让电机失去力矩、机械臂下垂）。
 *
 * ⚠️ NRST 复位会清掉从机 RAM：标定（0x70..0xCA）回出厂默认（限位不设防）、
 *    目标是 0。所以复位后【必须】补发 NVS 标定 + RESYNC，
 *    见 app_servo_reset_slave()。
 * ⚠️ v1 的 BSP_SHAKE_SW(SW-420 震动开关) 在 v2 实板上已不存在，本脚改为复位线。 */
#define BSP_SERVO_RST       GPIO_NUM_41     /* → PY32 NRST（低有效，开漏拉低） */

/* ==================== 传感器 ==================== */
#define BSP_PIR_OUT         GPIO_NUM_4      /* RTC GPIO：EXT1 唤醒源（高有效）；外部 100k↓GND */

/* ==================== USB 2:1 切换 + 相机 5V（IO1，同一根线） ====================
 *
 * 2026-11-10 原理图确认：IO1 这一根【同时】驱动两个器件（网络名 IO1_USB_SEL_EN）：
 *   · U3 TS3USB221ARSER 的 S：0 = PC 侧(1D±) / 1 = 相机侧(2D±)
 *   · U7 MT9700 的 EN（经 R12 120R 进来；R13 100k 下拉 ⇒ 默认断电）
 *       1 = +5V_USB_A 输出 → USB3（U-USBAS04P-F001）相机口 VBUS
 *
 * ⇒ "把 D± 切到相机" 与 "给相机上电" 在硬件上是【同一个动作】，软件拆不开。
 *   好处：彻底消除了"带电插拔"的中间态（SEL 一切过去相机就同时上电）。
 *   代价：任何一处单独去拉这根线，都会连带改变 USB 通路（debug 模式的
 *         USB-Serial-JTAG 会立刻掉线）——
 *   👉 所以只允许走 app_usb_set_camera() / app_usb_set_debug()，
 *      不要在别处直接写这两个宏、也不要单独调 bsp_power_enable_cam()。
 *
 * 默认电平：两者都【高有效】；R13 下拉保证复位期间为低 = PC 侧 + 相机断电
 *   （USB-Serial-JTAG 走 Type-C ②，烧录/看日志不受影响）。
 */
#define BSP_USB_MUX_SEL     GPIO_NUM_1      /* → U3 TS3USB221A S（0=PC 1=相机） */
#define BSP_CAM_PWR_EN      GPIO_NUM_1      /* → U7 MT9700 EN（1=+5V_USB_A 上电）★与 SEL 同一根线 */
#define BSP_BOOT_BTN        GPIO_NUM_0      /* strapping：仅作 BOOT 键 */

/* ==================== 调试串口（ROM 日志不再打到 LCD 上） ==================== */
#define BSP_UART_TXD        GPIO_NUM_43
#define BSP_UART_RXD        GPIO_NUM_44
