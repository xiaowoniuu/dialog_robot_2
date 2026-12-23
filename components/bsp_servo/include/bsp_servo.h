#pragma once

/*
 * 总线舵机从机板（PY32F030K28T6 @ I2C0, 7 位地址 0x10）
 *
 * 通信模型：寄存器文件（8 位寄存器地址 + 自动递增），多字节量【小端】。
 * 所有读写都走 bsp_i2c（同一把总线互斥锁），失败返回 esp_err_t。
 *
 * ★★ 本表必须与从机侧 `Bus servo controller board/Core/INC/servo_app.h`
 *    的寄存器定义【逐字节一致】，改任何一边都要同步改另一边。
 *
 *   0x00  STATUS   R   bit0=INITED  bit1..5=关节1..5 堵转  bit6=5V_SENSE 电平
 *                      bit7=POS_UNKNOWN（至少一路位置未知，逐路细节看 0xCB）
 *   0x01  CMD      W   bit0=进 STOP（从机执行后 I2C 不再应答）
 *                      bit1=立即结束全部关节的开环测试
 *   0x02  VERSION  R   固件版本（★与 BSP_SERVO_FW_VERSION_EXPECT 比对）
 *   0x03  FAULT    R   从机初始化故障位（见 BSP_SERVO_FT_*）
 *   0x04  DIR_MASK RW  uint8  运行期方向掩码：逐路翻转转向（标定用，掉电不保存）
 *   0x05  OPL_MS   RW  uint8  开环测试时长 ×100ms（写 0 → 用默认 2s）
 *   0x10..0x19  TARGET_1..5    RW  int16  目标角度 ×10（写满 2 字节即生效）
 *   0x20..0x29  POS_1..5       R   int16  当前角度 ×10（从机 2ms 刷新）
 *   0x30..0x39  STALL_1..5     RW  uint16 堵转计数（写 0 清除该关节堵转标志）
 *   0x40..0x49  ADCRAW_1..5    R   uint16 电位器原始 ADC 码（标定/诊断用）
 *   0x50..0x59  OPENDUTY_1..5  RW  int16  开环测试占空比；读回非 0 = 测试进行中
 *   0x60..0x69  DUTY_1..5      R   int16  从机最近一次【实际输出】的有符号占空比
 *   0x70..0xC9  标定块：6 组 × 5 关节，每组 uint16（小端），组内关节 0..4 连续
 *                     0x70 ADC_MIN     0x80 ADC_MAX      0x90 DEG_AT_MIN
 *                     0xA0 DEG_AT_MAX  0xB0 LIM_DEG_MIN  0xC0 LIM_DEG_MAX
 *   0xCA  CAL_FLAGS  RW  uint8  bit0..4 = 该关节标定有效（1 = 允许闭环输出）
 *                              ★从机出厂默认 = 全 1；写 0 = 该路位置未知、输出恒 0
 *   0xCB  POS_VALID  R   uint8  bit0..4 = 该关节本次读数可信（落在标定碳膜段内）
 *   0xCC  CMD2       W   bit0 = CAL_RESET（恢复出厂默认标定并清 CAL_FLAGS）
 *                        bit1 = RESYNC（位置重读 + 目标同步为当前位置）
 *   0xCD  INT_REASON R   uint8 事件锁存位（见 BSP_SERVO_INT_*）；保持到写 0xCE 清位
 *   0xCE  INT_CLEAR  W   uint8 写 1 清对应位；★一次只写 1 字节（指针会自动递增到 0xCF）
 *   0xCF  INT_CFG    RW  uint8 事件使能掩码（位定义同上；默认全开，写 0 = 全关）
 *
 * ★ POS / ADCRAW / DUTY 三个块都是 10 字节连续，可以用【一次事务】整块读回，
 *   比逐关节读少 4 次总线事务 —— app_servo 的轮询任务就是这么用的。
 *
 * ★事件中断线（v1.8 起）：从机 PA5 开漏输出 → 本机 BSP_SERVO_INT(IO40)。
 *   从机有事件就拉低，本机在 GPIO 下降沿中断里读 0xCD → 只读相关寄存器 → 写 0xCE。
 *   200ms 轮询【继续保留】做兜底与全量刷新；中断只是把"发现"从 ≤200ms 变成 ≤1ms。
 *
 * 角度单位统一为【0.1°】：-900 = -90.0°，3600 = 360.0°。
 * ★ 从机 v1.2 起目标是【单圈绝对角 0.0~360.0°】（不再是 ±90°）：
 *   位置只在一圈内唯一，真实可用行程由逐关节标定（0x70..0xC9）的软限位决定，
 *   超出会被从机夹紧。想让读数和屏幕口径一致，就按"0~360°"理解所有 T/P 值。
 *
 * 注意：从机（PY32）由 J3 的【常开 +3V3】供电，与 SERVO_PWR_EN / +5V_SERVO 无关 ——
 *       关掉舵机 5V 只会让电机没劲，I2C 仍然在线（技术方案 v9.12 起）。
 *       旧注释写的"舵机电源关断时它整块断电、I2C 完全不应答"是 v9.12 之前的说法，已作废。
 *       PY32 上电/唤醒后需要 15~20ms 重配时钟与外设，期间 I2C 不可用 ——
 *       上电探测必须重试，不能只探一次就判"缺件"。
 */

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- 寄存器表 ---------------- */

#define BSP_SERVO_REG_STATUS     0x00
#define BSP_SERVO_REG_CMD        0x01
#define BSP_SERVO_REG_VERSION    0x02
#define BSP_SERVO_REG_FAULT      0x03
#define BSP_SERVO_REG_DIR_MASK   0x04
#define BSP_SERVO_REG_OPL_MS     0x05
#define BSP_SERVO_REG_TARGET     0x10    /* + id*2 */
#define BSP_SERVO_REG_POS        0x20    /* + id*2 */
#define BSP_SERVO_REG_STALL      0x30    /* + id*2 */
#define BSP_SERVO_REG_ADCRAW     0x40    /* + id*2 */
#define BSP_SERVO_REG_OPENDUTY   0x50    /* + id*2 */
#define BSP_SERVO_REG_DUTY       0x60    /* + id*2 */

/* 标定块（6 组 × 5 关节 × uint16 小端；组内 + id*2） */
#define BSP_SERVO_REG_CAL_ADC_MIN   0x70
#define BSP_SERVO_REG_CAL_ADC_MAX   0x80
#define BSP_SERVO_REG_CAL_DEG_MIN   0x90
#define BSP_SERVO_REG_CAL_DEG_MAX   0xA0
#define BSP_SERVO_REG_LIM_DEG_MIN   0xB0
#define BSP_SERVO_REG_LIM_DEG_MAX   0xC0
#define BSP_SERVO_REG_CAL_FLAGS     0xCA
#define BSP_SERVO_REG_POS_VALID     0xCB
#define BSP_SERVO_REG_CMD2          0xCC
#define BSP_SERVO_REG_INT_REASON    0xCD    /* R   事件锁存位（BSP_SERVO_INT_*） */
#define BSP_SERVO_REG_INT_CLEAR     0xCE    /* W   写 1 清事件位 */
#define BSP_SERVO_REG_INT_CFG       0xCF    /* RW  事件使能掩码 */

/* 事件位（从机 servo_app.h 的 SERVO_INT_*，两端必须逐位一致） */
#define BSP_SERVO_INT_STALL      0x01    /* bit0 任一关节判定堵转 */
#define BSP_SERVO_INT_POS_LOST   0x02    /* bit1 任一关节位置由可信 → 未知 */
#define BSP_SERVO_INT_POS_BACK   0x04    /* bit2 任一关节位置由未知 → 恢复可信 */
#define BSP_SERVO_INT_AT_TARGET  0x08    /* bit3 任一关节进入死区（到位） */
#define BSP_SERVO_INT_5V         0x10    /* bit4 +5V_SENSE 电平变化（来/走都报） */
#define BSP_SERVO_INT_FAULT      0x20    /* bit5 FAULT(0x03) 新增故障位 */
#define BSP_SERVO_INT_OPL_DONE   0x40    /* bit6 开环测试到点自动结束 */
#define BSP_SERVO_INT_INITED     0x80    /* bit7 初始化完成（从机复位/上电后必报一次） */

/* STATUS 位定义 */
#define BSP_SERVO_ST_INITED      0x01
#define BSP_SERVO_ST_STALL_SHIFT 1       /* bit1..bit5 → 关节 0..4 */
#define BSP_SERVO_ST_5V_SENSE    0x40
#define BSP_SERVO_ST_POS_UNKNOWN 0x80    /* bit7：至少一路位置未知（细节看 0xCB） */

/* CMD 位定义 */
#define BSP_SERVO_CMD_SLEEP      0x01
#define BSP_SERVO_CMD_CLEAR_OPL  0x02    /* 立即结束全部关节的开环测试 */

/* CMD2 位定义（寄存器 0xCC，写后由从机主循环执行） */
#define BSP_SERVO_CMD2_CAL_RESET 0x01    /* 恢复出厂默认标定并清 CAL_FLAGS */
#define BSP_SERVO_CMD2_RESYNC    0x02    /* 位置重读 + 目标同步为当前位置 */

/* 从机固件版本（从机侧 SERVO_FW_VERSION）。★ 两端必须一致 ——
   带上这个比对之后，"改了从机但忘了烧进去"会直接在启动日志里报出来，
   不用再靠"行为对不上"去猜（之前吃过这个亏）。
   0x12 = v1.2：单圈绝对角 0.1° / 0~3600、逐关节标定下发(0x70..0xC9)、
                位置未知门控 —— 取代 v1.1 的 0.01° / ±90° 与"贴轨逃逸"。 */
#define BSP_SERVO_FW_VERSION_EXPECT  0x18   /* v1.8：+ PA5 INT 事件输出（0xCD/0xCE/0xCF），ADC 改 IN0..IN4
                                             *       v1.7：+ 总线连续救不回来 → 从机整片自复位
                                             *       v1.6：目标硬夹紧碳膜段 + 缺口自动回拉
                                             *       v1.5：IWDG 500ms；- STOP 睡眠（与 IWDG 互斥）
                                             *       v1.4：5V 缺失时停输出 + SCL 时钟延展卡死看门狗
                                             *       v1.3：主机命令睡眠 + 总线卡死自恢复 */

/* FAULT 位定义（从机侧初始化故障：从机不再挂死，而是把这些位报上来） */
#define BSP_SERVO_FT_I2C_OVF     0x01    /* bit0 I2C 溢出 / 丢字节 */
#define BSP_SERVO_FT_ADC_CAL     0x02    /* bit1 ADC 校准失败 */
#define BSP_SERVO_FT_ADC_INIT    0x04    /* bit2 ADC 初始化 / 通道配置失败 */
#define BSP_SERVO_FT_I2C_INIT    0x08    /* bit3 I2C 初始化失败 */
#define BSP_SERVO_FT_I2C_STUCK   0x20    /* bit5 总线 BUSY 卡死，从机已强制释放并重挂 */
#define BSP_SERVO_FT_IWDG_RESET  0x40    /* bit6 从机上一次启动是 IWDG 复位（CPU 卡死被救回） */
#define BSP_SERVO_FT_SW_RESET    0x80    /* bit7 从机自复位（CPU 活着但总线救不回来 → NVIC_SystemReset） */

/*
 * ★ "位置是否可信"的判据已从"ADC 码阈值"改为从机的 POS_VALID(0xCB)：
 *   v1.2 撤掉了"贴轨逃逸"，改为"位置未知门控" —— 读数落在该关节标定碳膜段
 *   [ADC_MIN, ADC_MAX] 之外（滑臂离轨 / 断线 / 激励没电）或该关节未标定，
 *   从机就【切断输出、清积分、不判堵转】，并把该路 POS_VALID 位清零。
 *   所以"从机到底有没有在驱动这一路"必须看 0xCB（逐路）或 STATUS.bit7（汇总），
 *   而不是在 ESP32 这边硬编码某个 ADC 阈值 —— 那个阈值是逐关节标定出来的。
 *   辅助手段仍在：DUTY（0x60..0x69）非 0 = 正在（尝试）输出。
 */
#define BSP_SERVO_DUTY_MAX         2399

/* ---------------- 关节 ---------------- */

#define BSP_SERVO_JOINT_NUM      5       /* 本板实际驱动的关节数 */

typedef enum {
    BSP_SERVO_J1 = 0,
    BSP_SERVO_J2,
    BSP_SERVO_J3,
    BSP_SERVO_J4,
    BSP_SERVO_J5,
} bsp_servo_id_t;

/* 角度范围（0.1°）：单圈绝对角 0.0~360.0°。
   ★从机只接受这一段，超出会被从机夹紧（不报错）。 */
#define BSP_SERVO_DEG_MIN        (0)
#define BSP_SERVO_DEG_MAX        (3600)

/* 单次 I2C 事务超时（ms）；0 = 用 bsp_i2c 的默认 100ms。
   PY32 刚唤醒时偶尔会 NACK，给足重试余量由上层负责。 */
#define BSP_SERVO_TIMEOUT_MS     100

/* ---------------- API ---------------- */

/*
 * 探测并初始化从机。幂等。
 * 会重试 3 次（间隔 20ms）等待 PY32 就绪，并确认 STATUS.INITED。
 * 返回 ESP_ERR_NOT_FOUND = 从机不在（未供电 / 地址错 / 板子没插）。
 */
esp_err_t bsp_servo_init(void);

/* 最近一次探测结论；init 成功后为 true */
bool bsp_servo_online(void);

/* 上层连续读失败后调用：标记离线，下一轮 bsp_servo_init() 会重新探测 */
void bsp_servo_mark_offline(void);

/* 读 STATUS 原始字节（含 INITED / 堵转位 / 5V_SENSE） */
esp_err_t bsp_servo_read_status(uint8_t *status);

/* 读固件版本（从机侧 SERVO_FW_VERSION） */
esp_err_t bsp_servo_read_version(uint8_t *ver);

/* 读 FAULT（从机侧初始化故障位，见 BSP_SERVO_FT_*）。
   从机在线但控制回路降级时，这里会非 0 —— 比"整块板子没应答"好查得多 */
esp_err_t bsp_servo_read_fault(uint8_t *fault);

/* 下发目标角度（0.01°）。超出 ±9000 由从机夹紧 */
esp_err_t bsp_servo_set_target(bsp_servo_id_t id, int16_t deg100);

/*
 * 一次事务下发全部 5 个关节（TARGET 区 0x10..0x19 连续，共 10 字节）。
 * 比逐关节写少 4 次事务，且 5 个关节的目标几乎同时到达（从机逐两字节生效），
 * 想让多关节"同时"起步时用这个。
 */
esp_err_t bsp_servo_set_target_all(const int16_t deg100[BSP_SERVO_JOINT_NUM]);

/* 读当前角度（0.01°） */
esp_err_t bsp_servo_read_pos(bsp_servo_id_t id, int16_t *deg100);

/* 读电位器原始 ADC 码（标定/诊断用） */
esp_err_t bsp_servo_read_adcraw(bsp_servo_id_t id, uint16_t *raw);

/* 读堵转累计次数 */
esp_err_t bsp_servo_read_stall(bsp_servo_id_t id, uint16_t *count);

/* 清除某关节的堵转标志与计数（会让它重新获得一次 150ms 启动窗口） */
esp_err_t bsp_servo_clear_stall(bsp_servo_id_t id);

/* ---------------- 运行期方向标定（寄存器 0x04） ----------------
 *
 * 为"逐路标定 SERVO_MOTOR_DIR_MASK"而生：不用改代码、不用重新烧从机，
 * 直接在界面上翻转某一路，看 P 是否开始跟着 T 走。
 * ⚠️ 掉电不保存 —— 标定完要把最终值填回从机 servo_app.h 的 SERVO_MOTOR_DIR_MASK。
 */
esp_err_t bsp_servo_set_dir_mask(uint8_t mask);
esp_err_t bsp_servo_read_dir_mask(uint8_t *mask);

/* ---------------- 开环测试（寄存器 0x50..0x59 / 0x05） ----------------
 *
 * 绕过从机的 ADC 合法性 / 死区 / 堵转，直接给某关节一个固定占空比。
 * 用途：把"软件/闭环算错"和"PY32 引脚之后（FM116C / 电机 / 接线）坏了"彻底分开 ——
 *       duty 非 0 而电机不动 ⇒ 一定是后者。
 * duty 会被从机夹到 ±2399；写 0 立即结束；到点（默认 2s，可用 bsp_servo_set_opl_ms 改）
 * 自动回 0 并把目标同步为当前位置。方向掩码仍然生效，所以它测的就是实际接线方向。
 */
esp_err_t bsp_servo_set_openloop(bsp_servo_id_t id, int16_t duty);
esp_err_t bsp_servo_set_opl_ms(uint8_t x100ms);      /* 写 0 → 用从机默认 2s */
esp_err_t bsp_servo_clear_openloop(void);

/* 读从机最近一次【实际输出】的占空比（寄存器 0x60..0x69）
   —— 判断"到底有没有在驱动"的唯一硬证据。 */
esp_err_t bsp_servo_read_duty(bsp_servo_id_t id, int16_t *duty);

/* ---------------- 逐关节标定（0x70..0xC9 / 0xCA）与位置可信（0xCB） ----------------
 *
 * 每个关节 6 个数：碳膜段两端 (ADC_MIN/ADC_MAX) ↔ 角度 (DEG_AT_MIN/MAX)，
 * 再加软限位 (LIM_DEG_MIN/MAX)。典型流程（技术方案 §2.6）：
 *   ① 开环测试把关节慢慢转满一圈，读 ADCRAW(0x40) 找出【递增段】的起止；
 *   ② bsp_servo_write_cal() 写入 6 项；③ bsp_servo_set_cal_flags() 置位启用；
 *   ④ ESP32 存 NVS，每次启动重新下发（从机掉电不保存标定）。
 * ⚠️ 未置 CAL_FLAGS 的关节【位置未知 → 输出恒 0】。
 *    从机出厂默认全 1（用出厂 200/3900 ↔ 0~360.0° 兜底），所以裸板也能看位置、能跑闭环。
 */
typedef struct {
    uint16_t adc_min;       /* 碳膜段端点 A 的 ADC 码（0..4095） */
    uint16_t adc_max;       /* 端点 B 的 ADC 码（允许 < adc_min = 电位器装反） */
    int16_t  deg_min;       /* 端点 A 对应角度（0.1°） */
    int16_t  deg_max;       /* 端点 B 对应角度（0.1°） */
    int16_t  lim_min;       /* 软限位下限（0.1°）。★必须 ≤ lim_max */
    int16_t  lim_max;       /* 软限位上限（0.1°） */
} bsp_servo_cal_t;

/* 读/写某关节整套标定（写 = 6 次 I2C 事务，每项 2 字节小端） */
esp_err_t bsp_servo_read_cal(bsp_servo_id_t id, bsp_servo_cal_t *cal);
esp_err_t bsp_servo_write_cal(bsp_servo_id_t id, const bsp_servo_cal_t *cal);

/* 读/写 CAL_FLAGS（bit0..4 = 关节 0..4；只低 5 位有效） */
esp_err_t bsp_servo_read_cal_flags(uint8_t *flags);
esp_err_t bsp_servo_set_cal_flags(uint8_t flags);

/* 读 POS_VALID（bit n = 关节 n 本次读数可信、可闭环；0 = 该路位置未知、输出恒 0） */
esp_err_t bsp_servo_read_pos_valid(uint8_t *bits);

/* CMD2：BSP_SERVO_CMD2_CAL_RESET（恢复出厂默认并清 CAL_FLAGS）
 *       BSP_SERVO_CMD2_RESYNC  （位置重读 + 目标同步为当前位置） */
esp_err_t bsp_servo_cmd2(uint8_t bits);

/* 整块读 5 路占空比（0x60..0x69 连续 10 字节，一次事务，比逐关节少 4 次） */
esp_err_t bsp_servo_read_duty_all(int16_t duty[BSP_SERVO_JOINT_NUM]);

/* 整块读 5 路位置 / 原始 ADC（同样一次事务） */
esp_err_t bsp_servo_read_pos_all(int16_t pos[BSP_SERVO_JOINT_NUM]);
esp_err_t bsp_servo_read_adcraw_all(uint16_t raw[BSP_SERVO_JOINT_NUM]);

/* ---------------- 事件中断（INT，从机 PA5 → 本机 BSP_SERVO_INT/IO40） ----------------
 *
 * 分工：本层只负责"引脚 + 信号量 + 3 个寄存器"，事件怎么解释交给 app_servo。
 *
 * ★IO40 没有外部上拉：bsp_servo_int_start() 会把该脚配成【内部上拉 + 下降沿中断】。
 *   内部上拉只有 ~45k，线长/贴近 PWM 时可能出现假边沿 —— 事件在从机侧是锁存的，
 *   假边沿最多让上层多读一次 INT_REASON（读到 0 就忽略），不会误判事件。
 * ★从机复位/未上电时该脚高阻 → 上拉拉高，不会误报。
 */
esp_err_t bsp_servo_int_start(void);            /* 幂等：配 GPIO + 装 ISR + 建信号量 */

/* 等一次事件（下降沿）。true = 有事件（★只代表"边沿到了"，必须再读 INT_REASON
   才知道是什么；也可能读到 0 = 假边沿）。timeout_ms = 0 表示不等待。 */
bool bsp_servo_int_wait(uint32_t timeout_ms);

/* 读事件锁存位（BSP_SERVO_INT_*）。读到 0 说明是假边沿或被别人清过了 */
esp_err_t bsp_servo_read_int_reason(uint8_t *bits);

/* 清事件位（写 0xCE）。★只写 1 字节：指针会自动递增到 0xCF（INT_CFG）。
   清完若已无待处理事件，从机会把 INT 脚释放回高电平。 */
esp_err_t bsp_servo_clear_int(uint8_t bits);

/* 事件使能掩码（0xCF）：按位屏蔽不需要的事件，写 0 = 全关（INT 恒为高） */
esp_err_t bsp_servo_read_int_cfg(uint8_t *mask);
esp_err_t bsp_servo_set_int_cfg(uint8_t mask);

/* 当前 INT 脚是否仍被从机拉着（有效电平 = 低）。调试用：
   true 但 INT_REASON 为 0 ⇒ 要么是假边沿、要么从机还没被我们清位 */
bool bsp_servo_int_asserted(void);

/* ---------------- 从机硬复位（IO41 → PY32 NRST，低有效） ----------------
 *
 * 2026-11-10 实板确认：IO41 直连 PY32 的 NRST(PF2)，v1 的 SW-420 震动开关已取消。
 *
 * 用途：从机把 SDA 钳死 / 0x10 完全不应答时的最后手段 —— 这是"按驱动板复位键"
 *   的电气等价，而且【不是 I2C 事务】，不会像 probe / 9 个恢复脉冲那样把钳制拖更久；
 *   也不需要断 5V（断 5V 会让机械臂失去力矩、臂下垂）。
 *
 * ⚠️ NRST 复位清掉从机 RAM：标定（0x70..0xCA）回出厂默认（限位不设防）、目标回 0。
 *    本层只负责"拉脚"，复位后的【补标定 + RESYNC】由 app_servo_reset_slave() 完成。
 * ⚠️ 拉低宽度别小于 1µs、也别超过几十 ms：1~20ms 都稳；本层不做内部节流，
 *    重复调用的间隔由上层保证（app_config.h 的 APP_SERVO_HW_RESET_MIN_GAP_MS）。
 */
esp_err_t bsp_servo_reset_start(void);              /* 幂等：配 IO41 为开漏输出并释放 */
esp_err_t bsp_servo_reset_pulse(uint32_t low_ms);   /* 拉低 low_ms → 释放，并标记从机离线 */

/* 便捷判断：status 字节里某关节是否堵转 */
static inline bool bsp_servo_status_stalled(uint8_t status, bsp_servo_id_t id)
{
    return (status & (1u << (BSP_SERVO_ST_STALL_SHIFT + (int)id))) != 0;
}

#ifdef __cplusplus
}
#endif
