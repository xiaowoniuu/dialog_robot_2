/*
 * 总线舵机控制板应用层实现（M4 · PY32F030K28T6）
 *
 * 设计依据：docs/桌面对话机器人技术方案.md
 *   §2.6  执行器（FM116C Sign-Magnitude 调制、堵转三层防护、避开 CHxN）
 *   §2.9  STOP 睡眠与唤醒（EXTI 双边沿 + 30~50ms 去抖 + 进 STOP 顺序）
 *   §C.4  M4 引脚分配表与实现注意
 *
 * ★ 三条来自文档的硬纪律，改代码前务必重读：
 *   1. PF1 永不配置；永不启用 HSE/LSE（本设计的时钟走内部 HSI + PLL）
 *   2. 堵转切断要驱动到【明确低电平】，不能变高阻 —— 高阻会让 FM116C 输入浮空拾噪
 *   3. 进 STOP 前必须关断 +3V3_POT（PA15），否则 5 路电位器常耗 3.3mA
 */

#include "main.h"
#include "servo_app.h"
#include "rcc.h"
#include "gpio.h"
#include "adc.h"
#include "tim.h"
#include "i2c.h"

#include <string.h>

/* ==================== 引脚 ==================== */

#define PIN_5V_SENSE        GPIO_PIN_7      /* PA7  → EXTI7，+5V_SERVO 经 100k/120k 分压 */
#define PIN_POT_PWR_EN      GPIO_PIN_15     /* PA15 → Q7 栅极（低 = 导通 = 电位器通电） */

/* 寄存器指针的自动递加上限 */
#define REG_LIMIT           (SERVO_REG_SPACE - 1u)

/* ==================== 电机 → 定时器/通道映射 ==================== */

typedef struct {
    TIM_HandleTypeDef *ha;
    uint32_t           cha;
    TIM_HandleTypeDef *hb;
    uint32_t           chb;
} motor_map_t;

/*
 * 电机 → 定时器/通道映射。
 *   列 A = ha/cha（duty > 0 时输出 PWM），列 B = hb/chb（duty < 0 时输出 PWM）。
 *
 * ⚠️ 本表以【实物接线】为准（2026-10-14 用户提供的对应表），与文档 §C.4 的草案不同：
 *      · MOT3 跨 TIM3 + TIM14（PF0 从原草案的 MOT5 挪到了 MOT3）
 *      · MOT5 跨 TIM16 + TIM3_CH2（PB5 从原草案的 MOT3 挪到了 MOT5）
 *    A/B 两列按"用户表里排在前面的引脚"填（即 A = IN1）。
 *    若实测某个关节转向与预期相反 → 改 SERVO_MOTOR_DIR_MASK 对应位，
 *    或把该行的两个通道对调；**不要改引脚**。
 *
 * 注意：10 个 (定时器, 通道) 组合必须互不重复 —— pwm_start_all()/pwm_stop_all()
 *       是按本表遍历启动/停止的，重复会造成某一路被启停两次而另一路漏掉。
 *       当前表：TIM1 CH1~CH4 各一次、TIM3 CH1~CH4 各一次、TIM14_CH1、TIM16_CH1 ✓
 */
static const motor_map_t s_motor[SERVO_JOINTS] = {
    { &htim1,  TIM_CHANNEL_2, &htim1,  TIM_CHANNEL_1 },   /* MOT1  PA9  (TIM1_CH2) → PA8  (TIM1_CH1) */
    { &htim1,  TIM_CHANNEL_4, &htim1,  TIM_CHANNEL_3 },   /* MOT2  PA11 (TIM1_CH4) → PA10 (TIM1_CH3) */
    { &htim3,  TIM_CHANNEL_1, &htim14, TIM_CHANNEL_1 },   /* MOT3  PA6  (TIM3_CH1) → PF0  (TIM14_CH1) */
    { &htim3,  TIM_CHANNEL_4, &htim3,  TIM_CHANNEL_3 },   /* MOT4  PB1  (TIM3_CH4) → PB0  (TIM3_CH3) */
    { &htim16, TIM_CHANNEL_1, &htim3,  TIM_CHANNEL_2 },   /* MOT5  PB8  (TIM16_CH1)→ PB5  (TIM3_CH2) */
};

/* ADC 扫描通道，顺序 = ADC 的扫描顺序（IN0 → IN4）
   ★v1.8：PA5/IN5 改作 INT 事件输出，不再参与采样，故只有 5 个通道。 */
#define SERVO_ADC_CH_NUM    5
static const uint32_t s_adc_ch[SERVO_ADC_CH_NUM] = {
    ADC_CHANNEL_0, ADC_CHANNEL_1, ADC_CHANNEL_2,
    ADC_CHANNEL_3, ADC_CHANNEL_4,
};

/*
 * ★ 电位器 → 关节的对应关系（实物接线，2026-10-14）。
 *   s_adc_ch[] 决定扫描顺序，扫描结果第 i 个值属于关节 s_adc2joint[i]。
 *   ADC_JOINT_NONE(0xFF) = 丢弃，留给将来扩展（当前 5 个通道全部有效）。
 *
 *   引脚与通道的对应（PY32 固定）：IN0=PA0 IN1=PA1 IN2=PA2 IN3=PA3 IN4=PA4
 *   ★IN5/PA5 已改作 HOST_INT 输出（v1.8），不再出现在本表。
 */
#define ADC_JOINT_NONE      0xFF
static const uint8_t s_adc2joint[SERVO_ADC_CH_NUM] = {
    /* IN0 (PA0) */ 2,              /* → MOT3 */
    /* IN1 (PA1) */ 3,              /* → MOT4 */
    /* IN2 (PA2) */ 0,              /* → MOT1 */
    /* IN3 (PA3) */ 1,              /* → MOT2 */
    /* IN4 (PA4) */ 4,              /* → MOT5 */
};

/* ==================== 关节状态 ==================== */

typedef struct {
    volatile int16_t  target;       /* 目标角度 ·100 */
    volatile int16_t  pos;          /* 当前角度 ·100 */
    volatile uint16_t adc;          /* 原始 ADC 码 */
    volatile uint16_t stall_cnt;    /* 堵转累计次数 */
    volatile int16_t  duty_out;     /* 最近一次实际写入 CCR 的有符号占空比（回读 0x60..） */
    int32_t  integ;                 /* 积分累加 */
    uint16_t mask_ms;               /* 启动屏蔽窗口剩余 */
    uint16_t win_ms;                /* 判定窗口计时 */
    uint8_t  pos_bad;               /* 1 = 本次读数落在标定碳膜段之外（位置未知） */
    int16_t  err_ref;               /* 判定窗口起点的 |err| */
    int16_t  open_duty;             /* 开环测试占空比（0 = 不在开环测试） */
    uint16_t open_ms;               /* 开环测试剩余时长 */
    uint8_t  stable_n;              /* 连续"在碳膜段内且稳定"的采样次数（上电静默期判据） */
    uint8_t  at_target;             /* 1 = 误差在死区内（用于"到位"事件边沿检测） */
    volatile uint8_t stall;         /* 1 = 已判堵转，输出已切断 */
} joint_t;

static joint_t s_j[SERVO_JOINTS];

/* ==================== I2C 从机 ==================== */

static volatile uint8_t s_regmap[SERVO_REG_SPACE];   /* 寄存器文件 */
static volatile uint8_t s_i2c_reg;                   /* 寄存器指针（读/写都自动递增） */
static uint8_t          s_i2c_rx_idx;                /* 本次事务已收字节数（0 = 收寄存器地址） */
static volatile bool    s_i2c_need_sleep;            /* 收到 CMD_SLEEP */
static volatile uint8_t s_cmd2;                      /* 收到 CMD2 位（ISR 只置位，主循环执行） */

/* ==================== 运行状态 ==================== */

static volatile bool s_tick;            /* TIM17 置位的 2ms 节拍 */
static volatile bool s_inited;          /* STATUS.INITED */
static bool          s_5v_present;      /* 当前是否检测到 +5V_SERVO */
static uint32_t      s_5v_low_tick;     /* 掉电起始时刻（去抖用） */
#if SERVO_SLEEP_ENABLE
static uint32_t      s_boot_tick;       /* 上电时刻（STOP 宽限期用，见 SERVO_5V_GRACE_MS） */
#endif
#if SERVO_SLEEP_ENABLE
static bool          s_in_stop;         /* 防止 STOP 重入（SLEEP=0 时整段睡眠代码不编译） */
#endif

/* 5V 断开后 PWM 是否已被彻底关掉（定时器停 + 引脚切 GPIO 低）。
   目的：不让 3V3 经 FM116C 的输入 ESD 二极管往已断电的 VM 网络灌电流，
   也不让重新上电时 5 路 H 桥同时满占空比启动。 */
static volatile bool s_pwm_off;
static uint32_t      s_busy_tick;       /* 总线 BUSY 起始时刻，0 = 当前不忙 */
/* 连续"放手 + 重挂"次数；ISR 在收到 STOPF（事务正常结束）时清零。
   达到 SERVO_I2C_RESET_AFTER 就整片复位 —— 见 i2c_recover_or_reset() 的说明。 */
static volatile uint8_t s_i2c_recover_tries;
static uint8_t       s_fault;           /* FAULT 寄存器内容（初始化故障标志） */

/* ★ 运行期可改的两项（寄存器 0x04 / 0x05）—— 现场标定转向、按需设开环测试时长 */
static uint8_t       s_dir_mask = SERVO_MOTOR_DIR_MASK;   /* 方向掩码，上电取编译期默认 */
static uint8_t       s_opl_ms   = SERVO_OPL_MS_DEFAULT;   /* 开环测试时长 ×100ms */

/* ---- 上电静默期（见 servo_app.h 的说明）---- */
static uint16_t s_quiet_ms;                          /* 剩余静默时间，0 = 已放开 */
static uint16_t s_prev_adc[SERVO_JOINTS];            /* 上一次采样值（稳定性判据用） */

/* ---- INT 事件输出（PA5，见 servo_app.h 的"主机事件中断"说明）----
 * s_int_reason 是【锁存】的事件位：主循环置位、I2C ISR 清位。
 * 置位用临界区保护（ISR 优先级 0 会抢在 |= 的读-改-写中间）；清位在 ISR 内天然不可打断。 */
static volatile uint8_t s_int_reason;               /* 已发生、未被主机清除的事件位 */
static uint8_t          s_int_cfg = SERVO_INT_CFG_DEF;   /* 事件使能掩码 */
static uint8_t          s_bad_prev[SERVO_JOINTS];    /* 上一拍 pos_bad 快照（有效性边沿检测） */

/* ---- 逐关节位置标定（见 servo_app.h 的"位置标定"说明）----
 * 上电先取编译期默认值；ESP32 启动后会把 NVS 里的标定整套下发覆盖。
 * ★ s_cal_flags 未置位的关节【位置未知 → 输出恒 0】，必须先标定。 */
static uint16_t s_cal_amin[SERVO_JOINTS];       /* 碳膜段端点 A 的 ADC 码 */
static uint16_t s_cal_amax[SERVO_JOINTS];       /* 碳膜段端点 B 的 ADC 码（允许 < A） */
static int16_t  s_cal_damin[SERVO_JOINTS];      /* 端点 A 对应角度（0.1°） */
static int16_t  s_cal_damax[SERVO_JOINTS];      /* 端点 B 对应角度（0.1°） */
static int16_t  s_lim_dmin[SERVO_JOINTS];       /* 软限位下限（0.1°） */
static int16_t  s_lim_dmax[SERVO_JOINTS];       /* 软限位上限（0.1°） */
static uint8_t  s_cal_flags;                    /* bit0..4 = 该关节标定有效 */

/*
 * ★ 非致命故障处理（2026-10-15 改）
 *
 * 以前这几个初始化失败走的是 main.c 里的 Error_Handler()：
 *     __disable_irq(); while (1) { }
 * 而 i2c_hw_init() 又是 servo_app_init() 里【最后】才调的 —— 于是 PWM / ADC / I2C
 * 任何一步 HAL 调用返回非 HAL_OK，整块 MCU 就静默趴死：I2C 从机根本不上线，
 * ESP32 那边只看到"0x10 无应答"，完全无法区分是"板子没跑"还是"某个外设初始化失败"。
 *
 * 现在改成：记录故障位 → 继续往下跑。I2C 提前到最前面初始化，所以
 *   · 通信一定在线（ESP32 能读到 FAULT，日志里会打出来）；
 *   · 调试器也能直接看 s_fault 变量。
 * 安全上不放松：ADC 没起来时 control_step() 会走"电位器断线"分支，输出强制为 0。
 */
/* INT 事件置位（定义在"硬件：INT 事件输出"一节；此处先声明，因为 servo_fault 会用到） */
static void int_event(uint8_t bit);

static void servo_fault(uint8_t bit)
{
    s_fault |= bit;
    s_regmap[SERVO_REG_FAULT] = s_fault;
    int_event(SERVO_INT_FAULT);     /* 0x03 变了 → 立刻通知主机，不用等它轮询 */
}

/* ==================== 前置声明 ==================== */

static void i2c_hw_init(void);

#if SERVO_IWDG_ENABLE
static void iwdg_hw_init(void);
__STATIC_INLINE void iwdg_feed(void);
#endif

#if SERVO_SLEEP_ENABLE
static void clock_reinit(void);
static void hw_restore(void);
/* from_cmd: true = 主机 CMD_SLEEP 触发（此时 5V 必然还在，不能因"5V 为高"而放弃睡）
             false = 旧的自毁式自动睡（5V 已掉，若中途又来了就别睡） */
static void enter_stop(bool from_cmd);
#endif
static void control_step(void);
static void regmap_refresh(void);
static void adc_sample(void);
static bool adc_in_band(uint8_t j, uint16_t adc);
static int16_t adc_to_deg_j(uint8_t j, uint16_t adc);
static void servo_set_target(uint8_t j, int16_t deg100);
static void cal_set_defaults(void);

/* ==================== 硬件：GPIO / PWM ==================== */

static void pwm_pins_af(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();

    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_NOPULL;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;

    /* PA8/PA9/PA10/PA11 → TIM1_CH1..CH4 */
    g.Pin       = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11;
    g.Alternate = GPIO_AF2_TIM1;
    HAL_GPIO_Init(GPIOA, &g);

    /* PA6 → TIM3_CH1 */
    g.Pin       = GPIO_PIN_6;
    g.Alternate = GPIO_AF1_TIM3;
    HAL_GPIO_Init(GPIOA, &g);

    /* PB0/PB1/PB5 → TIM3_CH3/CH4/CH2 */
    g.Pin       = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_5;
    g.Alternate = GPIO_AF1_TIM3;
    HAL_GPIO_Init(GPIOB, &g);

    /* PF0 → TIM14_CH1
       ⚠️ PF0 就是 OSC_IN：上电复位瞬间可能处于模拟/晶振输入态，
          必须显式重配成 AF 推挽，否则第 5 个关节没输出（文档 §C.4）。 */
    g.Pin       = GPIO_PIN_0;
    g.Alternate = GPIO_AF2_TIM14;
    HAL_GPIO_Init(GPIOF, &g);

    /* PB8 → TIM16_CH1 */
    g.Pin       = GPIO_PIN_8;
    g.Alternate = GPIO_AF2_TIM16;
    HAL_GPIO_Init(GPIOB, &g);
}

/* 进 STOP / 5V 断电时把 10 路 PWM 脚切成"推挽输出低"（不是高阻，见文件头纪律 2） */
static void pwm_pins_low(void)
{
    GPIO_InitTypeDef g = {0};

    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11,
                      GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_5 | GPIO_PIN_8, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOF, GPIO_PIN_0, GPIO_PIN_RESET);

    g.Pin = GPIO_PIN_6 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_5 | GPIO_PIN_8;
    HAL_GPIO_Init(GPIOB, &g);
    g.Pin = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOF, &g);
}

static void pwm_start_all(void)
{
    for (uint8_t j = 0; j < SERVO_JOINTS; j++) {
        HAL_TIM_PWM_Start(s_motor[j].ha, s_motor[j].cha);
        HAL_TIM_PWM_Start(s_motor[j].hb, s_motor[j].chb);
        __HAL_TIM_SET_COMPARE(s_motor[j].ha, s_motor[j].cha, 0);
        __HAL_TIM_SET_COMPARE(s_motor[j].hb, s_motor[j].chb, 0);
    }
}

static void pwm_stop_all(void)
{
    for (uint8_t j = 0; j < SERVO_JOINTS; j++) {
        HAL_TIM_PWM_Stop(s_motor[j].ha, s_motor[j].cha);
        HAL_TIM_PWM_Stop(s_motor[j].hb, s_motor[j].chb);
    }
}

static void pwm_hw_init(void)
{
    /* Studio 生成的 Period 是默认值 65535（≈732Hz），这里改成 20kHz。
       48MHz / (0+1) / (2399+1) = 20kHz */
    TIM_HandleTypeDef *hs[4] = { &htim1, &htim3, &htim14, &htim16 };
    for (uint8_t i = 0; i < 4; i++) {
        hs[i]->Init.Prescaler = 0;
        hs[i]->Init.Period    = SERVO_PWM_ARR;
        __HAL_TIM_SET_PRESCALER(hs[i], 0);
        __HAL_TIM_SET_AUTORELOAD(hs[i], SERVO_PWM_ARR);
        __HAL_TIM_SET_COUNTER(hs[i], 0);
    }

    pwm_pins_af();
    pwm_start_all();
    s_pwm_off = false;          /* 引脚已交还定时器，输出重新受 CCR 控制 */
}

/* ★5V 丢了：彻底停 PWM。
   比"输出 0% 占空比"更干净 —— 定时器不再跑，10 路脚由推挽输出明确拉低
   （不是高阻，见文件头纪律 2），这样 3V3 就不会经 FM116C 的输入 ESD
   二极管往已断电的 VM 网络灌电流（日志实证：那会把 3V3 拖塌、I2C 一起死）。 */
static void pwm_outputs_off(void)
{
    if (s_pwm_off) return;
    for (uint8_t j = 0; j < SERVO_JOINTS; j++) {
        s_j[j].duty_out = 0;
    }
    pwm_stop_all();
    pwm_pins_low();
    s_pwm_off = true;
}

/* ★5V 回来了：重新配 20kHz + 把引脚交还定时器 + 从 0 占空比起步。
   调用方必须已经保证 target = pos（control_step 的早退分支每 2ms 在同步），
   否则这一下会朝旧目标猛冲。 */
static void pwm_outputs_on(void)
{
    if (!s_pwm_off) return;
    pwm_hw_init();
}

/* ---- Sign-Magnitude 输出 ----
 *   duty > 0：IN1 = PWM(duty)，IN2 = 0   （正转，另一半周期待机 = 慢衰减）
 *   duty < 0：IN1 = 0，IN2 = PWM(-duty)  （反转）
 *   duty = 0：IN1 = IN2 = 0              （待机，静态 < 1µA）
 * ⚠️ PWM1 模式下 CCR = 0 即输出恒低，所以"固定低"用 CCR = 0 表示。 */
static void motor_out(uint8_t j, int32_t duty)
{
    if (j >= SERVO_JOINTS) return;
    if (s_pwm_off) return;      /* 外设已停，写 CCR 没有意义 */

    if (s_dir_mask & (1u << j)) duty = -duty;      /* ★运行期掩码（寄存器 0x04） */
    if (duty >  SERVO_DUTY_MAX) duty =  SERVO_DUTY_MAX;
    if (duty < -SERVO_DUTY_MAX) duty = -SERVO_DUTY_MAX;

    /* 回读寄存器 0x60..0x69 的数据源：应用了方向掩码与限幅之后的【最终】值。
       排查"软件 vs 驱动"时看它最直接：值非 0 而电机不动 ⇒ PY32 引脚之后的问题。 */
    s_j[j].duty_out = (int16_t)duty;

    uint32_t a = 0, b = 0;
    if (duty > 0)      a = (uint32_t)duty;
    else if (duty < 0) b = (uint32_t)(-duty);

    __HAL_TIM_SET_COMPARE(s_motor[j].ha, s_motor[j].cha, a);
    __HAL_TIM_SET_COMPARE(s_motor[j].hb, s_motor[j].chb, b);
}

/* 结束某关节的开环测试（回闭环前把目标同步为当前位置，避免猛冲） */
static void openduty_stop(uint8_t j)
{
    s_j[j].open_duty = 0;
    s_j[j].open_ms   = 0;
    s_regmap[SERVO_REG_OPENDUTY_BASE + j * 2]     = 0;
    s_regmap[SERVO_REG_OPENDUTY_BASE + j * 2 + 1] = 0;

    s_j[j].target  = s_j[j].pos;
    s_j[j].integ   = 0;
    s_j[j].mask_ms = SERVO_STALL_MASK_MS;
    s_j[j].win_ms  = 0;
    s_j[j].stall   = 0;             /* 开环测过一轮后允许闭环重新尝试 */
}

/* ==================== 硬件：ADC ==================== */

static void adc_hw_init(void)
{
    __HAL_RCC_ADC_CLK_ENABLE();

    /* PA0..PA4 = ADC1_IN0..IN4，模拟输入。
       ★PA5 不在其中：它已改作 INT 输出（adc.c 的 MspInit 仍会把它配成模拟输入，
         所以 int_hw_init() 必须在 adc_hw_init() 之后调用，把模式改回来）。
       注意 HAL_ADC_Init 只有在 State==RESET 时才走 MspInit，唤醒后不会重配 GPIO，
       所以这里自己兜一遍（幂等，成本可忽略）。 */
    GPIO_InitTypeDef ga = {0};
    ga.Pin  = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4;
    ga.Mode = GPIO_MODE_ANALOG;
    ga.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &ga);

    /* ★★ 必须开 LowPowerAutoWait，否则多通道扫描【只有第 1 个通道（IN0/PA0）】能被读到 ──
       这就是"只有 J3 有位置检测、其余 4 路读数恒 0 → 贴轨/橙色"的真正原因。

       机理（DISABLE 时）：
         · 软件启动后 ADC 自己以 ≈0.5µs/通道 的速度把整个序列跑完（5 通道合计 ≈3µs）；
         · adc_sample() 却是"轮询 EOC → 读 DR → 再轮询"的慢速消费方式，根本跟不上；
         · 第 1 次 PollForConversion 通过时序列早已结束，且 Overrun=PRESERVED(OVRMOD=0)
           使 DR 冻结在【第 1 个通道】的旧值上不再被后续通道覆盖；
         · 第 2 次轮询再也没有新的 EOC → 2ms 超时 → break。
       结果：整块序列只采纳了 IN0 的读数，落到 s_adc2joint[0] = 关节索引 2 = 界面上的 J3；
             其余 4 路 s_j[].adc 永远保持 0 → 判为位置未知 → 界面上是橙色。

       ENABLE 后 ADC 会等 DR 被读走再开始下一次转换，逐通道轮询才成立 ——
       这正是 py32f0xx_hal_adc.h 对 LowPowerAutoWait 的说明：
         "new conversion start only when the previous conversion has been treated
          by user software, using function HAL_ADC_GetValue()"，
       并且明确要求"配轮询用"、可"避免 overrun"。 */
    hadc1.Init.LowPowerAutoWait = ENABLE;

    /* 注意：HAL_ADC_Init 只在 State == RESET 时才会走 MspInit（那里有 ADC 复位）。
       首次调用会复位 ADC → CHSELR 清空，所以下面必须重新配置全部通道。 */
    if (HAL_ADC_Init(&hadc1) != HAL_OK) {
        servo_fault(SERVO_FT_ADC_INIT);     /* 不再 Error_Handler()：见 servo_fault() */
        return;
    }

    ADC_ChannelConfTypeDef c = {0};
    for (uint8_t i = 0; i < SERVO_ADC_CH_NUM; i++) {
        c.Channel = s_adc_ch[i];
        c.Rank    = ADC_RANK_CHANNEL_NUMBER;
        if (HAL_ADC_ConfigChannel(&hadc1, &c) != HAL_OK) {
            servo_fault(SERVO_FT_ADC_INIT);
            return;
        }
    }

    if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK) {
        servo_fault(SERVO_FT_ADC_CAL);      /* 协议里 bit1 本来就是留给它的 */
    }
}

/* 一次扫描读回 5 个通道（IN0..IN4；IN5/PA5 已改作 INT 输出）。
   ADC 时钟 = PCLK = 48MHz，单通道 ≈16 个周期 ≈0.4µs，5 通道不到 3µs，轮询足够快。 */
static void adc_sample(void)
{
    if (HAL_ADC_Start(&hadc1) != HAL_OK) return;

    for (uint8_t i = 0; i < SERVO_ADC_CH_NUM; i++) {
        if (HAL_ADC_PollForConversion(&hadc1, 2) != HAL_OK) break;
        uint16_t v = (uint16_t)HAL_ADC_GetValue(&hadc1);
        uint8_t  j = s_adc2joint[i];            /* ★按实物接线映射，不是按扫描顺序 */
        if (j < SERVO_JOINTS) s_j[j].adc = v;
    }
    HAL_ADC_Stop(&hadc1);
}

/* 恢复出厂默认标定。★出厂默认【即视为已标定】（CAL_FLAGS = 全 1）：
   裸板烧写后立刻能看位置、能跑闭环（与旧版本行为一致）；ESP32 下发逐关节真标定后覆盖。
   要回到"必须先标定"的锁死状态，用 CMD2.CAL_RESET（它在调用本函数后清掉 CAL_FLAGS）。 */
static void cal_set_defaults(void)
{
    for (uint8_t j = 0; j < SERVO_JOINTS; j++) {
        s_cal_amin[j]  = SERVO_CAL_ADC_MIN_DEF;
        s_cal_amax[j]  = SERVO_CAL_ADC_MAX_DEF;
        s_cal_damin[j] = SERVO_CAL_DEG_AT_MIN_DEF;
        s_cal_damax[j] = SERVO_CAL_DEG_AT_MAX_DEF;
        s_lim_dmin[j]  = SERVO_LIM_DEG_MIN_DEF;
        s_lim_dmax[j]  = SERVO_LIM_DEG_MAX_DEF;
    }
    s_cal_flags = SERVO_CAL_FLAGS_DEF;
}

/* 读数是否落在该关节的碳膜段内（允许端点反向）。
   ★这是"位置是否可信"的唯一判据：缺口（滑臂离轨）与断线都会落到段外。 */
static bool adc_in_band(uint8_t j, uint16_t adc)
{
    uint16_t lo = s_cal_amin[j];
    uint16_t hi = s_cal_amax[j];
    if (lo > hi) { uint16_t t = lo; lo = hi; hi = t; }
    return (adc >= lo && adc <= hi);
}

/* 逐关节比例式换算：adc → 角度（0.1°）。允许 ADC_MAX < ADC_MIN（电位器装反）。
   注意本函数【不夹紧到软限位】：它只做"碳膜段 ↔ 角度段"的线性映射，
   软限位在 servo_set_target() 里对【目标】生效。 */
static int16_t adc_to_deg_j(uint8_t j, uint16_t adc)
{
    const int32_t amin = (int32_t)s_cal_amin[j];
    const int32_t amax = (int32_t)s_cal_amax[j];
    const int32_t span_adc = amax - amin;
    if (span_adc == 0) return s_cal_damin[j];       /* 退化：整段压成一个点 */

    const int32_t dmin = (int32_t)s_cal_damin[j];
    const int32_t dmax = (int32_t)s_cal_damax[j];

    int32_t d = ((int32_t)adc - amin) * (dmax - dmin) / span_adc + dmin;
    if (d < (int32_t)SERVO_DEG_ABS_MIN) d = (int32_t)SERVO_DEG_ABS_MIN;
    if (d > (int32_t)SERVO_DEG_ABS_MAX) d = (int32_t)SERVO_DEG_ABS_MAX;
    return (int16_t)d;
}

/* 统一入口：只有"标定有效 + 读数在段内"才算位置已知，否则返回 false。
   pos 只在 true 时才有意义 —— 调用方务必用返回值把关。 */
static bool pos_from_adc(uint8_t j, uint16_t adc, int16_t *pos)
{
    if (((s_cal_flags >> j) & 1u) == 0)    return false;   /* 该关节还没标定 */
    if (!adc_in_band(j, adc))              return false;   /* 缺口 / 断线 */
    *pos = adc_to_deg_j(j, adc);
    return true;
}

/* ==================== 硬件：INT 事件输出（PA5） ====================
 *
 * 主机侧从"轮询寄存器"改为"等中断"：从机一有事件就把 INT 拉低，
 * 主机在 GPIO 中断里读 INT_REASON(0xCD) → 只读相关寄存器 → 写 INT_CLEAR(0xCE) 清位。
 *
 * ★置位只发生在主循环上下文（control_step / servo_app_loop / servo_app_init），
 *   清位只发生在 I2C ISR —— 所以置位用 PRIMASK 临界区保护，清位天然原子。
 * ★事件锁存：置位后一直保持有效电平，直到主机清位；只要还有未清的位就不释放，
 *   主机不会因为"来不及处理"而丢事件。
 */
#if SERVO_INT_ENABLE

#define INT_PORT    GPIOA
#define INT_PIN     ((uint16_t)(1u << SERVO_INT_GPIO_PIN))

#if SERVO_INT_OPEN_DRAIN && !SERVO_INT_ACTIVE_LOW
#error "开漏只能拉低：要高有效就必须用推挽（SERVO_INT_OPEN_DRAIN = 0）"
#endif

#if SERVO_INT_ACTIVE_LOW
#define INT_LEVEL_ACTIVE   GPIO_PIN_RESET
#define INT_LEVEL_IDLE     GPIO_PIN_SET
#else
#define INT_LEVEL_ACTIVE   GPIO_PIN_SET
#define INT_LEVEL_IDLE     GPIO_PIN_RESET
#endif

/* 有"已使能且未清"的事件 → 输出有效电平；否则释放到无效电平 */
static void int_pin_update(void)
{
    HAL_GPIO_WritePin(INT_PORT, INT_PIN,
                      (s_int_reason & s_int_cfg) ? INT_LEVEL_ACTIVE : INT_LEVEL_IDLE);
}

static void int_hw_init(void)
{
    GPIO_InitTypeDef g = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* ★先把输出锁存器写成"无效"电平，再切输出模式：
       锁存器复位值是 0，在低有效配置下那正好是【有效电平】—— 切过去的一瞬间
       主机会收到一个没有任何事件来源的假中断。 */
    HAL_GPIO_WritePin(INT_PORT, INT_PIN, INT_LEVEL_IDLE);

    g.Pin   = INT_PIN;
#if SERVO_INT_OPEN_DRAIN
    g.Mode  = GPIO_MODE_OUTPUT_OD;      /* 拉低 = 有效；释放后由主机侧上拉拉高 */
#else
    g.Mode  = GPIO_MODE_OUTPUT_PP;
#endif
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(INT_PORT, &g);

    s_regmap[SERVO_REG_INT_CFG] = s_int_cfg;
    int_pin_update();       /* 把 init 期间攒下的事件（如 FAULT）立刻反映出来 */
}

#else   /* SERVO_INT_ENABLE == 0：该脚保持未用，事件机照常记录（便于调试器观察） */

static void int_pin_update(void) { }
static void int_hw_init(void) { }

#endif  /* SERVO_INT_ENABLE */

/* 置位事件（★只在主循环上下文调用）。
   临界区保护：I2C ISR（优先级 0）会在 "s_int_reason |= bit" 的读-改-写中间插进来清位，
   不保护就会把主机的"清"覆盖回"置"。用 PRIMASK 保存/恢复，不破坏调用者的中断状态。 */
static void int_event(uint8_t bit)
{
    if ((s_int_cfg & bit) == 0) return;     /* 该事件被主机屏蔽 */

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_int_reason |= bit;
    s_regmap[SERVO_REG_INT_REASON] = s_int_reason;
    __set_PRIMASK(primask);

    int_pin_update();
}

/* 清事件位（由 I2C ISR 在收到 INT_CLEAR 时调用）。
   清完若已无待处理事件，INT 立即回到无效电平 —— 主机靠这个下降/上升沿区分"还有事"。 */
static void int_clear(uint8_t bits)
{
    s_int_reason &= (uint8_t)~bits;
    s_regmap[SERVO_REG_INT_REASON] = s_int_reason;
    int_pin_update();
}

/* ==================== 硬件：2ms 时基（TIM17） ==================== */

static void tim17_hw_init(void)
{
    __HAL_RCC_TIM17_CLK_ENABLE();

    /* 48MHz / 48000 = 1kHz；ARR = 1 → 每 2 个计数溢出一次 = 2ms */
    htim17.Init.Prescaler = 48000 - 1;
    htim17.Init.Period    = SERVO_CTRL_MS - 1;
    __HAL_TIM_SET_PRESCALER(&htim17, 48000 - 1);
    __HAL_TIM_SET_AUTORELOAD(&htim17, SERVO_CTRL_MS - 1);
    __HAL_TIM_SET_COUNTER(&htim17, 0);

    /* ★ 不用 HAL_TIM_Base_Start_IT：它带状态机检查（State 必须 READY），
       STOP 唤醒后重复调用可能静默失败 → 2ms 节拍丢失 → 舵机停摆。
       直接操作寄存器最稳，也不用关心 HAL 的内部状态。 */
    __HAL_TIM_SET_COUNTER(&htim17, 0);
    __HAL_TIM_CLEAR_FLAG(&htim17, TIM_FLAG_UPDATE);
    __HAL_TIM_ENABLE_IT(&htim17, TIM_IT_UPDATE);
    __HAL_TIM_ENABLE(&htim17);

    HAL_NVIC_SetPriority(TIM17_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM17_IRQn);
}

/* ==================== 硬件：I2C1 从机 ==================== */

static void i2c_pins_af(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    g.Mode      = GPIO_MODE_AF_OD;
    g.Pull      = GPIO_PULLUP;          /* 外部已有 4.7k 上拉，这里只是兜底 */
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF6_I2C;

    g.Pin = GPIO_PIN_12;                /* PA12 = I2C1_SDA */
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_6;                 /* PB6  = I2C1_SCL */
    HAL_GPIO_Init(GPIOB, &g);
}

/* I2C 两脚置高阻（释放总线）。
   ★不只进 STOP 要用：总线卡死自恢复也必须先把脚放开，SDA 才会回到高电平。
     所以这里不放在 SERVO_SLEEP_ENABLE 里。 */
static void i2c_pins_highz(void)
{
    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_NOPULL;

    g.Pin = GPIO_PIN_12;
    HAL_GPIO_Init(GPIOA, &g);
    g.Pin = GPIO_PIN_6;
    HAL_GPIO_Init(GPIOB, &g);
}

/* 把 I2C 从机整个"摘下来再挂回去"：
   关中断 → 关外设 → 引脚高阻（释放 SDA/SCL）→ 重新初始化。
   用于两处：进 STOP 前的最后释放、以及总线 BUSY 卡死后的自恢复。 */
static void i2c_release_and_reinit(void)
{
    I2C1->CR2 &= ~(I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN | I2C_CR2_ITERREN);
    I2C1->CR1 &= ~I2C_CR1_PE;

    /* 先放脚：如果此刻正在驱动 SDA=0，放成输入后由上拉把它拉回高电平 */
    i2c_pins_highz();
    HAL_Delay(1);

    i2c_hw_init();
}

/* 总线卡死时的统一恢复动作：先试"放手 + 重挂"，连续 N 次无效就整片复位。
 *
 * ★为什么"放手 1ms"经常救不回来：主机完成一次 START+ADDR+ACK+STOP 需要 >1ms 的
 *   干净窗口。只要重挂之后某个未清的中断又抢着把一位 0 打出去，总线就永远是"忙"，
 *   主机 probe 全部 timeout —— 屏幕（触摸）、舵机、电量一起失效，而软件看门狗
 *   每 100/200ms 跑一遍也毫无作用。这正是现场"必须手按驱动板复位键"的机理。
 * ★NVIC_SystemReset() 把外设状态机 / GPIO / 中断全部归零，与按复位键等效。
 *   代价很小：标定由 ESP32 的 NVS 自动补发（v1.6），复位约 20ms 不可用，
 *   复位原因会记在 FAULT bit7（SERVO_FT_SW_RESET）让主机看见。 */
static void i2c_recover_or_reset(void)
{
    i2c_release_and_reinit();

    if (s_i2c_recover_tries < 0xFFu) s_i2c_recover_tries++;

    if (s_i2c_recover_tries >= SERVO_I2C_RESET_AFTER) {
        /* 复位前把欠的电喂上，免得死在 NVIC_SystemReset 里（虽然不该发生） */
        NVIC_SystemReset();     /* 不返回 */
    }
}

static void i2c_hw_init(void)
{
    __HAL_RCC_I2C_CLK_ENABLE();

    /* ★切 AF 之前先把两脚输出锁存器写 1。
       STM32 在 AF 模式下、外设尚未使能（PE=0）时，引脚电平由 ODR 决定；
       ODR=0 就会在"上电唤醒 / 重新挂 I2C"的瞬间把 SCL/SDA 拉低 ——
       主机侧 probe 直接 timeout，而它发的 9 个恢复脉冲也发不出去
       （脉冲的前提是 SCL 能被拉高）。
       日志实证：上电 107ms 后 SCL 仍为 0，随后整条总线锁死。 */
    GPIOB->BSRR = GPIO_PIN_6;      /* SCL = 1（开漏，写 1 = 释放） */
    GPIOA->BSRR = GPIO_PIN_12;     /* SDA = 1 */

    i2c_pins_af();

    hi2c1.Instance          = I2C1;
    hi2c1.Init.ClockSpeed   = 100000;
    hi2c1.Init.DutyCycle    = I2C_DUTYCYCLE_2;
    /* ★ 必须写"地址 << 1"：PY32 的 HAL_I2C_Init 是
         MODIFY_REG(OAR1, I2C_OAR1_ADD1_7, OwnAddress1)
       它【不做移位】，直接把入参塞进 ADD[7:1]。
       Studio 默认填的 0xA0 会变成 7 位地址 0x50 —— 不是我们要的 0x10。 */
    hi2c1.Init.OwnAddress1     = SERVO_I2C_OAR_VALUE;      /* 0x10 << 1 = 0x20 */
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;    /* 允许时钟拉伸 */
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
        /* 不再 Error_Handler()（那会让整块板子静默趴死）。
           记下故障位后返回：至少 PWM/ADC/闭环还能跑，调试器也能看 s_fault。
           注意这一步失败时 ESP32 读不到 FAULT（总线上没人应答），只能靠调试器。 */
        servo_fault(SERVO_FT_I2C_INIT);
        return;
    }

    /* 从机不走 HAL 的 listen 状态机，自己用裸中断驱动（时序完全可控）。
       使能：EVT（ADDR/RXNE/TXE/STOPF）+ BUF + ERR（AF/BERR） */
    s_i2c_rx_idx = 0;
    s_i2c_reg    = 0;
    I2C1->CR2 |= (I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN | I2C_CR2_ITERREN);
    I2C1->CR1 |= I2C_CR1_ACK;

    HAL_NVIC_SetPriority(I2C1_IRQn, 0, 0);   /* 从机不能丢字节 → 最高优先级 */
    HAL_NVIC_EnableIRQ(I2C1_IRQn);
}

/* ==================== 硬件：EXTI（5V 有无） ==================== */

static void exti_hw_init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* ★ 文档要求【双边沿】：上升沿 = 5V 来了（唤醒），下降沿 = 5V 走了（该睡）。
       Studio 生成的是 GPIO_MODE_IT_RISING，这里必须纠正。 */
    g.Pin  = PIN_5V_SENSE;
    g.Mode = GPIO_MODE_IT_RISING_FALLING;
    g.Pull = GPIO_NOPULL;              /* 外部 100k/120k 分压已有确定电平 */
    HAL_GPIO_Init(GPIOA, &g);

    __HAL_GPIO_EXTI_CLEAR_IT(PIN_5V_SENSE);

    HAL_NVIC_SetPriority(EXTI4_15_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(EXTI4_15_IRQn);
}

/* ==================== 位置闭环 + 堵转 ==================== */

static void servo_set_target(uint8_t j, int16_t deg100)
{
    if (j >= SERVO_JOINTS) return;

    /* ★逐关节软限位（0.1°）—— 取代原来的全局 ±90°。
       行程由标定决定，且必须避开电位器缺口（见 servo_app.h 的"位置标定"）。 */
    if (deg100 < s_lim_dmin[j]) deg100 = s_lim_dmin[j];
    if (deg100 > s_lim_dmax[j]) deg100 = s_lim_dmax[j];

#if SERVO_BAND_CLAMP_ENABLE
    /* ★硬夹紧到碳膜段安全区（v1.6）：软限位是"人设的"，出厂默认 0/360 等于不设防；
       目标一旦越过碳膜端点，滑臂就进缺口 → POS_VALID=0 → 断力卡死，只能手拨。
       这里按【标定的 ADC 段】换算出的角度区间再夹一道（两端各内缩），
       即使软限位忘了标，也进不了缺口。 */
    {
        const int32_t d0 = (int32_t)s_cal_damin[j];
        const int32_t d1 = (int32_t)s_cal_damax[j];
        int32_t lo = (d0 < d1) ? d0 : d1;
        int32_t hi = (d0 < d1) ? d1 : d0;
        lo += SERVO_BAND_MARGIN_DEG;
        hi -= SERVO_BAND_MARGIN_DEG;
        if (lo > hi) { lo = (d0 + d1) / 2; hi = lo; }   /* 段太窄：只留中点 */
        if (deg100 < lo) deg100 = (int16_t)lo;
        if (deg100 > hi) deg100 = (int16_t)hi;
    }
#endif

    if (s_j[j].open_ms) openduty_stop(j);   /* 来新目标就退出开环测试（回到正常闭环） */

    s_j[j].target  = deg100;
    s_j[j].integ   = 0;
    s_j[j].mask_ms = SERVO_STALL_MASK_MS;   /* 新目标 → 重新开始启动屏蔽窗口 */
    s_j[j].win_ms  = 0;
    s_j[j].stall   = 0;                     /* 新目标 → 清除堵转，允许重试 */

    /* 把夹紧后的真实目标写回寄存器区：主机读 0x10.. 看到的就是生效值，
       不必在"命令没生效"和"被夹住了"之间反复怀疑。 */
    {
        const uint8_t off = (uint8_t)(SERVO_REG_TARGET_BASE + j * 2);
        s_regmap[off]     = (uint8_t)((uint16_t)deg100 & 0xFFu);
        s_regmap[off + 1] = (uint8_t)(((uint16_t)deg100 >> 8) & 0xFFu);
    }
}

#if SERVO_ESCAPE_ENABLE
static uint16_t s_esc_ms[SERVO_JOINTS];     /* 本次逃逸已持续时间 */
static uint16_t s_esc_cool[SERVO_JOINTS];   /* 冷却剩余时间 */

/* 缺口逃逸：pos_bad 时返回方向性占空比（0 = 不动）。
   判据只用两样东西 ——【最后一次可信位置】和【读数落在段外的哪一侧】。
   段外那个 ADC 值本身是垃圾（滑臂离轨后可能是 0，也可能是 4095），只用来判方向，
   绝不用来算角度。
   ★中段丢读数（断线 / 电位器失电）方向未知，一律不动 —— 那正是旧版"贴轨逃逸"
     顶着机械限位硬冲一段的来源，也是"设了目标不动、动一下就报堵转"的来源。 */
static int16_t escape_duty(uint8_t j, uint16_t adc)
{
    if (s_esc_cool[j]) {
        s_esc_cool[j] = (s_esc_cool[j] > SERVO_CTRL_MS)
                        ? (uint16_t)(s_esc_cool[j] - SERVO_CTRL_MS) : 0;
        return 0;
    }
    if (((s_cal_flags >> j) & 1u) == 0) return 0;   /* 没标定：不知道段在哪 */

    uint16_t alo = s_cal_amin[j];
    uint16_t ahi = s_cal_amax[j];
    if (alo > ahi) { const uint16_t t = alo; alo = ahi; ahi = t; }

    const int32_t d0 = (int32_t)s_cal_damin[j];
    const int32_t d1 = (int32_t)s_cal_damax[j];
    const int32_t lo_deg = (d0 < d1) ? d0 : d1;
    const int32_t hi_deg = (d0 < d1) ? d1 : d0;

    int16_t dir = 0;
    if ((int32_t)s_j[j].pos >= hi_deg - SERVO_ESCAPE_NEAR_DEG) {
        if (adc > ahi) dir = -1;        /* 从高端越界：往回（减角度）拉 */
    } else if ((int32_t)s_j[j].pos <= lo_deg + SERVO_ESCAPE_NEAR_DEG) {
        if (adc < alo) dir = +1;        /* 从低端越界：往回（增角度）拉 */
    }
    if (dir == 0) return 0;             /* 方向不可判定 → 保持断力（安全） */

    if (s_esc_ms[j] >= SERVO_ESCAPE_MS) {   /* 超时：放手，别顶着机械限位硬冲 */
        s_esc_ms[j]   = 0;
        s_esc_cool[j] = SERVO_ESCAPE_RETRY_MS;
        return 0;
    }
    s_esc_ms[j] = (uint16_t)(s_esc_ms[j] + SERVO_CTRL_MS);

    return (int16_t)(dir * (int32_t)(SERVO_DUTY_MAX * SERVO_ESCAPE_DUTY_PCT / 100));
}
#endif  /* SERVO_ESCAPE_ENABLE */

static void control_step(void)
{
    adc_sample();

    /* ---- 位置有效性边沿 → INT 事件 ----
       在各分支改写 pos_bad 之前，先拿上一拍快照比较（滞后一拍 = 2ms，无关紧要）；
       这样不管后面从哪个分支 continue 掉，边沿都跑不掉。 */
    for (uint8_t j = 0; j < SERVO_JOINTS; j++) {
        if (s_bad_prev[j] != s_j[j].pos_bad) {
            s_bad_prev[j] = s_j[j].pos_bad;
            int_event(s_j[j].pos_bad ? SERVO_INT_POS_LOST : SERVO_INT_POS_BACK);
        }
    }

    const uint32_t duty_thr_fast = (uint32_t)SERVO_DUTY_MAX * SERVO_STALL_DUTY_PCT / 100;
    const uint32_t duty_thr_slow = (uint32_t)SERVO_DUTY_MAX * SERVO_STUCK_DUTY_PCT / 100;

    /* ---- 上电静默期：全部关节都"在碳膜段内且稳定"就提前放开，否则等 SERVO_BOOT_QUIET_MS 兜底 ---- */
    if (s_quiet_ms) {
        bool all_ok = true;
        for (uint8_t j = 0; j < SERVO_JOINTS; j++) {
            if (s_j[j].stable_n < SERVO_BOOT_STABLE_N) { all_ok = false; break; }
        }
        if (all_ok) {
            s_quiet_ms = 0;
            /* 放开瞬间把目标同步为当前位置 → 首帧误差为 0，绝不猛冲 */
            for (uint8_t j = 0; j < SERVO_JOINTS; j++) {
                int16_t p;
                if (pos_from_adc(j, s_j[j].adc, &p)) {
                    s_j[j].pos    = p;
                    s_j[j].target = p;
                }
                s_j[j].integ  = 0;
                s_j[j].win_ms = 0;
            }
        } else {
            s_quiet_ms = (s_quiet_ms > SERVO_CTRL_MS) ? (uint16_t)(s_quiet_ms - SERVO_CTRL_MS) : 0;
        }
    }

    /* ★5V_SENSE = 低：电机没有力矩来源。
       此时闭环照跑只会把积分推到饱和，并在"重新上电"的瞬间以满占空比冲击 ——
       5 路 H 桥同时启动的浪涌会把 3V3 拖塌，PY32 的 I2C 从机随之卡死、钳住 SCL，
       主机侧 probe 全部 timeout。2026-10-20 实测："关闭舵机"6 秒后"开启舵机"
       就是这么掉线的（断 5V 期间读数一直正常，死在重新上电那一刻）。
       所以这里【只采样、不输出】：目标持续同步为当前位置，上电瞬间误差为 0，
       不需要等主机握手、也不依赖主机是否记得先发 CMD_SLEEP。 */
    if (!s_5v_present) {
        for (uint8_t j = 0; j < SERVO_JOINTS; j++) {
            int16_t p;
            if (pos_from_adc(j, s_j[j].adc, &p)) {
                s_j[j].pos     = p;
                s_j[j].pos_bad = 0;
            }
            s_j[j].target   = s_j[j].pos;   /* 断电期间被手拨过也没关系：跟着走 */
            s_j[j].integ    = 0;
            s_j[j].win_ms   = 0;
            s_j[j].stall    = 0;
            motor_out(j, 0);                /* 明确驱动到 0（不是高阻，见文件头纪律 2） */
        }
        regmap_refresh();                   /* 主机仍会读 P/T/STATUS：让它们反映真实位置 */
        return;
    }

    for (uint8_t j = 0; j < SERVO_JOINTS; j++) {
        joint_t *jo = &s_j[j];

        /* ---- 采样稳定性（静默期能否提前放开的唯一判据）----
           "可信" = 读数落在该关节的标定碳膜段内（缺口/断线都不算）；
           "稳定" = 与上次采样差 ≤ Δ。 */
        uint16_t d = (jo->adc > s_prev_adc[j]) ? (uint16_t)(jo->adc - s_prev_adc[j])
                                               : (uint16_t)(s_prev_adc[j] - jo->adc);
        s_prev_adc[j] = jo->adc;
        if (((s_cal_flags >> j) & 1u) && adc_in_band(j, jo->adc) &&
            d <= SERVO_BOOT_STABLE_DELTA) {
            if (jo->stable_n < 255) jo->stable_n++;
        } else {
            jo->stable_n = 0;
        }

        /* ---- 位置解算：只有"已标定 + 读数落在本关节碳膜段内"才算位置已知 ----
           ★ 段外（缺口 / 滑臂断线 / 电位器没供电）或该关节未标定 ⇒ pos_bad = 1，
             此时【保持上次已知的 pos 不动】：拿垃圾读数去闭环只会满占空比乱冲，
             位置可不可信由 POS_VALID(0xCB) 与 STATUS.POS_UNKNOWN 单独上报。
             读数回到有效区后下一拍自然恢复，无需任何清除动作。 */
        int16_t p;
        if (pos_from_adc(j, jo->adc, &p)) {
            jo->pos     = p;
            jo->pos_bad = 0;
#if SERVO_ESCAPE_ENABLE
            s_esc_ms[j]   = 0;      /* 已回到碳膜段：清逃逸状态 */
            s_esc_cool[j] = 0;
#endif
        } else {
            jo->pos_bad = 1;
        }

        /* ① 开环测试最优先：完全绕过位置门控 / 死区 / 堵转（方向掩码仍生效，
              所以它测的就是"实际接线方向"）。位置照常回读 —— 有没有动一目了然。 */
        if (jo->open_ms) {
            jo->open_ms = (jo->open_ms > SERVO_CTRL_MS) ? (uint16_t)(jo->open_ms - SERVO_CTRL_MS) : 0;
            jo->pos     = adc_to_deg_j(j, jo->adc);   /* 开环仅供目视，不做可信性门控 */
            if (jo->open_ms == 0) {
                openduty_stop(j);
                motor_out(j, 0);
                int_event(SERVO_INT_OPL_DONE);   /* 到点自动结束（手动写 0 不报） */
            } else {
                motor_out(j, jo->open_duty);
            }
            continue;
        }

        /* ② 上电静默期：输出恒 0，且目标持续跟随实测位置 → 放开时首帧误差为 0 */
        if (s_quiet_ms) {
            jo->target = jo->pos;
            jo->integ  = 0;
            jo->win_ms = 0;
            motor_out(j, 0);
            continue;
        }

        /* ③ ★位置未知门控★（v1.2 取代旧的"贴轨逃逸"）
              读数落在标定碳膜段之外（滑臂离轨 / 断线 / 电位器失电）或该关节未标定
              ⇒ 切断输出、清积分、不判堵转；等读数回到有效区自动恢复闭环。
              旧实现按"贴轨"给限时限幅逃逸输出，遇到 <20 的断线读数照样硬顶一段 ——
              那正是现场"设了目标不动、动一段就报堵转"的来源。 */
        if (jo->pos_bad) {
            jo->integ   = 0;
            jo->win_ms  = 0;
            jo->stall   = 0;                    /* 位置不可信 ⇒ 不保留堵转判定 */
            jo->at_target = 0;                  /* 恢复后重新"到位"才再报事件 */
            jo->mask_ms = SERVO_STALL_MASK_MS;  /* 恢复后给一个干净的启动屏蔽窗口 */
#if SERVO_ESCAPE_ENABLE
            /* ★缺口逃逸（v1.6）：不再一律断力。滑臂越过端点后，若最后可信位置
               贴着那一端、且段外读数确实在同一侧，就给限幅限时的反向蠕动把它拉回来；
               方向不可判定（断线/失电/中段）时 escape_duty() 返回 0，与老版本一致。 */
            motor_out(j, escape_duty(j, jo->adc));
#else
            motor_out(j, 0);
#endif
            continue;
        }

        /* ④ 正常闭环：位置可信才走到这里 */
        if (jo->mask_ms) {
            jo->mask_ms = (jo->mask_ms > SERVO_CTRL_MS) ? (uint16_t)(jo->mask_ms - SERVO_CTRL_MS) : 0;
            jo->win_ms  = 0;
        }

        if (jo->stall) {            /* 已判堵转：输出保持切断，等新目标 */
            motor_out(j, 0);
            continue;
        }

        int32_t err = (int32_t)jo->target - (int32_t)jo->pos;
        int32_t duty;

        if (err > -(int32_t)SERVO_DEADBAND && err < (int32_t)SERVO_DEADBAND) {
            duty       = 0;
            jo->integ  = 0;
            jo->win_ms = 0;
            /* 进入死区 = 到位：只在边沿报一次，避免主机每 2ms 被同一个事件唤醒 */
            if (!jo->at_target) {
                jo->at_target = 1;
                int_event(SERVO_INT_AT_TARGET);
            }
        } else {
            jo->at_target = 0;
            jo->integ += err;
            if (jo->integ >  SERVO_PID_I_LIMIT) jo->integ =  SERVO_PID_I_LIMIT;
            if (jo->integ < -SERVO_PID_I_LIMIT) jo->integ = -SERVO_PID_I_LIMIT;

            duty = err * SERVO_PID_KP_NUM / SERVO_PID_KP_DEN
                 + jo->integ * SERVO_PID_KI_NUM / SERVO_PID_KI_DEN;

            /* 输出饱和时回退积分（anti-windup，文档 §2.6 要求"谨慎用 I"） */
            if (duty > SERVO_DUTY_MAX) {
                duty = SERVO_DUTY_MAX;
                jo->integ -= err;
            } else if (duty < -SERVO_DUTY_MAX) {
                duty = -SERVO_DUTY_MAX;
                jo->integ -= err;
            }
        }

        motor_out(j, duty);

        /* ---- 堵转判定：只看"位置不跟随"（已定方案 A，无电流采样） ----
           条件：① 屏蔽窗口已过 ② 误差超死区 ③ 确实在使劲（≥90% 走①硬顶 / ≥10% 走②慢顶）
                 ④ 窗口内 |err| 下降不足 2°  → 判堵转，并"松开"（目标同步为当前位置 + 切输出） */
        int32_t aerr  = (err < 0) ? -err : err;
        int32_t aduty = (duty < 0) ? -duty : duty;

        /* 两级窗口：够 90% 满载走 ① 硬顶 500ms，否则走 ② 慢顶 2000ms。
           慢顶专治推杆顶到机械限位后 PI 停在 40%~50%、永远够不到 90% 的长期通电。 */
        const uint16_t win = ((uint32_t)aduty >= duty_thr_fast) ? SERVO_STALL_WIN_MS
                                                                : SERVO_STUCK_WIN_MS;

        if (jo->mask_ms == 0 && aerr > (int32_t)SERVO_DEADBAND &&
            (uint32_t)aduty >= duty_thr_slow) {
            if (jo->win_ms == 0) {
                jo->err_ref = (int16_t)aerr;
                jo->win_ms  = SERVO_CTRL_MS;
            } else {
                jo->win_ms = (uint16_t)(jo->win_ms + SERVO_CTRL_MS);
                if (jo->win_ms >= win) {
                    if (aerr > (int32_t)jo->err_ref - (int32_t)SERVO_STALL_PROGRESS) {
                        jo->stall = 1;
                        jo->stall_cnt++;
                        int_event(SERVO_INT_STALL);     /* 主机不必轮询 0x00/0x30 */
                        /* ★松开：先把目标同步为当前位置（误差归 0），再切断输出。
                           顶到限位时误差会一直留着，若只切输出、之后被 svo clr
                           放行，就会拿残余误差再冲一次 —— 同步之后就不会了。 */
                        jo->target = jo->pos;
                        jo->integ  = 0;
                        motor_out(j, 0);        /* ★切断到明确低电平 */
                    }
                    jo->win_ms = 0;
                }
            }
        } else {
            jo->win_ms = 0;
        }
    }

    regmap_refresh();
}

/* ==================== 寄存器文件 ==================== */

/* 标定块 6 组基址（0x70/0x80/0x90/0xA0/0xB0/0xC0），每组 SERVO_JOINTS×2 字节。
   顺序与头文件的 *_BASE 定义一致：ADC_MIN, ADC_MAX, DEG_AT_MIN, DEG_AT_MAX, LIM_MIN, LIM_MAX。
   regmap 回填与寄存器写入共用本表 —— 保证"读回值 == 单一真相 s_cal_*[]"。 */
static const uint8_t s_cal_base[6] = {
    SERVO_REG_CAL_ADC_MIN_BASE,    SERVO_REG_CAL_ADC_MAX_BASE,
    SERVO_REG_CAL_DEG_AT_MIN_BASE, SERVO_REG_CAL_DEG_AT_MAX_BASE,
    SERVO_REG_LIM_DEG_MIN_BASE,    SERVO_REG_LIM_DEG_MAX_BASE,
};

static void regmap_refresh(void)
{
    uint8_t st = 0;
    if (s_inited)     st |= SERVO_ST_INITED;
    if (s_5v_present) st |= SERVO_ST_5V_SENSE;

    uint8_t pv = 0;
    for (uint8_t j = 0; j < SERVO_JOINTS; j++) {
        if (s_j[j].stall) st |= (uint8_t)(1u << (SERVO_ST_STALL_SHIFT + j));
        if (s_j[j].pos_bad) st |= SERVO_ST_POS_UNKNOWN;   /* bit7：至少一路位置未知 */
        else                pv |= (uint8_t)(1u << j);     /* bit n = 关节 n 位置可信 */

        uint8_t b = (uint8_t)(SERVO_REG_POS_BASE + j * 2);
        s_regmap[b]     = (uint8_t)(s_j[j].pos & 0xFF);
        s_regmap[b + 1] = (uint8_t)((s_j[j].pos >> 8) & 0xFF);

        b = (uint8_t)(SERVO_REG_STALL_BASE + j * 2);
        s_regmap[b]     = (uint8_t)(s_j[j].stall_cnt & 0xFF);
        s_regmap[b + 1] = (uint8_t)((s_j[j].stall_cnt >> 8) & 0xFF);

        b = (uint8_t)(SERVO_REG_ADC_BASE + j * 2);
        s_regmap[b]     = (uint8_t)(s_j[j].adc & 0xFF);
        s_regmap[b + 1] = (uint8_t)((s_j[j].adc >> 8) & 0xFF);

        b = (uint8_t)(SERVO_REG_DUTY_BASE + j * 2);
        s_regmap[b]     = (uint8_t)((uint16_t)s_j[j].duty_out & 0xFF);
        s_regmap[b + 1] = (uint8_t)(((uint16_t)s_j[j].duty_out >> 8) & 0xFF);
    }

    /* ---- 标定块回填（0x70..0xC9 / 0xCA）----
       单一真相是 s_cal_*[] 数组：CAL_RESET 或默认值变化后读回值必须跟着变，
       否则 ESP32 会读到自己刚写进去、但已被从机重置过的"影子值"。 */
    for (uint8_t j = 0; j < SERVO_JOINTS; j++) {
        uint16_t v[6];
        v[0] = s_cal_amin[j];
        v[1] = s_cal_amax[j];
        v[2] = (uint16_t)s_cal_damin[j];
        v[3] = (uint16_t)s_cal_damax[j];
        v[4] = (uint16_t)s_lim_dmin[j];
        v[5] = (uint16_t)s_lim_dmax[j];
        for (uint8_t g = 0; g < 6; g++) {
            uint8_t b = (uint8_t)(s_cal_base[g] + j * 2);
            s_regmap[b]     = (uint8_t)(v[g] & 0xFF);
            s_regmap[b + 1] = (uint8_t)((v[g] >> 8) & 0xFF);
        }
    }
    s_regmap[SERVO_REG_CAL_FLAGS] = s_cal_flags;

    s_regmap[SERVO_REG_POS_VALID] = pv;            /* 0xCB：bit n = 关节 n 位置可信 */
    s_regmap[SERVO_REG_STATUS]   = st;
    s_regmap[SERVO_REG_VERSION]  = SERVO_FW_VERSION;
    s_regmap[SERVO_REG_FAULT]    = s_fault;
    s_regmap[SERVO_REG_DIR_MASK] = s_dir_mask;
    s_regmap[SERVO_REG_OPL_MS]   = s_opl_ms;
    s_regmap[SERVO_REG_INT_CFG]  = s_int_cfg;
    /* ★INT_REASON(0xCD) 不在这里回填：它由 int_event()/int_clear() 独占维护，
       周期性回填会在"ISR 刚清位"和"主循环写回旧值"之间产生假事件。 */
}

static uint8_t i2c_reg_read(uint8_t reg)
{
    if (reg >= SERVO_REG_SPACE) return 0;
    return s_regmap[reg];
}

static void i2c_reg_write(uint8_t reg, uint8_t val)
{
    if (reg >= SERVO_REG_SPACE) return;

    /* ---- TARGET 区（0x10..）：只写半字不可用，收到任一字节都按当前 2 字节解析。
           ESP32 侧一次写 2 字节（低→高），高字节到达时目标即生效。 ---- */
    if (reg >= SERVO_REG_TARGET_BASE &&
        reg < (SERVO_REG_TARGET_BASE + SERVO_JOINTS * 2)) {
        s_regmap[reg] = val;
        uint8_t j   = (uint8_t)((reg - SERVO_REG_TARGET_BASE) / 2);
        uint8_t off = (uint8_t)(SERVO_REG_TARGET_BASE + j * 2);
        int16_t t   = (int16_t)((uint16_t)s_regmap[off] |
                                ((uint16_t)s_regmap[off + 1] << 8));
        servo_set_target(j, t);
        return;
    }

    /* ---- STALL 区（0x30..）：写 0 清除该关节堵转标志与计数 ---- */
    if (reg >= SERVO_REG_STALL_BASE &&
        reg < (SERVO_REG_STALL_BASE + SERVO_JOINTS * 2)) {
        s_regmap[reg] = val;
        if (((reg - SERVO_REG_STALL_BASE) % 2) == 0) {
            uint8_t j = (uint8_t)((reg - SERVO_REG_STALL_BASE) / 2);
            uint16_t v = (uint16_t)((uint16_t)s_regmap[reg] |
                                    ((uint16_t)s_regmap[reg + 1] << 8));
            if (v == 0) {
                s_j[j].stall     = 0;
                s_j[j].stall_cnt = 0;
                s_j[j].mask_ms   = SERVO_STALL_MASK_MS;   /* 重新给一次启动窗口 */
                s_j[j].win_ms    = 0;
            }
        }
        return;
    }

    /* ---- OPENDUTY 区（0x50..）：写非 0 = 启动该关节的开环测试 ---- */
    if (reg >= SERVO_REG_OPENDUTY_BASE &&
        reg < (SERVO_REG_OPENDUTY_BASE + SERVO_JOINTS * 2)) {
        s_regmap[reg] = val;
        uint8_t j   = (uint8_t)((reg - SERVO_REG_OPENDUTY_BASE) / 2);
        uint8_t off = (uint8_t)(SERVO_REG_OPENDUTY_BASE + j * 2);
        int16_t v   = (int16_t)((uint16_t)s_regmap[off] |
                                ((uint16_t)s_regmap[off + 1] << 8));

        if (v >  (int16_t)SERVO_DUTY_MAX) v =  (int16_t)SERVO_DUTY_MAX;
        if (v < -(int16_t)SERVO_DUTY_MAX) v = -(int16_t)SERVO_DUTY_MAX;

        if (v == 0) {
            openduty_stop(j);
            motor_out(j, 0);
        } else {
            s_j[j].open_duty = v;
            s_j[j].open_ms   = (uint16_t)(s_opl_ms * 100);   /* 到点自动回 0，见 control_step */
            s_regmap[off]     = (uint8_t)((uint16_t)v & 0xFF);
            s_regmap[off + 1] = (uint8_t)(((uint16_t)v >> 8) & 0xFF);
        }
        return;
    }

    /* ---- 标定块（0x70..0xC9）：6 组 × 5 关节，uint16 小端 ----
           ★与 TARGET 区同策略：收到任一字节都按当前 2 字节重算并落到 s_cal_*[]，
             最后一个字节到达时值一定是完整的（中间态最多影响一拍位置判定）。
             ADC 码夹到 0..4095；角度按 int16 解释（adc_to_deg_j 内部还有一路夹紧）。
             ★LIM_MIN 请保证 ≤ LIM_MAX：对反序输入，夹紧逻辑安全但不直观。 */
    for (uint8_t g = 0; g < 6; g++) {
        uint8_t base = s_cal_base[g];
        if (reg < base || reg >= (uint8_t)(base + SERVO_JOINTS * 2)) continue;

        s_regmap[reg] = val;
        uint8_t  j   = (uint8_t)((reg - base) / 2);
        uint8_t  off = (uint8_t)(base + j * 2);
        uint16_t v   = (uint16_t)((uint16_t)s_regmap[off] |
                                  ((uint16_t)s_regmap[off + 1] << 8));

        switch (g) {
        case 0:  s_cal_amin[j]  = (v > 4095u) ? 4095u : v;  break;
        case 1:  s_cal_amax[j]  = (v > 4095u) ? 4095u : v;  break;
        case 2:  s_cal_damin[j] = (int16_t)v;               break;
        case 3:  s_cal_damax[j] = (int16_t)v;               break;
        case 4:  s_lim_dmin[j]  = (int16_t)v;               break;
        default: s_lim_dmax[j]  = (int16_t)v;               break;
        }

        /* 标定一变，该关节上一拍的位置结论立即作废，等下一拍重算 */
        s_j[j].pos_bad = 1;
        s_j[j].integ   = 0;
        return;
    }

    /* ---- CAL_FLAGS（0xCA）：bit0..4 = 该关节标定有效 ---- */
    if (reg == SERVO_REG_CAL_FLAGS) {
        s_cal_flags   = (uint8_t)(val & (uint8_t)((1u << SERVO_JOINTS) - 1u));
        s_regmap[reg] = s_cal_flags;
        return;
    }

    /* ---- CMD2（0xCC）：CAL_RESET / RESYNC ----
           ★只在这里记请求，真正动手放主循环：RESYNC 要重读 ADC，
             而 HAL_ADC_PollForConversion 会阻塞、且不能与主循环重入。 */
    if (reg == SERVO_REG_CMD2) {
        s_cmd2 |= val;
        return;
    }

    /* ---- 运行期方向掩码 ---- */
    if (reg == SERVO_REG_DIR_MASK) {
        s_dir_mask    = val;
        s_regmap[reg] = val;
        return;
    }

    /* ---- 开环测试时长（×100ms，0 → 默认值，超上限夹紧） ---- */
    if (reg == SERVO_REG_OPL_MS) {
        s_opl_ms      = (val == 0) ? SERVO_OPL_MS_DEFAULT : ((val > SERVO_OPL_MS_MAX) ? SERVO_OPL_MS_MAX : val);
        s_regmap[reg] = s_opl_ms;
        return;
    }

    /* ---- CMD ---- */
    if (reg == SERVO_REG_CMD) {
        if (val & SERVO_CMD_SLEEP) s_i2c_need_sleep = true;
        if (val & SERVO_CMD_CLEAR_OPL) {
            for (uint8_t j = 0; j < SERVO_JOINTS; j++) {
                openduty_stop(j);
                motor_out(j, 0);
            }
        }
        return;
    }

    /* ---- INT_CLEAR（0xCE）：写 1 清对应事件位 ----
           ★只写 1 个字节：寄存器指针会自动递增，再写就落到 INT_CFG(0xCF) 上了。
           清完若已无待处理事件，INT 脚在这里立刻释放（主机能靠边沿判断"还有没有事"）。 */
    if (reg == SERVO_REG_INT_CLEAR) {
        int_clear(val);
        return;
    }

    /* ---- INT_CFG（0xCF）：事件使能掩码 ----
           写 0 = 全关（INT 恒为无效电平）；改掩码可能让"已锁存但刚被屏蔽"的位
           不再驱动引脚，所以这里必须重算一次引脚电平。 */
    if (reg == SERVO_REG_INT_CFG) {
        s_int_cfg     = val;
        s_regmap[reg] = val;
        int_pin_update();
        return;
    }

    /* 其余（STATUS/VERSION/FAULT/POS/ADC/DUTY）只读，忽略写入 */
}

void servo_app_i2c_isr(void)
{
    uint32_t sr1 = I2C1->SR1;
    uint32_t sr2 = I2C1->SR2;

    /* 地址匹配：读 SR1 后读 SR2 才算清掉 ADDR（上面已经读过）。
       TRA = 1 → 主机要读（我们从机发送）；TRA = 0 → 主机要写。 */
    if (sr1 & I2C_SR1_ADDR) {
        s_i2c_rx_idx = 0;

        if (sr2 & I2C_SR2_TRA) {
            /* 从机发送：清 ADDR 后必须先预载首字节，之后由 TXE 续 */
            I2C1->DR = i2c_reg_read(s_i2c_reg);
            if (s_i2c_reg < REG_LIMIT) s_i2c_reg++;
        }
        return;
    }

    /* 接收：主机写入 */
    if (sr1 & I2C_SR1_RXNE) {
        uint8_t b = (uint8_t)I2C1->DR;
        if (s_i2c_rx_idx == 0) {
            s_i2c_reg    = b;              /* 事务的第一个字节永远是寄存器地址 */
            s_i2c_rx_idx = 1;
        } else {
            i2c_reg_write(s_i2c_reg, b);
            if (s_i2c_reg < REG_LIMIT) s_i2c_reg++;
        }
    }
    /* 发送：主机继续读 */
    else if ((sr1 & I2C_SR1_TXE) && (sr2 & I2C_SR2_TRA)) {
        I2C1->DR = i2c_reg_read(s_i2c_reg);
        if (s_i2c_reg < REG_LIMIT) s_i2c_reg++;
    }

    /* 停止条件：读 SR1 后写 CR1（PE 必须写 1） */
    if (sr1 & I2C_SR1_STOPF) {
        I2C1->CR1 |= I2C_CR1_PE;
        s_i2c_rx_idx = 0;
        /* 事务正常收尾 ⇒ 总线是好的，把"连续恢复失败"计数清零，
           否则几次偶发忙状态累积起来会把整片复位误触发。 */
        s_i2c_recover_tries = 0;
    }

    /* NACK / 仲裁丢失 / 总线错误：清标志，结束本次事务 */
    if (sr1 & I2C_SR1_AF) {
        I2C1->SR1 &= (uint32_t)~I2C_SR1_AF;
        s_i2c_rx_idx = 0;
    }
    if (sr1 & I2C_SR1_BERR) {
        I2C1->SR1 &= (uint32_t)~I2C_SR1_BERR;
        s_i2c_rx_idx = 0;
    }
    /* OVR（溢出/丢字节）：SR1 是 rc_w0，必须显式写 0 才清得掉。
       ★i2c_hw_init() 里开了 ERRIE（I2C_IT_ERR），OVR 一旦置位就会【持续】进中断；
         以前这里没有这一分支 → 中断空转 → 主循环彻底停摆，只有 IWDG 能救，
         主机侧看到的就是"0x10 永久不应答、硬复位也没用、只能断电"。
         FAULT bit0（SERVO_FT_I2C_OVF）此前定义了却从没被置位，正好在这里补上。 */
    if (sr1 & I2C_SR1_OVR) {
        I2C1->SR1 &= (uint32_t)~I2C_SR1_OVR;
        s_i2c_rx_idx = 0;
        servo_fault(SERVO_FT_I2C_OVF);
    }
}

void servo_app_tim17_isr(void)
{
    if (__HAL_TIM_GET_FLAG(&htim17, TIM_FLAG_UPDATE) != RESET) {
        __HAL_TIM_CLEAR_FLAG(&htim17, TIM_FLAG_UPDATE);
        s_tick = true;
    }
}

void servo_app_exti_isr(uint16_t pin)
{
    if (__HAL_GPIO_EXTI_GET_IT(pin) != 0) {
        __HAL_GPIO_EXTI_CLEAR_IT(pin);
        /* 只清标志。真正的判定（含 40ms 去抖）放在主循环里做 —— ISR 里不做事，
           一来避免打嗝保护期间反复进出睡眠，二来保持 ISR 短小。 */
    }
}

/* ==================== STOP 睡眠 / 唤醒 ==================== */

#if SERVO_SLEEP_ENABLE     /* = 0 时整段不参与编译（I2C 常在线，见 servo_app.h） */

/* STOP 会停掉 HSI 与 PLL：唤醒后必须重配时钟，
   否则系统以 HSI 8MHz 继续跑 —— PWM 频率、2ms 时基、I2C 分频全部错（文档 L1113）。 */
static void clock_reinit(void)
{
    Studio_RCC_Init();                  /* HSI 24MHz + PLL → SYSCLK 48MHz */
    SystemCoreClockUpdate();
    HAL_InitTick(TICK_INT_PRIORITY);    /* SysTick 按新主频重算 */
}

/* 唤醒后把外设重新拉起来（等价于 servo_app_init 的后半段） */
static void hw_restore(void)
{
    HAL_GPIO_WritePin(GPIOA, PIN_POT_PWR_EN, GPIO_PIN_RESET);   /* 电位器激励重新通电 */
    HAL_Delay(2);                                              /* 等 RC 滤波稳定 */

    exti_hw_init();
    pwm_hw_init();
    adc_hw_init();
    tim17_hw_init();
    int_hw_init();              /* 同样放在 adc_hw_init 之后：抢回 PA5 */
    i2c_hw_init();

    s_tick        = false;
    s_inited      = true;
    /* ★按实际电平取，不能硬编码 true：
       若这次"唤醒"其实是 5V 上的一段纹波/边沿，硬写 true 会让闭环以为
       有电而满占空比输出，把电源重新拖塌。 */
    s_5v_present  = (HAL_GPIO_ReadPin(GPIOA, PIN_5V_SENSE) != GPIO_PIN_RESET);
    s_5v_low_tick = 0;
    s_busy_tick   = 0;      /* 总线卡死计时清零（I2C 刚重挂） */

    /* 唤醒后同样走一次静默期：电位器激励刚重新通电，首帧读数不可信 */
    s_quiet_ms = SERVO_BOOT_QUIET_MS;
    for (uint8_t j = 0; j < SERVO_JOINTS; j++) {
        s_j[j].stable_n  = 0;
        s_j[j].pos_bad   = 1;       /* 电位器激励刚重新通电，读数未稳 → 先当未知 */
        s_j[j].at_target = 1;       /* target 已同步为 pos，别把"醒来"当成"到位" */
        s_bad_prev[j]    = 1;
    }

    regmap_refresh();
    int_event(SERVO_INT_INITED);    /* 唤醒完成：等价于一次上电，让主机重读一遍 */
}

/*
 * 进入 STOP。★ 顺序严格照技术方案 §2.9 的伪代码：
 *     清挂起 → 配 EXTI → 清挂起 → 读电平 → WFI
 *   最后那次"读电平"专门用来堵住"配置窗口期丢边沿"的漏洞。
 */
static void enter_stop(bool from_cmd)
{
    if (s_in_stop) return;
    s_in_stop = true;

    /* ★先确认总线没被自己拉着（时钟延展卡死）。
       日志实证：主机收到 NACK 之后 SCL 仍然是低 —— "不应答"不等于"放手"。
       带着一条低总线睡过去，主机侧 probe 全是 timeout，它发的 9 个恢复脉冲
       也无效（脉冲的前提是 SCL 能升高）。
       这里选择【不睡】：重挂 I2C 让主机还能找到我们。主机下一次 CMD_SLEEP
       会因为"仍在应答"而拒绝断电 —— 正好把危险挡在门外。 */
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6) == GPIO_PIN_RESET) {   /* PB6 = I2C1_SCL */
        servo_fault(SERVO_FT_I2C_STUCK);
        i2c_release_and_reinit();      /* 放脚 + 重挂，OwnAddress 重新生效 */
        s_in_stop = false;
        return;
    }

    /* ① 10 路 PWM 先置 0，再切"推挽输出低"（不是高阻！见文件头纪律 2）。
          ★同时把目标停在当前位置：STOP 会保留 RAM，不这么做的话醒来第一拍
            就会朝"睡觉前的旧目标"满占空比冲过去（休眠期间关节可能被手拨动）。 */
    for (uint8_t j = 0; j < SERVO_JOINTS; j++) {
        s_j[j].target = s_j[j].pos;
        s_j[j].integ  = 0;
        motor_out(j, 0);
    }
    pwm_outputs_off();      /* 已在 5V 断电路径关过就自动跳过（内部幂等） */

    /* ② 关掉耗电外设（STOP 期间时钟也停，但先停中断源更干净） */
    HAL_ADC_Stop(&hadc1);
    __HAL_RCC_ADC_CLK_DISABLE();
    __HAL_TIM_DISABLE_IT(&htim17, TIM_IT_UPDATE);   /* 与 tim17_hw_init 的寄存器直控配对 */
    __HAL_TIM_DISABLE(&htim17);
    __HAL_RCC_TIM17_CLK_DISABLE();

    /* ③ ★关断 +3V3_POT（PA15 拉高 = Q7 截止）→ 省掉 5 路电位器的 3.3mA（文档 §2.9） */
    HAL_GPIO_WritePin(GPIOA, PIN_POT_PWR_EN, GPIO_PIN_SET);

    /* ④ ★先等总线真正空闲，再撤 I2C：
          主机的 CMD_SLEEP 事务可能刚发完、STOP 还没被我们采样到（BUSY 仍为 1）。
          此刻若直接切高阻，从机可能正驱动 SDA=0 的某一位，主机就会看到
          SDA 一直被拉低 → 下次 START 判"总线忙"。
          最多等 SERVO_I2C_IDLE_WAIT_MS；等不到也放手（我们自己先释放总线）。 */
    {
        uint32_t t0 = HAL_GetTick();
        while ((I2C1->SR2 & I2C_SR2_BUSY) &&
               (HAL_GetTick() - t0) < SERVO_I2C_IDLE_WAIT_MS) {
            /* 忙等几毫秒：进 STOP 前不引入任务切换 */
        }
    }

    /* ⑤ I2C 引脚置高阻（★不是简单的关外设）：
          PY32 由常开 +3V3 供电，若引脚仍挂在 I2C 上，M1 的 4.7k 上拉会经
          ESD 二极管"幽灵供电"，把整条总线钳低 → 触摸/光感/INA226 全部失效。
          先关 NVIC 再关外设，避免关到一半被 ISR 打断。 */
    HAL_NVIC_DisableIRQ(I2C1_IRQn);     /* 只禁 I2C：EXTI7 必须留着唤醒 */
    I2C1->CR2 &= ~(I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN | I2C_CR2_ITERREN);
    I2C1->CR1 &= ~I2C_CR1_PE;
    i2c_pins_highz();
    s_busy_tick = 0;

    s_inited = false;
    regmap_refresh();

    /* ⑥ ★睡眠期间只保留"5V 回来"（上升沿）作为唤醒源。
       平时 EXTI 是双边沿（下降沿 = 5V 掉了），但主机现在的流程是
       "命令睡眠 → 紧接着断 IO42/5V" —— 那个下降沿会把刚睡下的从机
       立刻叫醒，等于白睡。所以睡之前改成上升沿；醒来后 hw_restore()
       会重新配回双边沿。 */
    {
        GPIO_InitTypeDef g = {0};
        g.Pin  = PIN_5V_SENSE;
        g.Mode = GPIO_MODE_IT_RISING;
        g.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(GPIOA, &g);
    }
    __HAL_GPIO_EXTI_CLEAR_IT(PIN_5V_SENSE);
    __HAL_GPIO_EXTI_CLEAR_IT(PIN_5V_SENSE);

    /* ⑦ 睡之前再读一次电平：只对"自动睡"有意义 —— 5V 掉了才睡，若配置窗口
          里又回来了就别睡。★主机命令睡眠时 5V 必然还在（主机是先握手、后断电），
          绝不能因为读到高电平就放弃睡觉，否则命令睡眠永远无效。 */
    if (!from_cmd && (HAL_GPIO_ReadPin(GPIOA, PIN_5V_SENSE) != GPIO_PIN_RESET)) {
        hw_restore();
        s_in_stop = false;
        return;
    }

    /* ⑧ 挂起 SysTick：否则挂起的中断会立刻把 MCU 唤醒 */
    HAL_SuspendTick();

    /* ⑨ ---------------- 挂起 ---------------- */
    HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);

    /* ============ 被 EXTI7（5V 回来）唤醒 ============ */
    HAL_ResumeTick();
    clock_reinit();                     /* 必须：STOP 停了 HSI/PLL */
    hw_restore();

    s_in_stop = false;
}

#endif  /* SERVO_SLEEP_ENABLE */

/* ==================== 主循环 ==================== */

void servo_app_loop(void)
{
    /* ① 2ms 节拍：闭环 + 采样。
          放在主循环而不是 TIM17 的 ISR 里 —— HAL_ADC_PollForConversion 依赖
          HAL_GetTick，在中断里若有同级中断会拿不到时间推进。 */
    if (s_tick) {
        s_tick = false;
        control_step();
    }

    /* ② ESP32 发来的 CMD_SLEEP：优先执行（此时 I2C 事务已结束）
          ★SERVO_SLEEP_ENABLE=0 时只清标志，不进 STOP —— 排障期 I2C 必须常在线 */
    if (s_i2c_need_sleep) {
        s_i2c_need_sleep = false;
#if SERVO_SLEEP_ENABLE
        enter_stop(true);       /* 主机命令睡眠：先睡，主机再断电 */
        return;
#endif
    }

    /* ②-b ★总线卡死自恢复（2026-10-19）
       主机在一次事务中途"走开"（SCL 停翻、没有 STOP）时，从机会停在等待下一个
       时钟的状态；如果那一拍它正在输出 0 位，SDA 就会被一直拉低 —— 主机下次
       START 检测到 SDA=0，判定总线忙，从此彻底锁死。
       这里用 BUSY 的持续时间做判据：正常一次事务 <1ms，100ms 还忙就是卡死。
       处理方式 = 关外设 + 引脚高阻 + 重新初始化，等价于给从机做一次软复位，
       把 SDA 释放回高电平。 */
    if (I2C1->SR2 & I2C_SR2_BUSY) {
        if (s_busy_tick == 0) {
            s_busy_tick = HAL_GetTick();
        } else if ((HAL_GetTick() - s_busy_tick) >= SERVO_I2C_STUCK_MS) {
            s_busy_tick = 0;
            servo_fault(SERVO_FT_I2C_STUCK);    /* 上报给 ESP32（FAULT 0x03） */
            i2c_recover_or_reset();             /* 连续多次无效 → 整片自复位 */
        }
    } else {
        s_busy_tick = 0;
    }

    /* ②-c ★SCL 持续为低 = 我们自己把总线卡住了（时钟延展）。
       从机在"等主机读走下一个字节"时会主动拉低 SCL；主机若因超时/复位没能把
       时钟发完，SCL 就永远低着。此时主机侧看到的是 probe timeout，它发的
       9 个恢复脉冲也无效（脉冲的前提是 SCL 能升高）；②-b 的 BUSY 看门狗同样
       管不到 —— 主机会不停重试，BUSY 计时每次都被打断清零。
       用引脚电平判据最直接：正常事务 <1ms，200ms 还低就重挂 I2C 外设。
       重挂后 OwnAddress 重新生效，主机下一次 probe 就能拿到 ACK。 */
    {
        static uint32_t scl_low_tick = 0;   /* 只服务这个看门狗 */
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6) == GPIO_PIN_RESET) {   /* PB6 = I2C1_SCL */
            if (scl_low_tick == 0) {
                scl_low_tick = HAL_GetTick();
            } else if ((HAL_GetTick() - scl_low_tick) >= SERVO_I2C_SCL_STUCK_MS) {
                scl_low_tick = 0;
                servo_fault(SERVO_FT_I2C_STUCK);
                i2c_recover_or_reset();     /* 连续多次无效 → 整片自复位 */
            }
        } else {
            scl_low_tick = 0;
        }
    }

    /* ③ CMD2（0xCC）：标定复位 / 位置重同步。与 CMD_SLEEP 同一套路 ——
          ISR 只置位，动手必须在主循环（RESYNC 要重读 ADC + 重算位置）。 */
    if (s_cmd2) {
        uint8_t c = s_cmd2;
        s_cmd2 = 0;

        if (c & SERVO_CMD2_CAL_RESET) {
            cal_set_defaults();
            s_cal_flags = 0;        /* 显式复位 ⇒ 回到"必须先标定"：位置未知、输出恒 0 */
        }

        if (c & SERVO_CMD2_RESYNC) {
            /* 位置重读 + 目标同步为当前位置：清积分/堵转/窗口，闭环从零误差重新起步 */
            for (uint8_t j = 0; j < SERVO_JOINTS; j++) {
                int16_t p;
                if (pos_from_adc(j, s_j[j].adc, &p)) {
                    s_j[j].pos     = p;
                    s_j[j].pos_bad = 0;
                }
                s_j[j].target  = s_j[j].pos;    /* ★目标 = 当前位置，绝不产生阶跃 */
                s_j[j].integ   = 0;
                s_j[j].win_ms  = 0;
                s_j[j].stall   = 0;
                s_j[j].mask_ms = SERVO_STALL_MASK_MS;
            }
        }

        regmap_refresh();
    }

    /* ③ 5V 有无 → 更新 STATUS.5V_SENSE。
          ★睡眠【只由主机 CMD_SLEEP 触发】：5V 消失只说明"没有力矩"，不说明该下线。
            自动睡会让"主机断 5V 省电"变成"从机失联"，上电时更会因 5V 未建立而
            睡死（唯一唤醒源正是那个还没来的 5V）。见 servo_app.h 的开关说明。 */
    bool now = (HAL_GPIO_ReadPin(GPIOA, PIN_5V_SENSE) != GPIO_PIN_RESET);

    if (now) {
        if (!s_5v_present) {
            s_5v_present = true;
            regmap_refresh();
            /* ★5V 回来了：重新挂 PWM。断电期间 control_step 的早退分支一直在把
               target 同步为当前位置，所以此刻误差为 0，不会猛冲。 */
            pwm_outputs_on();
            int_event(SERVO_INT_5V);
        }
        s_5v_low_tick = 0;
    } else {
        if (s_5v_present) {                 /* 刚检测到丢失：开始计时 */
            s_5v_present  = false;
            s_5v_low_tick = HAL_GetTick();
            regmap_refresh();
            int_event(SERVO_INT_5V);        /* 主机可据此判断"没有力矩了"，不必轮询 */
        }

        /* ★去抖 SERVO_5V_LOST_MS 后才彻底停 PWM：
           TPS61088 打嗝保护会让 5V 周期性塌陷，一掉就停会让电机抖个不停；
           这段窗口里 control_step 的早退分支已经把占空比压到 0，仍然安全。
           停掉之后 FM116C 输入端不再有高电平，重新上电时也就没有"5 路 H 桥
           同时满占空比启动"的浪涌 —— 那条浪涌会把 3V3 拖塌、I2C 一起死。 */
        if (s_5v_low_tick != 0 &&
            (HAL_GetTick() - s_5v_low_tick) >= SERVO_5V_LOST_MS) {
            pwm_outputs_off();
        }
#if SERVO_SLEEP_ENABLE
        /* 旧行为（默认关）：5V 丢失去抖后自动进 STOP。
           ★上电宽限期：ESP32 开出 +5V_SERVO 之前 SENSE 必然是 0，这段时间不能睡，
             否则"上电 40ms 就睡死、而唯一唤醒源就是那个还没来的 5V" —— 死锁。 */
        if (SERVO_AUTO_SLEEP_ON_5V_LOSS &&
            s_5v_low_tick != 0 &&
            (HAL_GetTick() - s_5v_low_tick) >= SERVO_5V_LOST_MS &&
            (HAL_GetTick() - s_boot_tick)  >= SERVO_5V_GRACE_MS) {
            enter_stop(false);
        }
#endif
    }

    /* ⑩ 喂狗：能走到这里，说明主循环【完整】跑完了一轮 —— 2ms 闭环、
          3 只总线看门狗（BUSY / SCL / 命令处理）都执行过了。
          CPU 卡在 HardFault 或某个 ISR 里时这里到不了，500ms 后整片复位。 */
#if SERVO_IWDG_ENABLE
    iwdg_feed();
#endif
}

/* ==================== 独立看门狗 ==================== */

#if SERVO_IWDG_ENABLE
/* 直接写寄存器，不走 HAL：
   ① HAL_IWDG 模块在 py32f0xx_hal_conf.h 里是关的，打开它还要把
      py32f0xx_hal_iwdg.c 加进 Keil 工程（.uvprojx 手改容易漏）；寄存器只有
      KR/PR/RLR/SR 四个，没必要引入这份耦合。
   ② 顺序必须与 HAL_IWDG_Init() 一致：先 0xCCCC 启动（同时强制打开 LSI 时钟），
      再 0x5555 解锁写保护，然后写 PR/RLR，等 SR 的 PVU/RVU 归零，最后 0xAAAA 重装。
      ★顺序反了（先写 PR 再启动）会静默无效 —— 写保护没解，PR/RLR 全被丢弃，
      看门狗按复位默认值跑，周期和预期完全不同。 */
static void iwdg_hw_init(void)
{
    const uint32_t t0 = HAL_GetTick();

    IWDG->KR  = 0x0000CCCCu;              /* IWDG_KEY_ENABLE：启动（此后无法关闭） */
    IWDG->KR  = 0x00005555u;              /* IWDG_KEY_WRITE_ACCESS_ENABLE */
    IWDG->PR  = SERVO_IWDG_PRESCALER;     /* /64 → 1.953ms/计数 */
    IWDG->RLR = SERVO_IWDG_RELOAD;        /* 256 → 约 500ms */
    while ((IWDG->SR != 0u) && ((HAL_GetTick() - t0) < 50u)) {
        /* 等 PVU/RVU 更新完成（LSI 5 个周期，最坏约 48ms） */
    }
    IWDG->KR  = 0x0000AAAAu;              /* IWDG_KEY_RELOAD：从满值重新开始数 */
}

/* 喂狗。★只在主循环调用，绝不在任何 ISR 里调用 ——
   "中断还活着、主循环卡死"正是最需要复位的场景，在 ISR 喂狗恰好把它盖住。 */
__STATIC_INLINE void iwdg_feed(void)
{
    IWDG->KR = 0x0000AAAAu;
}
#endif  /* SERVO_IWDG_ENABLE */

/* ==================== 初始化 ==================== */

static void joints_reset(void)
{
    for (uint8_t j = 0; j < SERVO_JOINTS; j++) {
        s_j[j].target    = 0;
        s_j[j].pos       = 0;
        s_j[j].adc       = 0;
        s_j[j].stall_cnt = 0;
        s_j[j].integ     = 0;
        s_j[j].mask_ms   = 0;
        s_j[j].win_ms    = 0;
        s_j[j].err_ref   = 0;
        s_j[j].stall     = 0;
        s_j[j].duty_out  = 0;
        s_j[j].pos_bad   = 1;       /* 位置未知，等首帧采样判定 */
        s_j[j].open_duty = 0;
        s_j[j].open_ms   = 0;
        s_j[j].stable_n  = 0;
        s_j[j].at_target = 1;       /* 上电即"在目标上"（target = pos = 0）→ 不报到位事件 */
        s_prev_adc[j]    = 0;
        s_bad_prev[j]    = 1;       /* 与上面的 pos_bad = 1 对齐，避免首个节拍报"恢复"事件 */
    }
}

void servo_app_init(void)
{
    /* ① 复位原因：必须【先读后清】。RCC_CSR 的 RMVF 是"写 1 清全部复位标志"，
       清完就再也分不清"正常上电"和"刚被看门狗咬过"。
       ★用 |= 而不是 = ：保住 LSION 等可写位的原值，只置 RMVF。 */
    const uint32_t csr = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;

    for (uint8_t i = 0; i < SERVO_REG_SPACE; i++) s_regmap[i] = 0;
    joints_reset();

    if (csr & RCC_CSR_IWDGRSTF) {
        /* 上报给 ESP32（FAULT 0x03）：说明上次不是正常启动，是被狗救回来的。
           能读到这一位本身就证明"看门狗确实在干活"，排查总线反复卡死时是关键证据。 */
        s_fault |= SERVO_FT_IWDG_RESET;
    }
    if (csr & RCC_CSR_SFTRSTF) {
        /* 软件自复位（i2c_recover_or_reset 的最后手段）。
           ★和 IWDG 位分开报：IWDG = CPU 死了；这一位 = CPU 活着但总线救不回来。
             两种情况要查的方向完全不同（前者查死循环/中断，后者查 I2C 事务时序）。 */
        s_fault |= SERVO_FT_SW_RESET;
    }

#if SERVO_IWDG_ENABLE
    /* ② 尽早启动：让 init 中间任何一步卡死（I2C、ADC、时钟重配）也能自愈。
          从启动到本函数返回约 20~30ms（含 HAL_Delay(5) + 5 通道 ADC），
          远小于 500ms 周期，不会误咬。 */
    iwdg_hw_init();
#endif

    /* ★出厂默认标定（含 CAL_FLAGS 全 1）。必须在第一次 adc_sample() 之前 ——
       pos_from_adc() 依赖 s_cal_amin/amax，否则首帧全部判"位置未知"，
       P 值恒 0、输出恒 0，看起来就像整个板子没工作。 */
    cal_set_defaults();

    /* 运行期可改的两项回到编译期默认（寄存器 0x04 / 0x05） */
    s_dir_mask = SERVO_MOTOR_DIR_MASK;
    s_opl_ms   = SERVO_OPL_MS_DEFAULT;

    /* ★上电静默期：先锁住输出，等读数"稳定且合理"再放开（见 servo_app.h 的说明） */
    s_quiet_ms = SERVO_BOOT_QUIET_MS;

    /* ---- 电位器激励：默认关断 ----
       Q7 是 P-MOS（AO3401），栅极 100k 上拉到 +3V3 → 复位/高阻即截止。
       ★Studio 生成的 gpio.c 把它初始化成【低电平】（= 导通 = 一直耗 3.3mA），
         与文档"复位默认关断"相悖，这里必须纠正。 */
    HAL_GPIO_WritePin(GPIOA, PIN_POT_PWR_EN, GPIO_PIN_SET);
    GPIO_InitTypeDef g = {0};
    g.Pin   = PIN_POT_PWR_EN;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &g);
    HAL_GPIO_WritePin(GPIOA, PIN_POT_PWR_EN, GPIO_PIN_SET);

    /* ★★ I2C 从机【最先】初始化（2026-10-15 调整）★★
       它是唯一的对外通道：只要它在，ESP32 就能读出 STATUS/FAULT，
       把"从机根本没跑"和"某个外设初始化失败"区分开。以前它排在 pwm/adc/tim17
       之后 —— 任何一步 HAL 失败（旧代码还会 Error_Handler 死等）都会连带把
       通信一起拖死，现场表现就是"0x10 无应答"，看不出原因。
       安全性不减：同步握手靠 STATUS.INITED（本函数最后才置位），
       ADC 没起来时 control_step() 会走"电位器断线"分支强制输出 0。 */
    i2c_hw_init();

    exti_hw_init();

    pwm_hw_init();
    adc_hw_init();
    tim17_hw_init();

    /* ★必须在 adc_hw_init() 之后：adc.c 的 MspInit 会把 PA5 配成模拟输入，
       这里是最后一次"抢回"该脚，把它切成 INT 输出。 */
    int_hw_init();

    /* ---- 电位器通电，等 RC 稳定后读一次初始位置 ---- */
    HAL_GPIO_WritePin(GPIOA, PIN_POT_PWR_EN, GPIO_PIN_RESET);
    HAL_Delay(5);

    adc_sample();
    for (uint8_t j = 0; j < SERVO_JOINTS; j++) {
        int16_t p;
        if (pos_from_adc(j, s_j[j].adc, &p)) {
            s_j[j].pos     = p;
            s_j[j].pos_bad = 0;
        } else {
            s_j[j].pos_bad = 1;         /* 激励刚通电 / 未标定 → 位置未知，输出恒 0 */
        }
        s_j[j].target  = s_j[j].pos;    /* ★上电目标 = 当前位置：不许猛冲 */
        s_j[j].stall   = 0;
        s_j[j].mask_ms = 0;
        s_bad_prev[j]  = s_j[j].pos_bad;   /* 快照对齐：首个节拍不报"位置丢失/恢复" */
    }

    s_5v_present  = (HAL_GPIO_ReadPin(GPIOA, PIN_5V_SENSE) != GPIO_PIN_RESET);
    s_5v_low_tick = s_5v_present ? 0 : HAL_GetTick();   /* 只用于 STATUS/去抖；睡眠由主机命令触发 */
#if SERVO_SLEEP_ENABLE
    s_boot_tick   = HAL_GetTick();                      /* 宽限期从这一刻开始算 */
#endif
    s_tick        = false;
    s_i2c_need_sleep = false;
    s_cmd2        = 0;
#if SERVO_SLEEP_ENABLE
    s_in_stop     = false;
#endif
    s_inited      = true;

    regmap_refresh();

    /* 最后一步才报 INITED：主机收到这条中断时，寄存器区已经全部就绪
       （STATUS.INITED / VERSION / 出厂标定 / 初始位置），可以直接整块读。 */
    int_event(SERVO_INT_INITED);

#if SERVO_IWDG_ENABLE
    iwdg_feed();        /* init 结束，交棒给主循环 */
#endif
}

/* ==================== 调试辅助 ==================== */

int16_t servo_app_get_pos(uint8_t j)    { return (j < SERVO_JOINTS) ? s_j[j].pos : 0; }
int16_t servo_app_get_target(uint8_t j) { return (j < SERVO_JOINTS) ? s_j[j].target : 0; }
uint16_t servo_app_get_adc(uint8_t j)   { return (j < SERVO_JOINTS) ? s_j[j].adc : 0; }
bool servo_app_is_stalled(uint8_t j)    { return (j < SERVO_JOINTS) && (s_j[j].stall != 0); }
bool servo_app_is_pos_valid(uint8_t j)  { return (j < SERVO_JOINTS) && (s_j[j].pos_bad == 0); }
int16_t servo_app_get_duty(uint8_t j)   { return (j < SERVO_JOINTS) ? s_j[j].duty_out : 0; }
uint8_t servo_app_get_dir_mask(void)    { return s_dir_mask; }
