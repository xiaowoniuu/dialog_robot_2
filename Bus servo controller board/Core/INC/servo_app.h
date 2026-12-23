#pragma once

/*
 * 总线舵机控制板应用层（M4 · PY32F030K28T6 · Cortex-M0+ @48MHz）
 *
 * 职责：
 *   ① 5 路直流电机（FM116C 单通道 H 桥）的 Sign-Magnitude PWM 调速
 *      —— 正转 IN1=PWM/IN2=低，反转 IN1=低/IN2=PWM，停止 IN1=IN2=0（待机）
 *   ② 5 路电位器位置采样（ADC1_IN0..IN4）+ 逐关节标定换算 + 位置闭环 PI
 *   ③ 堵转保护：**"位置不跟随"单判据** + 启动屏蔽窗口（技术方案 §2.6 层②，已定方案 A）
 *   ④ I2C1 从机 @0x10：寄存器文件模型，供 ESP32 读写目标/位置/状态/标定
 *   ⑤ 事件中断 INT（PA5）：堵转/到位/位置丢失/5V/故障/开环结束/上电 主动拉低，
 *      主机不必轮询（见下方"主机事件中断"与寄存器 0xCD~0xCF）
 *   ⑥ STOP 睡眠 / 唤醒（PA7 = EXTI7 双边沿）
 *      ★主机主导（2026-10-19）：只有 ESP32 写完 CMD_SLEEP 才睡；PA7 只在
 *        "+5V_SERVO 重新上电"时负责唤醒。5V 消失本身不再触发睡眠。
 *
 * ⚠️ 本文件与 servo_app.c 是【手工新增】的应用层，不属于 PY32 Studio 的生成范围。
 *    Studio 重新生成代码不会删掉这两个文件，但 MDK 工程（.uvprojx）里的文件列表
 *    可能被重写 —— 若编译时报 "undefined symbol servo_app_init"，重新把
 *    Core/SRC/servo_app.c 加回 Keil 的 Application/User/Core 分组即可。
 *
 * 引脚（★以实物接线为准，2026-10-14 用户提供的对应表；与文档 §C.4 草案不同）：
 *   关节   正转 PWM(IN1)          反转 PWM(IN2)          位置反馈
 *   MOT1   PA9  TIM1_CH2          PA8  TIM1_CH1          ADC1_IN2  PA2
 *   MOT2   PA11 TIM1_CH4          PA10 TIM1_CH3          ADC1_IN3  PA3
 *   MOT3   PA6  TIM3_CH1          PF0  TIM14_CH1         ADC1_IN0  PA0
 *   MOT4   PB1  TIM3_CH4          PB0  TIM3_CH3          ADC1_IN1  PA1
 *   MOT5   PB8  TIM16_CH1         PB5  TIM3_CH2          ADC1_IN4  PA4
 *
 *   其它：I2C1_SDA PA12 · I2C1_SCL PB6 · POT_PWR_EN PA15
 *         SERVO_5V_SENSE PA7(EXTI7) · SWD PA13/PA14
 *         HOST_INT PA5（事件输出，默认低有效开漏）
 *   ★PA5 原为"预留第 6 关节反馈 ADC1_IN5"，现改作 INT；ADC 因此只扫描 IN0..IN4。
 *
 *   ⚠️ 待实物核对：用户表里 MOT1 那行写的是 "ADC1_IN2 PA1"，但 IN2 固定是 PA2、
 *      IN1 才是 PA1；而 MOT4 已经占了 IN1/PA1。本代码按【通道号】取，即
 *      MOT1 = IN2 = PA2（这样 5 路互不重复）。若实物确实接在 PA1，请告知。
 *
 * 定时器分工（一个定时器的各通道频率必须一致，故同组只能同为 20kHz）：
 *   TIM1  CH1~CH4 : MOT1 / MOT2
 *   TIM3  CH1~CH4 : MOT3(A) / MOT4 / MOT5(B)     ← CH2 分给了 MOT5
 *   TIM14 CH1     : MOT3(B)
 *   TIM16 CH1     : MOT5(A)
 *   TIM17         : 纯时基，2ms 中断驱动闭环（不占引脚）
 */

#include <stdint.h>
#include <stdbool.h>

/* ==================== 关节 ==================== */

#define SERVO_JOINTS            5       /* 本板实际驱动 5 个关节 */

/* ==================== 位置标定（★逐关节，必须按实物标定） ====================
 *
 * 【为什么必须逐关节，而且不能再用一组全局值】
 *   5 路都是 360° 无限位舵机（用户 2026-10-16 确认），配的是【单圈】电位器，
 *   所以 ADC 是一条【锯齿】：
 *       转一圈：滑臂在碳膜上     → 电阻 0→5kΩ，ADC 单调递增（这一段才是有效行程）
 *              滑臂离开碳膜(缺口) → 电阻 ∞，ADC 节点【浮空】→ 读数无意义（可能任意值）
 *              落回起点             → 电阻回到最小值，ADC 重新从低值递增
 *   由此得到三条硬约束（改代码前务必读懂）：
 *     ① 位置只在一圈内唯一 ⇒ 软限位行程必须 < 360°，否则出现多圈歧义；
 *     ② 缺口处读数【不可靠且不可检测】（浮空节点可能读到任意值，不一定是 0/4095）
 *        ⇒ 唯一稳的做法是【让软限位把缺口排除在行程之外】，绝不主动转进缺口；
 *     ③ 每路的碳膜段端点各不相同 ⇒ 必须逐关节标定，不能共用一组 MIN/MAX。
 *
 * 【标定方法（每个关节）】
 *   1) 用开环测试(0x50)或断电手动，把关节慢慢转满一整圈；
 *      记录 ADCRAW(0x40) 的变化 → 找到【递增段】的起止 = ADC_MIN / ADC_MAX，
 *      以及缺口处读到的值（只作记录，不参与运算）；
 *   2) 给递增段两端指定角度：ADC_MIN ↔ DEG_AT_MIN，ADC_MAX ↔ DEG_AT_MAX。
 *      想让读数直接是绝对角 0~360°，就填 DEG_AT_MIN = 0、DEG_AT_MAX = 3600；
 *   3) 在递增段【内部】选一段作为可用行程 → LIM_DEG_MIN / LIM_DEG_MAX（软限位）。
 *      ★这段必须避开缺口所在的角度区间；
 *   4) 写寄存器 0x70..0xC9 验证闭环，置 0xCA 的 CAL_FLAGS 对应位启用，
 *      最后由 ESP32 存 NVS、每次启动下发（掉电不保存）。
 *
 * 【注意事项】
 *   · 未置 CAL_FLAGS 的关节【位置未知 → 输出恒 0】。
 *     ★但出厂默认是【已标定】（CAL_FLAGS_DEF 全 1 + 出厂 200/3900↔0~360°）：
 *       裸板烧写后立刻能看位置、能跑闭环 —— 否则连"用手转动看 P 变化"都做不到。
 *       要主动回到"必须先标定"的锁死状态，写 CMD2.CAL_RESET（0xCC bit0）。
 *     （开环测试 OPENDUTY 不受此限制，它正是用来标定的手段）。
 *   · 标定期间不要让从机跑闭环：无限位关节一旦转进缺口就会朝错误方向顶。
 *   · 允许 ADC_MAX < ADC_MIN（电位器装反），角度换算与有效性判断都会自动处理。
 *
 * 下面是【出厂默认】：把 200/3900 当整圈、角度直接 0~360.0°、软限位不设限。
 * 真实值必须标定 —— 用 0xCA 判断"这路到底标过没有"。
 */
#define SERVO_CAL_ADC_MIN_DEF   200
#define SERVO_CAL_ADC_MAX_DEF   3900
#define SERVO_CAL_DEG_AT_MIN_DEF 0      /* 0.1° → 0.0° */
#define SERVO_CAL_DEG_AT_MAX_DEF 3600   /* 0.1° → 360.0°（单圈） */
#define SERVO_LIM_DEG_MIN_DEF   0
#define SERVO_LIM_DEG_MAX_DEF   3600

/* 出厂 CAL_FLAGS：★上电默认【即视为已标定】（全部关节有效）。
   理由：裸板烧写后必须立刻能看到位置、能跑闭环。若出厂就判"位置未知 → 输出恒 0"，
   则连"用手转动看 P 值变化"这个唯一的人工反馈手段都没有了。
   ESP32 从 NVS 下发逐关节真标定后覆盖；想回到"必须先标定"的锁死状态，
   写 CMD2.CAL_RESET（0xCC bit0）—— 它会清掉这里的 CAL_FLAGS。 */
#define SERVO_CAL_FLAGS_DEF     ((uint8_t)((1u << SERVO_JOINTS) - 1u))

/* 角度绝对范围（0.1°）。int16 上限 32767 ⇒ ±3276.7°，够 0~360° 也够多圈记账。
 * ★单位是【0.1°】：-900 = -90.0°，3600 = 360.0°。
 *   为什么不是 0.01°：int16 在 0.01° 下上限只有 327.67°，装不下 360°；
 *   而且 12bit ADC 对应一圈的分辨率仅 360°/4096 ≈ 0.088°/码，
 *   0.1° 已经比 ADC 本身还细，0.01° 是虚假精度。 */
#define SERVO_DEG_ABS_MIN       (-32767)
#define SERVO_DEG_ABS_MAX       (32767)

/* 电机输出方向掩码：bit n = 1 表示第 n 个关节的 PID 输出取反。
   接线导致"正 duty 反而转反"时，把对应位置 1。
   ★ 这是【上电初值】：运行期可用寄存器 DIR_MASK(0x04) 逐路翻转，现场标定完
     再把最终值填回这里固化（不用反复烧写）。
   ★ 2026-10-16 实测值：J1~J4 的电机极性相对电位器是反的（表现为"T 调大、P 反而
     变小/跑飞"，即闭环成了正反馈）。逐路 bit0~bit3 置 1 后闭环正常，J5 不用动。
     注意：翻转的是【电机输出符号】，P 的读数方向与标定表完全不受影响。 */
#define SERVO_MOTOR_DIR_MASK    0x0F    /* bit0..3 = J1..J4 取反；bit4 = J5 不反 */

/* ==================== PWM ==================== */

/* 载波频率取 20kHz（技术方案 §2.6 要求 15–25kHz，避开可闻啸叫）。
   48MHz / 2400 = 20kHz，占空比分辨率 2400 级（≈11.2bit），调速够用。 */
#define SERVO_PWM_ARR           2399
#define SERVO_PWM_FREQ_HZ       20000

/* ==================== 位置闭环 ==================== */

#define SERVO_CTRL_MS           2       /* 闭环节拍（TIM17），与文档 §2.6 "2ms 节拍"一致 */
#define SERVO_DEADBAND          10      /* 死区 ±1.0°（0.1° 单位）：进死区输出 0，避免嗡嗡抖 */

/* PI 增益（定点，无浮点，M0+ 上更快）：
    duty = err * KP_NUM / KP_DEN + integ * KI_NUM / KI_DEN
  err 单位 0.1°；★duty 就是 PWM 计数（0..2399），占空比 = duty / 2400。
  ★ 2026-10-16 调参：原来的 KP=1.2 太小 —— 10° 误差只给 duty 120（5% 占空比），
  经 FM116C/H 桥后平均电压几乎推不动电机，现场表现就是"跟随很肉、像没动"。
  现取 KP=10：10.0° 误差(=100) → duty 1000（≈42% 满载）；100° 误差 → 满速。
  1° 以内误差的占空比仍偏小（duty 100 ≈ 4%），靠积分慢慢补 ——
  这是直流电机启动死区决定的；若"最后一段爬得太慢"，先加大 KI 或减小死区。
  KI=0.25：积分限幅 2000 时最多贡献 duty 500（≈21%），够消静差又不至于猛冲。 */
#define SERVO_PID_KP_NUM        100
#define SERVO_PID_KP_DEN        10
#define SERVO_PID_KI_NUM        1
#define SERVO_PID_KI_DEN        4
#define SERVO_PID_I_LIMIT       2000    /* 积分限幅（anti-windup） */
#define SERVO_DUTY_MAX          (SERVO_PWM_ARR)

/* ==================== 堵转保护（方案 A：仅"位置不跟随"） ==================== */

#define SERVO_STALL_MASK_MS     150     /* 目标变化后的启动屏蔽窗口（文档要求 100–150ms） */
#define SERVO_STALL_WIN_MS      500     /* ① 硬顶（|duty| ≥ 90% 满载）的判定窗口长度 */
#define SERVO_STALL_PROGRESS    20      /* 窗口内 |err| 至少要下降 2.0°（0.1° 单位），否则判堵转 */

/* ★2026-10-16 新增第二级判据（"慢顶"）—— 治【推杆顶到机械限位后长期通电】：
 *
 * 背景：原判据只认 ①（|duty| ≥ 90% 满载）。但 J1/J5 是推杆：顶死机械限位后位置
 *   不再变化、误差只剩几度，PI 输出稳定在 40%~50% 满载，永远够不到 90%
 *   ⇒【永不判堵转】⇒ 电机一直通电顶着：发热、白白耗电。
 *
 * 现在两级并列，谁先满足用谁；两级的动作完全相同，都是"松开"：
 *     ① 硬顶：|duty| ≥ 90% 且 500ms 内 |err| 没下降 2°  → 撞死 / 夹住 这类
 *     ② 慢顶：|duty| ≥ 10% 且 2000ms 内 |err| 没下降 2° → 推杆顶限位 这类
 *
 * ★慢顶的"进展下限"= 2.0° / 2s = 1.0°/s：只要位置真在走就不会误判；
 *   比这还慢的机构本来就是异常，也该停下来保护。
 * ★"松开" = 目标同步为当前位置（误差归 0）+ 切断输出，不会再顶着通电。 */
#define SERVO_STUCK_WIN_MS      2000    /* ② 慢顶判定窗口：用户要求"堵转超 2s 就松开" */
#define SERVO_STUCK_DUTY_PCT    10      /* ② 慢顶门槛：|duty| ≥ 满载的 10% 就算在使劲 */
#define SERVO_STALL_DUTY_PCT    90      /* 必须"在使劲"：|duty| ≥ 满载的 90% 才判 */

/* ==================== 位置未知门控（2026-10-16 新增，替换"贴轨逃逸"）=========
 *
 * 背景：以前的实现用【全局】SERVO_ADC_MIN/MAX=200/3900 做换算，并把换算结果
 *       夹到 ±90°。于是任何 <200 的读数（滑臂离轨、断线、或单纯的贴轨）
 *       都被夹成同一个值 -90.0°，闭环看到的误差【永远是满量程】：
 *         占空比饱和 → 500ms 内位置毫无变化 → 判堵转 → 红字。
 *       现场表现就是"设目标不动、动一段就报堵转"，而真正的原因是【反馈不可信】。
 *
 * 现在改为：读数落在本关节标定碳膜段 [ADC_MIN, ADC_MAX] 之外（或该关节未标定）
 *   ⇒ 判"位置未知"：切断输出、清积分、不判堵转、POS_VALID 对应位清零，
 *      等读数回到有效区自动恢复。
 * 缺口（滑臂离轨）与断线都会落到这一分支 —— 安全且不会假装在闭环。
 *
 * 注意：本机制【不负责】检测缺口。缺口位于软限位行程之外，正常永远走不到；
 *       标定时请确保所选行程不含缺口（见文件头"标定方法"第 3 步）。
 */

/* ==================== 上电静默期 ====================
 *
 * 为什么需要：上电头几十毫秒里电位器激励（+3V3_POT 的 RC）与 ADC 都还没稳，
 * 首帧可能算出离谱角度。若此时 ESP32 又把"目标 = 那个角度"同步下去，
 * 等读数跳回真实值就会出现几十度的误差 → 满占空比顶到限位 → 判堵转。
 * 静默期内：输出恒 0，且【目标持续跟随实测位置】，等读数稳定且有效再放开。
 */
#define SERVO_BOOT_QUIET_MS     600     /* 静默期最长时长（兜底） */
#define SERVO_BOOT_STABLE_N     8       /* 连续 N 次采样（2ms）变化 < Δ 即视为稳定 */
#define SERVO_BOOT_STABLE_DELTA 40      /* 稳定判据：|Δadc| ≤ 40 码 */

/* ==================== 开环测试 ====================
 * 绕过标定有效性 / 死区 / 堵转，直接给某关节一个固定占空比 ——
 * ① 用来把"软件/闭环问题"和"驱动/接线问题"彻底分开：
 *    duty 显示有值而电机不动 ⇒ 100% 是 PY32 引脚之后（FM116C / 电机 / 接线）；
 * ② 也是【标定】的推荐手段：未标定的关节闭环被锁死，只有它还能让电机转。
 * 写 0 立即结束；到点自动回 0，并把目标同步为当前位置（回闭环不会猛冲）。
 * 方向掩码仍生效 —— 测的就是实际接线方向。
 */
#define SERVO_OPL_MS_DEFAULT    20      /* OPL_MS 为 0 时用的默认时长（×100ms = 2s） */
#define SERVO_OPL_MS_MAX        100     /* 时长上限（×100ms = 10s，防呆） */

/* ==================== 主机事件中断（INT / PA5） ====================
 *
 * 【为什么要这根线】I2C 是从机总线，什么时候状态变化由从机决定，主机事先不知道
 *   ⇒ 以前只能【轮询】0x00/0x20/0x30：要么慢（几十 ms 才看到堵转），要么吃掉带宽
 *   （STATUS + 5×POS + 5×STALL 一次事务就十几字节，10ms 一轮把 100kHz 总线占掉大半）。
 *   现在从机在事件发生时把 INT 拉低，主机在 GPIO 中断里读 INT_REASON(0xCD) →
 *   只读相关寄存器 → 写 INT_CLEAR(0xCE) 清位，INT 脚自动释放。
 *
 * 【电平与驱动】默认【低有效 + 开漏】：
 *   · 开漏的理由：这根线可能与其它从机/中断源线与，且我们可能先被复位 —— 开漏
 *     永远不会和主机侧对驱。
 *   · ★上拉由【主机内部上拉】提供（本板目标 ESP32-S3 IO40，无外部上拉）：
 *     内部上拉典型 45kΩ → 拉低电流 ≈73µA、上升沿 ≈45k×线容(10~30pF) ≈0.5~1.5µs，
 *     对 ms 级事件绰绰有余。PA5 复位/未初始化时是高阻，此时只有主机上拉 → 读高，
 *     不会误报；从机没跑的时候线也有确定电平，正是这个组合的优点。
 *   · 45k 偏弱，线长或贴近 PWM 线时可能被噪声打出一个【假下降沿】。事件是锁存的，
 *     假边沿只会让主机多读一次 INT_REASON：读到 0 直接忽略即可（建议任务侧统计
 *     "空读"次数用于排查），功能上不会出错。
 *   · 若实测仍偶发：先把 SERVO_INT_OPEN_DRAIN 置 0（推挽）——从机主动输出高电平，
 *     根本不需要上拉、边沿更硬；主机内部上拉可同时保留，用来兜住我们从机复位的那几毫秒。
 *   · 要高有效必须同时把 SERVO_INT_OPEN_DRAIN 置 0（开漏只能拉低）。
 *   · 改引脚只需改 SERVO_INT_GPIO_PIN（当前 PA5）；该脚不再做 ADC 采样。
 *   · ⚠️ 主机侧 IO40 = MTDO（默认引脚 JTAG 的 TDO）。用 USB-Serial-JTAG(IO19/20)
 *     调试不受影响；若改回引脚 JTAG 会冲突。IO40 不是 strapping 脚，不影响启动。
 *
 * 【事件是"锁存"的】置位后一直保持，直到主机写 0xCE 清对应位；
 *   只要还有"已使能且未清"的位，INT 就保持有效电平，主机不会漏事件。
 *   事件位定义见下方 SERVO_INT_*，使能掩码见 INT_CFG(0xCF)。
 */
/* ★★ 2026-11-18 临时置 0（与主机 app_config.h 的 APP_SERVO_INT_ENABLE 成对）：
 *   PA5 保持未用（复位默认 = 模拟输入），不再输出任何电平。
 *   排查"碰电机线就跳动 / 整机调试受扰"是否由这根线引起。
 *   事件记录不受影响：int_event/int_clear 仍在跑、0xCD 仍会更新，只是不上引脚。 */
#define SERVO_INT_ENABLE        0       /* 1 = 启用 INT 事件输出；0 = 该脚保持未用 */
#define SERVO_INT_GPIO_PIN      5       /* PA5 */
#define SERVO_INT_ACTIVE_LOW    1       /* 1 = 低电平有效（推荐） */
#define SERVO_INT_OPEN_DRAIN    1       /* 1 = 开漏（需主机侧上拉）；0 = 推挽 */

/* 事件位（INT_REASON 0xCD / INT_CLEAR 0xCE / INT_CFG 0xCF 共用同一套位定义） */
#define SERVO_INT_STALL         0x01    /* bit0 任一关节判定堵转（STATUS 对应位同时置起） */
#define SERVO_INT_POS_LOST      0x02    /* bit1 任一关节位置由可信 → 未知 */
#define SERVO_INT_POS_BACK      0x04    /* bit2 任一关节位置由未知 → 恢复可信 */
#define SERVO_INT_AT_TARGET     0x08    /* bit3 任一关节进入死区（到位） */
#define SERVO_INT_5V            0x10    /* bit4 +5V_SENSE 电平变化（来/走都报） */
#define SERVO_INT_FAULT         0x20    /* bit5 FAULT(0x03) 新增故障位 */
#define SERVO_INT_OPL_DONE      0x40    /* bit6 开环测试到点自动结束（手动写 0 不报） */
#define SERVO_INT_INITED        0x80    /* bit7 初始化完成（一次性；主机据此做首轮全量读） */

#define SERVO_INT_CFG_DEF       0xFF    /* 默认全部事件使能；写 0 = 全关（INT 恒释放） */

/* ==================== STOP 睡眠 ==================== */

/* 1 = 允许 STOP 睡眠。★2026-10-19 起【只由主机命令触发】：
 *     ESP32 写完 CMD_SLEEP 后，从机等本次 I2C 事务结束（STOPF）→ 把目标停在
 *     当前位置 → 等总线 IDLE → 释放 I2C 两脚 → 进 STOP。
 *     休眠期间 PA7(EXTI7) 只等 +5V_SERVO 重新上电来唤醒。
 *   0 = 完全不睡：I2C 常在线。
 *
 * ★2026-10-21 定为 0：与 IWDG 互斥（见下方 SERVO_IWDG_ENABLE）。
 *   现状是主机【从不发】CMD_SLEEP（app_idle.c / app_servo.c 都已去掉该握手），
 *   所以这段本来就是死代码。换成看门狗后，"CPU 卡死也能自愈"比"能睡"更值钱。
 *   要恢复睡眠：先把 SERVO_IWDG_ENABLE 置 0，并【实测确认】PY32 在 STOP 期间
 *   IWDG 是否停止计数 —— 若不停，睡下去必然每 500ms 被狗复位一次。 */
#define SERVO_SLEEP_ENABLE      0

/* 1 = 保留旧行为：5V_SENSE 掉落后自动进 STOP
   0 = ★默认关闭（2026-10-19 定案，主机主导）
 *
 * 为什么关掉自动睡：从机由常开 +3V3 供电，5V 消失只说明"没有力矩"，不说明
 * "该下线"。自动睡有两个致命后果：
 *   ① 主机只是想断 5V 省电，一睡就得靠 5V 回来才能醒 —— 而 5V 什么时候回来
 *      由主机决定，双方没握手；
 *   ② 上电时 5V 还没建立（ESP32 要 1~2 秒才开）→ 从机 40ms 就睡死，而唯一
 *      唤醒源正是那个还没来的 5V，形成死锁（2026-10-18 现场的"0x10 无应答"）。
 * 现在睡眠完全由 ESP32 的 CMD_SLEEP 串行化触发，上电/掉电都不再影响 I2C。 */
#define SERVO_AUTO_SLEEP_ON_5V_LOSS 0

/* 自动睡才用到的两个参数（SERVO_AUTO_SLEEP_ON_5V_LOSS=0 时只是编译期常量）：
   5V_SENSE 掉落后的去抖时间。★必须 ≥30ms：TPS61088 的 ILIM 打嗝保护会让 5V
   周期性塌陷，不去抖会误判成"舵机断电"。 */
#define SERVO_5V_LOST_MS        40

/* 上电宽限期：从 MCU 启动算起这段时间内即使 5V_SENSE 为 0 也不进 STOP。
   3000ms 覆盖 ESP32 最慢的启动路径。 */
#define SERVO_5V_GRACE_MS       3000

/* ---- 主机主导睡眠 / 总线卡死自恢复（2026-10-19 新增） ---- */

/* 进 STOP 前等总线 BUSY 清零的最长时间（ms）。
   主机事务还在进行时就把引脚切成高阻，等于把总线从中间掐断。 */
#define SERVO_I2C_IDLE_WAIT_MS  5

/* 总线 BUSY 连续多久判定为"卡死"（ms）。
   典型场景：主机在一次读事务中途走开（SCL 停翻、没有 STOP），从机正输出 0 位
   → SDA 被一直拉低 → 主机下次 START 看到 SDA=0，判定总线忙，永久锁死。
   超时后从机主动放脚 + 重挂 I2C，相当于给总线做一次"软复位"。 */
#define SERVO_I2C_STUCK_MS      100

/* SCL 连续为低多久判定为"我们自己把总线拉死了"（ms）。
   ★这是 BUSY 看门狗管不到的另一半：从机在"等主机读走数据"时会做时钟延展、
     主动拉低 SCL。主机若因超时/复位没能把时钟发完，SCL 就永远低着 ——
     主机侧看到的是 probe timeout，而它发的 9 个恢复脉冲也无济于事
     （脉冲的前提是 SCL 能升高）。BUSY 计数还会被主机的持续重试不断打断。
   正常一次事务远小于 1ms（主机侧超时 100ms），所以 200ms 只会命中真卡死。 */
#define SERVO_I2C_SCL_STUCK_MS  200

/* ★连续多少次"放手 + 重挂 I2C"仍救不回来，就整片复位（NVIC_SystemReset）。
 *
 * 为什么必须有这一步：i2c_release_and_reinit() 只把两脚放开 1ms，而主机完成一次
 * START+ADDR+ACK+STOP 需要 >1ms 的干净窗口。只要从机外设重挂后又被某个未清的中断
 * 抢着输出一个 0 位，总线就【永远忙】：主机 probe 全 timeout，屏幕/舵机一起失效，
 * 而软件看门狗每 100/200ms 跑一遍也毫无作用 —— 这就是"必须手按复位键才好"的机理。
 *
 * 整片复位把外设状态机 / GPIO / 中断全部归零，与按一下板上的复位键等效。
 * 代价很小：标定由 ESP32 的 NVS 在上线后自动补发（v1.6），复位约 20ms 不可用。
 * 5 × 200ms ≈ 1 秒无应答就复位。 */
#define SERVO_I2C_RESET_AFTER   5

/* ==================== 缺口保护（v1.6） ====================
 *
 * 现场问题：关节转到行程两端时 POS_VALID=0（滑臂越过碳膜端点进入缺口），
 * 从机切断该路输出；而目标还停在缺口一侧，于是"再也调不动，只能用手拨回来"。
 *
 * 两道防线：
 *   ① 目标硬夹紧 —— 目标除了软限位，再夹一道按【标定碳膜段】换算出的角度区间
 *      （两端各内缩 SERVO_BAND_MARGIN_DEG）。软限位没标（默认 0/360）也不会把
 *      滑臂推进缺口。
 *   ② 缺口逃逸 —— 万一已经越界（惯性冲过头、标定缺失），若"最后一次可信位置"
 *      停在端点附近，就按反方向给一个限幅限时的蠕动，把滑臂拉回碳膜段；
 *      回到段内立刻恢复闭环，不需要人工干预。
 */
#define SERVO_BAND_CLAMP_ENABLE    1
#define SERVO_BAND_MARGIN_DEG      20      /* 0.1°：两端各内缩 2.0° */

#define SERVO_ESCAPE_ENABLE        1
#define SERVO_ESCAPE_DUTY_PCT      20      /* 逃逸占空比 = SERVO_DUTY_MAX × 20% */
#define SERVO_ESCAPE_MS            600     /* 单次逃逸最长时间（超时放弃 + 进入冷却） */
#define SERVO_ESCAPE_NEAR_DEG      100     /* 最后可信位置距端点 ≤10.0° 才动手 */
#define SERVO_ESCAPE_RETRY_MS      1000    /* 两次逃逸之间的冷却 */

/* ==================== 独立看门狗（IWDG） ====================
 *
 * 1 = 启用 IWDG。★这是"从机把整条总线拽死"的最后一道保险。
 *
 * 上面那三只看门狗（BUSY 100ms / SCL 200ms / 进 STOP 前等空闲）全都跑在
 * 【主循环】里 —— 只有 CPU 还活着，才轮得到它们执行。而真正的死法恰恰是
 * CPU 不活了：
 *   · HardFault（空指针、未对齐访问、栈溢出）→ 卡在 HardFault_Handler 死循环
 *   · 中断里等某个标志（I2C ISR 是最可能的一个）→ 主循环永远拿不到 CPU
 *   · 外设异常导致 HAL 的 while 等待永不返回
 * 这些情况下 SDA 会停在"正在输出 0"的那一拍，主机永久 timeout，
 * 而任何软件恢复代码都执行不到 —— 这就是"关下拉也救不回来"的真正原因。
 * IWDG 由独立的 LSI 驱动，CPU 死了照样计时；溢出 → 整片复位 → 引脚回到
 * 复位态（输入/高阻）→ 总线自动松开，主机下一次 probe 就能拿回 ACK。
 *
 * 时间基准：LSI = 32768Hz（system_py32f030.c 的 LSI_VALUE）
 *   T = 4 × 2^PR × RLR / 32768
 *   PR = /64 → 1.953ms/计数；RLR = 256 → 约 500ms
 * 主循环一轮 < 20ms（2ms 闭环 + 6 通道 ADC 各 ≤2ms），500ms 余量充足，
 * 又能在真卡死时半秒内脱身。
 *
 * ★代价一：IWDG 一旦启动【无法关闭】（只有复位能清），且 STOP 期间一般不停止
 *   计数 → 与 SERVO_SLEEP_ENABLE 互斥。
 * ★代价二：复位后到 Studio_GPIO_Init 之间约几毫秒，10 路 PWM 处于复位态
 *   （输入/高阻）。若 FM116C 输入端没有外部下拉，这段时间可能拾噪 ——
 *   若现场观察到"偶发抽动"，先查这 10 路有没有 10k↓GND。 */
/* ★★ 临时诊断：置 0 定位"0x10 完全不应答 + Keil 烧录 Flash Timeout"。
 *   2026-11-17：现象是 BOOT0=0（Flash 启动）时 Keil 连不上/烧不进，
 *   BOOT0=1（bootloader）时正常 —— 这是 IWDG 500ms 在 halt 期间复位芯片的典型表现。
 *   关掉之后：
 *     · Keil 不再需要 Connect-under-Reset 也能烧；
 *     · 若 0x10 立刻恢复应答 → 确认是 init 卡死被狗反复复位，接着查卡死点；
 *     · 若仍不应答 → 与看门狗无关，转到 i2c_hw_init 失败（FAULT bit3）。
 *   ★定位完必须改回 1（生产不能没有看门狗）。 */
#define SERVO_IWDG_ENABLE       0
#define SERVO_IWDG_PRESCALER    0x00000004u   /* IWDG_PR_PR_2 = /64 */
#define SERVO_IWDG_RELOAD       256u          /* ×1.953ms ≈ 500ms */

#if SERVO_SLEEP_ENABLE && SERVO_IWDG_ENABLE
#error "STOP 睡眠与 IWDG 不能同时启用：IWDG 启动后无法关闭，STOP 期间仍会计数，睡下去必然被看门狗复位。"
#endif

/* ==================== I2C 从机 ==================== */

#define SERVO_I2C_ADDR7         0x10            /* 7 位地址（技术方案 §2.10） */
#define SERVO_I2C_OAR_VALUE     (SERVO_I2C_ADDR7 << 1)   /* ★HAL 直接写 OAR1 的 ADD[7:1]，不移位 */
#define SERVO_I2C_TIMEOUT_MS    100

/* ---- 寄存器文件（字节编址，多字节量为【小端】） ----
 *
 *  [状态与命令]
 *   0x00  STATUS      R   bit0=INITED, bit1..5=关节1..5 堵转标志, bit6=5V_SENSE 电平,
 *                         bit7=至少一个关节"位置未知"（细节见 0xCB POS_VALID）
 *   0x01  CMD         W   bit0=进 STOP（写完由从机执行）
 *                         bit1=立即结束全部关节的开环测试
 *   0x02  VERSION     R   固件版本
 *   0x03  FAULT       R   bit0=I2C 溢出, bit1=ADC 未校准, bit2=ADC 初始化失败,
 *                         bit3=I2C 初始化失败（见下方 SERVO_FT_*）
 *   0x04  DIR_MASK    RW  uint8 运行期方向掩码（上电 = SERVO_MOTOR_DIR_MASK）
 *   0x05  OPL_MS      RW  uint8 开环测试单次时长 ×100ms（写 0 → 用默认 20 = 2s）
 *
 *  [实时数据]
 *   0x10..0x19  TARGET_1..5    RW  int16 (0.1°)，写满 2 字节即生效并重开屏蔽窗口
 *   0x20..0x29  POS_1..5       R   int16 (0.1°)，2ms 刷新
 *   0x30..0x39  STALL_1..5     RW  uint16 堵转计数；写 0 清除该关节堵转标志
 *   0x40..0x49  ADCRAW_1..5    R   uint16 原始 ADC 码（标定用）
 *   0x50..0x59  OPENDUTY_1..5  RW  int16 写非 0 = 该关节进入开环测试（±2399 夹紧）；
 *                                      到点或写 0 自动回 0，读回非 0 表示"测试进行中"
 *   0x60..0x69  DUTY_1..5      R   int16 最近一次【实际写入 CCR】的有符号占空比
 *                                      （已含方向掩码与限幅；正 = IN1 输出）
 *
 *  [逐关节标定（2026-10-16 新增）] —— 每个区都是 5 组 × 2 字节 = 10 字节连续，
 *   可一次事务整块读/写；写【高字节】(奇地址) 时才生效，避免半字中间态。
 *   0x70..0x79  CAL_ADC_MIN_1..5    RW  uint16 碳膜段端点 A 的 ADC 码（0..4095）
 *   0x80..0x89  CAL_ADC_MAX_1..5    RW  uint16 碳膜段端点 B 的 ADC 码（允许 < A = 装反）
 *   0x90..0x99  CAL_DEG_AT_MIN_1..5 RW  int16  端点 A 对应的角度（0.1°）
 *   0xA0..0xA9  CAL_DEG_AT_MAX_1..5 RW  int16  端点 B 对应的角度（0.1°）
 *                                     例：0 ~ 3600 → 读数直接就是绝对角 0~360.0°
 *   0xB0..0xB9  LIM_DEG_MIN_1..5    RW  int16  软限位下限（0.1°，行程内、避开缺口）
 *   0xC0..0xC9  LIM_DEG_MAX_1..5    RW  int16  软限位上限
 *   0xCA        CAL_FLAGS   RW  uint8 bit0..4 = 该关节标定有效（★未置位的关节输出恒 0）
 *   0xCB        POS_VALID   R   uint8 bit0..4 = 该关节本次读数有效（2ms 刷新）
 *   0xCC        CMD2        W   uint8 bit0 = 恢复默认标定并清 CAL_FLAGS
 *                                      bit1 = 立即重读位置并把目标同步为当前位置
 *
 *  [事件中断（v1.8）] —— 配合 PA5 的 INT 输出线，主机由"轮询"改为"中断驱动"
 *   0xCD        INT_REASON  R   uint8 事件锁存位（SERVO_INT_*）；置位后保持，直到写 0xCE 清
 *   0xCE        INT_CLEAR   W   uint8 写 1 清对应位；★一次只写 1 字节（指针会自动递增到 0xCF）
 *   0xCF        INT_CFG     RW  uint8 事件使能掩码（位定义同上，默认 SERVO_INT_CFG_DEF 全开）
 *                               ★未被使能的事件不置位、也不拉 INT；清位后若已无待处理
 *                                 事件，INT 脚立即回到无效电平（低有效 = 释放上拉）
 *
 *  ★ POS / ADCRAW / DUTY 三个块都是 10 字节连续，可用【一次事务】整块读回。
 */
#define SERVO_REG_STATUS             0x00
#define SERVO_REG_CMD                0x01
#define SERVO_REG_VERSION            0x02
#define SERVO_REG_FAULT              0x03
#define SERVO_REG_DIR_MASK           0x04
#define SERVO_REG_OPL_MS             0x05
#define SERVO_REG_TARGET_BASE        0x10
#define SERVO_REG_POS_BASE           0x20
#define SERVO_REG_STALL_BASE         0x30
#define SERVO_REG_ADC_BASE           0x40
#define SERVO_REG_OPENDUTY_BASE      0x50
#define SERVO_REG_DUTY_BASE          0x60
#define SERVO_REG_CAL_ADC_MIN_BASE   0x70
#define SERVO_REG_CAL_ADC_MAX_BASE   0x80
#define SERVO_REG_CAL_DEG_AT_MIN_BASE 0x90
#define SERVO_REG_CAL_DEG_AT_MAX_BASE 0xA0
#define SERVO_REG_LIM_DEG_MIN_BASE   0xB0
#define SERVO_REG_LIM_DEG_MAX_BASE   0xC0
#define SERVO_REG_CAL_FLAGS          0xCA
#define SERVO_REG_POS_VALID          0xCB
#define SERVO_REG_CMD2               0xCC
#define SERVO_REG_INT_REASON         0xCD    /* R   事件锁存位（SERVO_INT_*） */
#define SERVO_REG_INT_CLEAR          0xCE    /* W   写 1 清事件位 */
#define SERVO_REG_INT_CFG            0xCF    /* RW  事件使能掩码（最后 1 字节） */
#define SERVO_REG_SPACE              0xD0    /* 寄存器空间大小（字节） */

/* STATUS 位 */
#define SERVO_ST_INITED         0x01
#define SERVO_ST_STALL_SHIFT    1       /* bit1..bit5 → 关节 0..4 */
#define SERVO_ST_5V_SENSE       0x40
#define SERVO_ST_POS_UNKNOWN    0x80    /* bit7：至少一个关节位置未知（细节看 0xCB） */

/* CMD 位 */
#define SERVO_CMD_SLEEP         0x01
#define SERVO_CMD_CLEAR_OPL     0x02    /* 立即结束全部关节的开环测试 */

/* CMD2 位 */
#define SERVO_CMD2_CAL_RESET    0x01    /* 恢复默认标定并清 CAL_FLAGS */
#define SERVO_CMD2_RESYNC       0x02    /* 位置重读 + 目标同步为当前位置 */

/* FAULT 位（SERVO_REG_FAULT）
   ★ 初始化失败不再挂死在 Error_Handler，而是记到这一字节上报：
     只要 I2C 还能通，ESP32 就能读出"到底哪一步初始化失败了"。 */
#define SERVO_FT_I2C_OVF        0x01    /* bit0 I2C 溢出 / 丢字节 */
#define SERVO_FT_ADC_CAL        0x02    /* bit1 ADC 校准失败 */
#define SERVO_FT_ADC_INIT       0x04    /* bit2 ADC 初始化或通道配置失败 */
#define SERVO_FT_I2C_INIT       0x08    /* bit3 I2C 初始化失败（从机没上线） */
#define SERVO_FT_NOT_CALIBRATED 0x10    /* bit4 有未标定的关节（提示，不是故障） */
#define SERVO_FT_I2C_STUCK      0x20    /* bit5 总线 BUSY 卡死，已强制释放并重挂 I2C */
#define SERVO_FT_IWDG_RESET     0x40    /* bit6 上一次启动是 IWDG 复位（看门狗救过一次） */
#define SERVO_FT_SW_RESET       0x80    /* bit7 上一次启动是软件自复位（总线救不回来 → NVIC_SystemReset） */

/* 固件版本。★ 改动寄存器表/行为时必须递增 —— ESP32 侧有 BSP_SERVO_FW_VERSION_EXPECT
   与之比对，版本不符会明确告警，省掉"改了从机但没烧进去"这种排查。 */
#define SERVO_FW_VERSION        0x18    /* v1.8：+ PA5 INT 事件输出（INT_REASON 0xCD / INT_CLEAR 0xCE / INT_CFG 0xCF）
                                         *       ★ADC 扫描改为 IN0..IN4（PA5 让给 INT）
                                         *       v1.7：+ 总线连续 5 次救不回来 → 整片自复位（等效按复位键）
                                         *       v1.6：目标硬夹紧碳膜段 + 缺口自动回拉
                                         *       v1.5：IWDG 500ms；- STOP 睡眠（与 IWDG 互斥）
                                         *       v1.4：5V 缺失时停输出 + SCL 时钟延展卡死看门狗
                                         *       v1.3：主机命令睡眠 + 总线卡死自恢复 */

/* ==================== API ==================== */

/* 一次性初始化：修正 Studio 配置的偏差 + 启动 PWM/ADC/时基/I2C/EXTI。
   必须在 Studio_*_Init() 之后调用（见 main.c 的 USER CODE 2）。 */
void servo_app_init(void);

/* 主循环体：2ms 闭环、睡眠判定。不阻塞调用、不做忙等。 */
void servo_app_loop(void);

/* ---- 中断入口（由 py32f030_it.c 调用；不要在别处直接调用） ---- */
void servo_app_i2c_isr(void);           /* I2C1_IRQHandler            */
void servo_app_tim17_isr(void);         /* TIM17_IRQHandler  → 2ms 节拍 */
void servo_app_exti_isr(uint16_t pin);  /* EXTI4_15_IRQHandler（只用 PA7）*/

/* ---- 调试辅助（角度单位均为 0.1°） ---- */
int16_t  servo_app_get_pos(uint8_t joint);      /* 当前角度 ·10 */
int16_t  servo_app_get_target(uint8_t joint);   /* 目标角度 ·10 */
uint16_t servo_app_get_adc(uint8_t joint);      /* 原始 ADC 码 */
bool     servo_app_is_stalled(uint8_t joint);
bool     servo_app_is_pos_valid(uint8_t joint); /* 该关节读数是否有效（标定区间内） */
int16_t  servo_app_get_duty(uint8_t joint);     /* 最近一次实际写入 CCR 的有符号占空比 */
uint8_t  servo_app_get_dir_mask(void);          /* 运行期方向掩码 */
uint8_t  servo_app_get_cal_flags(void);         /* 已标定关节位掩码 */
