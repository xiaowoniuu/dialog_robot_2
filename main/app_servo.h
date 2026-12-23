#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "bsp_servo.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 关节运动控制（总线舵机板 PY32F030 @ I2C0 0x10）
 *
 * 分工：
 *   本模块  —— 舵机电源时序、目标角度下发、位置/堵转回读、缺件降级
 *   从机板  —— 位置闭环 PI（2ms 节拍）、堵转保护（"位置不跟随"判据）、STOP 睡眠
 *
 * 策略：
 *   ① 供电顺序不能反：先开 +5V_SERVO，等 APP_SERVO_BOOT_MS 给 PY32 启动时间，
 *      再探测。反过来必然探测失败（PY32 唤醒后 15~20ms 内 I2C 不应答）
 *   ② 探测不到 = 从机不在 → 关掉舵机电源并降级返回 ESP_OK。
 *      既没通信又给 5V 通电，只会白耗电并让舵机处于"有电无指令"的乱抖边缘
 *   ③ 周期回读位置与 STATUS（APP_SERVO_PERIOD_MS）；某关节【首次】出现堵转时
 *      打一条 WARN，恢复时打 INFO
 *   ④ 下发目标后由从机自己闭环，主板不做插值；要连续轨迹（关键帧/限速）再加
 *   ⑤ ★事件中断（APP_SERVO_INT_ENABLE，IO40）：从机堵转/到位/位置丢失·恢复/
 *      5V 变化/故障/开环结束/复位都会拉低 INT，servo_int_task 立刻刷新
 *      STATUS/POS/POS_VALID 并清位 —— 发现延迟从"最多 200ms"降到 1~2ms，
 *      从机复位（标定已回出厂默认）也能立刻补发 NVS 标定。
 *      轮询【不取消】：它负责兜底、边沿日志与 FAULT/ADCRAW 慢速诊断。
 *
 * ⚠️ 角度单位为 0.1°：单圈绝对角 0.0~360.0°（3600 = 360.0°）。
 *    ★从机 v1.2 起不再是 ±90°；实际可用行程由逐关节标定的软限位决定，
 *      超范围会被从机夹紧（不报错）。屏与命令行的口径与此完全一致。
 */

/* 启动。内部顺序：开舵机电源 → 等待 → bsp_servo_init → 建轮询任务。
   从机缺件时降级返回 ESP_OK（与 app_als 的约定一致，绝不阻塞启动） */
esp_err_t app_servo_start(void);

/* 从机是否在线（缺件、掉线、或已被命令进 STOP 后为 false） */
bool app_servo_online(void);

/* 下发单关节目标角度。从机不在线 → ESP_ERR_INVALID_STATE。
 * ★内部会取【动作锁】（超时 APP_SERVO_SET_LOCK_MS）：另一套动作正在执行时
 *   返回 ESP_ERR_TIMEOUT 而不是把人家走到一半的目标改掉。
 * ★I2C 写失败会自动重试一次（总线被触摸/电量轮询挤掉很常见）。 */
esp_err_t app_servo_set_angle(bsp_servo_id_t id, int16_t deg100);

/* 一次下发全部关节；数组顺序 = BSP_SERVO_J1..J5（同样受动作锁保护） */
esp_err_t app_servo_set_all(const int16_t deg100[BSP_SERVO_JOINT_NUM]);

/* ---------------- 动作串行化（一套动作 = 去 → 停 → 回） ----------------
 *
 * 用法：
 *     if (app_servo_motion_begin(600)) {
 *         app_servo_set_angle(id, to);
 *         app_servo_wait_arrived(id, to, 40, 900);
 *         vTaskDelay(...);
 *         app_servo_set_angle(id, back);
 *         app_servo_wait_arrived(id, back, 40, 900);
 *         app_servo_motion_end();
 *     }
 *
 * ★是【递归锁】：action 序列里再调 app_servo_set_angle() 不会自锁。
 *   拿不到锁就立即返回 false —— 调用方应跳过这套动作，绝不无限等待。
 */
bool app_servo_motion_begin(uint32_t timeout_ms);
void app_servo_motion_end(void);

/* 等该关节的【实际位置】进入 target ± tol（0.1°，按 0~3600 环形比较）。
 * 返回 true = 到位；false = 超时 / 从机离线 / 该路位置不可信（POS_VALID=0）。
 * ★位置来自缓存：开了事件中断时，从机"到位"那一刻就会刷新（延迟 1~2ms）；
 *   没开（或 INT 线没接）时靠 200ms 轮询，判定延迟最多一个轮询周期。 */
bool app_servo_wait_arrived(bsp_servo_id_t id, int16_t target,
                            int16_t tol_deg100, uint32_t timeout_ms);

/* ---------------- 基本姿态（Home）----------------
 *
 * 概念：5 个关节的一组"初始态"。存在 NVS 里，掉电不丢。
 *
 * 用法（CLI）：
 *     svo save      把【当前实际姿态】记为基本状态（要求 5 路 POS_VALID 都为 1）
 *     svo home      一键归位：5 路同步插补 → 一起动、一起停
 *     svo pose      打印已保存的基本姿态
 *
 * 同步归位：总时长由行程最大的那一路决定，其余关节按同一进度插值，
 * 每 APP_SERVO_SYNC_FRAME_MS 下发一帧。这样 5 个电机同起同停，
 * 而不是"各跑各的、快的先停"。
 */

/* 启动时自动调用；NVS 里没有记录不算错（返回 ESP_ERR_NOT_FOUND） */
esp_err_t app_servo_home_load(void);

/* ---------------- 逐关节标定持久化 ----------------
 *
 * ★从机（PY32）【不保存】标定：0x70..0xCA 是纯 RAM，复位就回出厂默认
 *   （200/3900 ↔ 0~360，软限位 0..360 = 不设防）。而"目标越过碳膜端点 →
 *   滑臂进缺口 → POS_VALID=0 → 切断输出 → 再也调不动"正是这么来的。
 * 所以由主机存一份，每次上线重新下发：
 *   开机探测成功 / 掉线重连成功 / 手动开 5V / 断电重启 / 从机 IWDG 复位后。
 */

/* 从从机读回 5 路标定 + CAL_FLAGS → NVS。`svo cal` 写成功后自动调用。 */
esp_err_t app_servo_cal_save(void);

/* NVS → 从机（含 CAL_FLAGS）。NVS 里没有记录返回 ESP_ERR_NOT_FOUND。 */
esp_err_t app_servo_cal_load(void);

/* 上线回调专用：调 load，失败只告警、不挡"从机已上线"。
   没有记录时提示"正在用出厂默认标定"。 */
esp_err_t app_servo_cal_push(void);

/* ---------------- 运行期方向掩码持久化（从机 0x04） ----------------
 *
 * 从机不保存 DIR_MASK：每次复位都回到编译期 SERVO_MOTOR_DIR_MASK。
 * 而"某几路电机的极性相对电位器是反的"取决于这一批的电机/驱动接线，
 * 现场用 `svo dir <j> flip` 调好后必须能记住，否则每次重启都要重翻 ——
 * 翻之前那几路是正反馈，一给目标就冲到碳膜端点，POS_VALID=0 直接断力。
 */

/* 从从机读回当前 DIR_MASK → NVS。`svo dir` 写成功后自动调用。 */
esp_err_t app_servo_dir_save(void);

/* NVS → 从机。NVS 里没有记录返回 ESP_ERR_NOT_FOUND（此时保持从机编译期默认）。 */
esp_err_t app_servo_dir_push(void);

/* 把当前实际位置存为基本姿态。任一路位置不可信 → 拒绝保存（避免存垃圾坐标） */
esp_err_t app_servo_home_save(void);

/* 取已保存的基本姿态；未保存 → false */
bool app_servo_home_get(int16_t out_deg100[BSP_SERVO_JOINT_NUM]);

/* 一键归位（内部取动作锁，持锁到全部到位/超时）。
 *   ESP_OK            → 5 路都在超时内到位
 *   ESP_ERR_NOT_FOUND → 还没保存过基本姿态
 *   ESP_ERR_TIMEOUT   → 已下发但有一路没在超时内到位（看日志的 Jx 行）
 *   ESP_ERR_INVALID_STATE → 从机离线 */
esp_err_t app_servo_go_home(void);

/* ---------------- 空闲自动归位 ----------------
 *
 * 最后一次成功下发目标后 N 秒无新动作 → 自动回初始态。0 = 关闭。
 * ★只在"保存过初始态 + 从机在线 + 非省电 + 非动画回放"时生效。
 * ★归位跑在独立任务里（不在 servo_task 里），否则 wait_arrived 读不到
 *   位置缓存、必然误报超时。
 */
/* 当前生效值 */
uint16_t  app_servo_auto_home_s(void);
/* NVS 里存着的值（用于告诉上位机"改了但没保存"） */
uint16_t  app_servo_auto_home_saved_s(void);

/* ★两步走，对应调试台的「应用（临时）」→「保存到设备」：
     set_auto_home_s()  → 只改运行时，掉电丢失
     save_auto_home_s() → 把当前运行时值写 NVS，重启不丢
   这样调参时可以反复试，确认满意再存 Flash。 */
esp_err_t app_servo_set_auto_home_s(uint16_t sec);
esp_err_t app_servo_save_auto_home_s(void);

/* ---------------- 公共插补 ----------------
 *
 * 从当前位置线性插补到 target，五路同起同停，每 APP_SERVO_SYNC_FRAME_MS 下发一帧。
 *   total_ms == 0 → 按 APP_SERVO_SYNC_DEG_PER_S 算时长，并夹到 SYNC_MIN/MAX（归位用）
 *   total_ms >  0 → 直接用该时长（只保证不短于 2 帧），关键帧动画的长过渡靠这条
 * 任一路 POS_VALID=0 → 跳过插补，直接下发终态。
 *
 * ★调用方必须已经持有动作锁（app_servo_motion_begin），本函数不再自己取。
 */
esp_err_t app_servo_move_interp(const int16_t target[BSP_SERVO_JOINT_NUM],
                                uint32_t total_ms);

/* 最近一次【下发】的目标角度（0.1°） */
int16_t app_servo_get_target(bsp_servo_id_t id);

/* 最近一次【回读】的实际角度（0.1°）；从机不在线时为 0。
   ★该路"位置未知"时它保持上一次可信值不动（不再被回写成目标），
     要判断可信性请用 app_servo_is_pos_valid()。 */
int16_t app_servo_get_pos(bsp_servo_id_t id);

/* 该关节本次读数是否可信（从机 POS_VALID(0xCB) 位 = 落在标定碳膜段内）。
   false = 从机已切断该路输出（缺口 / 滑臂断线 / 激励没电 / 未标定），P 值冻结不动 ——
   这是区分"从机不驱动"和"机械卡住"的唯一依据，UI 与诊断都靠它。 */
bool app_servo_is_pos_valid(bsp_servo_id_t id);

/*
 * 最近一次回读的某关节电位器原始 ADC 码（12 位）。
 *   *ok = false → 还没读到过（刚上线 / 从机离线），此时返回值无意义。
 * ★v1.2 起"读数是否可信"不再靠 ADC 阈值判断 —— 那个阈值是逐关节标定出来的，
 *   ESP32 这边不该硬编码。要看 app_servo_is_pos_valid()。
 *   ADCRAW 现在主要用于【标定】：转动关节时观察它找碳膜的递增段。
 */
uint16_t app_servo_get_adcraw(bsp_servo_id_t id, bool *ok);

/* 最近一次回读的从机 FAULT 位（位定义见 BSP_SERVO_FT_*）；0 = 正常 */
uint8_t app_servo_get_fault(void);

/* 最近一次回读的 STATUS 原始字节（位定义见 bsp_servo.h） */
uint8_t app_servo_get_status(void);

/* 某关节当前是否堵转（取自 STATUS 位） */
bool app_servo_is_stalled(bsp_servo_id_t id);

/* 清除某关节的堵转标志与计数；从机会重新给一次 150ms 启动窗口 */
esp_err_t app_servo_clear_stall(bsp_servo_id_t id);

/* 让所有电机"松开"：把目标设成当前位置 → 误差 0 → 从机输出占空比 0（FM116C 待机）。
   ⚠️ 这是"不加力"，不是"断电"；要断力请用 bsp_power_enable_servo(false) */
esp_err_t app_servo_relax_all(void);

/* 手动给从机断电重启（等价于"拔插舵机线"）：断电 → 等 → 上电 → init + RESYNC。
 * 只用于"5V 一直开着、0x10 却不应答"的救场（例如从机被别的路径叫进过 STOP）。
 * ★代价：断电窗口里电机没有力矩，机械臂可能下垂。只是想让从机重启的话，优先用
 *   app_servo_reset_slave()（拉 NRST，5V 不断）。 */
esp_err_t app_servo_power_cycle_slave(void);

/* ★给从机硬复位（IO41 → PY32 NRST，低脉冲）：5V 不断 → 电机保持力矩。
 *
 * 适用：从机把 SDA 钳死、0x10 + 触摸 0x38 一起不应答（总线已死）。
 * 做的事：拉低 NRST → 等 APP_SERVO_BOOT_MS → bsp_servo_init()
 *         → 补发 NVS 标定 → RESYNC（目标=当前位置）。
 *   ⚠️ NRST 复位清 RAM：标定回出厂默认（限位不设防），所以"补标定"这一步不能省，
 *      顺序也不能和 RESYNC 反过来（标定决定 ADC↔角度映射）。
 * 返回：ESP_OK = 复位后从机应答；ESP_ERR_INVALID_STATE = 正在上电窗口内或距上次
 *       复位不足 APP_SERVO_HW_RESET_MIN_GAP_MS（被节流）；其它 = 仍不应答。
 */
esp_err_t app_servo_reset_slave(void);

/* ★舵机 +5V 上下电（最简）—— 所有 UI/语音/CLI 的电源开关都走这两个。
 *
 * 关（off）：IO42 拉低，完事。没有 CMD_SLEEP、没有 NACK 确认、没有总线校验、
 *            也不会因为任何检查失败而"拒绝断电"。
 * 开（on） ：IO42 拉高 → 等 APP_SERVO_BOOT_MS → bsp_servo_init()（失败只告警，
 *            由 servo_task 继续重连）→ RESYNC（目标=当前位置，绝不猛冲）。
 *
 * ★安全性前提：从机固件 SERVO_AUTO_SLEEP_ON_5V_LOSS=0 —— 它只认主机的
 *   CMD_SLEEP 才睡。主机既然不再发，断电时 PY32 一直醒着（常开 +3V3），
 *   I2C 常在线，5V 回来也不需要上升沿唤醒。 */
esp_err_t app_servo_power_off_safe(void);
esp_err_t app_servo_power_on_safe(void);

#ifdef __cplusplus
}
#endif
