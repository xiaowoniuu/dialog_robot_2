/*
 * 关节运动控制（总线舵机板 PY32F030 @ I2C0 0x10）
 *
 * 与 app_als 同一套约定：
 *   · 对外只有 app_xxx_start()，内部自建任务
 *   · 缺件一律降级（LOGW + 返回 ESP_OK），绝不阻塞 app_main
 *   · 周期任务只读回读、不在里面做长阻塞
 */

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs.h"          /* 基本姿态（Home）掉电保存 */

#include "bsp_i2c.h"
#include "bsp_pins.h"     /* BSP_SERVO_INT（事件中断线 IO40） */
#include "bsp_power.h"
#include "bsp_servo.h"

#include "app_config.h"
#include "app_anim.h"     /* 空闲归位要避开动画回放（app_anim_is_playing） */
#include "app_idle.h"
#include "app_servo.h"

static const char *TAG = "servo";

/* 慢速诊断（从机 FAULT + 5 路 ADCRAW）的分频系数。
   这两项只跟硬件接线有关、变化极慢，但每 200ms 读 6 次会挤占触摸（50Hz）的带宽，
   所以每 SERVO_SLOW_DIV 个轮询周期读一轮 ≈ 1s。 */
#define SERVO_SLOW_DIV  5

/* ---------------- 对外状态 ---------------- */

static volatile uint8_t s_status;                            /* 最近一次 STATUS */
static volatile int16_t s_target[BSP_SERVO_JOINT_NUM];       /* 最近下发的目标 */
static volatile int16_t s_pos[BSP_SERVO_JOINT_NUM];          /* 最近回读的位置 */
static volatile uint16_t s_adcraw[BSP_SERVO_JOINT_NUM];      /* 最近回读的电位器原始 ADC 码 */
static volatile uint8_t  s_adc_ok;                           /* bit i = 关节 i 的 ADC 读到过 */
static volatile uint8_t  s_pos_valid;                        /* bit i = 关节 i 读数可信(0xCB) */
static uint16_t s_adc_logged[BSP_SERVO_JOINT_NUM];           /* 上次打日志时的 ADC 值（用于节流） */
static uint8_t  s_pos_valid_logged = 0xFF;                   /* 上次打日志时的 POS_VALID */
static volatile uint8_t  s_fault;                            /* 最近回读的从机 FAULT 位 */

/* 动作级互斥（递归锁）：一套"去 → 停 → 回"期间，别的调用方只能排队。
   为什么必须是递归的：动作序列持锁后，内部每一步还要调 app_servo_set_angle()。 */
static SemaphoreHandle_t s_motion;

/* 主机正在上电唤醒窗口：servo_task 这段时间必须闭嘴（不 probe、不 recover）。
   PY32 从 STOP 醒来要重配时钟 + 重挂 I2C，任何事务都会打断它。 */
static volatile bool s_waking = false;

/* 总线钳死的告警只打一次，别每 60 秒刷一条 */
static bool s_bus_dead_warned = false;

/* 从机被 IWDG 复位过之后只需补发一次标定。
   ★定义必须在这里（servo_task 在文件前部就要用），不能挪到标定小节里。 */
static bool s_cal_repush_done = false;

/* 有人手动要求上线过（`svo wake` / 电源开关）。APP_SERVO_PROBE_AT_BOOT=0 时，
   轮询任务只有看到这个标记才会去碰 0x10。 */
static volatile bool s_manual_wake = false;

/* ---- 空闲自动归位 ----
   s_last_motion_ms：最后一次【成功下发目标】的时刻。0 = 当前不计时
     （刚上电 / 刚归位完，必须再有新动作才开始累计）。
   s_home_running：归位进行中，防止重入。
   s_auto_home_s：空闲秒数，0 = 关闭。运行期可改、存 NVS。 */
static volatile uint32_t s_last_motion_ms;
static volatile bool     s_home_running;
static uint16_t          s_auto_home_s;        /* 当前生效（运行时） */
static uint16_t          s_auto_home_saved_s;  /* NVS 里存的，用于告诉上位机"改了没存" */

/* 基本姿态（Home）。★必须定义在文件前部：servo_task 的空闲归位判定要读 s_home_valid，
   而"基本姿态"小节在文件后半部分。 */
static int16_t s_home[BSP_SERVO_JOINT_NUM];
static bool    s_home_valid;

static inline bool motion_take(uint32_t timeout_ms)
{
    if (s_motion == NULL) return true;      /* 还没建（开机早期/子系统关闭）：退化为无锁 */
    return xSemaphoreTakeRecursive(s_motion, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

static inline void motion_give(void)
{
    if (s_motion) xSemaphoreGiveRecursive(s_motion);
}

/* 让"目标初值 = 当前位置"：上电与掉线重连两条路径都要走，所以抽成一个函数。
   少这一步的话目标会停在 0 —— 界面显示 0.00，而且下发第一个目标时电机会猛冲。 */
static void servo_sync_targets(void)
{
    for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
        int16_t p = 0;
        if (bsp_servo_read_pos((bsp_servo_id_t)i, &p) == ESP_OK) {
            s_pos[i]    = p;
            s_target[i] = p;
        }
    }
}

/*
 * 从机不该答时，把整条 I2C0 扫一遍 —— 一眼分清两种完全不同的故障：
 *   A. 一个器件都不应答 → 总线问题（接线 / M1 侧 4.7k 上拉 / 某从机把总线拉死）
 *   B. 触摸 0x38 在，只有 0x10 不在 → 就是那块板/那版固件的事
 * 只在开机探测失败时跑一次，不污染正常日志。
 */
static void servo_bus_scan(void)
{
    char   list[80];
    size_t used = 0;
    int    hits = 0;

    list[0] = '\0';
    for (uint8_t a = 0x08; a <= 0x77; a++) {
        if (!bsp_i2c_probe(a)) {
            continue;
        }
        hits++;
        if (used + 8 < sizeof(list)) {
            int r = snprintf(list + used, sizeof(list) - used, "%s0x%02X",
                             (hits > 1) ? " " : "", a);
            if (r > 0) {
                used += (size_t)r;
            }
        }
    }

    if (hits == 0) {
        ESP_LOGE(TAG, "I2C0 全扫：一个器件都没应答 →【总线问题，不是从机固件问题】"
                      "查 SCL=IO17/SDA=IO18、M1 侧 4.7k 上拉、是否有从机把 SDA/SCL 拉死");
        return;
    }

    ESP_LOGW(TAG, "I2C0 全扫到 %d 个器件：%s（触摸 0x38 / 光感 0x23 / 舵机 0x10）",
             hits, list);

    if (!bsp_i2c_probe(BSP_I2C_ADDR_FT5426)) {
        ESP_LOGW(TAG, "触摸 0x38 不在 → 总线半死，优先查硬件而不是从机代码");
    }
    if (bsp_i2c_probe(0x50)) {
        ESP_LOGW(TAG, "★ 0x50 有应答：极可能是 PY32 还在用 Studio 默认的 OwnAddress1=0xA0"
                      "（7 位 = 0x50）→ servo_app_init() 没执行到 i2c_hw_init()");
    }
}

/* ---------------- 总线健康判断 ---------------- */

static inline uint32_t uptime_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

/* 共享总线是否还活着：触摸 0x38 应答即可。
 * ★v2 起 INA226 已移除，0x38 是这条总线上唯一的"第三方证人"。
 * ★PY32 被惹毛时会按住 SDA，此时 0x38 也超时 —— 这就是"总线已死"的判据。
 *   继续 probe/recover 只会让钳制更久，所以 I2C 侧必须停手。
 *   v1.8 硬件起有 IO41 → PY32 NRST：**拉低这根线是唯一能让它松手的手段**
 *   （它由常开 3V3 供电，软件断不了电），见 app_servo_reset_slave()。 */
static bool bus_shared_alive(void)
{
    return bsp_i2c_probe(BSP_I2C_ADDR_FT5426);
}

/* ---------------- 从机断电重启 ---------------- */

/* 制造一次 +5V_SERVO 的下降沿 → 上升沿，强制 PY32 退出 STOP 重新上线。
 *
 * ★为什么不能只调 bsp_power_enable_servo(true)：
 *   它在 on == s_servo_on 时【直接 return】，一个 GPIO 边沿都不会产生。
 *   而从机的唤醒源就是 PA7 检到的上升沿 —— 所以"5V 一直开着、从机却已经
 *   睡下去"这种情况，软件怎么 probe 都救不回来，只有断电重上才行。
 *   用户"拔插舵机线就好了"正是这个动作的电气版。
 *
 * ★副作用：断电那 APP_SERVO_POWER_CYCLE_OFF_MS 里电机没有力矩，
 *   机械臂可能轻微下垂。
 * ★★重要：这个动作【默认不自动执行】（APP_SERVO_AUTO_POWER_CYCLE=0）。
 *   2026-10-20 实测：在从机还握着总线时切 5V，整条 I2C 立刻进入
 *   probe timeout，触摸/电量计一起失联 —— 比"从机不应答"严重得多。
 *   现在只留手动入口 `svo slaverst`，由人确认总线健康后再做。 */
static void servo_power_cycle(const char *why)
{
    /* 就是断电 → 等一会儿 → 上电。没有探活、没有总线恢复、没有静默窗口：
       制造一次 +5V_SERVO 的上升沿，让 PY32 重新上线。 */
    ESP_LOGW(TAG, "舵机断电重启（%s）", why);

    bsp_power_enable_servo(false);
    vTaskDelay(pdMS_TO_TICKS(APP_SERVO_POWER_CYCLE_OFF_MS));
    bsp_power_enable_servo(true);
    vTaskDelay(pdMS_TO_TICKS(APP_SERVO_BOOT_MS));
}

/* 手动触发的断电重启（CLI `svo slaverst`）。
 * 为什么留手动：自动做太危险（2026-10-20 实测把整条总线拉死），
 * 手动至少有串口日志和人在场。 */
esp_err_t app_servo_power_cycle_slave(void)
{
    s_waking = true;    /* 整个断电重启窗口里禁止 servo_task 插进来 */
    servo_power_cycle("手动");

    const esp_err_t err = bsp_servo_init();
    if (err == ESP_OK) {
        /* ★第一件事是补标定：从机断电期间一定被复位过，标定已回出厂默认（不设防），
           不先恢复碳膜段/限位就下目标，等于让它往缺口里冲。 */
        (void)app_servo_cal_push();
        (void)app_servo_dir_push();      /* 方向掩码同样是 RAM，复位就回编译期默认 */
        /* ★第二件事：目标 = 当前位置。断电期间关节可能被挪过，
           不 RESYNC 的话一给电就朝旧目标满占空比冲。 */
        (void)bsp_servo_cmd2(BSP_SERVO_CMD2_RESYNC);
        ESP_LOGI(TAG, "从机已应答并 RESYNC（目标=当前位置；芯片未被复位）");
    }
    s_waking = false;
    return err;
}

/* ---------------- 从机硬复位（IO41 → PY32 NRST） ----------------
 *
 * 与 app_servo_power_cycle_slave() 的分工：
 *   · power_cycle_slave()：断 5V —— 电机掉力、机械臂下垂，而且【从机其实没复位】
 *     （它由常开 3V3 供电，断 5V 只是让它以为舵机没电）；
 *   · reset_slave()      ：只拉 NRST —— 从机整体重启，5V 不断、力矩保持。
 *
 * ★NRST 复位 = 从机 RAM 全清：标定（0x70..0xCA）回出厂默认（限位不设防）、目标回 0。
 *   所以这里必须"先补标定、再 RESYNC"，顺序和 power_cycle 一样不能反。
 * ★节流：间隔不足 APP_SERVO_HW_RESET_MIN_GAP_MS 直接拒绝，防止上层在循环里狂调；
 *   返回 ESP_ERR_INVALID_STATE 时调用方应当安静地退避，不要当成故障打日志。
 */
esp_err_t app_servo_reset_slave(void)
{
    static uint32_t last_ms;

    if (s_waking) {
        return ESP_ERR_INVALID_STATE;    /* 别的上电/复位流程正在进行 */
    }
    const uint32_t now = uptime_ms();
    if (last_ms != 0 && (now - last_ms) < APP_SERVO_HW_RESET_MIN_GAP_MS) {
        return ESP_ERR_INVALID_STATE;    /* 节流：刚复位过，别又来一次 */
    }
    last_ms = (now != 0) ? now : 1;      /* 0 保留给"从没复位过" */

    s_waking = true;                     /* 窗口内禁止 servo_task 插进来 */

    const esp_err_t err_pulse = bsp_servo_reset_pulse(APP_SERVO_HW_RESET_LOW_MS);
    if (err_pulse != ESP_OK) {
        s_waking = false;
        return err_pulse;
    }

    /* PY32 重新跑 servo_app_init（I2C 最先初始化，约 20~30ms 后 0x10 才应答） */
    vTaskDelay(pdMS_TO_TICKS(APP_SERVO_BOOT_MS));

    const esp_err_t err = bsp_servo_init();
    if (err == ESP_OK) {
        (void)app_servo_cal_push();                  /* ★RAM 标定已被清 → 先补标定 */
        (void)app_servo_dir_push();                  /* ★方向掩码也是 RAM，一起补 */
        (void)bsp_servo_cmd2(BSP_SERVO_CMD2_RESYNC); /* ★再让目标 = 当前位置 */
        servo_sync_targets();
        s_cal_repush_done = true;                    /* 已经补过，别让 FAULT 轮询再补一遍 */
        ESP_LOGI(TAG, "从机硬复位完成（NRST，5V 未断）→ 标定已补发 + RESYNC");
    } else {
        ESP_LOGW(TAG, "硬复位后 0x10 仍不应答（%s）→ 交给轮询继续重连",
                 esp_err_to_name(err));
    }

    s_waking = false;
    return err;
}

/* ---------------- 舵机 +5V 上下电（最简） ---------------- */

/* 关舵机 = IO42 拉低。没有 CMD_SLEEP、没有 NACK 确认、没有总线校验。
 * ★为什么现在可以这么干：从机固件 SERVO_AUTO_SLEEP_ON_5V_LOSS=0，
 *   睡眠只认主机命令。既然主机再也不发 CMD_SLEEP，PY32 就一直醒着
 *   （靠常开 +3V3 供电），I2C 始终在线，5V 回来也不需要上升沿去唤醒它。 */
esp_err_t app_servo_power_off_safe(void)
{
    if (!bsp_power_servo_is_on()) return ESP_OK;
    bsp_power_enable_servo(false);
    ESP_LOGI(TAG, "舵机 +5V 已关闭（IO42 拉低）");
    return ESP_OK;
}

/* 开舵机 = IO42 拉高，等 5V 建立 + PY32 初始化，然后 init 一次。
 * 失败只告警：servo_task 的掉线重连会继续试，不用在这里挡路。 */
esp_err_t app_servo_power_on_safe(void)
{
    s_manual_wake = true;   /* 开机不探测时，靠这个标记放行轮询任务去试 0x10 */

    if (bsp_power_servo_is_on() && bsp_servo_online()) return ESP_OK;

    s_waking = true;                                /* 窗口内禁止 servo_task 插进来 */
    bsp_power_enable_servo(true);
    vTaskDelay(pdMS_TO_TICKS(APP_SERVO_BOOT_MS));   /* 5V 建立 + PY32 重配外设 */

    const esp_err_t err = bsp_servo_init();
    if (err == ESP_OK) {
        /* 先补标定（5V 关过 ⇒ 从机可能复位过 ⇒ 标定回出厂默认），再同步目标 */
        (void)app_servo_cal_push();
        (void)app_servo_dir_push();
        /* 目标 = 当前位置：断电期间关节可能被挪过，不许朝旧目标猛冲 */
        (void)bsp_servo_cmd2(BSP_SERVO_CMD2_RESYNC);
        ESP_LOGI(TAG, "舵机 +5V 已打开，从机在线");
    } else {
        ESP_LOGW(TAG, "舵机 +5V 已打开但从机未应答（%s）→ 交给 servo_task 继续重连",
                 esp_err_to_name(err));
    }
    s_waking = false;
    return err;
}

/* ---------------- 轮询任务 ---------------- */

/* 空闲自动归位：★必须单独一个任务，不能直接在 servo_task 里调 go_home()。
   原因：go_home 内部的 app_servo_wait_arrived() 依赖 servo_task 每 200ms 刷新
   的 s_pos 缓存；若从 servo_task 自己调，它会阻塞在那里，缓存不更新，
   到位判定必然超时 —— 表现就是"归位到一半报 TIMEOUT"。 */
static void auto_home_task(void *arg)
{
    (void)arg;

    const esp_err_t err = app_servo_go_home();

    ESP_LOGI(TAG, "空闲 %us → 自动归位（%s）",
             (unsigned)s_auto_home_s, esp_err_to_name(err));

    /* ★归位过程中 go_home 会反复调 set_all()，每次都会刷新 s_last_motion_ms。
       这里必须清 0，否则下一轮立刻又满足超时条件 → 无限归位。 */
    s_last_motion_ms = 0;
    s_home_running   = false;
    vTaskDelete(NULL);
}

static void servo_task(void *arg)
{
    (void)arg;

    int      prev_stall = 0;    /* 已上报过的堵转位图（bit0..4 → 关节 0..4） */
    unsigned fail       = 0;    /* 连续读取失败次数 */
    unsigned slow       = 0;    /* 慢速诊断分频计数 */
    uint8_t  prev_fault = 0xFF; /* 0xFF = 还没读到过（上线后强制打一次日志） */
    unsigned retry_ms   = APP_SERVO_PERIOD_MS;   /* 掉线重连的退避间隔（见下面注释） */
    unsigned dead_streak = 0;                    /* 连续重连失败次数（到阈值就断电重启） */

    while (1) {
        /* ★省电期间 +5V_SERVO 已断：别再每 200ms 去探测（必然失败，只会刷日志）。
           醒来后电源恢复，下面的重连分支会自动把从机重新拉起来。 */
        if (app_idle_is_asleep()) {
            vTaskDelay(pdMS_TO_TICKS(APP_SERVO_PERIOD_MS));
            continue;
        }

        /* ★主机自己正在上电唤醒窗口里：别 probe、别 recover。
           PY32 正在重配时钟 + 重挂 I2C，任何事务（尤其是 9 个恢复脉冲）
           都会把它打回原形（日志实证：上电 107ms 后 SCL=0，随后一直不应答）。 */
        if (s_waking) {
            vTaskDelay(pdMS_TO_TICKS(APP_SERVO_PERIOD_MS));
            continue;
        }

        /* ★开机静默窗口：这段时间【一次都不碰 0x10】。
           原因见 app_config.h 的 APP_SERVO_BOOT_QUIET_MS —— 实测过早探测
           会把 PY32 打进"按住 SDA"的死锁（事后只能靠 IO41→NRST 硬复位救）。
           静默期的目的是"一开始就别惹它"，不是"出事了再修"。 */
        if (uptime_ms() < (uint32_t)APP_SERVO_BOOT_QUIET_MS) {
            vTaskDelay(pdMS_TO_TICKS(APP_SERVO_PERIOD_MS));
            continue;
        }

        /* ---- 掉线重连：可能是 5V 被关过又开了 ----
         *
         * ★★ 这条路径会把共享 I2C 总线拖垮，必读：
         *   bsp_servo_init() 内部是「3 次 probe × 100ms 超时」，从机真掉线时
         *   一次调用就要占用总线最多 300ms；若像老代码那样每 200ms 重试一次，
         *   总线占用率 >50%，触摸（20ms 一次读）几乎全部超时 ——
         *   现象就是「触屏失灵」，而日志里只有 0x10 的 probe timeout，
         *   极容易被误判成"触摸芯片坏了 / I2C 总线挂了"。
         *
         *   所以这里做两件事：
         *     ① 先用一次轻量 probe 判断"在不在"（100ms 超时），不在就直接退避，
         *        不去走 bsp_servo_init() 的 3 次重试；
         *     ② 退避间隔 200 → 400 → 800 → 1600 → 3200 → 5000ms 递增，
         *        掉线时总线占用率降到 <2%，触摸完全不受影响。 */
        if (!bsp_servo_online()) {
            /* ★舵机电源被人为关掉时不探测：0x10 必然不在，探测只会白占总线，
               还会在每次失败时打一次总线恢复脉冲（触摸可能因此丢帧）。
               重新开启走 app_servo_power_on_safe()，它会自己 init 上线。 */
            if (!bsp_power_servo_is_on()) {
                vTaskDelay(pdMS_TO_TICKS(APP_SERVO_PERIOD_MS));
                continue;
            }

#if !APP_SERVO_PROBE_AT_BOOT
            /* 配置成"开机不碰 0x10"时，只有人手动要求（svo wake / 电源开关）才去探测 */
            if (!s_manual_wake) {
                vTaskDelay(pdMS_TO_TICKS(APP_SERVO_PERIOD_MS));
                continue;
            }
#endif

            /* ★先确认共享总线还活着：触摸 0x38 应答（v2 起 0x41 已随 INA226 移除）。
               触摸也不在 = 总线已被钳住（几乎总是 PY32 按住 SDA）。
               这时 probe 0x10、发 9 个恢复脉冲、重建 I2C 都只会让钳制更久。 */
            if (!bus_shared_alive()) {
#if APP_SERVO_AUTO_HW_RESET
                /* ★IO41 → PY32 NRST：这是"按驱动板复位键"的电气等价，
                   而且它不是 I2C 事务 —— 不会像 probe / 9 个脉冲那样把钳制拖更久，
                   也不用断 5V（断 5V 电机掉力、机械臂会下垂）。
                   返回 INVALID_STATE = 被节流或正在上电窗口内，安静退避即可。 */
                if (app_servo_reset_slave() == ESP_OK && bus_shared_alive()) {
                    ESP_LOGW(TAG, "硬复位后总线恢复（0x38 已应答），继续重连");
                    s_bus_dead_warned = false;
                    dead_streak = 0;
                    retry_ms    = APP_SERVO_PERIOD_MS;
                    continue;
                }
#endif
                if (!s_bus_dead_warned) {
                    s_bus_dead_warned = true;
#if APP_SERVO_AUTO_HW_RESET
                    ESP_LOGE(TAG, "I2C 已被钳住（0x38 不应答）→ 已尝试 NRST 硬复位仍无效；"
                                  "请按【舵机驱动板复位键】或拔插排线（冷却 %d ms 后自动重试）",
                             APP_SERVO_BUS_DEAD_COOLDOWN_MS);
#else
                    ESP_LOGE(TAG, "I2C 已被钳住（0x38 不应答）→ 停止一切探测；"
                                  "按【舵机驱动板复位键】或拔插排线即可恢复，之后自动重连（冷却 %d ms）",
                             APP_SERVO_BUS_DEAD_COOLDOWN_MS);
#endif
                }
                vTaskDelay(pdMS_TO_TICKS(APP_SERVO_BUS_DEAD_COOLDOWN_MS));
                continue;
            }
            s_bus_dead_warned = false;

            /* 只做一次轻量 probe；★不再发 9 个恢复脉冲 ——
               从机若正在 clock stretching，脉冲等于把它钉死在死锁里。 */
            if (!bsp_i2c_probe(BSP_I2C_ADDR_PY32) || bsp_servo_init() != ESP_OK) {
                /* ★主机侧复位只能救"主机状态机卡住"，救不了这两种情况：
                     ① 从机在 STOP 里睡着（只认 +5V_SERVO 上升沿）
                     ② 从机把 SDA 拉死（软件复位不会让它松手）
                   但 v1.8 起有 IO41 → NRST：整片重启能同时干掉 ①②，
                   且不动 5V（不掉力）。放到失败计数到阈值之后再做，避免
                   "从机还在初始化"被我们反复打断。 */
                ++dead_streak;
#if APP_SERVO_AUTO_HW_RESET
                if (dead_streak >= APP_SERVO_HW_RESET_FAILS &&
                    app_servo_reset_slave() == ESP_OK) {
                    dead_streak = 0;
                    retry_ms    = APP_SERVO_PERIOD_MS;
                    ESP_LOGW(TAG, "连续 %d 次重连失败 → 已 NRST 硬复位从机并重新上线",
                             APP_SERVO_HW_RESET_FAILS);
                    continue;
                }
#endif
#if APP_SERVO_AUTO_POWER_CYCLE
                if (dead_streak >= APP_SERVO_POWER_CYCLE_FAILS) {
                    dead_streak = 0;
                    servo_power_cycle("连续重连失败");
                }
#endif

                vTaskDelay(pdMS_TO_TICKS(retry_ms));
                retry_ms = (retry_ms < 5000u) ? retry_ms * 2u : 5000u;
                continue;
            }
            dead_streak = 0;
            retry_ms = APP_SERVO_PERIOD_MS;     /* 重新上线：恢复常规节奏 */
            ESP_LOGI(TAG, "舵机从机重新上线");
            prev_stall = 0;
            fail       = 0;
            slow       = SERVO_SLOW_DIV;    /* 上线后立刻把诊断读一遍 */
            prev_fault = 0xFF;
            s_adc_ok    = 0;                /* 旧读数作废，别让界面显示上一次的 */
            s_pos_valid = 0;                /* 位置可信位同理，等重新读到再置 */
            s_cal_repush_done = false;      /* 新一轮上线，允许再补发一次标定 */
            (void)app_servo_cal_push();     /* 先把标定补回从机（它可能被复位过） */
            (void)app_servo_dir_push();     /* 方向掩码同理：从机复位就回编译期默认 */
            servo_sync_targets();       /* 重连后同样"目标 = 当前位置"，不许猛冲 */
        }

        /* ---- STATUS ---- */
        uint8_t st = 0;
        if (bsp_servo_read_status(&st) != ESP_OK) {
            if (++fail >= APP_SERVO_FAIL_LIMIT) {
                ESP_LOGW(TAG, "连续 %u 次读取失败 → 判定从机离线", fail);
                bsp_servo_mark_offline();   /* 下一轮走上面的重连分支 */
                s_status    = 0;
                s_fault     = 0;
                s_adc_ok    = 0;            /* 离线后这些读数不再代表现场 */
                s_pos_valid = 0;
                fail     = 0;
            }
            vTaskDelay(pdMS_TO_TICKS(APP_SERVO_PERIOD_MS));
            continue;
        }
        fail     = 0;
        s_status = st;

        /* ---- 位置回读 ---- */
        for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
            int16_t p = 0;
            if (bsp_servo_read_pos((bsp_servo_id_t)i, &p) == ESP_OK) {
                s_pos[i] = p;
            }
        }

        /* ---- 位置可信位图（0xCB，1 字节；一次事务）----
           v1.2 的"位置未知门控"就靠它：该位为 0 时从机切断这一路输出、
           P 值冻结在最后一次可信值 —— 界面必须据此显示"这路没在驱动"。
           读失败就沿用上次的值（总比误报"全部未知"好）。 */
        uint8_t pv = 0;
        if (bsp_servo_read_pos_valid(&pv) == ESP_OK) {
            s_pos_valid = pv;
        }

        /* ---- 堵转变化只在"边沿"上报，避免刷屏 ---- */
        int mask = 0;
        for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
            if (bsp_servo_status_stalled(st, (bsp_servo_id_t)i)) {
                mask |= (1 << i);
            }
        }
        if (mask != prev_stall) {
            for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
                bool was = (prev_stall & (1 << i)) != 0;
                bool now = (mask & (1 << i)) != 0;
                if (!was && now) {
                    uint16_t cnt = 0;
                    bsp_servo_read_stall((bsp_servo_id_t)i, &cnt);
                    ESP_LOGW(TAG, "关节 %d 堵转（累计 %u 次）—— 从机已切断该路输出，等新目标",
                             i + 1, (unsigned)cnt);
                } else if (was && !now) {
                    ESP_LOGI(TAG, "关节 %d 堵转已解除", i + 1);
                }
            }
            prev_stall = mask;
        }

        /* ---- 慢速诊断：从机 FAULT + 5 路电位器原始 ADC 码 --------------------
           为什么非得读 ADCRAW：从机对"电位器断线 / 激励没电"的处理是
           【直接停输出 + 把 POS 回写成 TARGET】—— 于是位置看起来一直在跟着目标走、
           也永远不报堵转，但电机其实一动不动。只有 ADCRAW 能戳穿这一点，
           也是界面上"这路到底有没有在驱动"的唯一依据。 */
        if (++slow >= SERVO_SLOW_DIV) {
            slow = 0;

            uint8_t ft = 0;
            if (bsp_servo_read_fault(&ft) == ESP_OK) {
                s_fault = ft;
                /* ★从机被 IWDG 复位过 ⇒ 它的 RAM 标定已回出厂默认（不设防）
                   → 立刻补发一次 NVS 标定。
                   这一位是"启动时置位、整个上电周期保持"，没法靠边沿去重，
                   所以用一个一次性开关（重新上线时清掉）。 */
                if ((ft & (BSP_SERVO_FT_IWDG_RESET | BSP_SERVO_FT_SW_RESET))
                        && !s_cal_repush_done) {
                    s_cal_repush_done = true;
                    ESP_LOGW(TAG, "从机自行复位过（%s）→ 标定已回出厂默认，立刻补发 NVS 标定",
                             (ft & BSP_SERVO_FT_IWDG_RESET) ? "IWDG：CPU 卡死"
                                                            : "软件复位：总线救不回来");
                    (void)app_servo_cal_push();
                    (void)app_servo_dir_push();
                }
                if (ft != prev_fault) {
                    if (ft) {
                        ESP_LOGW(TAG, "从机自报初始化故障 0x%02X（控制回路可能降级）", ft);
                    } else if (prev_fault != 0xFF) {
                        ESP_LOGI(TAG, "从机初始化故障已清除");
                    }
                    prev_fault = ft;
                }
            }

            uint16_t raw[BSP_SERVO_JOINT_NUM];
            bool     got = false;
            for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
                raw[i] = s_adcraw[i];       /* 读失败则沿用上次的值 */
                if (bsp_servo_read_adcraw((bsp_servo_id_t)i, &raw[i]) == ESP_OK) {
                    s_adc_ok |= (uint8_t)(1u << i);
                    got = true;
                }
            }

            /* 只在读数发生【看得见】的变化时才打日志。
               ★以前是"任何变化都打"：电位器读数天然有 ±5 LSB 抖动，等于每秒一条，
                 调试台被这一行刷满，真正有用的 tts:/llm: 全被淹没 ——
                 2026-10-23 现场就是"信息太多，找不到"。
                 阈值 30 LSB ≈ 1.8°（12 位 ADC 对 0~360°）：真的动了才报。
                 另外"位置是否可信"翻转、以及开机后第一组读数，一定报。 */
            enum { ADC_LOG_STEP = 30 };
            bool moved = (s_adc_logged[0] == 0);        /* 首次读数：报一次打底 */
            for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
                const int d = (int)raw[i] - (int)s_adc_logged[i];
                if (d > ADC_LOG_STEP || d < -ADC_LOG_STEP) moved = true;
                s_adcraw[i] = raw[i];
            }

            if (got && (moved || s_pos_valid != s_pos_valid_logged)) {
                char   list[64];
                size_t used = 0;
                list[0] = '\0';
                for (int i = 0; i < BSP_SERVO_JOINT_NUM && used < sizeof(list) - 6; i++) {
                    int r = snprintf(list + used, sizeof(list) - used, "%s%u",
                                     (i > 0) ? " " : "", (unsigned)raw[i]);
                    if (r > 0) used += (size_t)r;
                }
                ESP_LOGI(TAG, "电位器 ADC(J1..J5) = %s   POS_VALID=0x%02X（位=0 → 该路位置未知，从机停输出）",
                         list, (unsigned)s_pos_valid);

                for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) s_adc_logged[i] = raw[i];
                s_pos_valid_logged = s_pos_valid;
            }
        }

        /* ---- 空闲自动归位 ----
           ★五个前置条件缺一不可：
             ① 保存过初始态；② 归位秒数 > 0；③ 不在省电（5V 已断，归位无意义
             且会白占总线）；④ 不在动画回放（动作锁会互相打架）；⑤ 确实超时了。
           ★只在这里【触发】，实际归位交给 auto_home_task —— 见它的注释。 */
        if (s_auto_home_s > 0 && s_home_valid && !s_home_running &&
            !app_idle_is_asleep() && !app_anim_is_playing() &&
            s_last_motion_ms != 0 &&
            (uptime_ms() - s_last_motion_ms) >= (uint32_t)s_auto_home_s * 1000u) {

            s_home_running = true;
            if (xTaskCreate(auto_home_task, "autohome", 3072, NULL, 3, NULL) != pdPASS) {
                s_home_running = false;
                ESP_LOGW(TAG, "自动归位任务创建失败（内存不足？）");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(APP_SERVO_PERIOD_MS));
    }
}

/* ---------------- 事件中断任务（INT @ IO40） ----------------
 *
 * 从机一有事件就把 IO40 拉低（开漏 + 本机内部上拉），这里在 ms 级被唤醒：
 *   ① 读 INT_REASON(0xCD) —— 读到 0 说明是假边沿（内部上拉只有 ~45k，抗噪差），
 *      直接忽略；事件在从机侧是【锁存】的，真事件不会因为一次空读丢掉；
 *   ② 立刻刷新"快变量"：STATUS / 5 路 POS / POS_VALID —— 界面与 wait_arrived
 *      因此从"最多晚 200ms"变成"晚 1~2ms"；
 *   ③ 少数需要动作的事件单独处理（从机复位 → 补标定 + RESYNC）；
 *   ④ 写 0xCE 清自己看到的那几位，从机随即释放 IO40。
 *
 * ★只清"本次读到的位"，不做"清全部"：清全部会吞掉在"读"与"清"之间新产生的事件。
 * ★堵转的边沿日志仍留在 servo_task 里（那边有 prev_stall 与累计计数），
 *   这里只刷新 + 打 DEBUG，避免同一条堵转被打印两次。
 * ★本任务绝不替代 200ms 轮询：轮询负责兜底、边沿日志与 FAULT/ADCRAW 慢速诊断。
 */
#if APP_SERVO_INT_ENABLE
static void servo_int_task(void *arg)
{
    (void)arg;
    unsigned false_edges = 0;

    while (1) {
        const bool by_edge = bsp_servo_int_wait(1000);

        /* ★兜底：没有新边沿、但线还是低 —— 说明有事件没被清掉（上一次读失败，
           或者事件产生在"s_waking / 离线"被跳过的窗口里）。
           电平判据能把"线一直低、再也不会有下降沿"这种死锁救回来；
           线是高的时候这一步只是一次 gpio_get_level，零总线开销。 */
        if (!by_edge && !bsp_servo_int_asserted()) {
            continue;
        }

        /* 上电唤醒窗口 / 从机离线：此时不碰总线（INT 可能是启动残留）。
           ★不检查 5V：从机由常开 3V3 供电，5V 断着它照样醒着、照样应答；
             这时候读位置反而有意义（电位器由从机那边的 3V3_POT 供电）。 */
        if (s_waking || !bsp_servo_online()) {
            continue;
        }

        uint8_t reason = 0;
        if (bsp_servo_read_int_reason(&reason) != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(50));  /* 总线被别的器件占着：别立刻重试 */
            continue;
        }

        if (reason == 0) {
            /* 假边沿：45k 内部上拉 + 长线/靠近 PWM 时偶发。不重试、也没有位可清。 */
            if (++false_edges == 1 || (false_edges % 50) == 0) {
                ESP_LOGD(TAG, "INT 空边沿（第 %u 次；45k 内部上拉抗噪有限，正常现象）",
                         false_edges);
            }
            continue;
        }

        /* ---- ① 从机复位/上电（INITED）：补标定 + 目标同步 ----
           这是 INT 最有价值的一条：以前要等 1s 一次的 FAULT 慢速轮询才发现
           "从机被看门狗咬过、标定已回出厂默认"。那一秒里若正好在下发目标，
           就是拿"不设防的限位"去驱动关节，可能把滑臂推进电位器缺口。 */
        if (reason & BSP_SERVO_INT_INITED) {
            uint8_t ft = 0;
            if (bsp_servo_read_fault(&ft) == ESP_OK) {
                s_fault = ft;
                if ((ft & (BSP_SERVO_FT_IWDG_RESET | BSP_SERVO_FT_SW_RESET)) &&
                    !s_cal_repush_done) {
                    s_cal_repush_done = true;
                    ESP_LOGW(TAG, "INT：从机复位过（%s）→ 立刻补发 NVS 标定 + RESYNC",
                             (ft & BSP_SERVO_FT_IWDG_RESET) ? "IWDG：CPU 卡死"
                                                            : "软件复位：总线救不回来");
                    (void)app_servo_cal_push();
                    (void)app_servo_dir_push();
                    (void)bsp_servo_cmd2(BSP_SERVO_CMD2_RESYNC);
                    servo_sync_targets();
                }
            }
        }

        /* ---- ② 刷新快变量 ---- */
        uint8_t st = 0;
        if (bsp_servo_read_status(&st) == ESP_OK) {
            s_status = st;
        }

        int16_t pos[BSP_SERVO_JOINT_NUM];
        if (bsp_servo_read_pos_all(pos) == ESP_OK) {
            for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
                s_pos[i] = pos[i];
            }
        }

        uint8_t pv = 0;
        if (bsp_servo_read_pos_valid(&pv) == ESP_OK) {
            if (pv != s_pos_valid) {
                ESP_LOGW(TAG, "POS_VALID 0x%02X → 0x%02X（位=0 的关节位置不可信，从机已断力）",
                         (unsigned)s_pos_valid, (unsigned)pv);
            }
            s_pos_valid = pv;
        }

        /* ---- ③ 稀疏事件日志（堵转只打 DEBUG，详情留给轮询） ---- */
        if (reason & BSP_SERVO_INT_5V) {
            ESP_LOGI(TAG, "INT：+5V_SERVO 电平变化（STATUS.5V_SENSE=%d）",
                     (st & BSP_SERVO_ST_5V_SENSE) ? 1 : 0);
        }
        if (reason & BSP_SERVO_INT_OPL_DONE) {
            ESP_LOGI(TAG, "INT：开环测试到点结束");
        }
        if (reason & BSP_SERVO_INT_AT_TARGET) {
            ESP_LOGD(TAG, "INT：有节到位（T/P 与 POS_VALID 已刷新）");
        }
        if (reason & (BSP_SERVO_INT_STALL | BSP_SERVO_INT_FAULT)) {
            ESP_LOGD(TAG, "INT：堵转/故障 0x%02X → 已刷新 STATUS；计数与详情由 200ms 轮询打印",
                     (unsigned)reason);
        }

        /* ---- ④ 清位：清完若已无待处理事件，从机会释放 IO40 ---- */
        if (bsp_servo_clear_int(reason) != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(50));
            if (bsp_servo_clear_int(reason) != ESP_OK) {
                ESP_LOGW(TAG, "INT 清位失败（重试后仍失败）→ 从机会一直拉着 IO40");
            }
        }
    }
}
#endif  /* APP_SERVO_INT_ENABLE */

/* ---------------- 可选：开机自检摆动 ---------------- */

#if APP_SERVO_SELFTEST
/* ⚠️ 只有在"机械行程已知、确认不会撞限位"时才开 APP_SERVO_SELFTEST。
   做法：全体关节先向 + 方向摆一点，再向 - 方向摆一点，最后回原位。 */
static void servo_selftest(void)
{
    int16_t base[BSP_SERVO_JOINT_NUM];
    for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
        base[i] = s_pos[i];
    }

    ESP_LOGW(TAG, "自检摆动：±%d.%d°（每段 %dms）",
             APP_SERVO_SELFTEST_DEG / 10, APP_SERVO_SELFTEST_DEG % 10,
             APP_SERVO_SELFTEST_MS);

    int16_t step[BSP_SERVO_JOINT_NUM];
    for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) step[i] = (int16_t)(base[i] + APP_SERVO_SELFTEST_DEG);
    app_servo_set_all(step);
    vTaskDelay(pdMS_TO_TICKS(APP_SERVO_SELFTEST_MS));

    for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) step[i] = (int16_t)(base[i] - APP_SERVO_SELFTEST_DEG);
    app_servo_set_all(step);
    vTaskDelay(pdMS_TO_TICKS(APP_SERVO_SELFTEST_MS));

    app_servo_set_all(base);
    vTaskDelay(pdMS_TO_TICKS(APP_SERVO_SELFTEST_MS));

    ESP_LOGW(TAG, "自检摆动结束，已回原位");
}
#endif

/* ---------------- 启动 ---------------- */

esp_err_t app_servo_start(void)
{
#if !APP_SERVO_ENABLE
    ESP_LOGI(TAG, "关节控制已关闭（APP_SERVO_ENABLE=0）");
    return ESP_OK;
#else
    /* ⓪ 动作锁：必须在自检/任何下发之前建好 */
    if (s_motion == NULL) {
        s_motion = xSemaphoreCreateRecursiveMutex();
        if (s_motion == NULL) {
            ESP_LOGE(TAG, "动作锁创建失败");
            return ESP_ERR_NO_MEM;
        }
    }

#if APP_SERVO_INT_ENABLE
    /* ⓪-b 事件中断线：★必须在第一次探测之前挂好。
       从机的 INITED 事件在它启动时就可能已经拉低过 IO40，晚挂虽然也能读到
       "引脚还是低的"，但我们就分不清那是事件还是噪声了。
       失败只告警：轮询照常工作，功能退回纯轮询。 */
    if (bsp_servo_int_start() != ESP_OK) {
        ESP_LOGW(TAG, "事件中断不可用（IO%d）→ 退回 200ms 纯轮询",
                 (int)BSP_SERVO_INT);
    }
#endif

    /* ① NVS：基本姿态 + 空闲归位设置。
       ★纯本地 Flash 读取，【不依赖从机在线】，所以必须放在 probe 之前无条件执行。
         原来这一行在 probe==ESP_OK 分支里（第 639 行附近），后果是：
         开机没探到 0x10（开机静默窗口 / 从机没起来 / 重连场景）时，
         NVS 里的初始态和空闲归位秒数永远不会被加载 ——
         表现出来就是"明明保存过，重启后调试台读回 0，也从不归位"。
         2026-10-21 现场就是这个。 */
    {
        const esp_err_t e = app_servo_home_load();
        ESP_LOGI(TAG, "NVS 初始态：%s；空闲归位 %u 秒%s",
                 (e == ESP_OK) ? "已加载" : "无记录",
                 (unsigned)app_servo_auto_home_s(),
                 app_servo_auto_home_s() ? "" : "（关闭）");
    }

    /* ② 供电。+5V_SERVO 是【电机的力矩来源】—— PY32 本身由 J3 的常开 +3V3 供电，
          所以"5V 没开"不等于"从机不在"，但不开它即使通信正常也没有力矩 */
    /* ⚠️ 2026-10-20 实测回退：开机在这里强制断电再上电，会把整条 I2C 拉死
       （日志：probe device timeout 连刷，触摸/电量全部失联）。
       原因就是休眠握手里那条纪律 —— 从机还握着总线时切它的 5V，
       它会把 SDA 钳在低电平，之后主机侧怎么复位都没用。
       所以开机【不】动电源，只在"总线健康、只有 0x10 不应答"时才允许
       在重连分支里做断电重启（见 servo_power_cycle 里的守卫）。 */
    if (!bsp_power_servo_is_on()) {
        bsp_power_enable_servo(true);           /* 注意：返回 void */
    }

    if (!bsp_power_servo_is_on()) {
        ESP_LOGE(TAG, "舵机电源打不开，关节功能不可用");
        return ESP_OK;                          /* 降级，不阻塞其它子系统 */
    }

    /* ② 等 PY32 起来：5V 建立 + 从机时钟/外设重配（15~20ms）+ 余量 */
    vTaskDelay(pdMS_TO_TICKS(APP_SERVO_BOOT_MS));

    /* ③ 探测从机：给足窗口重试，失败也【不关 5V、不放弃】
         从机的 I2C 只在自己"醒着"时在线，而唤醒 + 重配时钟/外设都需要时间。
         以前这里只探一次、失败就关 5V 并直接 return（连轮询任务都不建）——
         5V 一关，从机就再没人叫它，只能重启整机才恢复。 */
    esp_err_t probe = ESP_ERR_NOT_FOUND;
#if APP_SERVO_PROBE_AT_BOOT
    if (uptime_ms() < (uint32_t)APP_SERVO_BOOT_QUIET_MS) {
        /* ★开机静默窗口内一次都不探：实测这个时间点的 probe 会把 PY32 打进
           "按住 SDA"的死锁，整条 I2C（触摸/电量）一起失联。
           事后能靠 IO41→NRST 硬复位救回来，但那已经把触摸一起拖下水了。
           窗口结束后由 servo_task 负责探测与重连。 */
        ESP_LOGI(TAG, "开机静默窗口内（已 %u ms）→ 暂不探测 0x10，%d ms 后交给轮询任务",
                 (unsigned)uptime_ms(), APP_SERVO_BOOT_QUIET_MS);
    } else {
        for (int i = 0; i < APP_SERVO_PROBE_TRIES; i++) {
            probe = bsp_servo_init();
            if (probe == ESP_OK) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(APP_SERVO_PROBE_GAP_MS));
        }
    }
#else
    ESP_LOGW(TAG, "开机不探测舵机（APP_SERVO_PROBE_AT_BOOT=0）→ 需要时执行 `svo wake`");
#endif

    if (probe == ESP_OK) {
        /* ④ 先把 NVS 里的逐关节标定下发（从机 RAM 里的可能已被复位清掉），
              再让目标初值 = 当前位置。顺序不能反：标定决定 ADC↔角度映射，
              先同步目标会把旧映射算出来的位置当成真值。 */
        (void)app_servo_cal_push();
        (void)app_servo_dir_push();     /* 同步目标之前先把方向摆正，否则第一拍就是反的 */
        servo_sync_targets();

        /* ⑤ 基本姿态在函数开头已经无条件加载过了，这里不用再读一次 */

#if APP_SERVO_SELFTEST
        servo_selftest();
#endif
        ESP_LOGI(TAG, "关节控制已启动（%d 关节，轮询 %dms，舵机电源已开）",
                 BSP_SERVO_JOINT_NUM, APP_SERVO_PERIOD_MS);
    } else {
        /* ⚠️ 这里刻意不关 5V：按当前从机固件，I2C 与 5V 强相关，关了 5V 它就会
           进 STOP 且无人唤醒。代价是"从机没跑起来时 FM116C 输入可能浮空"，如果
           实测听到舵机嗡嗡抖，就要给 FM116C 的 IN1/IN2 加 100k↓GND 再改用
           "限时给 5V + 周期重试"的策略。 */
        ESP_LOGW(TAG, "舵机从机暂未应答 → 保持 5V，由轮询任务继续重连（开机静默窗口结束后）");
        /* ★只有总线还活着才做全扫：全扫是 0x08~0x77 逐个 probe，
           在已被钳住的线上一轮就要占用近 8 秒，只会雪上加霜。 */
        if (bus_shared_alive()) {
            servo_bus_scan();   /* 把"总线坏"和"只有它不应答"分开 */
        } else {
            ESP_LOGE(TAG, "触摸/电量都不应答 → 总线被钳住，跳过全扫（别再刺激它）");
        }
    }

    /* ⑤ 轮询任务：它是唯一的重连者，所以探测失败也必须建 */
    if (xTaskCreate(servo_task, "task_servo", 3072, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE(TAG, "关节任务创建失败");
        return ESP_ERR_NO_MEM;
    }

#if APP_SERVO_INT_ENABLE
    /* ⑥ 事件任务：只等中断、读 0xCD、刷新快变量、清位。
          创建失败也不影响主功能（轮询仍然覆盖全部读取）。 */
    if (xTaskCreate(servo_int_task, "servo_int", APP_SERVO_INT_TASK_STACK, NULL,
                    APP_SERVO_INT_TASK_PRIO, NULL) != pdPASS) {
        ESP_LOGW(TAG, "事件任务创建失败 → 退回 200ms 纯轮询");
    }
#endif

    return ESP_OK;
#endif
}

/* ---------------- 基本姿态（Home） ---------------- */
/* s_home / s_home_valid 已前移到文件顶部变量区（servo_task 要用） */

/* 环形角度差：结果落在 -1800..1800（走最短路径，不绕整圈） */
static int32_t angle_delta(int16_t from, int16_t to)
{
    int32_t d = (int32_t)to - (int32_t)from;
    while (d >  1800) d -= 3600;
    while (d < -1800) d += 3600;
    return d;
}

static int16_t angle_norm(int32_t a)
{
    a %= 3600;
    if (a < 0) a += 3600;
    return (int16_t)a;
}

esp_err_t app_servo_home_load(void)
{
    /* ① 空闲归位设置：与"有没有存过基本姿态"无关，先无条件读回来 */
    {
        nvs_handle_t h0;
        uint16_t sec = 0;
        if (nvs_open(APP_SERVO_HOME_NVS_NS, NVS_READONLY, &h0) == ESP_OK) {
            (void)nvs_get_u16(h0, APP_SERVO_AUTO_HOME_NVS_KEY, &sec);
            nvs_close(h0);
        }
        s_auto_home_s = (sec <= APP_SERVO_AUTO_HOME_MAX_S) ? sec : 0;
        s_auto_home_saved_s = s_auto_home_s;   /* 刚上电，运行时值 == NVS 值 */
        if (s_auto_home_s) {
            ESP_LOGI(TAG, "空闲归位设置已加载：%u 秒", (unsigned)s_auto_home_s);
        }
    }

    /* ② 基本姿态 */
    nvs_handle_t h;
    if (nvs_open(APP_SERVO_HOME_NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return ESP_ERR_NOT_FOUND;
    }

    int16_t  v[BSP_SERVO_JOINT_NUM];
    size_t   len = sizeof(v);
    esp_err_t err = nvs_get_blob(h, APP_SERVO_HOME_NVS_KEY, v, &len);
    nvs_close(h);

    if (err != ESP_OK || len != sizeof(v)) {
        return ESP_ERR_NOT_FOUND;
    }

    for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
        if (v[i] < 0 || v[i] > 3600) {
            ESP_LOGW(TAG, "基本姿态数据越界（J%d=%d），忽略", i + 1, v[i]);
            return ESP_ERR_INVALID_SIZE;
        }
    }

    memcpy(s_home, v, sizeof(v));
    s_home_valid = true;

    ESP_LOGI(TAG, "基本姿态已加载：J1..J5 = %d,%d,%d,%d,%d（0.1°）",
             s_home[0], s_home[1], s_home[2], s_home[3], s_home[4]);
    return ESP_OK;
}

esp_err_t app_servo_home_save(void)
{
    if (!bsp_servo_online()) return ESP_ERR_INVALID_STATE;

    int16_t v[BSP_SERVO_JOINT_NUM];
    for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
        if (!app_servo_is_pos_valid((bsp_servo_id_t)i)) {
            ESP_LOGE(TAG, "J%d 位置不可信（POS_VALID=0），拒绝保存基本姿态", i + 1);
            return ESP_ERR_INVALID_STATE;
        }
        v[i] = app_servo_get_pos((bsp_servo_id_t)i);
    }

    nvs_handle_t h;
    esp_err_t err = nvs_open(APP_SERVO_HOME_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;

    err = nvs_set_blob(h, APP_SERVO_HOME_NVS_KEY, v, sizeof(v));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) return err;

    memcpy(s_home, v, sizeof(v));
    s_home_valid = true;

    ESP_LOGI(TAG, "基本姿态已保存：J1..J5 = %d,%d,%d,%d,%d（0.1°）",
             v[0], v[1], v[2], v[3], v[4]);
    return ESP_OK;
}

bool app_servo_home_get(int16_t out_deg100[BSP_SERVO_JOINT_NUM])
{
    if (!out_deg100 || !s_home_valid) return false;
    memcpy(out_deg100, s_home, sizeof(s_home));
    return true;
}

uint16_t app_servo_auto_home_s(void)
{
    return s_auto_home_s;
}

uint16_t app_servo_auto_home_saved_s(void)
{
    return s_auto_home_saved_s;
}

/* ★只改【运行时】值，不写 NVS —— 对应调试台里的「应用（临时）」。
   这样调参时可以反复试，确认满意后再 save，避免把中间值写进 Flash。 */
esp_err_t app_servo_set_auto_home_s(uint16_t sec)
{
    if (sec > APP_SERVO_AUTO_HOME_MAX_S) return ESP_ERR_INVALID_ARG;

    /* 生效后重新开始计时：刚打开时不该立刻归位 */
    s_auto_home_s    = sec;
    s_last_motion_ms = 0;

    ESP_LOGI(TAG, "空闲归位 = %u 秒%s（仅运行时，未存 NVS；已存 %u 秒）",
             (unsigned)sec, sec ? "" : "（关闭）", (unsigned)s_auto_home_saved_s);
    return ESP_OK;
}

/* 把当前运行时值写进 NVS —— 对应调试台的「保存到设备」，重启不丢。 */
esp_err_t app_servo_save_auto_home_s(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(APP_SERVO_HOME_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;

    err = nvs_set_u16(h, APP_SERVO_AUTO_HOME_NVS_KEY, s_auto_home_s);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    if (err != ESP_OK) return err;

    s_auto_home_saved_s = s_auto_home_s;

    ESP_LOGI(TAG, "空闲归位已存 NVS：%u 秒%s",
             (unsigned)s_auto_home_s, s_auto_home_s ? "" : "（关闭）");
    return ESP_OK;
}

/* ---------------- 逐关节标定持久化 ----------------
 *
 * ★为什么要在主机存一份：从机的 0x70..0xCA 是纯 RAM，任何复位（上电、IWDG、
 *   拔插）都会回到出厂默认 200/3900 ↔ 0~360 + 软限位 0..360 —— 等于"不设防"，
 *   目标能把滑臂推进电位器缺口，然后 POS_VALID=0、该路断力，只能手拨。
 *
 * ★为什么 CAL_FLAGS 必须一起存：标志位决定"该路允不允许闭环输出"。
 *   标定值回来了但标志位是 0 → 5 路全部位置未知、输出恒 0，看起来像"电机全坏了"。
 */

typedef struct {
    bsp_servo_cal_t cal[BSP_SERVO_JOINT_NUM];
    uint8_t         flags;
} servo_cal_nvs_t;

/* 注：一次性开关 s_cal_repush_done 定义在文件前部（servo_task 更早引用） */

esp_err_t app_servo_cal_save(void)
{
    servo_cal_nvs_t v;
    memset(&v, 0, sizeof(v));

    for (int j = 0; j < BSP_SERVO_JOINT_NUM; j++) {
        const esp_err_t err = bsp_servo_read_cal((bsp_servo_id_t)j, &v.cal[j]);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "读 J%d 标定失败（%s）→ 不保存", j + 1, esp_err_to_name(err));
            return err;
        }
    }
    if (bsp_servo_read_cal_flags(&v.flags) != ESP_OK) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    nvs_handle_t h;
    esp_err_t err = nvs_open(APP_SERVO_CAL_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;

    err = nvs_set_blob(h, APP_SERVO_CAL_NVS_KEY, &v, sizeof(v));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "标定已存入 NVS（flags=0x%02X）→ 以后每次上线自动下发", v.flags);
    } else {
        ESP_LOGE(TAG, "标定存 NVS 失败：%s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t app_servo_cal_load(void)
{
    servo_cal_nvs_t v;
    size_t len = sizeof(v);

    nvs_handle_t h;
    esp_err_t err = nvs_open(APP_SERVO_CAL_NVS_NS, NVS_READONLY, &h);
    if (err != ESP_OK) return err;

    err = nvs_get_blob(h, APP_SERVO_CAL_NVS_KEY, &v, &len);
    nvs_close(h);

    if (err != ESP_OK || len != sizeof(v)) {
        return ESP_ERR_NOT_FOUND;
    }

    for (int j = 0; j < BSP_SERVO_JOINT_NUM; j++) {
        if (bsp_servo_write_cal((bsp_servo_id_t)j, &v.cal[j]) != ESP_OK) {
            ESP_LOGW(TAG, "下发 J%d 标定失败", j + 1);
            return ESP_ERR_INVALID_STATE;
        }
    }
    if (bsp_servo_set_cal_flags(v.flags) != ESP_OK) {
        ESP_LOGW(TAG, "下发 CAL_FLAGS 失败");
        return ESP_ERR_INVALID_STATE;
    }

    ESP_LOGI(TAG, "标定已从 NVS 下发到从机（flags=0x%02X）", v.flags);
    return ESP_OK;
}

esp_err_t app_servo_cal_push(void)
{
    const esp_err_t err = app_servo_cal_load();
    if (err == ESP_ERR_NOT_FOUND) {
        ESP_LOGW(TAG, "NVS 里没有标定 → 从机用出厂默认（200/3900 ↔ 0~360，限位 0..360，"
                      "等于不设防）；校准后执行 `svo cal` 会自动保存");
    } else if (err != ESP_OK) {
        ESP_LOGW(TAG, "标定下发失败：%s → 从机仍是出厂默认", esp_err_to_name(err));
    }
    return err;
}

/* ---------------- 方向掩码持久化（从机 0x04） ----------------
   同一个道理：从机上电回到编译期 SERVO_MOTOR_DIR_MASK，而"哪几路反"
   要看这一批的电机/驱动接线。现场 `svo dir 3 flip` 调好后，坑在于
   重启就丢 —— 翻之前那一路是【正反馈】：给个目标电机朝反方向冲，
   一路顶到碳膜端点 → POS_VALID=0 → 从机切断输出 → 看起来"怎么都调不动"。
   所以和标定一样：主机存一份，每次上线补发。 */
esp_err_t app_servo_dir_save(void)
{
    uint8_t mask = 0;
    esp_err_t err = bsp_servo_read_dir_mask(&mask);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "读 DIR_MASK 失败（%s）→ 不保存", esp_err_to_name(err));
        return err;
    }

    mask &= 0x1Fu;                       /* 从机只认 bit0..bit4 → J1..J5 */

    nvs_handle_t h;
    err = nvs_open(APP_SERVO_CAL_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;

    err = nvs_set_u8(h, APP_SERVO_DIR_NVS_KEY, mask);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "DIR_MASK 0x%02X 已存入 NVS → 以后每次上线自动下发（重启不用再翻）",
                 mask);
    } else {
        ESP_LOGE(TAG, "DIR_MASK 存 NVS 失败：%s", esp_err_to_name(err));
    }
    return err;
}

esp_err_t app_servo_dir_push(void)
{
    nvs_handle_t h;
    if (nvs_open(APP_SERVO_CAL_NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return ESP_ERR_NOT_FOUND;
    }

    uint8_t mask = 0;
    const esp_err_t err = nvs_get_u8(h, APP_SERVO_DIR_NVS_KEY, &mask);
    nvs_close(h);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        /* 没存过：保持从机编译期默认，不打扰 */
        ESP_LOGI(TAG, "NVS 里没有 DIR_MASK → 从机用编译期默认；调好后 `svo dir` 会自动保存");
        return ESP_ERR_NOT_FOUND;
    }
    if (err != ESP_OK) return err;

    mask &= 0x1Fu;
    const esp_err_t werr = bsp_servo_set_dir_mask(mask);
    if (werr == ESP_OK) {
        ESP_LOGI(TAG, "DIR_MASK 0x%02X 已从 NVS 下发到从机", mask);
    } else {
        ESP_LOGW(TAG, "DIR_MASK 下发失败：%s → 从机仍用编译期默认", esp_err_to_name(werr));
    }
    return werr;
}

/* 公共插补：五路同起同停，每 APP_SERVO_SYNC_FRAME_MS 下发一帧。
   ★调用方必须已经持有动作锁（go_home / 关键帧回放都是先 motion_begin 再进来），
     本函数内部只调 app_servo_set_all()，它自己会走递归锁，不会自锁。 */
esp_err_t app_servo_move_interp(const int16_t target[BSP_SERVO_JOINT_NUM],
                                uint32_t total_ms)
{
    if (!target) return ESP_ERR_INVALID_ARG;

    /* 起点取【实际位置】：目标缓存可能因为丢包/堵转而漂移 */
    int16_t from[BSP_SERVO_JOINT_NUM];
    bool pos_ok = true;
    for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
        if (!app_servo_is_pos_valid((bsp_servo_id_t)i)) { pos_ok = false; break; }
        from[i] = app_servo_get_pos((bsp_servo_id_t)i);
    }

    if (!pos_ok) {
        /* 没有可靠起点 → 插补无从谈起，直接下发终态，让从机自己走 */
        ESP_LOGW(TAG, "有位置不可信的关节 → 跳过插补，直接下发 5 个目标");
        return app_servo_set_all(target);
    }

#if APP_SERVO_SYNC_ENABLE
    uint32_t total = total_ms;
    if (total == 0) {
        /* 0 = 按速度算（归位走这条），再夹到 MIN/MAX */
        int32_t max_d = 0;
        for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
            int32_t d = angle_delta(from[i], target[i]);
            if (d < 0) d = -d;
            if (d > max_d) max_d = d;
        }
        total = (uint32_t)(max_d * 1000 / APP_SERVO_SYNC_DEG_PER_S);
        if (total < APP_SERVO_SYNC_MIN_MS) total = APP_SERVO_SYNC_MIN_MS;
        if (total > APP_SERVO_SYNC_MAX_MS) total = APP_SERVO_SYNC_MAX_MS;
        ESP_LOGI(TAG, "插补：最大行程 %d（0.1°），%ums，每 %dms 一帧",
                 max_d, (unsigned)total, APP_SERVO_SYNC_FRAME_MS);
    } else if (total < APP_SERVO_SYNC_FRAME_MS * 2u) {
        /* 显式时长（关键帧过渡）：只保证不短于 2 帧，★不夹 MAX —— 关键帧允许 2~5 秒慢过渡 */
        total = APP_SERVO_SYNC_FRAME_MS * 2u;
    }

    int16_t cur[BSP_SERVO_JOINT_NUM];
    for (uint32_t t = APP_SERVO_SYNC_FRAME_MS; t < total; t += APP_SERVO_SYNC_FRAME_MS) {
        for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
            const int32_t d = angle_delta(from[i], target[i]);
            cur[i] = angle_norm((int32_t)from[i] + d * (int32_t)t / (int32_t)total);
        }
        const esp_err_t e = app_servo_set_all(cur);
        if (e != ESP_OK) return e;
        vTaskDelay(pdMS_TO_TICKS(APP_SERVO_SYNC_FRAME_MS));
    }

    vTaskDelay(pdMS_TO_TICKS(APP_SERVO_SYNC_FRAME_MS));   /* 让最后一帧走完 */
    return app_servo_set_all(target);                     /* 精确收尾，消掉取整残差 */
#else
    return app_servo_set_all(target);
#endif
}

esp_err_t app_servo_go_home(void)
{
    if (!bsp_servo_online()) return ESP_ERR_INVALID_STATE;
    if (!s_home_valid) {
        ESP_LOGW(TAG, "还没有基本姿态：先把机器人摆好，执行 `svo save`");
        return ESP_ERR_NOT_FOUND;
    }

    if (!app_servo_motion_begin(APP_SERVO_HOME_LOCK_MS)) {
        return ESP_ERR_TIMEOUT;
    }

    /* 总时长由【行程最大】的那一路决定 → 五路同起同停 */
    int32_t max_d = 0;
    for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
        const int32_t d = angle_delta(app_servo_get_pos((bsp_servo_id_t)i), s_home[i]);
        const int32_t ad = (d < 0) ? -d : d;
        if (ad > max_d) max_d = ad;
    }

    uint32_t total = (uint32_t)(max_d * 1000 / APP_SERVO_SYNC_DEG_PER_S);
    if (total < APP_SERVO_SYNC_MIN_MS) total = APP_SERVO_SYNC_MIN_MS;
    if (total > APP_SERVO_SYNC_MAX_MS) total = APP_SERVO_SYNC_MAX_MS;

    ESP_LOGI(TAG, "归位：最大行程 %d（0.1°），插补 %ums", max_d, (unsigned)total);
    esp_err_t err = app_servo_move_interp(s_home, total);

    if (err == ESP_OK) {
        bool all = true;
        for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
            if (!app_servo_wait_arrived((bsp_servo_id_t)i, s_home[i],
                                        APP_SERVO_ARRIVE_TOL_DEG,
                                        APP_SERVO_ARRIVE_MS)) {
                all = false;
            }
        }
        if (!all) {
            ESP_LOGW(TAG, "归位：有节没在超时内到位（详细看上面的 Jx 行）");
            err = ESP_ERR_TIMEOUT;
        }
    }

    app_servo_motion_end();
    return err;
}

/* ---------------- 对外查询 ---------------- */

bool app_servo_online(void)
{
    return bsp_servo_online();
}

int16_t app_servo_get_target(bsp_servo_id_t id)
{
    if ((int)id < 0 || (int)id >= BSP_SERVO_JOINT_NUM) return 0;
    return s_target[id];
}

int16_t app_servo_get_pos(bsp_servo_id_t id)
{
    if ((int)id < 0 || (int)id >= BSP_SERVO_JOINT_NUM) return 0;
    return s_pos[id];
}

uint16_t app_servo_get_adcraw(bsp_servo_id_t id, bool *ok)
{
    if ((int)id < 0 || (int)id >= BSP_SERVO_JOINT_NUM) {
        if (ok) *ok = false;
        return 0;
    }
    if (ok) *ok = (s_adc_ok & (uint8_t)(1u << (int)id)) != 0;
    return s_adcraw[id];
}

uint8_t app_servo_get_fault(void)
{
    return s_fault;
}

uint8_t app_servo_get_status(void)
{
    return s_status;
}

bool app_servo_is_stalled(bsp_servo_id_t id)
{
    if ((int)id < 0 || (int)id >= BSP_SERVO_JOINT_NUM) return false;
    return bsp_servo_status_stalled(s_status, id);
}

bool app_servo_is_pos_valid(bsp_servo_id_t id)
{
    if ((int)id < 0 || (int)id >= BSP_SERVO_JOINT_NUM) return false;
    return (s_pos_valid & (uint8_t)(1u << (int)id)) != 0;
}

/* ---------------- 控制 ---------------- */

esp_err_t app_servo_set_angle(bsp_servo_id_t id, int16_t deg100)
{
    if ((int)id < 0 || (int)id >= BSP_SERVO_JOINT_NUM) return ESP_ERR_INVALID_ARG;
    if (!bsp_servo_online()) return ESP_ERR_INVALID_STATE;

    /* 动作锁：另一套动作正在跑时宁可这次不下发，也不要把人家走到一半的目标改掉。
       （本函数内部再用递归锁，所以动作序列持锁时这里不会自锁。） */
    if (!motion_take(APP_SERVO_SET_LOCK_MS)) {
        ESP_LOGW(TAG, "J%d 下发跳过：另一套动作正持有动作锁（>%dms）",
                 (int)id + 1, APP_SERVO_SET_LOCK_MS);
        return ESP_ERR_TIMEOUT;
    }

    esp_err_t err = bsp_servo_set_target(id, deg100);
    if (err != ESP_OK) {
        /* ★失败即重试一次：I2C0 上还挂着触摸(50Hz)/电量/光感，偶发仲裁或
           从机忙会让一次写失败。以前失败就没人补发 —— 回正指令一丢，头就
           一直歪着，直到下一次动作才"自己摆正"，正是这个现象。 */
        vTaskDelay(pdMS_TO_TICKS(2));
        err = bsp_servo_set_target(id, deg100);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "J%d 目标 %d 下发失败（重试后仍失败）：%s",
                     (int)id + 1, deg100, esp_err_to_name(err));
        }
    }

    if (err == ESP_OK) {
        s_target[id] = deg100;
        s_last_motion_ms = uptime_ms();     /* 空闲归位重新计时 */
    }

    motion_give();
    return err;
}

esp_err_t app_servo_set_all(const int16_t deg100[BSP_SERVO_JOINT_NUM])
{
    if (!deg100) return ESP_ERR_INVALID_ARG;
    if (!bsp_servo_online()) return ESP_ERR_INVALID_STATE;

    if (!motion_take(APP_SERVO_SET_LOCK_MS)) {
        ESP_LOGW(TAG, "全部下发跳过：另一套动作正持有动作锁（>%dms）",
                 APP_SERVO_SET_LOCK_MS);
        return ESP_ERR_TIMEOUT;
    }

    esp_err_t err = bsp_servo_set_target_all(deg100);
    if (err == ESP_OK) {
        for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
            s_target[i] = deg100[i];
        }
        s_last_motion_ms = uptime_ms();     /* 空闲归位重新计时 */
    }

    motion_give();
    return err;
}

/* ---------------- 动作串行化 ---------------- */

bool app_servo_motion_begin(uint32_t timeout_ms)
{
    const bool ok = motion_take(timeout_ms);
    if (!ok) {
        ESP_LOGW(TAG, "取动作锁超时（%ums）：别的动作还没结束，本次动作跳过", timeout_ms);
    }
    return ok;
}

void app_servo_motion_end(void)
{
    motion_give();
}

bool app_servo_wait_arrived(bsp_servo_id_t id, int16_t target,
                            int16_t tol_deg100, uint32_t timeout_ms)
{
    if ((int)id < 0 || (int)id >= BSP_SERVO_JOINT_NUM) return false;
    if (tol_deg100 <= 0) tol_deg100 = APP_SERVO_ARRIVE_TOL_DEG;
    if (timeout_ms == 0) timeout_ms = APP_SERVO_ARRIVE_MS;

    const TickType_t t0  = xTaskGetTickCount();
    const TickType_t win = pdMS_TO_TICKS(timeout_ms);

    while ((xTaskGetTickCount() - t0) < win) {
        if (!bsp_servo_online()) {
            ESP_LOGW(TAG, "J%d 到位等待中止：从机离线", (int)id + 1);
            return false;
        }
        if (!app_servo_is_pos_valid(id)) {
            /* 位置不可信（POS_VALID=0，通常是该路电位器没接好/被夹住）
               —— 这时候等多久都不会"到位"，直接放开，别把动作任务拖死。 */
            ESP_LOGW(TAG, "J%d 到位等待中止：位置不可信（POS_VALID=0）", (int)id + 1);
            return false;
        }

        int d = (int)s_pos[id] - (int)target;
        if (d < 0) d = -d;
        if (d > 1800) d = 3600 - d;      /* 0 与 3600 是同一个位置（环形） */

        if (d <= tol_deg100) return true;

        vTaskDelay(pdMS_TO_TICKS(20));   /* 位置是 200ms 轮询缓存，20ms 采样足够 */
    }

    ESP_LOGW(TAG, "J%d 到位超时（%ums）：目标 %d，当前 %d，容差 %d",
             (int)id + 1, timeout_ms, target, (int)s_pos[id], tol_deg100);
    return false;
}

esp_err_t app_servo_clear_stall(bsp_servo_id_t id)
{
    if ((int)id < 0 || (int)id >= BSP_SERVO_JOINT_NUM) return ESP_ERR_INVALID_ARG;
    if (!bsp_servo_online()) return ESP_ERR_INVALID_STATE;
    return bsp_servo_clear_stall(id);
}

esp_err_t app_servo_relax_all(void)
{
    if (!bsp_servo_online()) return ESP_ERR_INVALID_STATE;

    /* 目标 = 当前位置 → 误差 0 → 从机输出占空比 0 → FM116C 待机（不加力）。
       注意这不是断电，只是不加力。 */
    int16_t cur[BSP_SERVO_JOINT_NUM];
    for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
        cur[i] = s_pos[i];
    }
    return app_servo_set_all(cur);
}


