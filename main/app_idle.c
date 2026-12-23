/*
 * 空闲省电（分级）
 *
 *   一级（ST_LOW）：10 分钟无互动 → 断舵机/灯带支路 + 熄屏 + 功放静音；
 *                   语音前端/麦克风/I2S/WiFi 全部保持 → 语音、触摸都能秒回。
 *   二级（ST_SLEEP）：一级再持续 APP_IDLE_LOW_TO_SLEEP_MS（默认 3 分钟）
 *                   → 停 I2S、断 WiFi。此后只剩触摸能唤醒。
 *
 * ★v2（DC 适配器直供）的核心变化：固件里【没有 5V 总轨开关】了。
 *   v1 的"断 5V 轨（TPS61088 EN / IO40）"这一整套（含断后探测触摸、失败回滚）
 *   随 IO40 一起删除 —— 那套逻辑唯一的用途就是给自己制造 I2C 扰动再自检。
 *   现在一级省电只关支路，总线完全不受影响，因此：
 *     ① 唤醒不用重建 I2C、不用等 5V 建立；
 *     ② 二级升级前也不再需要"触摸还活着吗"这道门（它从没掉过电）。
 *
 * ★电源纪律（睡 / 醒）：
 *
 *   睡（一级）：
 *     熄屏 → 灯带断电(IO5) → 功放静音 → 舵机断电(IO42)。
 *     没有 CMD_SLEEP、没有 NACK 确认、没有总线恢复。
 *     ★前提是从机固件 SERVO_AUTO_SLEEP_ON_5V_LOSS=0：PY32 只认主机命令睡眠，
 *       主机不发它就醒着（常开 +3V3），I2C 常在线，5V 回来也不需要上升沿。
 *
 *   醒（一级回来）：
 *     屏幕/音频/网络先恢复 → 最后给 IO42 上电 → 等 APP_SERVO_BOOT_MS
 *     → bsp_servo_init()（失败只告警，交给 servo_task 重连）→ RESYNC。
 *
 *   ⚠️ 本设计的"二级省电"不是 ESP32 深度睡眠：触摸唤醒依赖 I2C，
 *      所以主机侧 I2C 外设不能关，只做上述"外设停用 + 支路断电"。
 *
 * ⚠️ app_voice_pause() / app_mic_pause() 只置标志位，不停 I2S 时钟；
 *    真正省电靠 bsp_audio_in_deinit() / bsp_audio_out_deinit()。
 */

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"

#include "bsp_audio.h"
#include "bsp_i2c.h"
#include "bsp_power.h"
#include "st7789.h"

#include "app_als.h"
#include "app_config.h"
#include "app_idle.h"
#include "app_mic.h"
#include "app_net.h"
#include "app_servo.h"
#include "app_ui.h"
#include "app_voice.h"

static const char *TAG = "idle";

/* pause 之后等多久才敢 deinit I2S：app_mic 任务的单次读超时是 200ms */
#define I2S_QUIET_MS    260

#define IDLE_STACK      4096   /* 进/出省电的调用链较深（voice_pause → mic → I2S） */
#define IDLE_PRIO       3

/* 省电档位。s_state 只在本任务里迁转，但被多个任务读，故加 volatile。 */
typedef enum {
    ST_AWAKE = 0,   /* 正常运行 */
    ST_LOW,         /* 一级：5V 已断、熄屏；语音/WiFi 仍在 */
    ST_SLEEP,       /* 二级：I2S 停、WiFi 断；仅触摸/电源键可唤醒 */
} idle_state_t;

static volatile idle_state_t s_state;
static volatile bool     s_wake_req;     /* 省电状态下又来了互动 */
static volatile bool     s_force_sleep;  /* 调试：跳过 10 分钟超时，立即进一级 */
static volatile bool     s_force_deep;   /* 调试：进一级后不等 3 分钟，立刻转二级 */
static volatile uint32_t s_last_act_ms;  /* 上次互动时刻（ms，esp_timer 时基） */
static volatile uint32_t s_low_ms;       /* 进入一级省电的时刻 */
static bool              s_started;

/* 进入省电前各支路的状态：只恢复"原本开着的"，
   避免把用户在 UI 里手动关掉的 [SRV]/[LED] 又打开 */
static bool s_led_was_on;
static bool s_servo_was_on;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* 反复复位总线 + 探测，直到从机应答。返回 true = 该地址已回 ACK。
   ★v2 只用于唤醒后的"触摸到底在不在"诊断：一级省电已经不再断电，
     正常情况第一次探测就该过；连续失败说明是别的问题（排线/从机）。 */
static bool i2c_wait_device(uint8_t addr7, int tries)
{
    for (int i = 0; i < tries; ++i) {
        (void)bsp_i2c_recover();
        if (bsp_i2c_probe(addr7)) return true;
        vTaskDelay(pdMS_TO_TICKS(APP_IDLE_WAKE_PROBE_MS));
    }
    return false;
}

/* ------------------------------------------------------------------ 对外 */

void app_idle_note_activity(void)
{
    s_last_act_ms = now_ms();
    if (s_state != ST_AWAKE) s_wake_req = true;
}

bool app_idle_is_asleep(void)
{
    return s_state != ST_AWAKE;
}

bool app_idle_is_deep_sleep(void)
{
    return s_state == ST_SLEEP;
}

void app_idle_wake(void)
{
    if (s_state != ST_AWAKE) s_wake_req = true;
}

void app_idle_sleep_now(void)
{
    if (s_state == ST_AWAKE) s_force_sleep = true;
}

void app_idle_deep_sleep_now(void)
{
#if !APP_IDLE_DEEP_ENABLE
    /* 插电版：二级已被编译期关掉。明确说一句，免得"睡觉"命令看起来像没反应。 */
    ESP_LOGW(TAG, "二级休眠已禁用（APP_IDLE_DEEP_ENABLE=0）→ 保持一级，语音唤醒可用");
    return;
#else
    if (s_state == ST_AWAKE) {
        s_force_sleep = true;    /* 先走完一级：断电必须由一级做 */
        s_force_deep  = true;
    } else if (s_state == ST_LOW) {
        s_force_deep  = true;
    }
#endif
}

uint32_t app_idle_idle_ms(void)
{
    return now_ms() - s_last_act_ms;
}

/* --------------------------------------------------- 一级：断支路 + 熄屏 */

/*
 * 只做"断电/熄屏"这一类动作，不动语音、I2S、WiFi：
 * 屏幕黑掉、舵机与灯带失电，但系统全活，触摸/语音都能秒回。
 * ★v2 没有 5V 总轨可切，这里的"断电"只针对 IO42 / IO5 两条支路。
 */
static void idle_enter_low(void)
{
    ESP_LOGW(TAG, "空闲 %u 秒 → 一级省电：熄屏 + 断舵机/灯带（5V 直供不可切；"
                  "语音/WiFi 保持，触摸、语音都能秒回）",
             (unsigned)(APP_IDLE_SLEEP_MS / 1000));

    /* 先置位：UI 立刻停止渲染，避免在熄屏过程中继续推帧 */
    s_state  = ST_LOW;
    s_low_ms = now_ms();
    vTaskDelay(pdMS_TO_TICKS(APP_IDLE_CHECK_MS));

    /* ① 舵机：直接拉低 IO42。
          不再发 CMD_SLEEP、不再等 NACK、不再做总线恢复 —— 从机固件只认主机命令
          睡眠，主机不发它就一直醒着（常开 +3V3），断电不会让它掉线，5V 回来
          也不需要上升沿唤醒。 */
    s_servo_was_on = bsp_power_servo_is_on();
#if APP_IDLE_CUT_SERVO
    bsp_power_enable_servo(false);
#endif

    /* ② 灯带断电（IO5 → U11 P-MOS）：这一路必须显式关，5V 总轨仍在 */
    s_led_was_on = bsp_power_led_is_on();
    bsp_power_enable_led(false);

    /* ③ 屏幕：背光挂在 5V 上，先主动置 0；面板进 SLPIN 省待机（GRAM 保留） */
    st7789_backlight_set(0);
    st7789_sleep(true);

    /* ④ 功放静音：只关 SD、不 deinit I2S —— 麦克风与唤醒词在二级之前都要继续工作。 */
#if APP_AUDIO_ENABLE
    (void)bsp_audio_amp_enable(false);
#endif

    /* ★v2：没有第 ⑤ 步了。v1 在这里拉低 EN_5V(IO40) 断掉整条 5V 轨，随之
       附带了"断轨把 I2C 从机一起带走、回滚也救不回来"的历史坑；DC 直供后
       这一路物理上不存在，问题也就没了。 */

#if APP_IDLE_DEEP_ENABLE
    ESP_LOGW(TAG, "一级省电已生效：熄屏 + 断舵机/灯带，5V 直供保持；"
                  "WiFi/语音保持；%u 秒后转二级",
             (unsigned)(APP_IDLE_LOW_TO_SLEEP_MS / 1000));
#else
    ESP_LOGW(TAG, "一级省电已生效：熄屏 + 断舵机/灯带；"
                  "二级已禁用 → 语音/麦克风/I2S/WiFi 全程保持，随时可语音唤醒");
#endif
}

/* ------------------------------------- 二级：停 I2S + 断 WiFi（不再碰电源） */

/* 返回 true = 真的进了二级；false = 被前置条件挡下（调用方可据此决定要不要提示）。
 * ★原来返回 void，调用方没法知道"升级失败"，`睡觉` 命令看起来就像没反应。 */
static bool idle_enter_sleep(void)
{
    if (s_state != ST_LOW) return false;

    /* ★升级前的最后一道门：触摸必须还在。二级会停掉语音前端，那之后就只剩触摸，
       探不到就等于把一台"点不亮、喊不醒"的机器留在桌上，顺延 3 分钟再试。 */
    if (!i2c_wait_device(APP_IDLE_TOUCH_PROBE_ADDR, 1)) {
        ESP_LOGE(TAG, "一级省电期间触摸 0x%02X 无应答 → 暂不升二级（保住语音唤醒），"
                      "3 分钟后再试", APP_IDLE_TOUCH_PROBE_ADDR);
        s_low_ms = now_ms();
        return false;
    }

    ESP_LOGW(TAG, "一级省电已满 %u 秒 → 二级省电：停 I2S + 断 WiFi",
             (unsigned)(APP_IDLE_LOW_TO_SLEEP_MS / 1000));

    s_state = ST_SLEEP;

    /* 语音前端 → 麦克风 → I2S 真正停时钟
       app_voice_pause() 内部会把 I2S1 还给 app_mic，所以顺序必须是
       voice → mic pause → 等 mic 任务退出读循环 → deinit。 */
#if APP_AUDIO_ENABLE
    app_voice_pause();
    app_mic_pause();
    vTaskDelay(pdMS_TO_TICKS(I2S_QUIET_MS));
    bsp_audio_in_deinit();
    bsp_audio_out_deinit();          /* 内含 amp_enable(false) + i2s_channel_disable */
#else
    (void)0;
#endif

    /* 网络：断开并关掉自动重连（唤醒后 app_net_connect() 重新拉起） */
#if APP_IDLE_CUT_WIFI
    app_net_disconnect();
#endif

    ESP_LOGW(TAG, "已进入二级省电：语音/I2S/WiFi 已关，仅触摸/电源键可唤醒");
    return true;
}

/* ------------------------------------------------------------ 唤醒（两级） */

static void idle_exit(void)
{
    const bool was_deep = (s_state == ST_SLEEP);

    ESP_LOGW(TAG, "检测到触摸/按键 → 退出%s省电，恢复外设",
             was_deep ? "二级" : "一级");

    /* ① 支路恢复：只恢复"进省电前本来开着的"那几路 ——
          用户在 UI 里关掉的 [LED]/[SRV] 不该被偷偷打开。
          ★v2 没有 5V 总轨，这一段不再需要"等电源建立 + 复位 I2C"。 */
    if (s_led_was_on) {
        bsp_power_enable_led(true);
    }

    /* ★触摸是唯一的"随手"唤醒手段：探一次确认它真的在。
       一级省电从没给触摸断过电，正常情况下第一次就该过；过不了说明是别的问题。 */
    if (!i2c_wait_device(APP_IDLE_TOUCH_PROBE_ADDR, 1)) {
        ESP_LOGE(TAG, "唤醒后触摸 0x%02X 无应答：先查排线/从机，必要时按 RESET",
                 APP_IDLE_TOUCH_PROBE_ADDR);
    }

    /* ② 屏幕：先出 SLPIN，再开背光（顺序反了会先闪一下黑屏） */
    st7789_sleep(false);
    st7789_backlight_set(APP_BL_DEFAULT_PCT);
    app_als_resync();                /* 让自动背光下一轮按当前环境重设亮度 */

    /* ★唤醒落点与开机一致：回表情页，不停在休眠前的子页（舵机调试/信息页/5V 页…） */
    app_ui_reset_to_face();

    /* ③ 音频：一级只是静音，二级才 deinit 过 I2S，恢复路径不同 */
    if (was_deep) {
#if APP_AUDIO_ENABLE
        /* ★每一步都必须报错。
           以前写成 `if (init == ESP_OK) {...}` —— 输出初始化失败就被静默跳过，
           而输入初始化成功又会 app_voice_resume()，于是语音链路是"活的"、
           喇叭却是关的：一播报就 i2s_channel_write: The channel is not enabled，
           日志里却找不到任何"为什么没声音"。 */
        const esp_err_t oerr = bsp_audio_out_init();
        if (oerr == ESP_OK) {
            bsp_audio_set_volume_db(APP_AUDIO_VOLUME_DB);
        } else {
            ESP_LOGE(TAG, "唤醒后 I2S 输出初始化失败：%s（内部 RAM 最大块 %u B）"
                          "→ 本次唤醒没有声音，需重启恢复",
                     esp_err_to_name(oerr),
                     (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
        }

        const esp_err_t ierr = bsp_audio_in_init();
        if (ierr == ESP_OK) {
            app_mic_resume();
            if (oerr == ESP_OK) {
                app_voice_resume();      /* 内部会 app_mic_pause() 抢回 I2S1 */
            } else {
                /* 输出没恢复就别恢复语音：否则每次播报都失败，还会顶掉 AFE 的时间预算 */
                ESP_LOGE(TAG, "I2S 输出未恢复 → 暂不恢复语音识别（避免反复播放失败）");
            }
        } else {
            ESP_LOGE(TAG, "唤醒后 I2S 输入初始化失败：%s → 本次唤醒听不到人说话",
                     esp_err_to_name(ierr));
        }
#endif
    } else {
#if APP_AUDIO_ENABLE
        (void)bsp_audio_amp_enable(true);   /* 一级省电只关过功放 SD */
#endif
    }

    /* ④ 网络：一级从没断开过，只有二级需要重连 */
    if (was_deep) {
#if APP_IDLE_CUT_WIFI
        (void)app_net_connect();
#endif
    }

    /* ⑤ 舵机：最后一步上电（放在屏幕/语音/网络之后）。
          上电 → 等启动 → init → RESYNC。不应答只告警，交给 servo_task 重连。 */
#if APP_IDLE_CUT_SERVO
    if (s_servo_was_on) {
        vTaskDelay(pdMS_TO_TICKS(APP_IDLE_SERVO_ON_DELAY_MS));
#if APP_IDLE_CUT_SERVO
        bsp_power_enable_servo(true);
#endif
        vTaskDelay(pdMS_TO_TICKS(APP_SERVO_BOOT_MS));
        if (bsp_servo_init() == ESP_OK) {
            (void)bsp_servo_cmd2(BSP_SERVO_CMD2_RESYNC);   /* 目标 = 当前位置 */
            vTaskDelay(pdMS_TO_TICKS(APP_IDLE_SERVO_ON_SETTLE_MS));
        } else {
            ESP_LOGW(TAG, "唤醒后舵机从机未应答 → 交给 servo_task 继续重连");
        }
    }
#endif

    s_state       = ST_AWAKE;
    s_wake_req    = false;
    s_force_deep  = false;
    s_last_act_ms = now_ms();

    ESP_LOGW(TAG, "省电已退出（屏幕%s已恢复）", was_deep ? "/语音/网络" : "");
}

/* ------------------------------------------------------------------ 任务 */

static void idle_task(void *arg)
{
    (void)arg;

    s_last_act_ms = now_ms();

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(APP_IDLE_CHECK_MS));

        /* ★v2 没有电源键可轮询了（没有软开关，IO2 空置）。
             互动只剩触摸与语音事件，两者都经 app_evt → app_idle_note_activity()。 */

        /* ---- 省电中：唤醒优先，其次是一级 → 二级的升级 ---- */
        if (s_state != ST_AWAKE) {
            if (s_wake_req) {
                idle_exit();
            } else if (APP_IDLE_DEEP_ENABLE &&
                       s_state == ST_LOW &&
                       (s_force_deep ||
                        (now_ms() - s_low_ms) >= APP_IDLE_LOW_TO_SLEEP_MS)) {
                const bool forced = s_force_deep;
                /* 先清标志：升级失败时若保留，会每 200ms 重试一次并刷屏；
                   内部已把 s_low_ms 推后，3 分钟后会自动再试。 */
                s_force_deep = false;
                if (!idle_enter_sleep() && forced) {
                    /* 用户明确说了"睡觉"却没进二级 —— 必须说出为什么，
                       否则表现就是"命令没反应"，只能靠猜。 */
                    ESP_LOGW(TAG, "「睡觉」未能升到二级（原因见上一行）→ "
                                  "保持一级省电，语音唤醒仍然可用");
                }
            }
            continue;
        }

        /* 正在出声（TTS/提示音）说明人还在用，先不计时 */
#if APP_AUDIO_ENABLE
        if (bsp_audio_is_playing()) {
            s_last_act_ms = now_ms();
            continue;
        }
#endif

        if (s_force_sleep || (now_ms() - s_last_act_ms) >= APP_IDLE_SLEEP_MS) {
            s_force_sleep = false;
            idle_enter_low();       /* s_force_deep 由下一轮循环接手 */
        }
    }
}

esp_err_t app_idle_start(void)
{
    if (s_started) return ESP_OK;

#if !APP_IDLE_ENABLE
    ESP_LOGI(TAG, "空闲省电已关闭（APP_IDLE_ENABLE=0）");
    s_started = true;
    return ESP_OK;
#else
    s_last_act_ms = now_ms();

    if (xTaskCreate(idle_task, "task_idle", IDLE_STACK, NULL, IDLE_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "空闲任务创建失败");
        return ESP_ERR_NO_MEM;
    }
    s_started = true;

#if APP_IDLE_DEEP_ENABLE
    ESP_LOGI(TAG, "空闲省电已启用：%u 秒无互动 → 一级（断舵机/灯带+熄屏，语音+WiFi 保持）；"
                  "再 %u 秒 → 二级（停 I2S，WiFi %s）",
             (unsigned)(APP_IDLE_SLEEP_MS / 1000),
             (unsigned)(APP_IDLE_LOW_TO_SLEEP_MS / 1000),
             APP_IDLE_CUT_WIFI ? "断开" : "保持");
#else
    ESP_LOGI(TAG, "空闲省电已启用（插电版）：%u 秒无互动 → 一级（断舵机/灯带+熄屏）；"
                  "★二级休眠已禁用，语音前端全程保持，随时可语音唤醒",
             (unsigned)(APP_IDLE_SLEEP_MS / 1000));
#endif
    return ESP_OK;
#endif
}
