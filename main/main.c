#include <stdbool.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_chip_info.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"

#include "st7789.h"
#include "test_lcd.h"
#include "test_voice.h"
#include "gfx.h"
#include "face.h"
#include "ft5426.h"
#include "touch_cal.h"
#include "mood.h"
#include "bsp_audio.h"
#include "bsp_power.h"

#include "app_config.h"
#include "app_events.h"
#include "app_idle.h"
#include "app_input.h"
#include "app_ui.h"
#include "app_als.h"
#include "app_led.h"
#include "app_pir.h"
#include "app_anim.h"
#include "app_servo.h"
#include "app_mic.h"
#include "app_voice.h"
#include "app_net.h"
#include "app_nls.h"
#include "app_llm.h"
#include "app_weather.h"
#include "app_tts.h"
#include "app_say.h"
#include "app_gesture.h"
#include "app_react.h"
#include "app_cli.h"
#include "app_usb.h"
#include "heap_diag.h"

static const char *TAG = "app";

/*
 * 启动流程只做两件事：
 *   1) 硬件初始化 —— 单线程执行，绝不与任何人抢总线/屏幕，最简单也最安全
 *   2) 建事件队列 + 启动任务，之后 main 任务退出
 *
 * 初始化顺序不能随意调换：
 *   · 屏幕 → 显存 → 表情（表情依赖显存尺寸）
 *   · NVS   → 触摸校准（校准结果存 NVS）
 *   · 触摸  → 输入任务（输入任务会立刻开始扫 I2C）
 * 阶段一览（后续每完成一个阶段就往这里插一段）：
 *   [已实现] ① 负载使能 + USB 2:1 通路（v2：DC 直供，无锁存/无软关机）
 *            ② 显示 ③ 表情 ④ 触摸 + 校准
 *            ⑤ 音频(I2S0 功放 / I2S1 双麦)
 *            ⑥-c 环境光自动背光(BH1750 @0x23)   ← v2 删除了 INA226 电量
 *            ⑥-d 关节舵机(总线舵机板 PY32F030 @0x10，5 关节 + 堵转上报)
 *            ⑥-f 麦克风应用层(app_mic：电平 / VAD / 声源方位 DOA)
 *            ⑥-g 语音唤醒(ESP-SR AFE + WakeNet：喊唤醒词 → 转头 + 眨眼)
 *            ⑥-h 会话窗口(唤醒 → 应答音 → 录一整句 → 结束音/上报时长·峰值)
 *            ⑥-i AEC 参考回灌("MMR") —— 放音不再被自己当成"有人在说话"
 *            ⑥-j （已删除）离线命令词与命令动作：唤醒后只说一句，整句上云识别
 *            ⑥-a 灯带(WS2812B ×8 @IO39：呼吸/彩虹/追逐/手动 + 情绪·对话场景联动)
 *   [待接入] ⑥-b PIR / 摇一摇
 *            ⑦ 深睡与唤醒源
 *            ⑧ 云端对话(ASR → LLM → TTS) ⑨ 情绪统一分发
 *              ★ASR 用阿里云智能语音交互（NLS 一句话识别），P2/P3 已接入
 *              ★P4 接 DeepSeek 对话，P5 接 TTS 播报 + 意图动作
 */

/* 复位原因翻译成人话。
 *
 * ★为什么单独再打一遍（用 bsp_power 这个 tag）：
 *   调试台 tools/voice_console.py 的"只看重要日志"是按 tag 白名单过滤的
 *   （nls/llm/tts/weather/idle/bsp_power/servo/voice），app 的启动横幅会被丢掉。
 *   2026-10-23 现场：TTS 一出声机器就重启，控制台上却看不到任何原因 ——
 *   因为唯一那行线索（复位原因）正好被过滤了。 */
static const char *reset_reason_text(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:   return "上电/适配器接入";
    case ESP_RST_EXT:       return "外部复位脚";
    case ESP_RST_SW:        return "软件重启（esp_restart）";
    case ESP_RST_PANIC:     return "★程序崩溃 panic（往上翻 Guru Meditation / backtrace）";
    case ESP_RST_INT_WDT:   return "★中断看门狗（CPU 被长时间占用）";
    case ESP_RST_TASK_WDT:  return "★任务看门狗（某任务卡死不喂狗）";
    case ESP_RST_WDT:       return "★看门狗（其他类型）";
    case ESP_RST_DEEPSLEEP: return "深睡唤醒";
    case ESP_RST_BROWNOUT:  return "★电压跌落 brownout（适配器带不动 / 喇叭电流 / 舵机堵转）";
    case ESP_RST_SDIO:      return "SDIO 复位";
    default:                return "未知";
    }
}

static void log_reset_reason(void)
{
    const esp_reset_reason_t r = esp_reset_reason();

    ESP_LOGW("bsp_power", "本次复位原因：%s", reset_reason_text(r));

    if (r == ESP_RST_BROWNOUT) {
        ESP_LOGW("bsp_power", "★供电顶不住：先查 DC 适配器（电流够不够 / 线材 / 接触）与 5V 负载，"
                              "再把音量降到 `tts vol 40` 试；舵机堵转也会瞬间拉垮 5V");
    } else if (r == ESP_RST_PANIC) {
        ESP_LOGW("bsp_power", "★崩溃复位：完整串口日志往上翻（调试台的\"只看重要日志\"会过滤掉 panic 行）");
    }
}

#if APP_LOG_BOOT_INFO
static void log_boot_info(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);

    ESP_LOGI(TAG, "================================");
    ESP_LOGI(TAG, "桌面对话机器人 · M1 核心板启动");
    ESP_LOGI(TAG, "芯片: %s rev%d.%d, %d 核, 复位原因=%d",
             CONFIG_IDF_TARGET,
             chip.revision / 100, chip.revision % 100,
             chip.cores, (int)esp_reset_reason());
    ESP_LOGI(TAG, "内部堆: %u 字节   PSRAM: %u 字节",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    ESP_LOGI(TAG, "================================");
}
#endif

#if APP_AUDIO_ENABLE && APP_AUDIO_BOOT_BEEP
/* 开机提示音：1kHz / 120ms，两端淡入淡出避免"啪"的爆音。
   它的真正用途是【一眼验证功放通路】：能听到就说明 I2S0 + SD 使能 + 喇叭都正常。 */
static void play_boot_beep(void)
{
    enum { TOTAL_FRAMES = 1920, CHUNK = 256, FADE = 80 };   /* 120ms @16kHz */
    static int16_t buf[CHUNK];
    const float freq = 1000.0f;
    const float amp  = 0.25f;                               /* -12dBFS，留足余量 */

    for (int done = 0; done < TOTAL_FRAMES; done += CHUNK) {
        int n = (TOTAL_FRAMES - done < CHUNK) ? (TOTAL_FRAMES - done) : CHUNK;

        for (int i = 0; i < n; i++) {
            int idx = done + i;
            float env = 1.0f;
            if (idx < FADE) env = (float)idx / FADE;
            else if (idx > TOTAL_FRAMES - FADE) env = (float)(TOTAL_FRAMES - idx) / FADE;

            float s = sinf(2.0f * (float)M_PI * freq * (float)idx / (float)BSP_AUDIO_SAMPLE_RATE);
            buf[i] = (int16_t)(s * env * amp * 32767.0f);
        }
        bsp_audio_write_mono(buf, (size_t)n, 1000);
    }
}
#endif

void app_main(void)
{
#if APP_TEST_LCD_ONLY
    /* ============== ★诊断模式：只跑屏幕 ==============
     * 见 app_config.h 里 APP_TEST_LCD_ONLY 的说明：不经 bsp_power / USB / NVS，
     * 不建任何任务，只把 ST7789 + 背光拉起来然后死循环显示测试。
     * 目的：把"反复重启"的嫌疑先收敛到硬件（屏幕/排线/供电）还是软件（堆损坏）。 */
    test_lcd_only();
    return;                                  /* 不可达：内部是死循环 */
#endif

#if APP_TEST_VOICE_ONLY
    /* ============== ★诊断模式：只跑语音前端 ==============
     * 不启动屏幕/表情/触摸/舵机/灯环/PIR/电平表/WiFi/CLI，只做
     * I2S1 → AFE(WakeNet) 创建与喂数据，用来判断崩溃是"内部 RAM 不够"
     * 还是 esp-sr/esp-dl 本身的问题。见 main/test_voice.c 顶部说明。 */
    test_voice_only();
    return;                                  /* 不可达：内部是死循环 */
#endif

    /* ============== 电源与 USB 通路：先定死三路支路的初态 ==============
     *
     * ★v2 是 DC 5V 适配器直供，v1 那套"1.6s 内必须拉高 PWR_HOLD 否则松手断电"
     *   的抢电时序已经不存在了（软开关、TPS61088、INAs 都随供电方案一起去掉）。
     *   所以这里不做任何"抢电源"动作，只做两件事：
     *     ① 三路负载使能脚（LED/SERVO/CAM）先全部关断，等上层按需打开；
     *     ② USB 2:1 切到 debug 侧（SEL=0）、相机 5V 关 —— 保证烧录/日志可用。
     */
    ESP_ERROR_CHECK(bsp_power_init());
    ESP_ERROR_CHECK(app_usb_start());

    /* 紧接着把"上一次为什么重启"讲清楚（见 log_reset_reason）。
       放在这里是因为调试台的白名单会吃掉启动横幅，而这行必须被看见。 */
    log_reset_reason();

#if APP_POWER_EN_LED_AT_BOOT
    bsp_power_enable_led(true);
#endif
#if APP_POWER_EN_SERVO_AT_BOOT
    bsp_power_enable_servo(true);   /* 默认关：没有 PWM 时舵机会乱抖 */
#endif
    HP_DIAG(TAG, "电源+USB");

    /* ==================== 阶段 0：NVS ==================== */
    /* touch_cal 内部也会 init，这里提前 init 是为了后续 WiFi/配置存储复用同一个 NVS */
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    HP_DIAG(TAG, "NVS");

#if APP_LOG_BOOT_INFO
    log_boot_info();
#endif

    /* ==================== 阶段 1：显示 ==================== */
    ESP_ERROR_CHECK(st7789_init());
    ESP_ERROR_CHECK(st7789_rotation(APP_SCREEN_ROTATION));
    st7789_fill_screen_raw(0x0000);            /* 整屏含四角涂黑（圆角外区域） */

    ESP_ERROR_CHECK(st7789_backlight_init());
    st7789_backlight_set(APP_BL_DEFAULT_PCT);

    uint16_t w = st7789_width(), h = st7789_height();
    ESP_LOGI(TAG, "屏幕就绪：%ux%u", w, h);
    HP_DIAG(TAG, "ST7789");

    /* ==================== 阶段 2：显存与表情 ==================== */
    ESP_ERROR_CHECK(gfx_init(w, h, APP_CORNER_RADIUS));
    face_init(w, h);
    HP_DIAG(TAG, "gfx+face");
#if APP_SHOWCASE_DEMO
    face_set_autocycle(true);                  /* 演示：自动轮播全部表情 */
#else
    face_set_autocycle(false);                 /* 正常：表情由情绪系统驱动 */
#endif

    /* ==================== 阶段 3：触摸 + 校准 ==================== */
    touch_cal_init();
    if (!touch_cal_valid()) {
        ESP_LOGW(TAG, "无校准数据，直接进入校准");
        touch_cal_start(w, h);
    } else {
        ESP_LOGI(TAG, "开机 4s 内稳定长按屏幕 3s 可重新校准");
    }
    mood_init();

    /* 触摸初始化失败不影响表情显示：只告警，继续跑 */
    if (ft5426_init() != ESP_OK) {
        ESP_LOGW(TAG, "触摸初始化失败（表情与后续语音不受影响）");
    }
    HP_DIAG(TAG, "触摸");

    /* 先把第一帧画出来，避免任何后续初始化造成黑屏 */
    face_update(0);
    face_draw();
    gfx_flush();
    HP_DIAG(TAG, "首帧刷新");

    /* ==================== 阶段 4：音频 ==================== */
    /* 输出/输入各自独立初始化：任一路失败都不影响屏幕与表情继续工作 */
#if APP_AUDIO_ENABLE
    if (bsp_audio_out_init() == ESP_OK) {
        bsp_audio_set_volume_db(APP_AUDIO_VOLUME_DB);
#if APP_AUDIO_BOOT_BEEP
        play_boot_beep();
#endif
    } else {
        ESP_LOGW(TAG, "I2S0 输出初始化失败（喇叭不可用）");
    }

    if (bsp_audio_in_init() == ESP_OK) {
#if APP_AUDIO_SELFTEST
        bsp_audio_mic_selftest(3);
#endif
    } else {
        ESP_LOGW(TAG, "I2S1 输入初始化失败（麦克风不可用）");
    }
#endif
    HP_DIAG(TAG, "I2S0+I2S1");

    /* ==================== 阶段 5：启动任务 ==================== */
    ESP_ERROR_CHECK(app_evt_init());         /* 先建事件队列 */
    ESP_ERROR_CHECK(app_input_start(w, h));  /* 触摸输入任务 */
    ESP_ERROR_CHECK(app_ui_start(w, h));     /* 屏幕/表情任务 */
    HP_DIAG(TAG, "事件+输入+UI");
    /* ★v2 没有"长按电源键关机"了：适配器插着时软件断不掉电（只会黑屏后报错重试），
       真正的关机手段是拔适配器。v2 没有软开关，原电源键 IO2 已空置。 */

    /* ==================== 阶段 6c：环境光 ====================
     * 走已验证的 I2C0（与触摸共用总线，bsp_i2c 内部有互斥）。
     * 带【缺件容错】：探测不到只降级为固定背光，返回值恒为 ESP_OK，
     * 所以不用 ESP_ERROR_CHECK（那会把缺件当致命错误）。
     * ★v2：INA226 电量监测已删除（DC 供电无电池）。 */
    app_als_start();     /* BH1750 → 自动背光（缺件 → 降级固定 60%） */
    HP_DIAG(TAG, "ALS");

    /* ==================== 阶段 6c-2：灯环（WS2812 ×8 @ IO39） ====================
     * +5V_LED 由 IO5 控制的 U11 P-MOS 从 DC 5V 取电（5V 总轨常供，不可切）。
     * 默认灯效 OFF，只初始化 RMT、不点灯 —— 见 APP_LED_BOOT_EFFECT。
     * 调试用 `led` 命令或 tools/periph_tuner.py。 */
    app_led_start();
    HP_DIAG(TAG, "LED");

    /* ==================== 阶段 6b：人体感应（PIR @ IO4） ====================
     * 纯观测：50ms 轮询 + 100ms 去抖，上升沿发 EV_PIR_WAKE（UI 侧切表情/灯效）。
     * 没有"缺件探测" —— 接没接、有没有用，靠 `pir status` 的 level/triggers 判断。 */
    app_pir_start();     /* 见 `pir help` */
    HP_DIAG(TAG, "PIR");

    /* ==================== 阶段 6d：关节舵机 ====================
     * 顺序敏感：app_servo_start() 内部会先开 +5V_SERVO、等从机启动，
     * 再去探测 0x10 —— PY32 被 5V 唤醒后 15~20ms 内 I2C 完全不应答，
     * 反过来先探测必然误判"缺件"。
     * 同样带缺件容错：探测不到就关掉舵机电源并降级返回 ESP_OK
     * （既没通信又一直通电，只会白耗电，还会让舵机处在"有电无指令"的乱抖边缘）。 */
    app_servo_start();   /* PY32 @0x10 → 5 关节位置回读 + 堵转上报 */
    HP_DIAG(TAG, "SERVO");

    /* ==================== 阶段 6e：示教动画 ====================
     * 只做"录制/回放"的调度，不占任务：录制任务由 `svo rec start` 现场创建。
     * 启动时把 NVS 里已有的动画列一遍（开机日志就能看到有哪些可播）。 */
    app_anim_start();    /* 见 `svo anim help` */
    HP_DIAG(TAG, "ANIM");

    /* ==================== 阶段 8 · P8：说话手势 ====================
     * 只建一个低优先级任务，不做任何动作；真正开始动是 TTS 出声那一刻
     * （app_react 收到 PLAY 状态后调 app_gesture_start_kind）。
     * ★必须放在 app_servo_start() 之后：起手要读 5 路位置缓存当基准。 */
    (void)app_gesture_start();
    HP_DIAG(TAG, "GESTURE");

    /* ==================== 阶段 6f：麦克风（电平 / VAD / 声源定位） ====================
     * 依赖阶段 4 的 bsp_audio_in_init()（这里再调一次是幂等的，只为"单独启用"时不漏）。
     * 它只【读】I2S1 并算电平/方位，不写屏幕、不碰 I2C，所以放哪儿都不冲突；
     * 放在这里是为了让"屏幕/触摸/舵机都就绪"之后，界面上的 [MIC] 页一进去就有数。
     * 缺件（没有麦 / I2S1 打不开）只降级告警，返回恒为 ESP_OK。 */
    app_mic_start();     /* I2S1 ×2 → 电平表 + VAD + DOA 方位角（见 `mic help`） */
    HP_DIAG(TAG, "MIC");

    /* ==================== 阶段 8 · P5b：本地应答音（“诶”） ====================
     * 只建任务 + 一张音频表，不改音量、不初始化 I2S（用阶段 4 那条通路）。
     * ★必须在 app_voice_start() 之前：语音一跑起来随时可能命中唤醒词，
     *   那时 app_say 必须已经就绪，否则第一声"诶"会丢。 */
    app_say_start();
    HP_DIAG(TAG, "SAY");

    /* ==================== 阶段 6g：语音唤醒（esp-sr AFE + WakeNet） ====================
     * ★顺序不能反：app_voice 会 app_mic_pause() 把 I2S1 抢过去（单一采集者），
     *   所以必须在 app_mic_start() 之后启动。
     * 模型来自 model 分区（partitions.csv），靠 `idf.py flash` 随 srmodels.bin 一起烧进去。 */
    app_voice_start();   /* 喊唤醒词 → 转头 + 眨眼（见 `voice help`） */

    /* ==================== 阶段 7：联网（WiFi STA + SNTP） ====================
     * 放在命令行之前：一进 REPL 就能用 `net st` 看连接状态。
     * 不阻塞开机：连接是事件驱动的，没有凭据时只打提示（`net ssid/pass/conn`）。
     * ★凭据在 NVS，不写死在固件里。 */
#if APP_NET_ENABLE
    if (app_net_start() != ESP_OK) {
        ESP_LOGW(TAG, "网络栈启动失败（本地功能不受影响）");
    }
#endif

    /* ==================== 阶段 7b：空闲省电 ====================
     * 放在语音与联网之后 —— 进省电时要 app_voice_pause() 并断 WiFi。
     * 10 分钟无互动（触摸/语音唤醒）→ 熄屏 + 关外设（舵机/灯带）+ 断网。
     * ★一级省电保留触摸与语音唤醒（5V 直供，不再断轨）；二级才是"只剩触摸"，
     *   因为语音前端在二级是真停（I2S 都 deinit 了）。
     * 开关与超时见 app_config.h 的 APP_IDLE_*；动作顺序见 app_idle.c。 */
    (void)app_idle_start();

    /* ==================== 阶段 8 · P2/P3：云端语音识别（阿里云 NLS） ====================
     * 放在联网之后：它开机就要换 Token（HTTPS），网络没起来这一步必然失败。
     * 带缺件容错：AK/SK 没配只告警，唤醒/本地命令词照常工作。 */
    app_nls_start();     /* 录音 PCM → 阿里云 → 文字（见 `nls help`） */

    /* ==================== 阶段 8 · P4：云端对话（DeepSeek） ====================
     * 只建任务、读 key，不发请求；真正联网是在 `llm ask` 或 P4-c 的自动链路里。
     * 没有 key 只告警：不影响识别与本地命令词。 */
    app_llm_start();     /* 文字 → 文字（见 `llm help`） */
    app_weather_start(); /* 和风天气：抓一次缓存 1h（见 `weather help`） */

    /* ==================== 阶段 8 · P5a：云端语音合成（阿里云 NLS） ====================
     * 只建任务；Token 复用 nls 那一张，不额外配置任何凭证。 */
    app_tts_start();     /* 文字 → PCM → 喇叭（见 `tts help`） */

    /* ==================== 阶段 8 · P8：反应编排 ====================
     * 把"表情 + 声音 + 动作"编成一条时间线：唤醒→聆听→思考→出声→收尾，
     * 并且【回答表情要等 TTS 真正出声才切】—— 这是消除割裂感的关键一步。
     *
     * ★顺序死规矩：必须在 app_tts_start() 之后。
     *   它要做的事是 app_tts_set_state_cb()，回调一来就可能被调用，
     *   撞上"TTS 还没起来"会白丢第一次状态。
     * ★同时也必须在 app_gesture_start() 之后（里面会用到手势模块）。 */
    (void)app_react_start();

    /* ==================== 阶段 6e：调试命令行（UART0） ====================
     * 与烧录/日志共用 IO43(TXD)/IO44(RXD) @115200，不需要额外引脚或 USB-TTL。
     * 放在最后启动：它不依赖触摸屏，起来之后舵机的全部调试（目标下发、位置回读、
     * 方向标定 DIR_MASK、开环测试、I2C 扫描）都可以只靠串口完成。 */
#if APP_CLI_ENABLE
    /* ★失败时【不要】在这里打日志：REPL 建不起来通常意味着 UART0 驱动
       已经被 esp_console 删掉了，这时任何日志都会在 uart_write_bytes 的
       错误分支里再打一条日志 → 无限递归爆栈（详见 app_cli.c 里那段说明）。
       失败详情由 app_cli_start() 自己在"驱动还在"的前提下打印。 */
    (void)app_cli_start();
#endif

    ESP_LOGI(TAG, "初始化完成，任务已接管（拖动=眼球跟随，点按=眨眼，开机 4s 内长按=重校准）");
    vTaskDelete(NULL);                       /* main 任务功成身退 */
}
