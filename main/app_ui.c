#include "app_ui.h"
#include "app_config.h"
#include "app_events.h"
#include "app_idle.h"
#include "app_als.h"
#include "app_mic.h"
#include "app_servo.h"
#include "app_voice.h"
#include "app_led.h"
#include "app_react.h"     /* ★P8：唤醒等事件统一交给反应编排层 */
#include "bsp_power.h"
#include "face.h"
#include "gfx.h"
#include "mood.h"
#include "touch_cal.h"
#include "st7789.h"
#include "ui_font.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdio.h>
#include <string.h>

static const char *TAG = "ui";

#define UI_STACK          4096
#define UI_PRIO           4         /* 低于输入任务：先保证触摸采样 */
#define UI_FACE_PERIOD_MS 20        /* 表情界面 50fps（同时是收事件的等待上限） */

#define TAP_MAX_MS        600       /* 短按上限：≤ 这个时长抬起算"单击" */
#define CAL_BOOT_WINDOW   4000      /* 只有开机 4s 内的稳定长按才受理重校准（防误触） */
#define TAP_SUPPRESS_MS   500       /* 校准刚结束的短暂屏蔽，免得最后一击被当成单击 */
#define INFO_REFRESH_MS   250       /* 信息页重绘周期（数值变化慢，不必 50fps） */

/* ---- 模块选择层（UI_MENU）的手势阈值 ---- */
#define MENU_TIMEOUT_MS   10000     /* 模块层无操作多久回表情 */
#define MENU_SWIPE_PX     40        /* 水平位移超过它才算滑动（防手抖） */
#define MENU_DOUBLE_MS    400       /* 两次点击间隔小于它算双击 */

/* 舵机页重绘周期：与从机的位置回读同频（app_servo 每 APP_SERVO_PERIOD_MS 回读一次）。
   同频的意义：位置一有新值就出现在屏上，不必再等一个周期 —— 观感就是"实时"。 */
#define SERVO_REFRESH_MS  APP_SERVO_PERIOD_MS

/* ---- 5V 控制界面：入口按钮（表情页右上角）与页内按钮的版面 ---- */
#define PWR_ENTRY_W       40        /* 入口按钮（右/上边距按圆角内缘取值，见下） */
#define PWR_ENTRY_H       22
#define PWR_ENTRY_MR      10        /* 距屏幕右缘 */
#define PWR_ENTRY_MT      24        /* 距屏幕上缘 */
#define PWR_SW_W          200       /* 控制页的大开关按钮 */
#define PWR_SW_H          56
#define PWR_SW_Y          46
#define PWR_BACK_W        96
#define PWR_BACK_H        30
#define PWR_BACK_Y        130

/* ---- 舵机调试界面 ----
   两个入口按钮在表情页右上角【纵向排布】：[5V] 在上（y=24）、[SVO] 在下（y=50）。
   页内版式全部按 s_ui.w/h 自适应计算（横屏 320x170 与竖屏 170x320 都成立），
   所以这里只定义入口按钮，页内坐标由 ui_servo_geom() 现算。
   调整步长用 APP_SERVO_UI_STEP_DEG（app_config.h）。 */
#define SVO_ENTRY_W       40
#define SVO_ENTRY_H       22
#define SVO_ENTRY_MT      50        /* 正好排在 5V 入口（y=24，高 22）下方 */

/* ---- 舵机 +5V 控制页（UI_SRV_PWR）的入口按钮 ----
   ★排在 [SVO]（y=50，高 22）下方 → y=76。
     前两个按钮要按"到角心的距离 < r"校验，因为它们落在圆角(r=50)的弧段上；
     而圆角圆心在 y=50 —— y>50 之后右边缘已经是直线段，所以这个按钮
     （占 y 76..98）整块都可见，不必再做那道校验。 */
#define SRVPWR_ENTRY_W    40
#define SRVPWR_ENTRY_H    22
#define SRVPWR_ENTRY_MT   76

/* ---- 灯带 +5V 控制页（UI_LED_PWR）的入口按钮 ----
   ★排在 [SRV]（y=76，高 22）下方 → y=102。
     横屏 320x170(r=50)：下圆角从 y=119 起才开始收边，y=124 处右边界仍到 x=318，
     本按钮最右 x = w-10 = 310 → 整块可见，与右下角的电量图标（y=142 起）也不重叠。 */
#define LEDPWR_ENTRY_W    40
#define LEDPWR_ENTRY_H    22
#define LEDPWR_ENTRY_MT   102

/* ---- 麦克风页（UI_MIC）的入口按钮：★放在【左上角】，不在右上角那一列 ----
   右上角已被 [5V]/[SVO]/[SRV]/[LED] 占满（y = 24/50/76/102，各高 22），
   再往下（y=128）就会撞上右下角的电量图标（y=142 起）。
   左上角与右上角几何完全对称：按钮最远点 (10, 24) 到角心 (50, 50) 的距离
   同样 ≈ 47.7 < r=50，整块可见；表情的眼睛/眉毛最左约 x=94，也不会压到。 */
#define MIC_ENTRY_W       40
#define MIC_ENTRY_H       22
#define MIC_ENTRY_ML      10        /* 距屏幕左缘 */
#define MIC_ENTRY_MT      24

/* 麦克风页重绘周期：电平一直在变，太慢就不像"实时"；100ms = 10fps 够用，
   也比 50fps 省 5 倍 SPI 带宽 */
#define MIC_REFRESH_MS    100

/* 电平条几何：纵向范围决定左右安全内缩（圆角），横向由 ui_mic_geom() 现算 */
#define MIC_BAR_Y0        36        /* 第一条（左耳）上沿 */
#define MIC_BAR_DY        26        /* 条间距 */
#define MIC_BAR_H         18

/* 舵机页标题栏的上边距。★ 3 会落在圆角裁剪区内，所以标题栏的左右边距
   必须由 ui_title_margin() 按圆角现算，不能写死（见那里的注释）。 */
#define SVO_TITLE_MT      3

typedef enum {
    UI_FACE = 0,    /* 表情界面（默认，也是唯一"常驻"的界面） */
    /* ★模块选择层（= 设置界面）：表情页上【双击】进入。
       居中一次只显示一个模块，左右滑动切换、双击进入、长按回表情、
       10 秒无操作自动回表情。所有功能入口都收进这一层，
       主页因此可以只留表情；单击留给"切换表情"。 */
    UI_MENU,
    UI_CAL,         /* 触摸校准 */
    UI_INFO,        /* 电压/电流/电量信息页（长按切换） */
    UI_SRV_PWR,     /* 舵机 +5V 开关页（点右上角 [SRV] 入口进入） */
    UI_LED_PWR,     /* 灯带 +5V 开关页（点右上角 [LED] 入口进入） */
    UI_MIC,         /* 麦克风电平 / VAD / 声源方位页（点左上角 [MIC] 入口进入） */
    UI_SERVO,       /* 舵机调试页（点右上角 [SVO] 入口进入） */
} ui_mode_t;

static struct {
    uint16_t   w, h;
    ui_mode_t  mode;
    uint32_t   boot_ms;         /* 开机至今毫秒数 */
    uint32_t   suppress_ms;     /* >0 时忽略单击 */
    uint32_t   info_ms;         /* 信息页重绘计时 */
    uint32_t   servo_ms;        /* 舵机页重绘计时（状态会自己变：在线/堵转/目标） */
    uint32_t   mic_ms;          /* 麦克风页重绘计时（电平一直在变，必须周期性刷） */
    bool       srvpwr_dirty;    /* 舵机 5V 页需要重绘（静态页，仅状态变化时推屏） */
    bool       ledpwr_dirty;    /* 灯带 5V 页需要重绘（同上，静态页） */
    bool       servo_dirty;     /* 舵机页需要重绘（点过按钮 / 到点了） */
    bool       touch_down;      /* 当前是否按住（喂给情绪系统） */
    int16_t    touch_x, touch_y;
    /* ---- 模块选择层 / 手势 ---- */
    uint8_t    menu_idx;        /* 当前选中的模块（0 .. UI_MENU_N-1） */
    bool       menu_dirty;      /* 进层 / 切换时置位，立刻画一帧 */
    uint32_t   idle_ms;         /* 距上次触摸的时长（模块层 10 秒超时用） */
    uint32_t   tap_ms;          /* 上一次单击的时刻（双击判定） */
    int16_t    tap_x, tap_y;    /* 上一次单击的位置（双击要求靠近同一点） */
    bool       tap_pend;        /* 表情页单击已记下：等双击窗口过去再切表情 */
    int16_t    down_x, down_y;  /* 本次按下的起点（滑动判定） */
    TickType_t last_tick;
} s_ui;

/* 模块选择层的实现放在渲染区（要复用各子页的进入函数），
   但事件处理在这之前就要调用它们 —— 先声明。 */
static void ui_enter_menu(bool on);
static void ui_menu_step(int dir);
static void ui_menu_activate(void);

/* ==================== 事件处理 ==================== */

static void ui_enter_cal(void)
{
    ESP_LOGI(TAG, "进入触摸校准：依次点击 左上 → 右上 → 右下 → 左下");
    touch_cal_start(s_ui.w, s_ui.h);
    s_ui.mode = UI_CAL;
    s_ui.touch_down = false;
}

static void ui_enter_info(bool on)
{
    s_ui.mode     = on ? UI_INFO : UI_FACE;
    s_ui.info_ms  = INFO_REFRESH_MS;      /* 进/出都立刻画一帧 */
    s_ui.touch_down = false;
    ESP_LOGI(TAG, "%s", on ? "进入信息页（长按退出）" : "退出信息页");
}

/* 矩形命中（屏幕坐标，左闭右开）。
   ★ "可见才可点击"：落在圆角遮罩外的点不属于任何按钮。
     少了这道闸，贴角按钮会出现"看得见的那半能点、看不见的那半居然也能点"，
     手感与视觉不一致（原来 [BACK] 就是这样：右侧 3/4 被圆角遮掉却照样响应）。
   5V 页与舵机页共用，所以放在条件编译之外。 */
static bool ui_hit(int16_t x, int16_t y, int16_t rx, int16_t ry, int16_t rw, int16_t rh)
{
    if (!gfx_point_visible(x, y)) return false;
    return x >= rx && x < rx + rw && y >= ry && y < ry + rh;
}

/* 表情页单击：切到下一个表情（19 种循环）。
 * ★必须走 mood_hold()，不能直接 face_set_expression()：
 *   表情页每帧都会 mood_update() 覆盖表情，直接设一帧 20ms 后就被冲掉。
 *   mood_hold 是"用户选的表情"，会一直保持到下次切换。 */
static void ui_face_next_expression(void)
{
    const int nxt = ((int)face_get_expression() + 1) % (int)FACE_COUNT;
    mood_hold((face_expr_t)nxt);
    ESP_LOGI(TAG, "单击 → 切换表情 %d/%d", nxt, (int)FACE_COUNT - 1);
}

/* ★v2 删除了 [5V] 总轨控制页（UI_PWR）：DC 适配器直供后没有 TPS61088，
   固件侧不存在"整条 5V 可切"这件事，页面留着只会误导。
   下面两页切的是【支路】（+5V_SERVO / +5V_LED），继续保留。 */

#if APP_SRVPWR_UI_ENABLE
/*
 * 舵机 +5V 控制页（UI_SRV_PWR）
 *
 * 与上面的 5V 页是【串联的两级】，不是重复：
 *   IO40 → TPS61088 EN → 产生整条 5V 轨（上面的 5V 页关这一级）
 *   IO42 → U10 P-MOS   → 把 5V 切到 +5V_SERVO（本页关这一级）
 * ★EN 拉低后 TPS61088 输出端仍有残压，只关 IO40 无法让电机真正失电 ——
 *   会出现"有电无指令"的误触发。本页按 app_servo.h 的约定做【断力】
 *   （该头文件明确写道：要断力请用 bsp_power_enable_servo(false)）。
 * ★PY32 从机由常开 +3V3 供电，所以断开 5V 后 I2C/位置回读/标定全部照常。
 *
 * 入口：表情页右上角 [SRV]（颜色即状态）；出口：页内 [BACK] 或长按。
 */

static void ui_enter_srvpwr(bool on)
{
    s_ui.mode         = on ? UI_SRV_PWR : UI_FACE;
    s_ui.srvpwr_dirty = on;             /* 进页面立刻画一帧；退出后由表情页接管 */
    s_ui.touch_down   = false;
    s_ui.suppress_ms  = TAP_SUPPRESS_MS;
    ESP_LOGI(TAG, "%s（舵机 +5V 当前 %s）",
             on ? "进入舵机 5V 页" : "退出舵机 5V 页",
             bsp_power_servo_is_on() ? "ON" : "OFF");
}

/*
 * ★重新上电前必须先 RESYNC，否则关节会【猛冲】：
 *   断电期间电机没力，人手或重力可以把关节挪走；而从机（常开 +3V3 供电）一直在
 *   刷新位置 P，它的【目标】却还停在断电前那个值。此刻一给电，闭环就会从当前
 *   位置满占空比冲向那个老目标 —— 轻则打手，重则撞坏机构。
 *   RESYNC 让从机"位置重读 + 目标同步为当前位置"，与上电、掉线重连走的是同一条
 *   纪律（app_servo.c 的 servo_sync_targets()）。
 */
static void ui_srvpwr_tap(int16_t x, int16_t y)
{
    const int16_t sx = (int16_t)((s_ui.w - PWR_SW_W) / 2);
    const int16_t sy = PWR_SW_Y;
    const int16_t bx = (int16_t)((s_ui.w - PWR_BACK_W) / 2);
    const int16_t by = PWR_BACK_Y;

    if (ui_hit(x, y, sx, sy, PWR_SW_W, PWR_SW_H)) {
        const bool on = !bsp_power_servo_is_on();
        /* ★必须走安全上下电：直接切 P-MOS 会让从机在"还握着总线、还在满占空比
           输出"的时候被掐电，再上电时 5 路 H 桥同时启动 → 浪涌把 I2C 拖死
           （2026-10-20 实测，见 app_servo.h 的说明）。 */
        const esp_err_t err = on ? app_servo_power_on_safe()
                                 : app_servo_power_off_safe();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "舵机电源%s失败：%s（保持原状态）",
                     on ? "开" : "关", esp_err_to_name(err));
        }
        s_ui.srvpwr_dirty = true;
    } else if (ui_hit(x, y, bx, by, PWR_BACK_W, PWR_BACK_H)) {
        ui_enter_menu(true);
    }
}
#endif  /* APP_SRVPWR_UI_ENABLE */

#if APP_LEDPWR_UI_ENABLE
/*
 * 灯带 +5V 控制页（UI_LED_PWR）
 *
 *   IO40 → TPS61088 EN → 整条 5V 轨（[5V] 页关这一级）
 *   IO5  → M2 的 U11 P-MOS → 把 5V 切到 +5V_LED（本页关这一级）
 *
 * ★本页当前的主要用途是【标定这一路的极性】：
 *   bsp_power.c 里 EN_LED_PWR_ACTIVE_LOW 还是"按原理图推断"的值（1 = 拉低导通），
 *   而同一套 P-MOS 高边开关的 SERVO 实测下来是反的（高有效）。
 *   所以状态行写的是【使能脚的实际输出电平】（bsp_power_led_en_is_high()），
 *   而不是软件以为的极性 —— 切 ON/OFF 时拿万用表量 +5V_LED，一次就能对上：
 *     ON 时 +5V_LED 无电压 ⇒ 把 EN_LED_PWR_ACTIVE_LOW 改成 0。
 *
 * ★与 [SRV] 页的差别：灯带没有"指令"这回事（WS2812 不发数据就是不亮），
 *   所以这里不需要舵机页那样在重新上电后补一次 RESYNC。
 *
 * 入口：表情页右上角 [LED]（颜色即状态）；出口：页内 [BACK] 或长按。
 */

static void ui_enter_ledpwr(bool on)
{
    s_ui.mode         = on ? UI_LED_PWR : UI_FACE;
    s_ui.ledpwr_dirty = on;             /* 进页面立刻画一帧；退出后由表情页接管 */
    s_ui.touch_down   = false;
    s_ui.suppress_ms  = TAP_SUPPRESS_MS;
    ESP_LOGI(TAG, "%s（灯带 +5V 当前 %s，IO5 电平 %s）",
             on ? "进入灯带 5V 页" : "退出灯带 5V 页",
             bsp_power_led_is_on() ? "ON" : "OFF",
             bsp_power_led_en_is_high() ? "HIGH" : "LOW");
}

static void ui_ledpwr_tap(int16_t x, int16_t y)
{
    const int16_t sx = (int16_t)((s_ui.w - PWR_SW_W) / 2);
    const int16_t sy = PWR_SW_Y;
    const int16_t bx = (int16_t)((s_ui.w - PWR_BACK_W) / 2);
    const int16_t by = PWR_BACK_Y;

    if (ui_hit(x, y, sx, sy, PWR_SW_W, PWR_SW_H)) {
        bsp_power_enable_led(!bsp_power_led_is_on());
        s_ui.ledpwr_dirty = true;
    } else if (ui_hit(x, y, bx, by, PWR_BACK_W, PWR_BACK_H)) {
        ui_enter_menu(true);
    }
}
#endif  /* APP_LEDPWR_UI_ENABLE */

#if APP_MIC_UI_ENABLE
/*
 * 麦克风页（UI_MIC）—— 双麦电平 + VAD + 声源方位
 *
 * 本页是"看得见的标定台"，与 `mic` 命令行展示同一组数（同一个 app_mic_get_stats），
 * 所以两边不会出现"屏幕说 LEFT、串口说 RIGHT"。
 *
 * 页面从上到下：
 *   L [####......]  -32.4 dB      左耳电平（原始 PCM 的 RMS）
 *   R [###.......]  -35.1 dB      右耳电平
 *   VAD: VOICE 1.2S / VAD: QUIET 有没有人在说话（带迟滞，不会临界乱跳）
 *   DOA LEFT 42                   方位角：0=正左 90=正前 180=正右（与方案 §4.2 一致）
 *                                  未判出时显示 "DOA --"
 *
 * ★入口在【左上角】（[MIC]），因为右上角那一列已经被 4 个电源/舵机入口占满了。
 *   入口颜色即状态：青=正在说话、暗青=有在听但静音、黄=麦不可用（查接线）。
 *
 * 出口：页内 [BACK] 或全局长按。
 */

static void ui_enter_mic(bool on)
{
    s_ui.mode       = on ? UI_MIC : UI_FACE;
    s_ui.mic_ms     = MIC_REFRESH_MS;    /* 进/出都立刻画一帧 */
    s_ui.touch_down = false;
    s_ui.suppress_ms = TAP_SUPPRESS_MS;
    ESP_LOGI(TAG, "%s（麦克风%s）", on ? "进入麦克风页" : "退出麦克风页",
             app_mic_is_running() ? "运行中" : "未运行");
}

/* 页内只有 [BACK] 一个可点元素，没有会被误触的动作，允许慢慢点 */
static void ui_mic_tap(int16_t x, int16_t y)
{
    const int16_t bx = (int16_t)((s_ui.w - PWR_BACK_W) / 2);
    if (ui_hit(x, y, bx, PWR_BACK_Y, PWR_BACK_W, PWR_BACK_H)) {
        ui_enter_menu(true);
    }
}
#endif  /* APP_MIC_UI_ENABLE */

#if APP_SERVO_UI_ENABLE
/*
 * 舵机调试页（UI_SERVO）—— 5 个关节逐个 ± 步进微调。
 *
 * 版式全部按 s_ui.w/h 现算，横屏 320x170 与竖屏 170x320 都成立：
 *   ┌────────────────────────────────────────┐
 *   │ SERVO ON|NO POS|FAULT|NO SLAVE  [BACK] │  标题栏高 = h/6
 *   ├────────────────────────────────────────┤
 *   │ J1  [-]   T175.1  P174.8   [+]         │  ↓ 每行高 = h/6，共 5 行
 *   │ J2  [-]   T +0.00  P +0.00   [+]       │
 *   │ …                                      │
 *   └────────────────────────────────────────┘
 *
 * [-] / [+] 每次把该关节目标 ∓/± 一个步长（APP_SERVO_UI_STEP_DEG）。
 * ★ 每行显示的是【T 目标 + P 实际位置】两个数，不是只显示目标：
 *   只显示目标的话，"按了没动"和"已经到位"在屏幕上长得一模一样。
 *   颜色即状态（青=在跟随 / 红=堵转 / 黄=从机没在驱动它 / 灰=从机离线）。
 *
 * 行内显示的是【目标角度】（你按出来的），实际位置由从机自己闭环跟随；
 * 想看实际位置用信息页/后续的 app_arm。
 *
 * ★ 版面必须"让开四角"：屏幕是圆角矩形，四角被 gfx 遮罩切成黑的。
 *   横屏(r=50)时，最下面一行 J5 正好压在左下/右下圆角里 —— 原来的写法把
 *   [-] [+] 摆在 x=26 与 x=w-4-bw，实测 J5 的 [+] 会被切掉近一半。
 *   现在每行的左右边距都由 gfx_safe_margin() 按圆角现算（g->pad），
 *   圆角半径怎么调都不会再切到内容。
 */
typedef struct {
    int16_t row_y, row_h;       /* 第 row 行的纵向范围 */
    int16_t btn_w, btn_h;
    int16_t pad;                /* 本行的安全内缩（由圆角现算） */
    int16_t minus_x;            /* [-] 左边界 */
    int16_t plus_x;             /* [+] 左边界 */
    int16_t text_x;             /* 角度文字的可用区起点 */
} servo_geom_t;

static void ui_servo_geom(uint8_t row, servo_geom_t *g)
{
    const int16_t h6 = (int16_t)(s_ui.h / 6);

    g->row_h = h6;
    g->row_y = (int16_t)(h6 * (row + 1));

    /* 按钮尺寸：跟随屏宽/行高，并夹到可用范围（太窄点不中，太高占满行） */
    int16_t bw = (int16_t)(s_ui.w / 7);
    if (bw < 26) bw = 26;
    if (bw > 52) bw = 52;
    g->btn_w = bw;

    int16_t bh = (int16_t)(h6 - 8);
    if (bh < 16) bh = 16;
    if (bh > 34) bh = 34;
    g->btn_h = bh;

    /* ★ 圆角内缘：本行全部元素（"J1" 标签 + [-] [+]）纵向覆盖范围算出的内缩。
       圆角遮罩左右对称，所以一个 pad 同时管左右两边。 */
    const int16_t row_ty = (int16_t)(g->row_y + (g->row_h - UI_FONT8X16_H) / 2);
    const int16_t btn_y  = (int16_t)(g->row_y + (g->row_h - g->btn_h) / 2);
    g->pad = gfx_safe_margin(row_ty, (int16_t)(btn_y + g->btn_h - 1));
    if (g->pad < 4) g->pad = 4;                     /* 竖直中段：只留一点物理边距 */

    g->minus_x = (int16_t)(g->pad + UI_FONT8X16_W * 2 + 6);   /* 左侧让出 "J1" 两字符宽 */
    g->plus_x  = (int16_t)(s_ui.w - g->pad - bw);
    g->text_x  = (int16_t)(g->minus_x + bw + 6);
}


/*
 * 舵机页标题栏几何（绘图与命中共用同一套，改一处不会走偏）。
 *
 * ★ 标题栏是"贴角"元素：横屏时它只有 h/6 = 28px 高，[BACK] 盒子又顶在 y=3，
 *   那里圆角(r=50)已经把 x 收进去 33px —— 原来的写法把 [BACK] 放在 x=w-4-40=276，
 *   结果 40px 宽的盒子在 y=3 那行只剩 276..286 可见，"BACK" 文字右半截被吃掉，
 *   "SERVO" 的首字母同样落在遮罩外。且命中判定用的是完整矩形，
 *   于是"看不见的一半也能点中"。
 *   现在：文字左对齐到安全内缘、[BACK] 右边缘同样收进安全内缘，
 *   并配合 ui_hit() 的可见性闸门 —— 看得见的都能点，看不见的都点不到。
 */
static int16_t ui_title_margin(void)
{
    const int16_t h6 = (int16_t)(s_ui.h / 6);
    const int16_t ty = (int16_t)((h6 - UI_FONT8X16_H) / 2);

    /* 标题栏所有内容的纵向覆盖范围：文字行 ∪ [BACK] 盒子 */
    int16_t y0 = (ty < (int16_t)SVO_TITLE_MT) ? ty : (int16_t)SVO_TITLE_MT;
    int16_t y1 = (int16_t)(ty + UI_FONT8X16_H - 1);
    const int16_t by1 = (int16_t)(SVO_TITLE_MT + SVO_ENTRY_H - 1);
    if (by1 > y1) y1 = by1;

    return gfx_safe_margin(y0, y1);
}

static int16_t ui_servo_back_x(void) { return (int16_t)(s_ui.w - ui_title_margin() - SVO_ENTRY_W); }
static int16_t ui_servo_back_y(void) { return (int16_t)SVO_TITLE_MT; }

static void ui_enter_servo(bool on)
{
    s_ui.mode        = on ? UI_SERVO : UI_FACE;
    s_ui.servo_dirty = on;
    s_ui.touch_down  = false;
    s_ui.suppress_ms = TAP_SUPPRESS_MS;     /* 防这一击的余波落进新界面的按钮 */
    ESP_LOGI(TAG, "%s（从机%s）", on ? "进入舵机调试页" : "退出舵机调试页",
             app_servo_online() ? "在线" : "离线");
}

/* 点一次 [-] / [+]：该关节目标 ∓ 一个步长并立即下发 */
static void ui_servo_nudge(uint8_t row, int8_t dir)
{
    if (row >= BSP_SERVO_JOINT_NUM) return;

    if (!app_servo_online()) {
        ESP_LOGW(TAG, "舵机从机离线，忽略本次调整");
        return;
    }

    int32_t t = (int32_t)app_servo_get_target((bsp_servo_id_t)row)
              + (int32_t)dir * APP_SERVO_UI_STEP_DEG;

    if (t < BSP_SERVO_DEG_MIN) t = BSP_SERVO_DEG_MIN;
    if (t > BSP_SERVO_DEG_MAX) t = BSP_SERVO_DEG_MAX;

    esp_err_t err = app_servo_set_angle((bsp_servo_id_t)row, (int16_t)t);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "关节 %d 目标下发失败（err=%d）", row + 1, (int)err);
    }
    s_ui.servo_dirty = true;
}

/* 舵机页里的一次点击（不做短按限时：页内没有"眨眼"这类误触敏感动作） */
static void ui_servo_tap(int16_t x, int16_t y)
{
    /* 标题栏右端的 [BACK]（坐标与绘制共用 ui_servo_back_*，不会画一套点一套） */
    if (ui_hit(x, y, ui_servo_back_x(), ui_servo_back_y(), SVO_ENTRY_W, SVO_ENTRY_H)) {
        ui_enter_menu(true);
        return;
    }

    for (uint8_t i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
        servo_geom_t g;
        ui_servo_geom(i, &g);

        const int16_t btn_y = (int16_t)(g.row_y + (g.row_h - g.btn_h) / 2);
        if (ui_hit(x, y, g.minus_x, btn_y, g.btn_w, g.btn_h)) {
            ui_servo_nudge(i, -1);
            return;
        }
        if (ui_hit(x, y, g.plus_x, btn_y, g.btn_w, g.btn_h)) {
            ui_servo_nudge(i, +1);
            return;
        }
    }
}
#endif  /* APP_SERVO_UI_ENABLE */

static void ui_handle_event(const app_evt_t *e)
{
    /* ---- 有触摸就重置"无操作"计时（模块层的 10 秒超时靠它） ---- */
    if (e->type == EV_TOUCH_DOWN || e->type == EV_TOUCH_MOVE ||
        e->type == EV_TOUCH_UP   || e->type == EV_TOUCH_HOLD) {
        s_ui.idle_ms = 0;
    }

    /* ★v2：没有电池，也就没有 EV_BATTERY_LEVEL / EV_BATTERY_LOW 这两类事件，
         右下角电量图标、低电闪烁、低电灯效一并删除。 */

    /* ---- 长按 = 返回上一层：子页 → 模块层 → 表情 ----
       ★开机 4 秒内的长按仍然进触摸校准 —— 这是唯一的重校准入口，不能弄丢。 */
    if (e->type == EV_TOUCH_HOLD) {
        if (s_ui.mode == UI_CAL) return;               /* 校准期间不响应长按 */

        if (s_ui.mode == UI_MENU) {                    /* 模块层 → 表情 */
            ui_enter_menu(false);
            return;
        }
        if (s_ui.mode == UI_FACE) {                    /* 表情页已是顶层 */
            if (s_ui.boot_ms < CAL_BOOT_WINDOW) ui_enter_cal();
            return;
        }
        /* 其余都是子页 → 回模块层（不是直接跳回表情：连续调几个模块时少走一步） */
        ui_enter_menu(true);
        return;
    }

    /* ---- 校准模式：喂【原始坐标】给校准器（此时映射还没建立，屏幕坐标无意义） ---- */
    if (s_ui.mode == UI_CAL) {
        if (e->type == EV_TOUCH_UP) {
            touch_cal_feed(e->rx, e->ry, false);
        } else if (e->type == EV_TOUCH_DOWN || e->type == EV_TOUCH_MOVE) {
            touch_cal_feed(e->rx, e->ry, true);
        }
        return;
    }

    /* ---- 信息页：不吃任何触摸（只有上面的长按能退出） ---- */
    if (s_ui.mode == UI_INFO) return;

#if APP_SRVPWR_UI_ENABLE
    /* ---- 舵机 5V 页：同样是"抬起即判定命中"（调试页允许慢慢点） ---- */
    if (s_ui.mode == UI_SRV_PWR) {
        if (e->type == EV_TOUCH_UP && s_ui.suppress_ms == 0) {
            ui_srvpwr_tap(e->x, e->y);
        }
        return;
    }
#endif

#if APP_LEDPWR_UI_ENABLE
    /* ---- 灯带 5V 页：与舵机 5V 页同一种交互 ---- */
    if (s_ui.mode == UI_LED_PWR) {
        if (e->type == EV_TOUCH_UP && s_ui.suppress_ms == 0) {
            ui_ledpwr_tap(e->x, e->y);
        }
        return;
    }
#endif

#if APP_MIC_UI_ENABLE
    /* ---- 麦克风页：只有 [BACK] 一个按钮，抬起即判定 ---- */
    if (s_ui.mode == UI_MIC) {
        if (e->type == EV_TOUCH_UP && s_ui.suppress_ms == 0) {
            ui_mic_tap(e->x, e->y);
        }
        return;
    }
#endif

#if APP_SERVO_UI_ENABLE
    /* ---- 舵机页：同样是"抬起即判定命中"（调试页允许慢慢点） ---- */
    if (s_ui.mode == UI_SERVO) {
        if (e->type == EV_TOUCH_UP && s_ui.suppress_ms == 0) {
            ui_servo_tap(e->x, e->y);
        }
        return;
    }
#endif

    switch (e->type) {
    case EV_TOUCH_DOWN:
        s_ui.touch_down = true;
        s_ui.touch_x = e->x;
        s_ui.touch_y = e->y;
        s_ui.down_x  = e->x;      /* 记下起点，抬起时判"这是滑动还是点击" */
        s_ui.down_y  = e->y;
        break;

    case EV_TOUCH_MOVE:
        s_ui.touch_x = e->x;
        s_ui.touch_y = e->y;
        /* 眼球跟着手指看（拖动时最直观的反馈） */
        face_look_at(e->x, e->y);
        break;

    case EV_TOUCH_UP: {
        s_ui.touch_down = false;
        if (s_ui.suppress_ms != 0) break;

        const int16_t dx = (int16_t)(e->x - s_ui.down_x);
        const int16_t dy = (int16_t)(e->y - s_ui.down_y);
        const int16_t adx = (dx < 0) ? (int16_t)-dx : dx;
        const int16_t ady = (dy < 0) ? (int16_t)-dy : dy;
        const bool swipe = (adx >= MENU_SWIPE_PX) && (adx > ady);

        if (s_ui.mode == UI_MENU) {
            /* 模块层：滑动切模块、双击进入、单击只做"选中"反馈 */
            if (swipe) {
                ui_menu_step((dx > 0) ? -1 : +1);   /* 手指向右 → 上一项 */
                s_ui.tap_ms = 0;
                break;
            }
            if (e->arg < TAP_MAX_MS) {
                const uint32_t now = s_ui.boot_ms;
                const int16_t tx = (int16_t)(e->x - s_ui.tap_x);
                const int16_t ty = (int16_t)(e->y - s_ui.tap_y);
                const bool dbl = (s_ui.tap_ms != 0)
                              && ((now - s_ui.tap_ms) < MENU_DOUBLE_MS)
                              && (((tx < 0) ? -tx : tx) < MENU_SWIPE_PX)
                              && (((ty < 0) ? -ty : ty) < MENU_SWIPE_PX);
                if (dbl) {
                    s_ui.tap_ms = 0;
                    ui_menu_activate();
                    break;
                }
                s_ui.tap_ms = now;
                s_ui.tap_x  = e->x;
                s_ui.tap_y  = e->y;
                face_trigger_blink();       /* 第一下：给个"收到了"的反馈 */
            }
            break;
        }

        /* 表情页：
           · 单击 → 切换下一个表情
           · 双击 → 进设置界面（模块选择层）
           ★单击要等双击窗口过去再执行，否则双击的第一下会先切一次表情。
           ★双击判定只看本页自己记的 tap_pend（菜单层也用 tap_ms，不能混）。 */
        if (!swipe && e->arg < TAP_MAX_MS) {
            const uint32_t now = s_ui.boot_ms;
            const int16_t  tx  = (int16_t)(e->x - s_ui.tap_x);
            const int16_t  ty  = (int16_t)(e->y - s_ui.tap_y);
            const bool dbl = s_ui.tap_pend
                          && ((now - s_ui.tap_ms) < MENU_DOUBLE_MS)
                          && (((tx < 0) ? -tx : tx) < MENU_SWIPE_PX)
                          && (((ty < 0) ? -ty : ty) < MENU_SWIPE_PX);

            if (dbl) {
                s_ui.tap_pend = false;
                s_ui.tap_ms   = 0;
                ESP_LOGI(TAG, "双击 → 进入设置界面");
                ui_enter_menu(true);
                break;
            }

            /* 第一下：先记下来，等 MENU_DOUBLE_MS 过去再真正切表情 */
            s_ui.tap_ms   = now;
            s_ui.tap_x    = e->x;
            s_ui.tap_y    = e->y;
            s_ui.tap_pend = true;
            face_trigger_blink();      /* 立刻给一个"收到了"的反馈 */
        }
        break;
    }

    /* EV_TOUCH_HOLD 已在函数开头处理（全局手势，不受界面限制） */

    case EV_CAL_REQUEST:
        ui_enter_cal();
        break;

    /* ---- 语音：唤醒词命中（生产者：app_voice 的 fetch 任务） ---- */
    case EV_VOICE_WAKE:
        /* 唤醒 = "打招呼"：从任何子页回到表情页 → 眨一次眼 → 惊讶一下下。
         *
         * 表情这里【不能】直接调 face_set_expression() —— 表情页每帧都会
         * 走 mood_update()，它会无条件覆盖成"情绪系统算出来的那个"，
         * 直接设一帧就被冲掉了。必须从 mood_feel() 这个统一入口进。 */
        if (s_ui.mode != UI_FACE) s_ui.mode = UI_FACE;
        face_trigger_blink();
        /* ★P8：统一交给编排层 —— 唤醒=惊讶 + 灯闪，随后它会把状态交给"聆听"。
           以前这里直接 mood_feel(FACE_SURPRISED, 1200)，1.2 秒后表情掉回基础值，
           聆听期间就是一片面无表情。 */
        app_react_set_state(APP_REACT_WAKE);
        app_led_scene_set(APP_LED_SCENE_WAKE);
        ESP_LOGI(TAG, "唤醒词命中 → 眨眼 + 惊讶 + 灯环闪亮（第 %u 次%s）",
                 (unsigned)e->arg, e->arg ? "" : "，手动触发");
        break;
    case EV_VOICE_END: {
        /* 一轮对话收尾：只在"还在听/刚唤醒"时回待机。
           ★不能无条件设 IDLE —— 这一句可能已经交给 app_nls 上传，识别任务
             随即就会把灯切到"思考"；无条件 IDLE 会把它刷掉（事件比任务快）。 */
        const app_led_scene_t sc = app_led_scene_get();
        if (sc == APP_LED_SCENE_LISTEN || sc == APP_LED_SCENE_WAKE) {
            app_led_scene_set(APP_LED_SCENE_IDLE);
        }
        ESP_LOGI(TAG, "[预留] 对话结束 → 应回 FACE_LOOK");
        break;
    }
    case EV_PIR_WAKE:
        app_led_scene_set(APP_LED_SCENE_WAKE);
        ESP_LOGI(TAG, "[预留] PIR 迎宾 → 应切 FACE_SURPRISED");
        break;

    default:
        break;
    }
}

/* ==================== 渲染 ==================== */

/* ★v2：DC 供电没有电池，右下角电量图标（ui_draw_battery）整块删除。
   原来 6 处 "子页一律显示电量" 的调用点也一并去掉。 */

/* ---------------- 信息页（长按切换） ---------------- */

#define COL_INFO_BG   st7789_rgb565(2, 6, 10)
#define COL_INFO_TXT  st7789_rgb565(0, 235, 210)   /* 与表情同色系 */
#define COL_INFO_DIM  st7789_rgb565(0, 130, 120)
#define COL_INFO_WARN st7789_rgb565(235, 175, 50)

/*
 * 版面（按 320x170 横屏设计；竖屏 170x320 下同样落在可视区内）：
 *   右列 scale=1（ 8x16/字符）：照度 / 背光 / 空闲堆 / 运行时间 / 操作提示
 * ★v2：左列（电量 / 电压 / 电流 / 功率）随 INA226 一起删除。
 */
static void ui_render_info(void)
{
    gfx_clear(COL_INFO_BG);

    char buf[24];

    /* ★v2：左列的 BAT / V / MA / W 整块删除（无电池、无 INA226）。
       信息页现在只剩右列的环境与系统状态。 */

    /* ---------- 右列：照度 / 背光 / 内存 / 运行时间 ---------- */
    if (app_als_is_auto()) {
        snprintf(buf, sizeof(buf), "LUX %4d", (int)(app_als_last_lux() + 0.5f));
    } else {
        snprintf(buf, sizeof(buf), "LUX  --");
    }
    ui_font_draw_text(196, 42, buf, COL_INFO_DIM, 1);

    snprintf(buf, sizeof(buf), "BL  %3u%%", (unsigned)st7789_backlight_get());
    ui_font_draw_text(196, 62, buf, COL_INFO_DIM, 1);

    snprintf(buf, sizeof(buf), "HEAP%4uK", (unsigned)(esp_get_free_heap_size() / 1024u));
    ui_font_draw_text(196, 82, buf, COL_INFO_DIM, 1);

    snprintf(buf, sizeof(buf), "UP  %4uS", (unsigned)(s_ui.boot_ms / 1000u));
    ui_font_draw_text(196, 102, buf, COL_INFO_DIM, 1);

    ui_font_draw_text(196, 130, "HOLD=EXIT", COL_INFO_DIM, 1);
}

/* ---------------- 舵机 +5V 开关页（UI_SRV_PWR） ---------------- */

#if APP_SRVPWR_UI_ENABLE

#define COL_SRVP_BG      st7789_rgb565(2, 6, 10)
#define COL_SRVP_TXT     st7789_rgb565(0, 235, 210)   /* 与 5V 页同色系 */
#define COL_SRVP_DIM     st7789_rgb565(0, 130, 120)
#define COL_SRVP_ON      st7789_rgb565(0, 235, 210)   /* 青：通 */
#define COL_SRVP_ON_FILL st7789_rgb565(0, 55, 49)
#define COL_SRVP_OFF     st7789_rgb565(130, 130, 130) /* 灰：断 */

/*
 * 整页重绘：标题 + 大开关 + 状态行 + [BACK]。
 * 版式与 5V 页一致（复用 PWR_SW_* / PWR_BACK_*），只有状态行写的是本页实际
 * 控制的那一级通路 —— 对着原理图核对时一眼能对上，不用猜。
 */
static void ui_render_srvpwr(void)
{
    const bool     on = bsp_power_servo_is_on();
    const uint16_t c  = on ? COL_SRVP_ON : COL_SRVP_OFF;
    const int16_t  sx = (int16_t)((s_ui.w - PWR_SW_W) / 2);
    const int16_t  sy = PWR_SW_Y;
    const int16_t  bx = (int16_t)((s_ui.w - PWR_BACK_W) / 2);
    const int16_t  by = PWR_BACK_Y;

    gfx_clear(COL_SRVP_BG);

    /* ---- 标题 ---- */
    const char *title = "SERVO +5V";
    ui_font_draw_text((int16_t)((s_ui.w - ui_font_text_w(title, 2)) / 2), 8,
                      title, COL_SRVP_TXT, 2);

    /* ---- 大开关：3px 描边；开启时内部实心填充 ---- */
    gfx_fill_rect(sx, sy, PWR_SW_W, 3, c);
    gfx_fill_rect(sx, (int16_t)(sy + PWR_SW_H - 3), PWR_SW_W, 3, c);
    gfx_fill_rect(sx, sy, 3, PWR_SW_H, c);
    gfx_fill_rect((int16_t)(sx + PWR_SW_W - 3), sy, 3, PWR_SW_H, c);
    if (on) {
        gfx_fill_rect((int16_t)(sx + 3), (int16_t)(sy + 3),
                      (uint16_t)(PWR_SW_W - 6), (uint16_t)(PWR_SW_H - 6), COL_SRVP_ON_FILL);
    }

    const char *st = on ? "ON" : "OFF";
    ui_font_draw_text((int16_t)(sx + (PWR_SW_W - ui_font_text_w(st, 2)) / 2),
                      (int16_t)(sy + (PWR_SW_H - UI_FONT8X16_H * 2) / 2), st, c, 2);

    /* ---- 状态行：写出实际控制的引脚与电平（IO42 低=通、高=断）。
            ★"软件说 ON"不等于引脚真的对（bsp_power_enable_servo 是无条件置位的），
              极性可疑时以万用表实测为准。 ---- */
    char buf[32];
    snprintf(buf, sizeof(buf), "IO42 P-MOS %s", on ? "LOW/ON" : "HIGH/OFF");
    ui_font_draw_text((int16_t)((s_ui.w - ui_font_text_w(buf, 1)) / 2), 108,
                      buf, COL_SRVP_DIM, 1);

    /* ---- 返回按钮 ---- */
    gfx_fill_rect(bx, by, PWR_BACK_W, 2, COL_SRVP_DIM);
    gfx_fill_rect(bx, (int16_t)(by + PWR_BACK_H - 2), PWR_BACK_W, 2, COL_SRVP_DIM);
    gfx_fill_rect(bx, by, 2, PWR_BACK_H, COL_SRVP_DIM);
    gfx_fill_rect((int16_t)(bx + PWR_BACK_W - 2), by, 2, PWR_BACK_H, COL_SRVP_DIM);
    ui_font_draw_text((int16_t)(bx + (PWR_BACK_W - ui_font_text_w("BACK", 1)) / 2),
                      (int16_t)(by + (PWR_BACK_H - UI_FONT8X16_H) / 2), "BACK", COL_SRVP_TXT, 1);
}

#endif  /* APP_SRVPWR_UI_ENABLE */

/* ---------------- 灯带 +5V 开关页（UI_LED_PWR） ---------------- */

#if APP_LEDPWR_UI_ENABLE

#define COL_LEDP_BG      st7789_rgb565(2, 6, 10)
#define COL_LEDP_TXT     st7789_rgb565(0, 235, 210)   /* 与 5V / 舵机页同色系 */
#define COL_LEDP_DIM     st7789_rgb565(0, 130, 120)
#define COL_LEDP_ON      st7789_rgb565(0, 235, 210)   /* 青：通 */
#define COL_LEDP_ON_FILL st7789_rgb565(0, 55, 49)
#define COL_LEDP_OFF     st7789_rgb565(130, 130, 130) /* 灰：断 */

/*
 * 整页重绘：标题 + 大开关 + 状态行 + [BACK]。版式复用 PWR_SW_* / PWR_BACK_*，
 * 与 5V / 舵机 5V 两页完全一致 —— 三页只有"状态行写哪一级通路"这一处不同。
 *
 * ★状态行写【两个独立的事实】：
 *     IO5 = HIGH/LOW      ← 引脚上的真实电平（万用表量的就是它）
 *     +5V_LED ON/OFF      ← 软件认定的负载状态
 *   两者之间的矛盾（软 ON 而引脚电平与预期相反）一眼就能看出来，
 *   比只写 "ON/OFF" 有用得多。
 */
static void ui_render_ledpwr(void)
{
    const bool     on = bsp_power_led_is_on();
    const bool     hi = bsp_power_led_en_is_high();
    const uint16_t c  = on ? COL_LEDP_ON : COL_LEDP_OFF;
    const int16_t  sx = (int16_t)((s_ui.w - PWR_SW_W) / 2);
    const int16_t  sy = PWR_SW_Y;
    const int16_t  bx = (int16_t)((s_ui.w - PWR_BACK_W) / 2);
    const int16_t  by = PWR_BACK_Y;

    gfx_clear(COL_LEDP_BG);

    /* ---- 标题 ---- */
    const char *title = "LED +5V";
    ui_font_draw_text((int16_t)((s_ui.w - ui_font_text_w(title, 2)) / 2), 8,
                      title, COL_LEDP_TXT, 2);

    /* ---- 大开关：3px 描边；开启时内部实心填充 ---- */
    gfx_fill_rect(sx, sy, PWR_SW_W, 3, c);
    gfx_fill_rect(sx, (int16_t)(sy + PWR_SW_H - 3), PWR_SW_W, 3, c);
    gfx_fill_rect(sx, sy, 3, PWR_SW_H, c);
    gfx_fill_rect((int16_t)(sx + PWR_SW_W - 3), sy, 3, PWR_SW_H, c);
    if (on) {
        gfx_fill_rect((int16_t)(sx + 3), (int16_t)(sy + 3),
                      (uint16_t)(PWR_SW_W - 6), (uint16_t)(PWR_SW_H - 6), COL_LEDP_ON_FILL);
    }

    const char *st = on ? "ON" : "OFF";
    ui_font_draw_text((int16_t)(sx + (PWR_SW_W - ui_font_text_w(st, 2)) / 2),
                      (int16_t)(sy + (PWR_SW_H - UI_FONT8X16_H * 2) / 2), st, c, 2);

    /* ---- 状态行：引脚实际电平 + 负载状态（IO5 → M2 U11 P-MOS → +5V_LED） ---- */
    char buf[32];
    snprintf(buf, sizeof(buf), "IO5 %s  +5V_LED %s", hi ? "HIGH" : "LOW", on ? "ON" : "OFF");
    ui_font_draw_text((int16_t)((s_ui.w - ui_font_text_w(buf, 1)) / 2), 108,
                      buf, COL_LEDP_DIM, 1);

    /* ---- 返回按钮 ---- */
    gfx_fill_rect(bx, by, PWR_BACK_W, 2, COL_LEDP_DIM);
    gfx_fill_rect(bx, (int16_t)(by + PWR_BACK_H - 2), PWR_BACK_W, 2, COL_LEDP_DIM);
    gfx_fill_rect(bx, by, 2, PWR_BACK_H, COL_LEDP_DIM);
    gfx_fill_rect((int16_t)(bx + PWR_BACK_W - 2), by, 2, PWR_BACK_H, COL_LEDP_DIM);
    ui_font_draw_text((int16_t)(bx + (PWR_BACK_W - ui_font_text_w("BACK", 1)) / 2),
                      (int16_t)(by + (PWR_BACK_H - UI_FONT8X16_H) / 2), "BACK", COL_LEDP_TXT, 1);
}

#endif  /* APP_LEDPWR_UI_ENABLE */

/* ---------------- 麦克风页（UI_MIC） ---------------- */

#if APP_MIC_UI_ENABLE

#define COL_MIC_BG   st7789_rgb565(2, 6, 10)
#define COL_MIC_TXT  st7789_rgb565(0, 235, 210)    /* 与表情/其它页同色系 */
#define COL_MIC_DIM  st7789_rgb565(0, 130, 120)
#define COL_MIC_SLOT st7789_rgb565(8, 30, 36)      /* 电平条底槽：很暗，不抢眼 */
#define COL_MIC_WARN st7789_rgb565(235, 175, 50)   /* 黄：麦不可用 */
#define COL_MIC_ERR  st7789_rgb565(235, 70, 60)    /* 红：削顶 */

/* dBFS → 0..100（给电平条；-60dB 为 0%，0dB 为 100%） */
static uint8_t ui_mic_db_to_pct(float db)
{
    if (db <= -60.0f) return 0;
    if (db >= 0.0f) return 100;
    return (uint8_t)((db + 60.0f) * 100.0f / 60.0f + 0.5f);
}

/*
 * 本页的电平来源要【跟着 I2S1 的所有者走】：
 *   · app_mic 在跑（语音前端关着）→ 用 app_mic 的 RMS
 *   · app_voice 在跑（AFE 占着 I2S1）→ 用 AFE 自己的电平表
 * ★否则语音前端一启动，本页就冻在"暂停前最后一帧"的数值上不动，
 *   看起来特别像麦克风坏了（实际是被暂停了）。
 */
typedef struct {
    bool    from_afe;      /* true = 数据来自 app_voice 的 AFE 电平表 */
    float   db_l, db_r;
    bool    clip_l, clip_r;
    bool    active;        /* 有信号（用于入口按钮配色） */
    bool    ok;            /* 采集链路是活的 */
    uint8_t shift;
    int8_t  shift_tip;
    float   lr_diff;
    bool    voice;         /* app_mic 的 VAD（AFE 模式下不可用，恒 false） */
} ui_mic_view_t;

static void ui_mic_view(ui_mic_view_t *v)
{
    memset(v, 0, sizeof(*v));

    if (app_voice_is_running()) {
        app_voice_stats_t av;
        app_voice_get_stats(&av);
        v->from_afe  = true;
        v->db_l      = av.mic_live_l_db;
        v->db_r      = av.mic_live_r_db;
        v->clip_l    = (av.clip_pct_l > 0);
        v->clip_r    = (av.clip_pct_r > 0);
        v->ok        = av.afe_ok && (av.feed_blocks > 0);
        v->shift     = av.mic_shift;
        v->shift_tip = av.shift_tip;
        v->lr_diff   = av.lr_diff_db;
        v->active    = (v->db_l > -50.0f) || (v->db_r > -50.0f);
        return;
    }

    app_mic_stats_t st;
    app_mic_get_stats(&st);
    v->from_afe  = false;
    v->db_l      = st.rms_l_db;
    v->db_r      = st.rms_r_db;
    v->clip_l    = (st.clip_pct_l > 0);
    v->clip_r    = (st.clip_pct_r > 0);
    v->ok        = st.inited && (st.blocks > 0);
    v->shift     = st.mic_shift;
    v->shift_tip = 0;
    v->active    = st.voice;
    v->voice     = st.voice;
}

/* 电平条两侧的固定占位："L"/"R" 标签 与 右侧的 dB 数字 */
#define MIC_BAR_LABEL_PAD  (UI_FONT8X16_W + 4)
#define MIC_BAR_DB_PAD     (ui_font_text_w("-88.8", 1) + 6)

/*
 * 电平条几何：本页内容都在竖直中段，唯一的"贴角"风险在底部 [BACK]，
 * 所以左右边距按"电平条区域的纵向范围"取圆角内缩，并留一点物理边距。
 * 三段恰好铺满 [pad, w-pad]：标签（左对齐到 pad）→ 条 → dB 数字（右对齐到 w-pad）。
 * 画与量共用这一个函数，所以改布局不会出现"数字被挤出圆角"。
 */
static void ui_mic_geom(int16_t *bar_x, int16_t *bar_w)
{
    int16_t pad = gfx_safe_margin(MIC_BAR_Y0, (int16_t)(MIC_BAR_Y0 + MIC_BAR_DY + MIC_BAR_H - 1));
    if (pad < 16) pad = 16;

    *bar_x = (int16_t)(pad + MIC_BAR_LABEL_PAD);
    *bar_w = (int16_t)(s_ui.w - pad - MIC_BAR_DB_PAD - *bar_x);
}

/* 一条电平条：标签 + 底槽 + 实心填充 + 右侧 dB 数字（几何由 ui_mic_geom 给出） */
static void ui_mic_bar(int16_t x, int16_t y, int16_t w, const char *label,
                       uint8_t pct, float db, bool clip)
{
    const int16_t  ty = (int16_t)(y + (MIC_BAR_H - UI_FONT8X16_H) / 2);
    const uint16_t c  = clip ? COL_MIC_ERR : COL_MIC_TXT;

    ui_font_draw_text((int16_t)(x - MIC_BAR_LABEL_PAD), ty, label, COL_MIC_DIM, 1);

    gfx_fill_rect(x, y, (uint16_t)w, MIC_BAR_H, COL_MIC_SLOT);
    /* 2px 描边 */
    gfx_fill_rect(x, y, 2, MIC_BAR_H, c);
    gfx_fill_rect((int16_t)(x + w - 2), y, 2, MIC_BAR_H, c);

    const int16_t fill = (int16_t)((int32_t)(w - 4) * pct / 100);
    if (fill > 0) gfx_fill_rect((int16_t)(x + 2), y, (uint16_t)fill, MIC_BAR_H, c);

    char buf[12];
    snprintf(buf, sizeof(buf), "%5.1f", (double)db);
    ui_font_draw_text((int16_t)(x + w + 6), ty, buf, c, 1);
}

static void ui_render_mic(void)
{
    ui_mic_view_t v;
    ui_mic_view(&v);

    gfx_clear(COL_MIC_BG);

    /* ---- 标题：直接标出"现在是谁在用电平表" ---- */
    const char *title = v.from_afe ? "MIC (AFE)" : "MIC (APP)";
    ui_font_draw_text((int16_t)((s_ui.w - ui_font_text_w(title, 2)) / 2), 6,
                      title, COL_MIC_TXT, 2);

    int16_t bx, bw;
    ui_mic_geom(&bx, &bw);

    /* ---- 两条电平条 ---- */
    ui_mic_bar(bx, MIC_BAR_Y0, bw, "L", ui_mic_db_to_pct(v.db_l), v.db_l, v.clip_l);
    ui_mic_bar(bx, (int16_t)(MIC_BAR_Y0 + MIC_BAR_DY), bw, "R",
               ui_mic_db_to_pct(v.db_r), v.db_r, v.clip_r);

    char buf[48];
    uint16_t vc = COL_MIC_DIM;

    /* ---- 状态行 ---- */
    if (!v.ok) {
        snprintf(buf, sizeof(buf), "NO MIC  CHECK I2S1 WIRING");
        vc = COL_MIC_WARN;
    } else if (v.from_afe) {
        /* AFE 模式下没有 app_mic 的 VAD，就显示"哪一路是活的 + 增益建议"，
           这两条信息正是调唤醒率时要看的 */
        if (v.shift_tip > 0) {
            snprintf(buf, sizeof(buf), "SHIFT %u -> %d  (LOUDER)",
                     (unsigned)v.shift, v.shift_tip);
            vc = COL_MIC_WARN;
        } else if (APP_VOICE_MIC_NUM >= 2) {
            /* 双麦才关心左右差；单麦时另一边本来就是地板，显示它只会误导 */
            snprintf(buf, sizeof(buf), "SHIFT %u  OK  LRDIFF %.0f",
                     (unsigned)v.shift, (double)v.lr_diff);
            vc = COL_MIC_TXT;
        } else {
            snprintf(buf, sizeof(buf), "SHIFT %u  OK  SINGLE MIC", (unsigned)v.shift);
            vc = COL_MIC_TXT;
        }
    } else if (v.voice) {
        snprintf(buf, sizeof(buf), "VAD VOICE");
        vc = COL_MIC_TXT;
    } else {
        snprintf(buf, sizeof(buf), "VAD QUIET");
    }
    ui_font_draw_text((int16_t)((s_ui.w - ui_font_text_w(buf, 1)) / 2), 88, buf, vc, 1);

    /* ---- 大号那一行：AFE 模式下用来说明"谁占了 I2S1"，否则显示方位角 ---- */
    uint16_t dc = COL_MIC_DIM;
    if (v.from_afe) {
        snprintf(buf, sizeof(buf), "AFE OWNS I2S1");
        dc = COL_MIC_DIM;
    } else {
        app_mic_stats_t st;
        app_mic_get_stats(&st);
        if (st.doa_valid) {
            snprintf(buf, sizeof(buf), "DOA %s %.0f", app_mic_doa_side_str(st.doa_deg),
                     (double)st.doa_deg);
            dc = COL_MIC_TXT;
        } else {
            snprintf(buf, sizeof(buf), "DOA --");
        }
    }
    ui_font_draw_text((int16_t)((s_ui.w - ui_font_text_w(buf, 2)) / 2), 104, buf, dc, 2);

    /* ---- [BACK] ---- */
    const int16_t bkx = (int16_t)((s_ui.w - PWR_BACK_W) / 2);
    gfx_fill_rect(bkx, PWR_BACK_Y, PWR_BACK_W, 2, COL_MIC_DIM);
    gfx_fill_rect(bkx, (int16_t)(PWR_BACK_Y + PWR_BACK_H - 2), PWR_BACK_W, 2, COL_MIC_DIM);
    gfx_fill_rect(bkx, PWR_BACK_Y, 2, PWR_BACK_H, COL_MIC_DIM);
    gfx_fill_rect((int16_t)(bkx + PWR_BACK_W - 2), PWR_BACK_Y, 2, PWR_BACK_H, COL_MIC_DIM);
    ui_font_draw_text((int16_t)(bkx + (PWR_BACK_W - ui_font_text_w("BACK", 1)) / 2),
                      (int16_t)(PWR_BACK_Y + (PWR_BACK_H - UI_FONT8X16_H) / 2),
                      "BACK", COL_MIC_TXT, 1);
}

#endif  /* APP_MIC_UI_ENABLE */

/* ---------------- 舵机调试页（UI_SERVO） ---------------- */

#if APP_SERVO_UI_ENABLE

#define COL_SVO_BG      st7789_rgb565(2, 6, 10)
#define COL_SVO_TXT     st7789_rgb565(0, 235, 210)    /* 与表情同色系 */
#define COL_SVO_DIM     st7789_rgb565(0, 130, 120)
#define COL_SVO_LINE    st7789_rgb565(8, 30, 36)      /* 行分隔线：压得很暗 */
#define COL_SVO_WARN    st7789_rgb565(235, 175, 50)
#define COL_SVO_ERR     st7789_rgb565(235, 70, 60)    /* 堵转 */

/* 2px 描边方框 + 居中 1x 文字（[-] / [+] / [BACK] 共用） */
static void ui_servo_box(int16_t x, int16_t y, int16_t w, int16_t h,
                         const char *label, uint16_t c)
{
    gfx_fill_rect(x, y, w, 2, c);
    gfx_fill_rect(x, (int16_t)(y + h - 2), w, 2, c);
    gfx_fill_rect(x, y, 2, h, c);
    gfx_fill_rect((int16_t)(x + w - 2), y, 2, h, c);
    ui_font_draw_text((int16_t)(x + (w - ui_font_text_w(label, 1)) / 2),
                      (int16_t)(y + (h - UI_FONT8X16_H) / 2), label, c, 1);
}

/*
 * 角度（0.1°）→ 定长 5 字符：1751 → "175.1" / 3600 → "360.0" / 51 → "  5.1"。
 * v1.2 起是【单圈绝对角 0~360.0°】（无符号），整数部分 ≤ 3 位，
 * 用 %3d 补齐后宽度固定 ⇒ "Txxxxx  Pxxxxx" 的总宽度稳定，
 * "放不放得下"的判断才可预期。
 */
static void ui_deg5(int16_t deg10, char *out, size_t n)
{
    int32_t v = (deg10 < 0) ? 0 : (int32_t)deg10;   /* 从机侧已夹到 0..3600，这里再兜一次 */
    if (v > 3600) v = 3600;
    snprintf(out, n, "%3d.%d", (int)(v / 10), (int)(v % 10));
}

/* 该关节的位置是否被从机判为"未知"（POS_VALID 位 = 0 ⇒ 从机已切断该路输出）。
   ★v1.2 起这个结论由从机按【逐关节标定的碳膜段】给出，
     ESP32 不再自己拿一个硬编码的 ADC 阈值去猜。 */
static bool ui_servo_pos_unknown(uint8_t i)
{
    return !app_servo_is_pos_valid((bsp_servo_id_t)i);
}

/*
 * 整页重绘：标题栏 + 5 行关节。
 * 几何全部取自 ui_servo_geom() / ui_servo_back_*()，与命中检测（ui_servo_tap）
 * 共用同一套结果 —— 以后改版式只改那几个函数，画和点不会走偏。
 *
 * 每行同时显示两个数：
 *   T = 目标（你按 [-] / [+] 出来的，按下立刻变）
 *   P = 从机 2ms 闭环回读的实际位置（随轮询刷新）
 * 只显示目标的话，"按了没动"和"已经到位"在屏幕上长得一模一样。
 */
static void ui_render_servo(void)
{
    const bool    online = app_servo_online();
    const int16_t h6     = (int16_t)(s_ui.h / 6);
    const int16_t ty     = (int16_t)((h6 - UI_FONT8X16_H) / 2);

    gfx_clear(COL_SVO_BG);

    /* ---- 标题栏（左右边距按圆角内缘现算，见 ui_title_margin） ---- */
    const int16_t tm     = ui_title_margin();
    const int16_t back_x = ui_servo_back_x();

    /* 状态词把"从机为什么不动"直接写在标题上，省得靠猜：
         NO SLAVE = 从机不在线   FAULT = 从机自报初始化故障
         NO POS   = 有路位置未知（POS_VALID=0：缺口/断线/未标定 → 从机切断该路输出）
         ON       = 正常 */
    const char *status;
    uint16_t    st_c;
    if (!online) {
        status = "NO SLAVE"; st_c = COL_SVO_WARN;
    } else if (app_servo_get_fault()) {
        status = "FAULT";    st_c = COL_SVO_WARN;
    } else {
        bool unknown = false;
        for (uint8_t i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
            if (ui_servo_pos_unknown(i)) { unknown = true; break; }
        }
        status = unknown ? "NO POS" : "ON";
        st_c   = unknown ? COL_SVO_WARN : COL_SVO_TXT;
    }

    const int16_t sw   = ui_font_text_w(status, 1);
    const int16_t room = (int16_t)(back_x - 4 - tm);      /* 标题区可用宽度 */

    if ((int16_t)(UI_FONT8X16_W * 5 + 6 + sw) <= room) {
        /* 横屏 320 宽走这条："SERVO ON" / "SERVO NO SLAVE" */
        ui_font_draw_text(tm, ty, "SERVO", online ? COL_SVO_TXT : COL_SVO_DIM, 1);
        ui_font_draw_text((int16_t)(tm + UI_FONT8X16_W * 5 + 6), ty, status, st_c, 1);
    } else if (sw <= room) {
        /* 窄屏（竖屏 170）放不下两个词：只画状态，别和 [BACK] 叠字 */
        ui_font_draw_text(tm, ty, status, st_c, 1);
    } else {
        ui_font_draw_text(tm, ty, "SERVO", online ? COL_SVO_TXT : COL_SVO_DIM, 1);
    }
    ui_servo_box(back_x, ui_servo_back_y(), SVO_ENTRY_W, SVO_ENTRY_H, "BACK", COL_SVO_TXT);

    /* ---- 5 行关节 ---- */
    char buf[24];
    for (uint8_t i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
        servo_geom_t g;
        ui_servo_geom(i, &g);

        const int16_t row_ty = (int16_t)(g.row_y + (g.row_h - UI_FONT8X16_H) / 2);
        const int16_t btn_y  = (int16_t)(g.row_y + (g.row_h - g.btn_h) / 2);

        gfx_fill_rect(0, (int16_t)(g.row_y + g.row_h - 1), s_ui.w, 1, COL_SVO_LINE);

        const bool     stalled = online && app_servo_is_stalled((bsp_servo_id_t)i);
        const uint16_t btn_c   = online ? COL_SVO_TXT : COL_SVO_DIM;

        snprintf(buf, sizeof(buf), "J%u", (unsigned)(i + 1));
        ui_font_draw_text(g.pad, row_ty, buf, COL_SVO_DIM, 1);

        ui_servo_box(g.minus_x, btn_y, g.btn_w, g.btn_h, "-", btn_c);
        ui_servo_box(g.plus_x,  btn_y, g.btn_w, g.btn_h, "+", btn_c);

        /*
         * 数值区同时给出目标与实际 —— 这是判断"到底有没有在动"的关键。
         * 颜色即状态：
         *   青色 = 在跟随（P 正在追 T）
         *   红色 = 已堵转（从机切了该路输出）
         *   黄色 = 从机没在驱动它（该路位置未知 POS_VALID=0 → 从机切断输出、P 冻结）
         *   灰色 = 从机离线
         */
        char tb[8], pb[8];
        ui_deg5(app_servo_get_target((bsp_servo_id_t)i), tb, sizeof(tb));
        ui_deg5(app_servo_get_pos((bsp_servo_id_t)i),    pb, sizeof(pb));

        snprintf(buf, sizeof(buf), "T%s  P%s", tb, pb);

        /* 窄屏（竖屏 170）放不下两组数值 → 退回"只看目标" */
        if (ui_font_text_w(buf, 1) > (int16_t)(g.plus_x - 4 - g.text_x)) {
            snprintf(buf, sizeof(buf), "T%s", tb);
        }

        uint16_t txt_c;
        if (stalled) {
            txt_c = COL_SVO_ERR;
        } else if (!online) {
            txt_c = COL_SVO_DIM;
        } else if (ui_servo_pos_unknown(i)) {
            txt_c = COL_SVO_WARN;
        } else {
            txt_c = COL_SVO_TXT;
        }

        const int16_t tw = ui_font_text_w(buf, 1);
        ui_font_draw_text((int16_t)(g.text_x + (g.plus_x - 4 - g.text_x - tw) / 2),
                          row_ty, buf, txt_c, 1);
    }
}

#endif  /* APP_SERVO_UI_ENABLE */

/* ==================== 模块选择层（UI_MENU） ==================== */

/* 主页只留表情，所有功能入口都收进这一层：
 *   表情页双击 → 进层；进层后左右滑动 → 切换模块；双击 → 进入模块；长按 → 回表情；
 *   10 秒没有触摸 → 自动回表情（避免停在菜单上一直点着屏）。
 *   ★表情页单击留给"切换表情"，不再用于进层。
 * ★模块名只能用 ASCII：ui_font 只有 8x16 / 16x32 的 ASCII 字模，没有中文字库。 */
typedef enum {
    UI_MENU_ITEM_SRV_PWR = 0,   /* 舵机 +5V */
    UI_MENU_ITEM_LED_PWR,   /* 灯带 +5V */
    UI_MENU_ITEM_MIC,       /* 麦克风电平 */
    UI_MENU_ITEM_SERVO,     /* 舵机调试 */
    UI_MENU_ITEM_INFO,      /* 系统信息 */
    UI_MENU_ITEM_N
} ui_menu_item_t;

static const struct {
    const char *title;
    const char *sub;
} s_menu_items[UI_MENU_ITEM_N] = {
    { "SERVO", "5V RAIL"  },
    { "LED",   "5V RAIL"  },
    { "MIC",   "LEVEL"    },
    { "SERVO", "DEBUG"    },
    { "INFO",  "SYSTEM"   },
};

static void ui_enter_menu(bool on)
{
    s_ui.mode        = on ? UI_MENU : UI_FACE;
    s_ui.menu_dirty  = on;
    s_ui.touch_down  = false;
    /* ★进层只屏蔽 80ms（长按抬起的那一下余波），不能是 500ms ——
       否则"双击进入模块"的第二下（间隔 200~300ms）会被直接吃掉。 */
    s_ui.suppress_ms = on ? 80 : TAP_SUPPRESS_MS;
    s_ui.idle_ms     = 0;
    /* ★回表情时清掉单击状态，避免下次进层被一个很老的时间戳误判成双击。 */
    if (!on) {
        s_ui.tap_ms   = 0;
        s_ui.tap_pend = false;
    }
    ESP_LOGI(TAG, "%s（选中 %s）", on ? "进入模块选择层" : "回到表情界面",
             s_menu_items[s_ui.menu_idx].title);
}

/* 进入当前选中的模块。被编译开关关掉的模块保持不动，只在日志里说一声 —— 
   宁愿"点了没反应"，也不要在这里跳到一个不存在的页面。 */
static void ui_menu_activate(void)
{
    switch ((ui_menu_item_t)s_ui.menu_idx) {
#if APP_SRVPWR_UI_ENABLE
    case UI_MENU_ITEM_SRV_PWR: ui_enter_srvpwr(true); return;
#endif
#if APP_LEDPWR_UI_ENABLE
    case UI_MENU_ITEM_LED_PWR: ui_enter_ledpwr(true); return;
#endif
#if APP_MIC_UI_ENABLE
    case UI_MENU_ITEM_MIC:     ui_enter_mic(true);    return;
#endif
#if APP_SERVO_UI_ENABLE
    case UI_MENU_ITEM_SERVO:   ui_enter_servo(true);  return;
#endif
    case UI_MENU_ITEM_INFO:    ui_enter_info(true);   return;
    default: break;
    }
    ESP_LOGW(TAG, "模块 %s 未启用（编译开关关闭）", s_menu_items[s_ui.menu_idx].title);
}

/* 切换模块：dir=+1 下一项，-1 上一项，两端循环 */
static void ui_menu_step(int dir)
{
    int idx = (int)s_ui.menu_idx + dir;
    if (idx < 0)                idx = UI_MENU_ITEM_N - 1;
    if (idx >= UI_MENU_ITEM_N)  idx = 0;
    s_ui.menu_idx   = (uint8_t)idx;
    s_ui.menu_dirty = true;
    /* 切换后立刻给一次触觉反馈（屏幕这一层没有马达，用"眨眼"代替） */
    face_trigger_blink();
}

static void ui_render_menu(void)
{
    const uint16_t col_bg  = st7789_rgb565(2, 6, 10);
    const uint16_t col_txt = st7789_rgb565(0, 235, 210);
    const uint16_t col_dim = st7789_rgb565(0, 130, 120);
    const uint16_t col_off = st7789_rgb565(0, 60, 55);

    gfx_clear(col_bg);

    const int16_t cx = (int16_t)(s_ui.w / 2);
    const int16_t cy = (int16_t)(s_ui.h / 2);

    /* 中央卡片：一次只显示一个模块 */
    const int16_t box_w = (int16_t)(s_ui.w * 6 / 10);
    const int16_t box_h = (int16_t)(s_ui.h * 5 / 10);
    const int16_t x = (int16_t)(cx - box_w / 2);
    const int16_t y = (int16_t)(cy - box_h / 2);

    /* 2px 边框：与电源页按钮同一套画法，风格不至于跳 */
    gfx_fill_rect(x, y, (uint16_t)box_w, 2, col_dim);
    gfx_fill_rect(x, (int16_t)(y + box_h - 2), (uint16_t)box_w, 2, col_dim);
    gfx_fill_rect(x, y, 2, (uint16_t)box_h, col_dim);
    gfx_fill_rect((int16_t)(x + box_w - 2), y, 2, (uint16_t)box_h, col_dim);

    const char *title = s_menu_items[s_ui.menu_idx].title;
    const char *sub   = s_menu_items[s_ui.menu_idx].sub;

    ui_font_draw_text((int16_t)(cx - ui_font_text_w(title, 2) / 2),
                      (int16_t)(cy - 22), title, col_txt, 2);
    ui_font_draw_text((int16_t)(cx - ui_font_text_w(sub, 1) / 2),
                      (int16_t)(cy + 14), sub, col_dim, 1);

    /* 左右箭头：暗示"可以滑" */
    ui_font_draw_text((int16_t)(x + 8), (int16_t)(cy - 16), "<", col_dim, 2);
    ui_font_draw_text((int16_t)(x + box_w - 8 - ui_font_text_w(">", 2)),
                      (int16_t)(cy - 16), ">", col_dim, 2);

    /* 位置指示点：6 个方块，当前项高亮 */
    const int16_t dot = 6, gap = 6;
    const int16_t total = (int16_t)(UI_MENU_ITEM_N * dot + (UI_MENU_ITEM_N - 1) * gap);
    int16_t dx = (int16_t)(cx - total / 2);
    const int16_t dy = (int16_t)(y + box_h + 8);
    for (int i = 0; i < UI_MENU_ITEM_N; i++) {
        gfx_fill_rect(dx, dy, dot, dot, (i == s_ui.menu_idx) ? col_txt : col_off);
        dx = (int16_t)(dx + dot + gap);
    }

    gfx_flush();
}

static void ui_render_face(uint32_t dt)
{
#if !APP_SHOWCASE_DEMO
    /* 正常模式：触摸喂给情绪系统，由情绪决定表情 */
    mood_feed_touch(s_ui.touch_down, s_ui.touch_x, s_ui.touch_y, dt);
    mood_update(dt);
#else
    /* 演示模式：表情由 face.c 内置轮播驱动；mood 接管会与之打架，故不喂 */
    (void)dt;
#endif
    face_update(dt);
    face_draw();
    /* ★主页只留表情：电量图标和那 5 个入口按钮全部移除。
       入口改由"双击 → 模块选择层（设置）"承载，电量在模块层与各子页里显示。 */
    gfx_flush();
}

static void ui_task(void *arg)
{
    (void)arg;

    ESP_LOGI(TAG, "UI 任务启动，当前界面：%s",
             (s_ui.mode == UI_CAL)   ? "触摸校准" :
             (s_ui.mode == UI_SERVO) ? "舵机调试" : "表情");

    uint32_t hb_ms = 0;

    while (1) {
        /* ---- 0. 省电中：只清事件队列，绝不渲染 ----
           背光已置 0、面板已 SLPIN，此时推帧纯属浪费 SPI 带宽和 CPU。
           触摸事件仍要消费（否则 16 深的队列几毫秒就满），
           而 app_evt_send() 已经在入队时把 idle 叫醒，这里只负责不卡死。 */
        if (app_idle_is_asleep()) {
            app_evt_t se;
            while (app_evt_receive(&se, 200)) {
                /* ★事件只用来清队列，【不交给 ui_handle_event】：
                   黑屏时那一下触屏只是"唤醒动作"，不该在看不见的情况下
                   误进菜单 / 误启触摸校准。唤醒任务由 app_evt_send() 里的
                   app_idle_note_activity() 负责，与这里是否消费无关。 */
                (void)se;
            }
            s_ui.last_tick = xTaskGetTickCount();   /* 防止醒来后 dt 一次爆到上限 */
            s_ui.idle_ms   = 0;
            hb_ms          = 0;
            continue;
        }

        /* ---- 1. 收事件：等一帧的时间，把队列里的事件一次处理干净 ---- */
        uint32_t wait_ms = UI_FACE_PERIOD_MS;
        app_evt_t e;
        while (app_evt_receive(&e, wait_ms)) {
            wait_ms = 0;
            ui_handle_event(&e);
        }

        /* ---- 2. 帧计时 ---- */
        TickType_t now = xTaskGetTickCount();
        uint32_t dt = (uint32_t)((now - s_ui.last_tick) * portTICK_PERIOD_MS);
        s_ui.last_tick = now;
        if (dt > 200) dt = 200;
        s_ui.boot_ms += dt;
        if (s_ui.suppress_ms) {
            s_ui.suppress_ms = (s_ui.suppress_ms > dt) ? (s_ui.suppress_ms - dt) : 0;
        }

        /* ---- 2.5 无操作计时：模块选择层 10 秒没人碰 → 回表情 ---- */
        if (s_ui.mode == UI_MENU) {
            s_ui.idle_ms += dt;
            if (s_ui.idle_ms >= MENU_TIMEOUT_MS) {
                ESP_LOGI(TAG, "模块层 10 秒无操作 → 回表情界面");
                ui_enter_menu(false);
            }
        } else {
            s_ui.idle_ms = 0;
        }

        /* ---- 2.6 表情页单击：过了双击窗口还没等来第二下 → 才切表情 ---- */
        if (s_ui.tap_pend && (s_ui.boot_ms - s_ui.tap_ms) >= MENU_DOUBLE_MS) {
            s_ui.tap_pend = false;
            s_ui.tap_ms   = 0;
            if (s_ui.mode == UI_FACE) ui_face_next_expression();
        }

        /* ---- 3. 校准结束 → 回表情界面 ---- */
        if (s_ui.mode == UI_CAL && !touch_cal_active()) {
            s_ui.mode = UI_FACE;
            s_ui.suppress_ms = TAP_SUPPRESS_MS;
            s_ui.touch_down = false;
            ESP_LOGI(TAG, "校准结束，回到表情界面");
        }

        /* ---- 4. 渲染当前界面 ---- */
        if (s_ui.mode == UI_MENU) {
            ui_render_menu();            /* 内部已 flush（含电量图标） */
        } else if (s_ui.mode == UI_CAL) {
            touch_cal_draw();
            gfx_flush();
        } else if (s_ui.mode == UI_INFO) {
            /* 数值变化慢，限流重绘，不必白烧 50fps */
            s_ui.info_ms += dt;
            if (s_ui.info_ms >= INFO_REFRESH_MS) {
                s_ui.info_ms = 0;
                ui_render_info();
                gfx_flush();
            }
#if APP_SRVPWR_UI_ENABLE
        } else if (s_ui.mode == UI_SRV_PWR) {
            /* 与 5V 页一样是静态页：只在进入 / 切换开关后重绘一次 */
            if (s_ui.srvpwr_dirty) {
                s_ui.srvpwr_dirty = false;
                ui_render_srvpwr();
                gfx_flush();
            }
#endif
#if APP_LEDPWR_UI_ENABLE
        } else if (s_ui.mode == UI_LED_PWR) {
            /* 与 5V / 舵机 5V 页一样是静态页：只在进入 / 切换开关后重绘一次 */
            if (s_ui.ledpwr_dirty) {
                s_ui.ledpwr_dirty = false;
                ui_render_ledpwr();
                gfx_flush();
            }
#endif
#if APP_MIC_UI_ENABLE
        } else if (s_ui.mode == UI_MIC) {
            /* 与舵机页同理：电平/VAD/角度都在自己变，必须周期性重绘，
               只是这里不需要"点过按钮立刻刷"，所以只按周期走 */
            s_ui.mic_ms += dt;
            if (s_ui.mic_ms >= MIC_REFRESH_MS) {
                s_ui.mic_ms = 0;
                ui_render_mic();
                gfx_flush();
            }
#endif
#if APP_SERVO_UI_ENABLE
        } else if (s_ui.mode == UI_SERVO) {
            /* 点过按钮立刻重绘；此外按 INFO_REFRESH_MS 周期刷一次 ——
               在线状态、堵转标志、其它来源改的目标角度都会自己变，不能只等点击 */
            s_ui.servo_ms += dt;
            if (s_ui.servo_dirty || s_ui.servo_ms >= SERVO_REFRESH_MS) {
                s_ui.servo_dirty = false;
                s_ui.servo_ms    = 0;
                ui_render_servo();
                gfx_flush();
            }
#endif
        } else {
            ui_render_face(dt);
        }

        /* ---- 5. 心跳：每秒一次，定位卡死位置 ---- */
        hb_ms += dt;
        if (hb_ms >= 1000) {
            hb_ms = 0;
            ESP_LOGI(TAG, "alive t=%ums expr=%d heap=%u",
                     (unsigned)s_ui.boot_ms, (int)face_get_expression(),
                     (unsigned)esp_get_free_heap_size());
        }
    }
}

void app_ui_reset_to_face(void)
{
    /* 校准是"必须走完"的模态流程：半路切回表情会让校准数据只写一半 */
    if (s_ui.mode == UI_CAL) return;

    if (s_ui.mode != UI_FACE) {
        ESP_LOGI(TAG, "退出子页 → 回到表情界面");
    }

    s_ui.mode         = UI_FACE;
    s_ui.touch_down   = false;
    s_ui.idle_ms      = 0;
    s_ui.info_ms      = INFO_REFRESH_MS;      /* 下次进信息页立刻画一帧 */
    s_ui.menu_dirty   = false;
    s_ui.srvpwr_dirty = false;
    s_ui.ledpwr_dirty = false;
    s_ui.servo_dirty  = false;
    /* 唤醒那一下触屏只用于点亮屏幕，不该被解析成单击/长按 */
    s_ui.suppress_ms  = TAP_SUPPRESS_MS;
}

esp_err_t app_ui_start(uint16_t disp_w, uint16_t disp_h)
{
    s_ui.w = disp_w;
    s_ui.h = disp_h;
    /* main 里如果没有校准数据已经 touch_cal_start() 过，这里要跟着进校准界面 */
    if (touch_cal_active()) {
        s_ui.mode = UI_CAL;
    } else {
#if APP_SERVO_UI_ENABLE && APP_SERVO_UI_BOOT
        /* 「只验证舵机」阶段：跳过表情界面，开机直接进调试页。
           长按是全局手势，开机 4s 内长按仍可进触摸校准。 */
        s_ui.mode = UI_SERVO;
#else
        s_ui.mode = UI_FACE;
#endif
    }
    s_ui.ledpwr_dirty = false;
    s_ui.mic_ms = MIC_REFRESH_MS;        /* 进麦克风页立刻画一帧 */
#if APP_SERVO_UI_ENABLE
    s_ui.servo_dirty = (s_ui.mode == UI_SERVO);   /* 开在舵机页则立刻画一帧 */
#endif
    s_ui.last_tick = xTaskGetTickCount();

    if (xTaskCreate(ui_task, "task_ui", UI_STACK, NULL, UI_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "UI 任务创建失败");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
