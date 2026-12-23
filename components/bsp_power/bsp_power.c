#include "esp_log.h"
#include "driver/gpio.h"

#include "bsp_pins.h"
#include "bsp_power.h"

static const char *TAG = "bsp_power";

/*
 * 负载使能极性集中在这里（实测与原理图不符时只改这三行，不动调用方）：
 *   LED    → ★2026-10-18 实测为【高有效】，与 SERVO 同拓扑（原按原理图推断的"拉低导通"是错的）
 *   SERVO  → ★2026-10-16 实测为【高有效】，不是按原理图推断的"拉低导通"。
 *   CAM    → ★2026-11-10 原理图确认：EN 与 USB 2:1 的 S 【共用 IO1】（高有效）。
 *            MT9700 的 EN 经 R12 120R 接 IO1，R13 100k 下拉 ⇒ 默认断电。
 *            也就是说"切 USB 到相机"和"给相机上电"是同一个电平、同一个动作，
 *            软件拆不开 —— 详细说明见 bsp_pins.h 的 IO1 注释。
 *            （保留了 GPIO_NUM_NC 的容错分支：将来若把这两路拆成两根脚，
 *              改 bsp_pins.h 把 BSP_CAM_PWR_EN 设成 NC 即可，代码无需再动。）
 *
 * ★SERVO 这一路踩过的坑（改回来就是修它）：
 *   现象：界面显示 OFF 时舵机反而通电，显示 ON 时反而断电 —— 极性整体反了。
 *   连带副作用：老值(1)下 gpio_init 的初值 lvl(false,1)=HIGH 恰好=【通电】，
 *   而 app_servo_start() 紧接着又发 enable(true)→lvl(true,1)=LOW→【断电】，
 *   等于"开机过程中把舵机电源关掉"，正好也解释了之前"舵机没电/电机误触发"。
 *   改成 0 之后：初值 HIGH=断电、enable(true)=HIGH=通电，两个方向都对了。
 *
 * ★LED 这一路（2026-10-18 用户实测确认"反了"，改 1 → 0）：
 *   现象与 SERVO 完全一致 —— [LED] 页切 ON 时 +5V_LED 反而没有电。
 *   原因：U11 与 U10 是【同一套 P-MOS 高边开关】，栅极极性当然一样。
 *   改 0 之后：bsp_power_init() 初值 LOW=断电，enable(true)=HIGH=通电，语义恢复正确。
 *   ⚠️ 与 SERVO 同样的连带效应：老值下"开机即 enable_led(true)"实际是断电，
 *     所以之前灯带一直没电其实是这个 bug 造成的（不是灯带没接好）。
 *   触摸屏 [LED] 页仍会把本引脚真实电平画在屏上，换板/改板后可据此复核。
 */
#define EN_LED_PWR_ACTIVE_LOW    0     /* ★实测高有效：0 = 输出高电平才通电 */
#define EN_SERVO_PWR_ACTIVE_LOW  0     /* ★实测高有效：0 = 输出高电平才通电 */
#define EN_CAM_PWR_ACTIVE_LOW    0     /* MT9700 EN：高 = +5V_USB_A 上电（与 USB SEL 同脚） */

/* ★编译期护栏：相机使能与 USB 2:1 选择必须指向同一根脚（硬件上 IO1 同时驱动
   U3 的 S 与 U7 的 EN）。将来如果拆成两根线，先改 bsp_pins.h，这个断言会提醒你
   同步检查 app_usb.c 里"先切 SEL 再上电"的时序是否还成立。 */
typedef char bsp_cam_en_must_equal_usb_sel[(BSP_CAM_PWR_EN == BSP_USB_MUX_SEL) ? 1 : -1];

static bool s_led_on;
static bool s_servo_on;
static bool s_cam_on;

static inline int lvl(bool on, int active_low)
{
    return active_low ? !on : on;
}

/* ==================== 常规初始化 ==================== */

esp_err_t bsp_power_init(void)
{
    /* 负载使能脚：先全部关断（按极性换算），再按上层要求逐个打开。
       ★CAM 若配置成 GPIO_NUM_NC（"这根脚不存在"）：绝不能进 pin_bit_mask
         （1ULL<<(-1) 是 UB），所以掩码运行期拼，留 NC 判断。 */
    uint64_t mask = (1ULL << BSP_LED_PWR_EN) | (1ULL << BSP_SERVO_PWR_EN);
    if (BSP_CAM_PWR_EN != GPIO_NUM_NC) {
        mask |= (1ULL << BSP_CAM_PWR_EN);
    }

    gpio_config_t load = {
        .pin_bit_mask = mask,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    esp_err_t ret = gpio_config(&load);
    if (ret != ESP_OK) return ret;

    gpio_set_level(BSP_LED_PWR_EN,    lvl(false, EN_LED_PWR_ACTIVE_LOW));
    gpio_set_level(BSP_SERVO_PWR_EN,  lvl(false, EN_SERVO_PWR_ACTIVE_LOW));
    if (BSP_CAM_PWR_EN != GPIO_NUM_NC) {
        gpio_set_level(BSP_CAM_PWR_EN, lvl(false, EN_CAM_PWR_ACTIVE_LOW));
    }
    s_led_on = s_servo_on = s_cam_on = false;

    /* BOOT 键（电源键已经不存在了：v2 没有软开关，IO2 空置） */
    gpio_config_t boot = {
        .pin_bit_mask = (1ULL << BSP_BOOT_BTN),  /* BOOT 键对地短路，需要上拉 */
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ret = gpio_config(&boot);
    if (ret != ESP_OK) return ret;

    if (BSP_CAM_PWR_EN == GPIO_NUM_NC) {
        ESP_LOGI(TAG, "负载使能已初始化：LED=IO%d SERVO=IO%d CAM=未接（+5V_USB_A 常通）",
                 (int)BSP_LED_PWR_EN, (int)BSP_SERVO_PWR_EN);
    } else {
        ESP_LOGI(TAG, "负载使能已初始化：LED=IO%d SERVO=IO%d CAM=IO%d（均关断，DC 5V 直供）",
                 (int)BSP_LED_PWR_EN, (int)BSP_SERVO_PWR_EN, (int)BSP_CAM_PWR_EN);
    }
    return ESP_OK;
}

/* ==================== 负载使能 ==================== */

void bsp_power_enable_led(bool on)
{
    if (on == s_led_on) return;
    gpio_set_level(BSP_LED_PWR_EN, lvl(on, EN_LED_PWR_ACTIVE_LOW));
    s_led_on = on;
    ESP_LOGI(TAG, "灯带电源 %s", on ? "开启" : "关闭");
}

void bsp_power_enable_servo(bool on)
{
    if (on == s_servo_on) return;
    gpio_set_level(BSP_SERVO_PWR_EN, lvl(on, EN_SERVO_PWR_ACTIVE_LOW));
    s_servo_on = on;
    ESP_LOGI(TAG, "舵机电源 %s", on ? "开启" : "关闭");
}

/* ★不要单独调用：摄像头上电必须与 USB SEL 配对（见 bsp_power.h / app_usb.c）。
   这里只做"拉脚"这一件事，不带任何延时 —— 稳定时间由 app_usb 负责。 */
void bsp_power_enable_cam(bool on)
{
    if (on == s_cam_on) return;

    /* 容错分支：CAM 使能被配成 GPIO_NUM_NC（未接）时，+5V 常通、没有脚可拉。
       只更新软件状态，让上层（app_usb）的"断电重枚举"流程照常走完。 */
    if (BSP_CAM_PWR_EN == GPIO_NUM_NC) {
        s_cam_on = on;
        ESP_LOGD(TAG, "摄像头 5V 请求 %s（未接控制脚，实际常通）", on ? "开启" : "关闭");
        return;
    }

    gpio_set_level(BSP_CAM_PWR_EN, lvl(on, EN_CAM_PWR_ACTIVE_LOW));
    s_cam_on = on;
    ESP_LOGI(TAG, "摄像头 5V %s", on ? "开启" : "关闭");
}

bool bsp_power_led_is_on(void)   { return s_led_on; }
bool bsp_power_servo_is_on(void) { return s_servo_on; }
bool bsp_power_cam_is_on(void)   { return s_cam_on; }

bool bsp_power_led_en_is_high(void)
{
    return gpio_get_level(BSP_LED_PWR_EN) != 0;
}
