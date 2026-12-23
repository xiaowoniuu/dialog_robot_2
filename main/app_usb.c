#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"      /* APP_USB_CAM_FRAME_IN_PSRAM 用 MALLOC_CAP_SPIRAM */
#include "driver/gpio.h"

#include "bsp_pins.h"
#include "bsp_power.h"
#include "app_config.h"
#include "app_usb.h"

#if APP_USB_HOST_ENABLE
#include "usb/usb_host.h"
#include "usb/uvc_host.h"
#endif

/*
 * ★tag 刻意用 "bsp_power"：调试台 tools/voice_console.py 的"只看重要日志"是按
 *   tag 白名单过滤的（nls/llm/tts/weather/idle/bsp_power/servo/voice）。
 *   模式切换/相机枚举是"插上相机不认"时唯一的现场线索，必须能出现在控制台上。
 */
static const char *TAG = "bsp_power";

static volatile app_usb_mode_t s_mode = APP_USB_MODE_OFF;
static bool s_started;

static void sel_set(bool camera_side)
{
    gpio_set_level(BSP_USB_MUX_SEL, camera_side ? 1 : 0);
}

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* ============================ UVC 取流 ============================ */

#if APP_USB_HOST_ENABLE

typedef struct {
    TaskHandle_t  task;
    SemaphoreHandle_t done_sem;      /* 任务退出前 give，set_debug 等它 */
    volatile bool stop_req;          /* set_debug 置位：请任务收摊 */
    volatile bool switching;

    bool          host_installed;
    bool          uvc_installed;
    bool          streaming;
    uvc_host_stream_hdl_t stream;

    volatile uint32_t frames;
    volatile uint32_t errors;
    volatile uint32_t last_ms;
    volatile uint32_t last_bytes;
    uint16_t      h_res, v_res;
} usb_cam_t;

static usb_cam_t s_cam;

static const char *fmt_name(enum uvc_host_stream_format f)
{
    switch (f) {
    case UVC_VS_FORMAT_MJPEG: return "MJPEG";
    case UVC_VS_FORMAT_YUY2:  return "YUY2";
    case UVC_VS_FORMAT_H264:  return "H264";
    case UVC_VS_FORMAT_H265:  return "H265";
    case UVC_VS_FORMAT_NV12:  return "NV12";
    default:                  return "DEF";
    }
}

/* 流事件：断开 / 传输错误 / 缓冲溢出 */
static void cam_stream_cb(const uvc_host_stream_event_data_t *event, void *user_ctx)
{
    (void)user_ctx;

    switch (event->type) {
    case UVC_HOST_TRANSFER_ERROR:
        s_cam.errors++;
        ESP_LOGW(TAG, "相机传输错误（累计 %u 次）", (unsigned)s_cam.errors);
        break;

    case UVC_HOST_DEVICE_DISCONNECTED:
        /* ★按驱动的约定：断开时必须在回调里 close 掉这条流，否则句柄悬空。
           之后 s_cam.stream = NULL，收摊阶段不会再碰它。 */
        ESP_LOGW(TAG, "相机已断开（USB）—— 重新插好后打 `usb camera` 再来一次");
        s_cam.streaming = false;
        if (s_cam.stream) {
            (void)uvc_host_stream_close(event->device_disconnected.stream_hdl);
            s_cam.stream = NULL;
        }
        break;

    case UVC_HOST_FRAME_BUFFER_OVERFLOW:
        s_cam.errors++;
        ESP_LOGW(TAG, "相机帧缓冲溢出（帧大于 APP_USB_CAM_FRAME_SIZE？累计 %u 次）",
                 (unsigned)s_cam.errors);
        break;

    case UVC_HOST_FRAME_BUFFER_UNDERFLOW:
        s_cam.errors++;
        ESP_LOGW(TAG, "相机帧缓冲下溢（处理太慢，累计 %u 次）", (unsigned)s_cam.errors);
        break;

    default:
        break;
    }
}

/* 帧回调：这里只做统计（不持有缓冲）。
 * 返回 true = 帧已消费，驱动可以直接复用这块内存；
 * 返回 false 就必须 uvc_host_frame_return() 还回去 —— 我们不解码，所以永远 true。 */
static bool cam_frame_cb(const uvc_host_frame_t *frame, void *user_ctx)
{
    (void)user_ctx;

    s_cam.frames++;
    s_cam.last_ms    = now_ms();
    s_cam.last_bytes = (uint32_t)frame->data_len;
    s_cam.h_res      = (uint16_t)frame->vs_format.h_res;
    s_cam.v_res      = (uint16_t)frame->vs_format.v_res;

    /* 每 30 帧报一次，既不刷屏也能立刻看出"到底有没有在出帧" */
    if ((s_cam.frames % 30u) == 1u) {
        ESP_LOGI(TAG, "相机出帧：%ux%u %s，第 %u 帧，本帧 %u 字节",
                 (unsigned)frame->vs_format.h_res, (unsigned)frame->vs_format.v_res,
                 fmt_name(frame->vs_format.format),
                 (unsigned)s_cam.frames, (unsigned)frame->data_len);
    }
    return true;
}

/* 收摊：停流 → 关流 → 卸 UVC → 抽干 USB 事件 → 卸 Host */
static void cam_teardown(void)
{
    if (s_cam.stream) {
        if (s_cam.streaming) {
            (void)uvc_host_stream_stop(s_cam.stream);
            s_cam.streaming = false;
        }
        (void)uvc_host_stream_close(s_cam.stream);
        s_cam.stream = NULL;
    }

    if (s_cam.uvc_installed) {
        esp_err_t err = uvc_host_uninstall();
        if (err != ESP_OK) ESP_LOGW(TAG, "uvc_host_uninstall 失败：%s", esp_err_to_name(err));
        s_cam.uvc_installed = false;
    }

    if (s_cam.host_installed) {
        /* ★卸 Host 之前必须把"没有 client / 设备已释放"这两个事件抽干净，
           否则 usb_host_uninstall() 会返回 ESP_ERR_INVALID_STATE 并把 Host 留在半死状态。 */
        for (int i = 0; i < 100; i++) {
            uint32_t flags = 0;
            if (usb_host_lib_handle_events(pdMS_TO_TICKS(10), &flags) != ESP_OK) break;
            if (flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
                (void)usb_host_device_free_all();
            }
            if (flags & USB_HOST_LIB_EVENT_FLAGS_ALL_FREE) break;
        }
        esp_err_t err = usb_host_uninstall();
        if (err != ESP_OK) ESP_LOGW(TAG, "usb_host_uninstall 失败：%s", esp_err_to_name(err));
        s_cam.host_installed = false;
    }
}

/* 相机任务：装 Host → 装 UVC → 开流 → 边抽事件边等停 → 收摊。
 * 整个生命周期都在这一个任务里，避免"事件任务与卸载方竞争"。 */
static void cam_task(void *arg)
{
    (void)arg;

    ESP_LOGI(TAG, "相机任务启动：装 USB Host");
    const usb_host_config_t host_cfg = {
        .skip_phy_setup = false,
        .intr_flags     = ESP_INTR_FLAG_LOWMED,
    };
    esp_err_t err = usb_host_install(&host_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_install 失败：%s（IO19/20 是否已被 JTAG 占用？）",
                 esp_err_to_name(err));
        goto out;
    }
    s_cam.host_installed = true;

    const uvc_host_driver_config_t uvc_cfg = {
        .driver_task_stack_size = APP_USB_CAM_TASK_STACK,
        .driver_task_priority   = 5,
        .xCoreID                = tskNO_AFFINITY,
        .create_background_task = true,     /* UVC 自己处理 client 事件 */
        .event_cb               = NULL,
    };
    err = uvc_host_install(&uvc_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uvc_host_install 失败：%s", esp_err_to_name(err));
        goto out;
    }
    s_cam.uvc_installed = true;

    const uvc_host_stream_config_t stream_cfg = {
        .event_cb = cam_stream_cb,
        .frame_cb = cam_frame_cb,
        .user_ctx = NULL,
        .usb = {
            .dev_addr        = 0,       /* 0 = 任意地址 */
            .vid             = 0,       /* 0 = 任意 VID/PID（相机不固定型号时最省事） */
            .pid             = 0,
            .uvc_stream_index = 0,
        },
        .vs_format = {
            .h_res  = APP_USB_CAM_H_RES,
            .v_res  = APP_USB_CAM_V_RES,
            .fps    = APP_USB_CAM_FPS,
            .format = APP_USB_CAM_MJPEG ? UVC_VS_FORMAT_MJPEG : UVC_VS_FORMAT_DEFAULT,
        },
        .advanced = {
            .number_of_frame_buffers = APP_USB_CAM_FRAME_BUFFERS,
            .frame_size              = APP_USB_CAM_FRAME_SIZE,
#if APP_USB_CAM_FRAME_IN_PSRAM
            .frame_heap_caps         = MALLOC_CAP_SPIRAM,
#else
            .frame_heap_caps         = 0,
#endif
            .number_of_urbs          = APP_USB_CAM_URBS,
            .urb_size                = APP_USB_CAM_URB_SIZE,
        },
    };

    ESP_LOGI(TAG, "等相机枚举（最多 %d ms）…", APP_USB_CAM_OPEN_TIMEOUT_MS);
    err = uvc_host_stream_open(&stream_cfg, pdMS_TO_TICKS(APP_USB_CAM_OPEN_TIMEOUT_MS),
                               &s_cam.stream);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "没找到可用的 UVC 设备（%s）—— 查相机是否上电、USB-A 线序 2D± 是否接对",
                 esp_err_to_name(err));
        s_cam.stream = NULL;
        goto out;
    }

    err = uvc_host_stream_start(s_cam.stream);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uvc_host_stream_start 失败：%s（分辨率/格式协商不成功？）",
                 esp_err_to_name(err));
        goto out;
    }
    s_cam.streaming = true;
    ESP_LOGW(TAG, "相机出流中：请求 %dx%d@%d %s（实际格式看日志里的出帧行）",
             APP_USB_CAM_H_RES, APP_USB_CAM_V_RES, APP_USB_CAM_FPS,
             APP_USB_CAM_MJPEG ? "MJPEG" : "设备默认");

    /* 主循环：抽 USB 库事件（UVC 的 client 事件由它自己的后台任务处理） */
    while (!s_cam.stop_req) {
        uint32_t flags = 0;
        if (usb_host_lib_handle_events(pdMS_TO_TICKS(50), &flags) != ESP_OK) break;
        if (flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            (void)usb_host_device_free_all();
        }
    }

out:
    cam_teardown();

    ESP_LOGW(TAG, "相机任务退出（共收 %u 帧，错误 %u 次）",
             (unsigned)s_cam.frames, (unsigned)s_cam.errors);
    s_cam.switching = false;
    s_cam.task      = NULL;
    if (s_cam.done_sem) xSemaphoreGive(s_cam.done_sem);
    vTaskDelete(NULL);
}

#endif  /* APP_USB_HOST_ENABLE */

/* ============================ 对外接口 ============================ */

esp_err_t app_usb_start(void)
{
    if (s_started) return ESP_OK;

#if !APP_USB_ENABLE
    ESP_LOGW(TAG, "USB 子系统已关闭（APP_USB_ENABLE=0）：SEL/CAM_EN 保持悬空默认（下拉）");
    s_mode    = APP_USB_MODE_OFF;
    s_started = true;
    return ESP_OK;
#else
    /* ★IO1 一根线同时接 U3 的 S 与 U7 的 EN（MT9700，R13 100k 下拉）。
       本函数与 bsp_power_init() 都会把 IO1 配成输出并置低，两处配置完全等价、
       电平也一致，不会互相打架；"谁拥有这根脚"已经不重要了 ——
       重要的是别让第三方单独去拉它（见 bsp_pins.h 的 IO1 注释）。 */
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << BSP_USB_MUX_SEL,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    esp_err_t ret = gpio_config(&io);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "USB SEL(IO%d) 配置失败：%s", (int)BSP_USB_MUX_SEL, esp_err_to_name(ret));
        return ret;
    }

    /* 上电默认：SEL=0（PC 侧 1D±）、CAM 断电。硬件下拉本来就是这个状态，
       固件显式再设一次只是为了不依赖"外部电阻被焊掉"这种意外。 */
    sel_set(false);
    bsp_power_enable_cam(false);

#if APP_USB_HOST_ENABLE
    s_cam.done_sem = xSemaphoreCreateBinary();
    if (s_cam.done_sem == NULL) {
        ESP_LOGE(TAG, "USB 切换信号量创建失败");
        return ESP_ERR_NO_MEM;
    }
#endif

    s_mode    = APP_USB_MODE_DEBUG;
    s_started = true;
    ESP_LOGI(TAG, "USB 通路就绪：默认 debug 模式（SEL=IO%d 低，CAM 5V 关）",
             (int)BSP_USB_MUX_SEL);
    return ESP_OK;
#endif
}

app_usb_mode_t app_usb_get_mode(void)
{
    return s_mode;
}

const char *app_usb_mode_name(app_usb_mode_t m)
{
    switch (m) {
    case APP_USB_MODE_DEBUG:  return "debug";
    case APP_USB_MODE_CAMERA: return "camera";
    default:                  return "off";
    }
}

void app_usb_get_stats(app_usb_stats_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));

    out->mode           = s_mode;
    out->sel_camera     = app_usb_sel_is_camera();
    out->cam_power      = bsp_power_cam_is_on();
    out->fps            = APP_USB_CAM_FPS;
    out->h_res          = APP_USB_CAM_H_RES;
    out->v_res          = APP_USB_CAM_V_RES;

#if APP_USB_HOST_ENABLE
    out->host_installed = s_cam.host_installed;
    out->uvc_installed  = s_cam.uvc_installed;
    out->streaming      = s_cam.streaming;
    out->switching      = s_cam.switching;
    out->frames         = s_cam.frames;
    out->errors         = s_cam.errors;
    out->last_ms        = s_cam.last_ms;
    out->last_bytes     = s_cam.last_bytes;
    if (s_cam.h_res && s_cam.v_res) {      /* 协商结果覆盖"请求值" */
        out->h_res = s_cam.h_res;
        out->v_res = s_cam.v_res;
    }
#endif
}

bool app_usb_sel_is_camera(void)
{
    return gpio_get_level(BSP_USB_MUX_SEL) != 0;
}

esp_err_t app_usb_set_debug(void)
{
#if !APP_USB_ENABLE
    return ESP_ERR_NOT_SUPPORTED;
#else
    if (s_mode == APP_USB_MODE_DEBUG) return ESP_OK;

    ESP_LOGW(TAG, "USB 切到 debug 模式：停流 → 卸 UVC/Host → 断 CAM 5V → 再切 SEL");

#if APP_USB_HOST_ENABLE
    if (s_cam.task) {
        s_cam.stop_req = true;
        /* 等相机任务收摊（含 usb_host_uninstall），最多 3s；超时也继续往下走，
           因为最坏情况是 Host 没卸干净 —— 那也不能把 SEL 留在相机侧。 */
        if (xSemaphoreTake(s_cam.done_sem, pdMS_TO_TICKS(3000)) != pdTRUE) {
            ESP_LOGW(TAG, "相机任务 3s 内没退出（卸载超时），继续切回 debug");
        }
        s_cam.stop_req = false;
    }
#endif

    /* ★相机 5V 与 USB SEL 是同一根线（IO1）：这一句同时把 D± 切回 PC 侧、
       并让 MT9700 断电。硬件上做不到"D± 还挂在相机、相机先断电"，也就不存在
       带电插拔的风险。下面的 wait 留给相机 VBUS 放电（避免影响随后的 Host 卸载）。 */
    bsp_power_enable_cam(false);
    vTaskDelay(pdMS_TO_TICKS(APP_USB_DEBUG_SETTLE_MS));

    /* 同脚再写一次（幂等）：保留这行是为了将来两条线拆开后顺序仍然正确 */
    sel_set(false);

    s_mode = APP_USB_MODE_DEBUG;
    ESP_LOGW(TAG, "已切回 debug 模式（SEL=0，CAM 5V 关）：烧录/日志走 Type-C ②");
    return ESP_OK;
#endif
}

esp_err_t app_usb_set_camera(void)
{
#if !APP_USB_ENABLE
    return ESP_ERR_NOT_SUPPORTED;
#else
    if (s_mode == APP_USB_MODE_CAMERA) return ESP_OK;

#if !APP_USB_HOST_ENABLE
    ESP_LOGW(TAG, "只切电不取流（APP_USB_HOST_ENABLE=0）：SEL=1 + CAM 上电");
#endif

    ESP_LOGW(TAG, "USB 切到 camera 模式：先切 SEL（切断 JTAG）→ 再给相机上电");

    /* ① debug 模式下 IO19/20 是 USB-Serial-JTAG 的，先把总线让出来。
          ⚠️ 这一步之后 Type-C ② 的日志就没了（UART0 那条 CLI 通路仍然在），
             所以提示必须在切之前打出来。 */

    /* ② 切 SEL：D± 接到 2D±（相机侧）。
       ★IO1 同时也驱动 MT9700 的 EN —— 这一句拉高的瞬间相机【同时】上电，
         硬件层面不存在"先接 D± 再上电"的中间态，所以不会带电插拔。 */
    sel_set(true);
    vTaskDelay(pdMS_TO_TICKS(APP_USB_SWITCH_SETTLE_MS));

    /* ③ 同脚再确认一次相机上电（幂等），然后等它完成上电自检（UVC 枚举要这个窗口） */
    bsp_power_enable_cam(true);
    vTaskDelay(pdMS_TO_TICKS(APP_USB_CAM_SETTLE_MS));

    s_mode = APP_USB_MODE_CAMERA;

#if APP_USB_HOST_ENABLE
    /* ④ 装 Host + UVC 并开流：放进独立任务，别占着 REPL 任务的 4KB 栈，
          也避免 open 的 5s 超时把命令行卡死。 */
    if (s_cam.task == NULL) {
        s_cam.stop_req  = false;
        s_cam.frames    = 0;
        s_cam.errors    = 0;
        s_cam.switching = true;
        if (xTaskCreate(cam_task, "usb_cam", APP_USB_CAM_TASK_STACK, NULL, 5, &s_cam.task) != pdPASS) {
            s_cam.task      = NULL;
            s_cam.switching = false;
            ESP_LOGE(TAG, "相机任务创建失败（内部 RAM 不足？）");
            return ESP_ERR_NO_MEM;
        }
    }
    ESP_LOGW(TAG, "已切到 camera 模式（SEL=1，CAM 5V 开）：Type-C ② 的日志/烧录已断开");
    ESP_LOGW(TAG, "    取流进度看 `usb status`；要回 PC 侧请在 UART0 打 `usb debug`");
#else
    ESP_LOGW(TAG, "已切到 camera 模式（SEL=1，CAM 5V 开），但 APP_USB_HOST_ENABLE=0 不取流");
#endif
    return ESP_OK;
#endif
}
