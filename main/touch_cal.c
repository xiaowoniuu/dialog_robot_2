#include <string.h>
#include <math.h>
#include <stdlib.h>
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "st7789.h"
#include "gfx.h"
#include "touch_cal.h"

static const char *TAG = "tpcal";
#define NVS_NS  "tpcal"
#define NVS_KEY "cal"

typedef struct {
    int16_t x_min, x_max, y_min, y_max;
    uint8_t swap;     /* 1 = 原始 Y 轴对应屏幕 X 轴 */
    uint8_t valid;
} cal_data_t;

static cal_data_t s_cal = {0};
static bool     s_active = false;
static uint8_t  s_step = 0;          /* 0左上 1右上 2右下 3左下 */
static uint16_t s_w = 0, s_h = 0;
static bool     s_wait_up = false;
static int32_t  s_acc_x = 0, s_acc_y = 0, s_n = 0;
static int16_t  s_rx[4], s_ry[4];

static void target_point(uint8_t step, int16_t *x, int16_t *y)
{
    int16_t mx = (int16_t)(s_w * 0.12f), my = (int16_t)(s_h * 0.15f);
    switch (step) {
    case 0: *x = mx;           *y = my;           break;  /* 左上 */
    case 1: *x = s_w - 1 - mx; *y = my;           break;  /* 右上 */
    case 2: *x = s_w - 1 - mx; *y = s_h - 1 - my; break;  /* 右下 */
    default:*x = mx;           *y = s_h - 1 - my; break;  /* 左下 */
    }
}

static void disc(int16_t cx, int16_t cy, int16_t r, uint16_t c)
{
    for (int16_t dy = -r; dy <= r; dy++) {
        int16_t dx = (int16_t)sqrtf((float)(r * r - dy * dy));
        gfx_fill_rect(cx - dx, cy + dy, (uint16_t)(dx * 2 + 1), 1, c);
    }
}

static void cal_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_blob(h, NVS_KEY, &s_cal, sizeof(s_cal));
    nvs_commit(h);
    nvs_close(h);
}

static void cal_finish(void)
{
    int32_t tlx = s_rx[0], trx = s_rx[1], brx = s_rx[2], blx = s_rx[3];
    int32_t tly = s_ry[0], try_ = s_ry[1], bry = s_ry[2], bly = s_ry[3];

    /* 原始坐标哪个轴跨度大，哪个就是屏幕的长轴(X) */
    int32_t span_x = abs(((tlx + blx) / 2) - ((trx + brx) / 2));
    int32_t span_y = abs(((tly + bly) / 2) - ((try_ + bry) / 2));
    int32_t swap = (span_y > span_x) ? 1 : 0;

    if (!swap) {
        s_cal.x_min = (tlx + blx) / 2; s_cal.x_max = (trx + brx) / 2;
        s_cal.y_min = (tly + try_) / 2; s_cal.y_max = (bly + bry) / 2;
    } else {
        s_cal.x_min = (tly + bly) / 2; s_cal.x_max = (try_ + bry) / 2;
        s_cal.y_min = (tlx + trx) / 2; s_cal.y_max = (blx + brx) / 2;
    }
    s_cal.swap  = (uint8_t)swap;
    s_cal.valid = 1;
    cal_save();
    s_active = false;
    ESP_LOGI(TAG, "校准完成 swap=%d x[%d,%d] y[%d,%d]",
             (int)swap, s_cal.x_min, s_cal.x_max, s_cal.y_min, s_cal.y_max);
}

void touch_cal_init(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        size_t len = sizeof(s_cal);
        if (nvs_get_blob(h, NVS_KEY, &s_cal, &len) != ESP_OK) s_cal.valid = 0;
        nvs_close(h);
    }
    ESP_LOGI(TAG, "cal valid=%d swap=%d x[%d,%d] y[%d,%d]", s_cal.valid,
             s_cal.swap, s_cal.x_min, s_cal.x_max, s_cal.y_min, s_cal.y_max);
}

bool touch_cal_valid(void)  { return s_cal.valid == 1; }
bool touch_cal_active(void) { return s_active; }

void touch_cal_start(uint16_t w, uint16_t h)
{
    s_w = w; s_h = h; s_active = true; s_step = 0;
    s_wait_up = false; s_acc_x = s_acc_y = s_n = 0;
    ESP_LOGI(TAG, "进入校准：依次点击 左上 → 右上 → 右下 → 左下");
}

void touch_cal_feed(uint16_t raw_x, uint16_t raw_y, bool down)
{
    if (!s_active) return;

    if (down) {
        s_acc_x += raw_x; s_acc_y += raw_y; s_n++;
        s_wait_up = true;
    } else if (s_wait_up) {
        if (s_n > 0) {
            s_rx[s_step] = (int16_t)(s_acc_x / s_n);
            s_ry[s_step] = (int16_t)(s_acc_y / s_n);
            ESP_LOGI(TAG, "点 %d 原始坐标 (%d,%d)", s_step, s_rx[s_step], s_ry[s_step]);
            s_step++;
        }
        s_acc_x = s_acc_y = 0; s_n = 0; s_wait_up = false;
        if (s_step >= 4) cal_finish();
    }
}

void touch_cal_draw(void)
{
    uint16_t bg     = st7789_rgb565(8, 12, 22);
    uint16_t c_yel  = st7789_rgb565(255, 200, 60);
    uint16_t c_done = st7789_rgb565(80, 220, 120);
    uint16_t c_todo = st7789_rgb565(70, 80, 95);

    gfx_clear(bg);

    /* 四角进度点 */
    for (uint8_t i = 0; i < 4; i++) {
        int16_t px, py;
        target_point(i, &px, &py);
        uint16_t c = (i < s_step) ? c_done : ((i == s_step) ? c_yel : c_todo);
        disc(px, py, 5, c);
    }

    /* 当前目标：圆环 + 十字 */
    if (s_step < 4) {
        int16_t tx, ty;
        target_point(s_step, &tx, &ty);
        disc(tx, ty, 17, c_yel);
        disc(tx, ty, 11, bg);
        disc(tx, ty, 4,  c_yel);
        gfx_fill_rect(tx - 30, ty - 1, 60, 3, c_yel);
        gfx_fill_rect(tx - 1, ty - 30, 3, 60, c_yel);
    }
}

void touch_cal_map(uint16_t raw_x, uint16_t raw_y,
                   int16_t *sx, int16_t *sy, uint16_t w, uint16_t h)
{
    int32_t ax = s_cal.swap ? raw_y : raw_x;
    int32_t ay = s_cal.swap ? raw_x : raw_y;
    int32_t xr = s_cal.x_max - s_cal.x_min;
    int32_t yr = s_cal.y_max - s_cal.y_min;

    int32_t px = (xr != 0) ? ((ax - s_cal.x_min) * (w - 1) / xr) : (w / 2);
    int32_t py = (yr != 0) ? ((ay - s_cal.y_min) * (h - 1) / yr) : (h / 2);

    if (px < 0) px = 0;
    if (px > (int32_t)w - 1) px = w - 1;
    if (py < 0) py = 0;
    if (py > (int32_t)h - 1) py = h - 1;
    *sx = (int16_t)px;
    *sy = (int16_t)py;
}
