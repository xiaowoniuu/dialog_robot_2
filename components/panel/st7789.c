#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/ledc.h"
#include "bsp_pins.h"
#include "st7789.h"

static const char *TAG = "st7789";

#define LCD_SPI_HOST   SPI2_HOST
/* 80MHz 的三条前提（见 bsp_pins.h 顶部注释）：
   SPI2_HOST(FSPI) + IO_MUX 的 IO12(SCLK)/IO11(MOSI) + miso/quadwp/quadhd = -1。
   若出现花屏，先把这里降到 40MHz 定位是"信号完整性"还是"驱动时序"问题。 */
#define LCD_SPI_CLK_HZ BSP_LCD_PIXEL_CLK_HZ
#define LCD_CHUNK      16384              /* 单次 DMA 传输上限(字节)，16KB 减少事务数 */

/* 面板原生参数 */
#define PANEL_W_NATIVE 170
#define PANEL_H_NATIVE 320
#define COL_OFFSET     35                 /* 170 宽在 240 列 GRAM 中居中 */

static spi_device_handle_t s_spi = NULL;
static uint16_t s_w = PANEL_W_NATIVE;
static uint16_t s_h = PANEL_H_NATIVE;
static uint8_t  s_xoff = COL_OFFSET;   /* 显示 X 轴在 GRAM 上的偏移 */
static uint8_t  s_yoff = 0;            /* 显示 Y 轴在 GRAM 上的偏移 */
static uint16_t s_rr   = 0;            /* 圆角矩形裁剪半径，0=不裁剪 */

/* 像素换序缓冲：SPI 需高字节在前；放内部 DRAM 以便 DMA 读 */
static uint8_t s_buf[LCD_CHUNK] __attribute__((aligned(4)));

/* ---------------- 底层收发 ---------------- */

/* 传输失败计数：初始化序列只要中途丢一帧，面板就会停在"半初始化"状态
 * （GRAM 还是上电随机值）→ 开机一片灰。st7789_init() 据此决定要不要整段重来。 */
static int s_tx_err;

static void lcd_write(const uint8_t *data, size_t len, bool is_cmd)
{
    gpio_set_level(BSP_LCD_DC, is_cmd ? 0 : 1);   /* DC: 0=命令 1=数据 */
    while (len) {
        size_t chunk = (len > LCD_CHUNK) ? LCD_CHUNK : len;
        spi_transaction_t t = {0};
        t.length    = chunk * 8;
        t.tx_buffer = data;
        esp_err_t ret = spi_device_polling_transmit(s_spi, &t);
        if (ret != ESP_OK) {
            /* ★偶发失败必须重试：面板初始化序列中途丢一帧，会留下"半初始化"
               状态（GRAM 还是上电随机值）→ 开机一片灰、UI 后续刷也救不回来。
               重试一次的成本远低于重新 init 整个面板。 */
            ESP_LOGW(TAG, "spi tx err %s，重试一次", esp_err_to_name(ret));
            vTaskDelay(pdMS_TO_TICKS(1));
            ret = spi_device_polling_transmit(s_spi, &t);
        }
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "spi tx err %s（重试后仍失败）", esp_err_to_name(ret));
            s_tx_err++;
            return;
        }
        data += chunk;
        len  -= chunk;
    }
}

static void lcd_cmd(uint8_t cmd)
{
    lcd_write(&cmd, 1, true);
}

static void lcd_data(const uint8_t *d, size_t n)
{
    lcd_write(d, n, false);
}

static void lcd_cmd_data(uint8_t cmd, const uint8_t *d, size_t n)
{
    lcd_cmd(cmd);
    if (n) lcd_data(d, n);
}

/* ---------------- 初始化 ---------------- */

static void lcd_gpio_init(void)
{
    gpio_config_t io = {0};
    io.pin_bit_mask = (1ULL << BSP_LCD_DC) | (1ULL << BSP_LCD_RST);
    io.mode         = GPIO_MODE_OUTPUT;
    io.pull_up_en   = GPIO_PULLUP_DISABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type    = GPIO_INTR_DISABLE;
    gpio_config(&io);
}

static esp_err_t lcd_spi_init(void)
{
    spi_bus_config_t buscfg = {0};
    buscfg.mosi_io_num     = BSP_LCD_MOSI;
    buscfg.miso_io_num     = -1;
    buscfg.sclk_io_num     = BSP_LCD_SCLK;
    buscfg.quadwp_io_num   = -1;
    buscfg.quadhd_io_num   = -1;
    buscfg.max_transfer_sz = LCD_CHUNK * 2;

    spi_device_interface_config_t devcfg = {0};
    devcfg.clock_speed_hz = LCD_SPI_CLK_HZ;
    devcfg.mode           = 0;
    devcfg.spics_io_num   = BSP_LCD_CS;
    devcfg.queue_size     = 1;
    devcfg.flags          = SPI_DEVICE_HALFDUPLEX;

    esp_err_t ret = spi_bus_initialize(LCD_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) return ret;
    return spi_bus_add_device(LCD_SPI_HOST, &devcfg, &s_spi);
}

static void lcd_hw_reset(void)
{
    gpio_set_level(BSP_LCD_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(BSP_LCD_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(120));
}

static void lcd_init_seq(void)
{
    lcd_cmd(0x01);                      /* SWRESET */
    vTaskDelay(pdMS_TO_TICKS(120));

    lcd_cmd(0x11);                      /* SLPOUT */
    vTaskDelay(pdMS_TO_TICKS(120));

    /* MADCTL 初始值，方向由 st7789_rotation() 覆盖 */
    {
        uint8_t v = 0x00;               /* RGB 顺序：此面板不需要 BGR 位 */
        lcd_cmd_data(0x36, &v, 1);
    }
    {
        uint8_t v = 0x55;               /* COLMOD = RGB565 */
        lcd_cmd_data(0x3A, &v, 1);
    }

    lcd_cmd_data(0xB2, (uint8_t[]){0x0C, 0x0C, 0x00, 0x33, 0x33}, 5); /* PORCTRL */
    lcd_cmd_data(0xB7, (uint8_t[]){0x35}, 1);   /* GCTRL */
    lcd_cmd_data(0xBB, (uint8_t[]){0x19}, 1);   /* VCOMS */
    lcd_cmd_data(0xC0, (uint8_t[]){0x2C}, 1);   /* LCMCTRL */
    lcd_cmd_data(0xC2, (uint8_t[]){0x01}, 1);   /* VDVVRHEN */
    lcd_cmd_data(0xC3, (uint8_t[]){0x12}, 1);   /* VRH */
    lcd_cmd_data(0xC4, (uint8_t[]){0x20}, 1);   /* VDV */
    lcd_cmd_data(0xC6, (uint8_t[]){0x0F}, 1);   /* FRCTRL2 */
    lcd_cmd_data(0xD0, (uint8_t[]){0xA4, 0xA1}, 2); /* PWCTRL1 */

    /* 伽马校正（标准 ST7789V 参数） */
    lcd_cmd_data(0xE0, (uint8_t[]){0xD0, 0x04, 0x0D, 0x11, 0x13, 0x2B, 0x3F,
                                   0x54, 0x4C, 0x18, 0x0D, 0x0B, 0x1F, 0x23}, 14);
    lcd_cmd_data(0xE1, (uint8_t[]){0xD0, 0x04, 0x0C, 0x11, 0x13, 0x2C, 0x3F,
                                   0x44, 0x51, 0x2F, 0x1F, 0x1F, 0x20, 0x23}, 14);

    lcd_cmd(0x21);                      /* INVON */
    vTaskDelay(pdMS_TO_TICKS(20));
    lcd_cmd(0x13);                      /* NORON */
    vTaskDelay(pdMS_TO_TICKS(20));
    lcd_cmd(0x29);                      /* DISPON */
    vTaskDelay(pdMS_TO_TICKS(120));
}

esp_err_t st7789_init(void)
{
    lcd_gpio_init();
    gpio_set_level(BSP_LCD_DC, 0);
    gpio_set_level(BSP_LCD_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(50));

    esp_err_t ret = lcd_spi_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    /* ★初始化序列的重试：lcd_write 失败只打日志、不影响返回值，所以
       面板可能"初始化了一半"却仍返回 ESP_OK。这种状态下 GRAM 保留上电
       随机值，表现就是开机灰屏、后续怎么刷都不对。
       这里统计传输错误，有错就把整段复位+初始化重来一次（最多 2 次）。 */
    for (int attempt = 0; attempt < 2; attempt++) {
        s_tx_err = 0;
        lcd_hw_reset();
        lcd_init_seq();
        if (s_tx_err == 0) break;
        ESP_LOGW(TAG, "面板初始化期间出现 %d 次 SPI 错误 → 整段重试", s_tx_err);
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    return st7789_rotation(0);
}

/* ---------------- 方向与窗口 ---------------- */

esp_err_t st7789_rotation(uint8_t rot)
{
    uint8_t madctl, xoff, yoff;
    uint16_t w, h;

    switch (rot) {
    case 0:  /* 竖屏：X 轴用 GRAM 列(240)，170 居中 → 偏移35；Y 轴用行(320) */
        madctl = 0x00; w = 170; h = 320; xoff = COL_OFFSET; yoff = 0;
        break;
    case 1:  /* 横屏 90°：MV=1，X 轴改用 GRAM 行(320，偏移0)，Y 轴用列(240，偏移35) */
        madctl = 0x60; w = 320; h = 170; xoff = 0; yoff = COL_OFFSET;
        break;
    case 2:  /* 竖屏 180° */
        madctl = 0xC0; w = 170; h = 320; xoff = COL_OFFSET; yoff = 0;
        break;
    case 3:  /* 横屏 270° */
        madctl = 0xA0; w = 320; h = 170; xoff = 0; yoff = COL_OFFSET;
        break;
    default:
        ESP_LOGE(TAG, "rotation must be 0..3");
        return ESP_ERR_INVALID_ARG;
    }

    s_w = w; s_h = h; s_xoff = xoff; s_yoff = yoff;
    lcd_cmd_data(0x36, &madctl, 1);
    return ESP_OK;
}

uint16_t st7789_width(void)  { return s_w; }
uint16_t st7789_height(void) { return s_h; }

void st7789_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    uint8_t d[4];
    /* CASET 始终是显示 X 轴，RASET 始终是显示 Y 轴。
       MV 位只改变它们各自对应的 GRAM 轴，偏移由 st7789_rotation() 算好。 */
    uint16_t ca0 = x0 + s_xoff, ca1 = x1 + s_xoff;
    uint16_t ra0 = y0 + s_yoff, ra1 = y1 + s_yoff;

    d[0] = ca0 >> 8; d[1] = ca0 & 0xFF;
    d[2] = ca1 >> 8; d[3] = ca1 & 0xFF;
    lcd_cmd_data(0x2A, d, 4);           /* CASET */

    d[0] = ra0 >> 8; d[1] = ra0 & 0xFF;
    d[2] = ra1 >> 8; d[3] = ra1 & 0xFF;
    lcd_cmd_data(0x2B, d, 4);           /* RASET */

    lcd_cmd(0x2C);                      /* RAMWR，此后为像素数据 */
}

/* ---------------- 圆角矩形裁剪 ---------------- */

static uint16_t isqrt_u32(uint32_t n)
{
    uint32_t res = 0, bit = 1UL << 30;
    while (bit > n) bit >>= 2;
    while (bit) {
        if (n >= res + bit) { n -= res + bit; res = (res >> 1) + bit; }
        else res >>= 1;
        bit >>= 2;
    }
    return (uint16_t)res;
}

/* 计算第 y 行在圆角矩形内的水平可见范围 [xa, xb] */
static void rr_span(int16_t y, int16_t *xa, int16_t *xb)
{
    int16_t w = (int16_t)s_w, h = (int16_t)s_h;
    int16_t r = (int16_t)s_rr;

    if (r <= 0) { *xa = 0; *xb = w - 1; return; }
    if (y < 0 || y >= h) { *xa = 1; *xb = 0; return; }   /* 行在屏外 */
    if (r > w / 2) r = w / 2;
    if (r > h / 2) r = h / 2;

    int16_t dy = 0;
    if (y < r)               dy = r - y;
    else if (y >= h - r)     dy = y - (h - 1 - r);

    int16_t dx = 0;
    if (dy > 0) {
        uint32_t v = (uint32_t)r * r - (uint32_t)dy * dy;
        dx = r - (int16_t)isqrt_u32(v);
    }
    *xa = dx;
    *xb = w - 1 - dx;
}

void st7789_set_corner_radius(uint16_t r)
{
    s_rr = r;
}

/* ---------------- 像素输出 ---------------- */

static void write_pixels_raw(const uint16_t *px, uint32_t n)
{
    while (n) {
        uint32_t c = n;
        if (c > (LCD_CHUNK / 2)) c = LCD_CHUNK / 2;
        for (uint32_t i = 0; i < c; i++) {
            s_buf[i * 2]     = (uint8_t)(px[i] >> 8);  /* 高字节在前 */
            s_buf[i * 2 + 1] = (uint8_t)(px[i] & 0xFF);
        }
        lcd_write(s_buf, c * 2, false);
        px += c;
        n  -= c;
    }
}

/* 不做裁剪的矩形填充 */
static void fill_rect_raw(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    uint32_t n = (uint32_t)w * h;
    st7789_set_window(x, y, x + w - 1, y + h - 1);
    while (n) {
        uint32_t c = n;
        if (c > (LCD_CHUNK / 2)) c = LCD_CHUNK / 2;
        for (uint32_t i = 0; i < c; i++) {
            s_buf[i * 2]     = (uint8_t)(color >> 8);
            s_buf[i * 2 + 1] = (uint8_t)(color & 0xFF);
        }
        lcd_write(s_buf, c * 2, false);
        n -= c;
    }
}

void st7789_fill_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    if (w == 0 || h == 0) return;

    if (s_rr == 0) {
        fill_rect_raw(x, y, w, h, color);
        return;
    }

    /* 逐行裁剪到圆角矩形，并把连续相同的行合并成一次填充 */
    uint16_t y_end = y + h - 1;
    int16_t run_a = 0, run_b = -1;
    uint16_t run_y0 = 0, run_h = 0;

    for (uint16_t yy = y; yy <= y_end; yy++) {
        int16_t xa, xb;
        rr_span((int16_t)yy, &xa, &xb);

        int16_t ra = (int16_t)x, rb = (int16_t)(x + w - 1);
        if (ra < xa) ra = xa;
        if (rb > xb) rb = xb;

        if (ra > rb) {                                   /* 整行被裁掉 */
            if (run_h) {
                fill_rect_raw(run_a, run_y0, (uint16_t)(run_b - run_a + 1), run_h, color);
                run_h = 0;
            }
            continue;
        }
        if (run_h && ra == run_a && rb == run_b) {
            run_h++;
        } else {
            if (run_h) {
                fill_rect_raw(run_a, run_y0, (uint16_t)(run_b - run_a + 1), run_h, color);
            }
            run_a = ra; run_b = rb; run_y0 = yy; run_h = 1;
        }
    }
    if (run_h) {
        fill_rect_raw(run_a, run_y0, (uint16_t)(run_b - run_a + 1), run_h, color);
    }
}

void st7789_blit_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                      const uint16_t *pixels)
{
    if (w == 0 || h == 0) return;

    if (s_rr == 0) {
        st7789_set_window(x, y, x + w - 1, y + h - 1);
        write_pixels_raw(pixels, (uint32_t)w * h);
        return;
    }

    for (uint16_t row = 0; row < h; row++) {
        int16_t xa, xb;
        rr_span((int16_t)(y + row), &xa, &xb);
        int16_t ra = (int16_t)x, rb = (int16_t)(x + w - 1);
        if (ra < xa) ra = xa;
        if (rb > xb) rb = xb;
        if (ra > rb) continue;
        st7789_set_window((uint16_t)ra, y + row, (uint16_t)rb, y + row);
        write_pixels_raw(pixels + (uint32_t)row * w + (uint32_t)(ra - (int16_t)x),
                         (uint32_t)(rb - ra + 1));
    }
}

void st7789_clear(uint16_t color)
{
    st7789_fill_rect(0, 0, s_w, s_h, color);
}

void st7789_fill_screen_raw(uint16_t color)
{
    uint16_t old = s_rr;
    s_rr = 0;                       /* 临时关闭裁剪，把四角也涂上 */
    fill_rect_raw(0, 0, s_w, s_h, color);
    s_rr = old;
}

void st7789_draw_pixel(uint16_t x, uint16_t y, uint16_t color)
{
    st7789_fill_rect(x, y, 1, 1, color);
}

/* ---------------- 背光（LEDC PWM，IO6） ----------------
 *
 * 方案 §2.2：LCD_BL 刻意放在普通脚（IO6）而不是 JTAG 风险区 —— 因为"背光失效=黑屏"，
 * 后果比灯带/舵机严重。这里用 LEDC 低频 PWM 做无级调光，供 app_als(BH1750) 自动调光。
 */

#define BL_MODE      LEDC_LOW_SPEED_MODE
#define BL_TIMER     LEDC_TIMER_0
#define BL_CHANNEL   LEDC_CHANNEL_0
#define BL_RES       LEDC_TIMER_10_BIT       /* 0..1023 */
#define BL_FREQ_HZ   5000                    /* 5kHz：无可见闪烁，且不进入可听噪段 */
#define BL_DUTY_MAX  1023

static uint16_t s_bl_duty = BL_DUTY_MAX;

/* 把"亮度百分比"换算成实际占空比（含极性处理） */
static uint32_t bl_duty_from_percent(uint8_t percent)
{
    if (percent > 100) percent = 100;
#if BSP_LCD_BL_ACTIVE_LOW
    percent = (uint8_t)(100 - percent);
#endif
    return (uint32_t)BL_DUTY_MAX * percent / 100;
}

esp_err_t st7789_backlight_init(void)
{
    ledc_timer_config_t t = {
        .speed_mode      = BL_MODE,
        .duty_resolution = BL_RES,
        .timer_num       = BL_TIMER,
        .freq_hz         = BL_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    esp_err_t ret = ledc_timer_config(&t);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ledc_timer_config 失败: %s", esp_err_to_name(ret));
        return ret;
    }

    ledc_channel_config_t c = {
        .gpio_num   = BSP_LCD_BL,
        .speed_mode = BL_MODE,
        .channel    = BL_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = BL_TIMER,
        .duty       = bl_duty_from_percent(100),
        .hpoint     = 0,
    };
    ret = ledc_channel_config(&c);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ledc_channel_config 失败: %s", esp_err_to_name(ret));
        return ret;
    }
    return st7789_backlight_set(100);
}

esp_err_t st7789_backlight_set(uint8_t percent)
{
    if (percent > 100) percent = 100;

    uint32_t duty = bl_duty_from_percent(percent);
    s_bl_duty = (uint16_t)duty;

    esp_err_t ret = ledc_set_duty(BL_MODE, BL_CHANNEL, duty);
    if (ret != ESP_OK) return ret;
    return ledc_update_duty(BL_MODE, BL_CHANNEL);
}

uint8_t st7789_backlight_get(void)
{
    uint32_t percent = (uint32_t)s_bl_duty * 100 / BL_DUTY_MAX;
#if BSP_LCD_BL_ACTIVE_LOW
    percent = 100 - percent;
#endif
    return (uint8_t)percent;
}

/* ---------------- 面板休眠（空闲省电用） ----------------
 *
 * 只关面板不关背光的话，屏幕看起来仍是亮的 —— 所以调用方必须先熄背光。
 * SLPIN 后 GRAM 内容保留，唤醒时不需要整屏重刷也能出图；
 * 但本项目所有画面都是每帧重绘的，唤醒后自然恢复。
 */
esp_err_t st7789_sleep(bool on)
{
    if (!s_spi) return ESP_ERR_INVALID_STATE;

    lcd_cmd(on ? 0x10 : 0x11);              /* SLPIN / SLPOUT */
    vTaskDelay(pdMS_TO_TICKS(on ? 10 : 120));  /* 数据手册：SLPOUT 后 120ms 才能发帧 */
    return ESP_OK;
}
