/*
 * test_lcd.c —— 只保留屏幕的最小可运行体（诊断用）
 *
 * 设计原则：把变量降到最少。
 *   · 不初始化 NVS / PSRAM 池之外的任何东西（PSRAM 由启动代码自动加进堆，管不了）
 *   · 不初始化 gfx / face / anim / 触摸 / 音频 / 语音 / WiFi —— 一个都不碰
 *   · 运行时只分配一块 32x32 的静态缓冲（2KB .bss），不做任何动态内存操作
 *
 * 所以：
 *   · 如果这里还"不断重启"→ 屏幕/排线/供电，或者 ST7789 驱动本身，与上层无关；
 *   · 如果这里稳，而正式固件崩在 app_voice_start() → 堆被上层写坏了。
 *
 * 依赖：只有 components/panel 的 st7789.c 和 app_config.h 的两个宏
 *       （APP_SCREEN_ROTATION / APP_BL_DEFAULT_PCT）。
 */

#include "test_lcd.h"

#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_chip_info.h"
#include "esp_heap_caps.h"

#include "st7789.h"
#include "app_config.h"

static const char *TAG = "lcdtest";

/* 测试用静态缓冲：故意不做动态分配，避免"测试体自己"引入堆变量 */
static uint16_t s_blk[32 * 32];

/* ---------------- 小工具 ---------------- */

static void pause_ms(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

/* 1px 矩形描边（用 4 条 fill_rect 拼，顺便验证窗口设定是否正确） */
static void draw_border(uint16_t w, uint16_t h, uint16_t color)
{
    st7789_fill_rect(0, 0, w, 1, color);
    st7789_fill_rect(0, (uint16_t)(h - 1), w, 1, color);
    st7789_fill_rect(0, 0, 1, h, color);
    st7789_fill_rect((uint16_t)(w - 1), 0, 1, h, color);
}

/* 四角各画一个 12x12 的实心方块：任何一个没出现在角上 = X/Y 偏移或旋转映射错了 */
static void draw_corner_marks(uint16_t w, uint16_t h, uint16_t color)
{
    const uint16_t s = 12;
    st7789_fill_rect(0, 0, s, s, color);
    st7789_fill_rect((uint16_t)(w - s), 0, s, s, color);
    st7789_fill_rect(0, (uint16_t)(h - s), s, s, color);
    st7789_fill_rect((uint16_t)(w - s), (uint16_t)(h - s), s, s, color);
}

/* 步骤 1：整屏纯色（含圆角外区域，用 raw 填） */
static void step_solid(void)
{
    static const uint16_t colors[] = {
        0xF800,   /* 红 */
        0x07E0,   /* 绿 */
        0x001F,   /* 蓝 */
        0xFFFF,   /* 白 */
        0x0000,   /* 黑 */
    };
    for (size_t i = 0; i < sizeof(colors) / sizeof(colors[0]); i++) {
        st7789_fill_screen_raw(colors[i]);
        pause_ms(400);
    }
}

/* 步骤 2：8 条竖彩条 —— 验证整屏寻址范围（末尾 1 列如果缺色 = 分辨率/窗口差 1） */
static void step_bars(uint16_t w, uint16_t h)
{
    static const uint16_t c[8] = {
        0xFFFF, 0xFFE0, 0x07FF, 0x07E0, 0xF81F, 0xF800, 0x001F, 0x0000,
    };
    for (uint16_t i = 0; i < 8; i++) {
        uint16_t x0 = (uint16_t)((uint32_t)w * i / 8);
        uint16_t x1 = (uint16_t)((uint32_t)w * (i + 1) / 8);
        st7789_fill_rect(x0, 0, (uint16_t)(x1 - x0), h, c[i]);
    }
    pause_ms(1200);
}

/* 步骤 3：边框 + 四角标记 —— 验证偏移/旋转（角标必须正好在四个角上） */
static void step_frame(uint16_t w, uint16_t h)
{
    st7789_fill_screen_raw(0x0000);
    draw_border(w, h, 0xFFFF);
    draw_corner_marks(w, h, 0xF800);
    pause_ms(1200);
}

/* 步骤 4：32x32 方块从左走到右 —— 验证 blit 批量写入（SPI/DMA 通路） */
static void step_move(uint16_t w, uint16_t h)
{
    /* 造一个渐变方块，色带方向能看出有没有字节序/行序错乱 */
    for (uint16_t y = 0; y < 32; y++) {
        for (uint16_t x = 0; x < 32; x++) {
            s_blk[y * 32 + x] = st7789_rgb565((uint8_t)(x * 8), (uint8_t)(y * 8), 0x40);
        }
    }

    st7789_fill_screen_raw(0x0000);
    draw_border(w, h, 0xFFFF);

    uint16_t y = (uint16_t)((h - 32) / 2);
    for (uint16_t x = 0; x + 32 <= w; x += 4) {
        st7789_blit_rect(x, y, 32, 32, s_blk);
        pause_ms(12);
    }
}

/* 步骤 5：背光扫一遍 10%→100%→10% —— 验证 LEDC(PWM, IO6) 与背光升压供电 */
static void step_backlight(void)
{
    for (int p = 10; p <= 100; p += 10) {
        st7789_backlight_set((uint8_t)p);
        pause_ms(40);
    }
    for (int p = 100; p >= 10; p -= 10) {
        st7789_backlight_set((uint8_t)p);
        pause_ms(40);
    }
    st7789_backlight_set(APP_BL_DEFAULT_PCT);
}

void test_lcd_only(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);

    ESP_LOGW(TAG, "=================================================");
    ESP_LOGW(TAG, "★LCD 单体诊断模式（APP_TEST_LCD_ONLY=1）");
    ESP_LOGW(TAG, "  只初始化 ST7789 + 背光，其余外设/任务全部不启动");
    ESP_LOGW(TAG, "  若本模式仍反复重启 → 屏幕/排线/供电硬件方向");
    ESP_LOGW(TAG, "=================================================");
    ESP_LOGI(TAG, "芯片: %s rev%d.%d, %d 核, 复位原因=%d",
             CONFIG_IDF_TARGET, chip.revision / 100, chip.revision % 100,
             chip.cores, (int)esp_reset_reason());
    ESP_LOGI(TAG, "启动时内存: 内部 %u B / PSRAM %u B",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    ESP_ERROR_CHECK(st7789_init());
    ESP_ERROR_CHECK(st7789_rotation(APP_SCREEN_ROTATION));
    st7789_fill_screen_raw(0x0000);         /* 含圆角外区域一起涂黑 */

    ESP_ERROR_CHECK(st7789_backlight_init());
    st7789_backlight_set(APP_BL_DEFAULT_PCT);

    uint16_t w = st7789_width();
    uint16_t h = st7789_height();
    ESP_LOGI(TAG, "屏幕就绪：%ux%u，背光 %u%%，开始循环测试", w, h,
             (unsigned)st7789_backlight_get());

    uint32_t round = 0;
    TickType_t t_log = xTaskGetTickCount();

    while (true) {
        round++;

        step_solid();
        step_bars(w, h);
        step_frame(w, h);
        step_move(w, h);
        step_backlight();

        /* 每轮打一次存活 + 堆状态：如果堆在"只跑屏幕"时也漂移/损坏，
           说明问题不在上层软件 —— 这行日志就是判据。 */
        if ((xTaskGetTickCount() - t_log) >= pdMS_TO_TICKS(1000)) {
            t_log = xTaskGetTickCount();
            bool ok = heap_caps_check_integrity_all(true);
            ESP_LOGI(TAG, "存活 第 %u 轮 · 内部堆 %u B · PSRAM %u B · 堆完整性 %s",
                     (unsigned)round,
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
                     ok ? "OK" : "★损坏");
        }
    }
}
