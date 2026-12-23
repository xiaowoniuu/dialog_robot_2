/*
 * WS2812B 灯带 RMT 驱动
 *
 * 为什么用字节编码器而不是自己写 encoder：
 *   WS2812 的每一位就是"高 N 个 tick + 低 M 个 tick"，正好等于
 *   rmt_new_bytes_encoder() 的 bit0/bit1 语义（每个 bit → 一个 symbol）。
 *   没必要自己写 rmt_encode_* 回调。
 *
 * 为什么分辨率选 40MHz：
 *   25ns/tick 下 350/700/900/550ns 都是整数 tick；
 *   8MHz(125ns) 会把 T0H 量化成 375ns（勉强）而 T0L 变成 1000ns，
 *   占空比偏差大，低亮度时容易误码。
 */

#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "esp_check.h"
#include "esp_rom_sys.h"

#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"

#include "bsp_pins.h"
#include "bsp_led.h"

static const char *TAG = "ws2812";

#define LED_RES_HZ          (40 * 1000 * 1000)

/* 40MHz ⇒ 1 tick = 25ns */
#define LED_T0H_TICKS       14      /* 350ns */
#define LED_T0L_TICKS       36      /* 900ns */
#define LED_T1H_TICKS       28      /* 700ns */
#define LED_T1L_TICKS       22      /* 550ns */

#define LED_RESET_US        350     /* WS2812B 要求 >280µs，留余量 */

#define LED_MAX_COUNT       64
#define LED_MEM_SYMBOLS     64      /* 硬件 block 48 个 symbol，取偶数倍的块 */

static rmt_channel_handle_t s_chan;
static rmt_encoder_handle_t s_enc;

static uint16_t s_count;
static uint8_t  s_bright = 40;

static uint8_t *s_rgb;      /* 调用方看到的颜色（RGB 顺序） */
static uint8_t *s_tx;       /* 真正发出去的字节（GRB + 亮度缩放） */

static inline uint8_t scale8(uint8_t v, uint8_t bright)
{
    /* v * bright / 100，四舍五入。bright=0 时必须是纯 0 */
    if (bright == 0 || v == 0) return 0;
    return (uint8_t)(((uint16_t)v * bright + 50) / 100);
}

esp_err_t bsp_led_init(uint16_t count)
{
    if (count == 0 || count > LED_MAX_COUNT) return ESP_ERR_INVALID_ARG;

    if (s_chan) {
        /* 幂等：灯珠数变了就重建缓冲区 */
        if (count == s_count) return ESP_OK;
        bsp_led_deinit();
    }

    s_rgb = calloc((size_t)count * 3, 1);
    s_tx  = calloc((size_t)count * 3, 1);
    if (!s_rgb || !s_tx) {
        free(s_rgb); free(s_tx);
        s_rgb = s_tx = NULL;
        return ESP_ERR_NO_MEM;
    }

    rmt_tx_channel_config_t chan_cfg = {
        .gpio_num          = BSP_LED_DATA,
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .resolution_hz     = LED_RES_HZ,
        .mem_block_symbols = LED_MEM_SYMBOLS,
        .trans_queue_depth = 4,
        .intr_priority     = 0,
        .flags.init_level  = 0,     /* ★空闲电平必须是低：悬空/上电时灯珠不乱闪 */
    };
    esp_err_t err = rmt_new_tx_channel(&chan_cfg, &s_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "RMT 通道创建失败: %s", esp_err_to_name(err));
        goto fail;
    }

    rmt_bytes_encoder_config_t enc_cfg = {
        .bit0 = {
            .level0    = 1,
            .duration0 = LED_T0H_TICKS,
            .level1    = 0,
            .duration1 = LED_T0L_TICKS,
        },
        .bit1 = {
            .level0    = 1,
            .duration0 = LED_T1H_TICKS,
            .level1    = 0,
            .duration1 = LED_T1L_TICKS,
        },
        .flags.msb_first = 1,       /* WS2812 高位先出 */
    };
    err = rmt_new_bytes_encoder(&enc_cfg, &s_enc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "RMT 编码器创建失败: %s", esp_err_to_name(err));
        goto fail;
    }

    err = rmt_enable(s_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "RMT 通道使能失败: %s", esp_err_to_name(err));
        goto fail;
    }

    s_count = count;
    s_bright = 40;
    memset(s_rgb, 0, (size_t)count * 3);
    memset(s_tx,  0, (size_t)count * 3);

    ESP_LOGI(TAG, "WS2812 就绪：%u 颗 @ IO%d，亮度 %u%%",
             (unsigned)count, (int)BSP_LED_DATA, (unsigned)s_bright);
    return ESP_OK;

fail:
    if (s_enc)  { rmt_del_encoder(s_enc);  s_enc = NULL; }
    if (s_chan) { rmt_del_channel(s_chan); s_chan = NULL; }
    free(s_rgb); free(s_tx);
    s_rgb = s_tx = NULL;
    return err;
}

esp_err_t bsp_led_deinit(void)
{
    if (s_chan) {
        (void)rmt_disable(s_chan);
        (void)rmt_del_channel(s_chan);
        s_chan = NULL;
    }
    if (s_enc) {
        (void)rmt_del_encoder(s_enc);
        s_enc = NULL;
    }
    free(s_rgb); free(s_tx);
    s_rgb = s_tx = NULL;
    s_count = 0;
    return ESP_OK;
}

bool bsp_led_ready(void)      { return s_chan != NULL && s_rgb != NULL; }
uint16_t bsp_led_count(void)  { return s_count; }

void bsp_led_set_pixel(uint16_t idx, uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_rgb || idx >= s_count) return;
    uint8_t *p = &s_rgb[(size_t)idx * 3];
    p[0] = r; p[1] = g; p[2] = b;
}

void bsp_led_fill(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_rgb) return;
    for (uint16_t i = 0; i < s_count; i++) bsp_led_set_pixel(i, r, g, b);
}

void bsp_led_clear(void)
{
    if (!s_rgb) return;
    memset(s_rgb, 0, (size_t)s_count * 3);
}

void bsp_led_set_brightness(uint8_t pct)
{
    if (pct > 100) pct = 100;
    s_bright = pct;
}

uint8_t bsp_led_get_brightness(void) { return s_bright; }

esp_err_t bsp_led_show(void)
{
    if (!s_chan || !s_rgb || !s_tx) return ESP_ERR_INVALID_STATE;

    /* RGB → GRB（WS2812 的字节顺序是 G-R-B），同时套软件亮度 */
    for (uint16_t i = 0; i < s_count; i++) {
        const uint8_t *p = &s_rgb[(size_t)i * 3];
        uint8_t *q = &s_tx[(size_t)i * 3];
        q[0] = scale8(p[1], s_bright);   /* G */
        q[1] = scale8(p[0], s_bright);   /* R */
        q[2] = scale8(p[2], s_bright);   /* B */
    }

    rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,                /* 不循环：发一帧就停 */
    };
    esp_err_t err = rmt_transmit(s_chan, s_enc, s_tx,
                                 (size_t)s_count * 3, &tx_cfg);
    if (err != ESP_OK) return err;

    /* 等这一帧真正从引脚出去，再补复位低电平 */
    err = rmt_tx_wait_all_done(s_chan, 100);
    esp_rom_delay_us(LED_RESET_US);
    return err;
}
