#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/gpio.h"

#include "bsp_pins.h"
#include "bsp_i2c.h"
#include "ft5426.h"

static const char *TAG = "ft5426";

/* ---------------- 底层读写（走共享总线，内部已加锁） ---------------- */

static esp_err_t tp_read(uint8_t reg, uint8_t *buf, size_t len)
{
    return bsp_i2c_read_reg(FT5426_I2C_ADDR, reg, buf, len, 100);
}

/* ---------------- 复位/初始化 ---------------- */

static void tp_gpio_init(void)
{
    gpio_config_t io = {0};

    io.pin_bit_mask = (1ULL << BSP_TP_RST);
    io.mode         = GPIO_MODE_OUTPUT;
    io.pull_up_en   = GPIO_PULLUP_DISABLE;
    io.intr_type    = GPIO_INTR_DISABLE;
    gpio_config(&io);

    io.pin_bit_mask = (1ULL << BSP_TP_INT);
    io.mode         = GPIO_MODE_INPUT;
    io.pull_up_en   = GPIO_PULLUP_ENABLE;   /* INT 低有效，模块内无上拉 */
    gpio_config(&io);
}

static void tp_hw_reset(void)
{
    gpio_set_level(BSP_TP_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level(BSP_TP_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(30));    /* 低电平 ≥10ms 触发复位 */
    gpio_set_level(BSP_TP_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(200));   /* 复位后需足够时间才能响应 I2C */
}

esp_err_t ft5426_init(void)
{
    esp_err_t ret = bsp_i2c_init();
    if (ret != ESP_OK) return ret;

    tp_gpio_init();

    /* ★★ 必须先释放复位，再探测 ★★
       tp_gpio_init() 刚把 IO8(TP_RST) 配成输出，而输出寄存器复位值是 0
       → RST 被拉低 = 芯片被按在复位里 → 它对任何 I2C 地址都不应答 → probe 必然失败。
       （原顺序把 probe 放在 tp_hw_reset() 之前，等于"在复位状态下找芯片"，
         100% 报 "总线上找不到 0x38"，且 probe 失败会 return，复位那句永远跑不到。）
       另外：I2C 上拉用 1k 也完全够（比 4.7k 更强），日志里的 "(4.7k)" 只是通用提示。 */
    tp_hw_reset();

    if (!bsp_i2c_probe(FT5426_I2C_ADDR)) {
        ESP_LOGE(TAG, "总线上找不到 0x%02X —— 查 TP_RST(IO8) 是否已拉高、FPC 是否插到位、模块供电",
                 FT5426_I2C_ADDR);
        return ESP_ERR_NOT_FOUND;
    }

    /* 清一个残留触摸事件，避免上电瞬间误触发 */
    uint8_t td = 0xFF;
    (void)tp_read(0x02, &td, 1);

    ft5426_dump_info();
    return ESP_OK;
}

void ft5426_dump_info(void)
{
    uint8_t dev_mode = 0xFF, chip_id = 0x00, fw_ver = 0x00;

    esp_err_t r1 = tp_read(0x00, &dev_mode, 1);   /* device mode，正常应回 0x00 */
    esp_err_t r2 = tp_read(FT5426_CHIPID_REG, &chip_id, 1);
    (void)tp_read(0xA6, &fw_ver, 1);              /* firmware id（仅打印，无需错误码） */

    ESP_LOGI(TAG, "自检: mode(ret=%d, 0x%02X) chip_id(ret=%d, 0x%02X) fw(0x%02X)",
             (int)r1, dev_mode, (int)r2, chip_id, fw_ver);

    if (r2 == ESP_OK && chip_id != 0x54) {
        ESP_LOGW(TAG, "chip id 期望 0x54，实测 0x%02X —— 若触摸正常可忽略", chip_id);
    }
}

/* ---------------- 扫描 ---------------- */

esp_err_t ft5426_scan(ft5426_touch_t *t)
{
    if (!t) return ESP_ERR_INVALID_ARG;
    memset(t, 0, sizeof(*t));

    uint8_t td = 0;
    esp_err_t ret = tp_read(0x02, &td, 1);        /* TD_STATUS：触点数量 */
    if (ret != ESP_OK) return ret;

    td &= 0x0F;
    if (td == 0) return ESP_OK;
    if (td > FT5426_MAX_POINTS) td = FT5426_MAX_POINTS;

    uint8_t raw[FT5426_MAX_POINTS * 6];
    ret = tp_read(0x03, raw, (size_t)td * 6);     /* 每个触点 6 字节 */
    if (ret != ESP_OK) return ret;

    t->count = td;
    for (uint8_t i = 0; i < td; i++) {
        const uint8_t *p = &raw[i * 6];
        t->points[i].x      = (uint16_t)(((p[0] & 0x0F) << 8) | p[1]);
        t->points[i].y      = (uint16_t)(((p[2] & 0x0F) << 8) | p[3]);
        t->points[i].weight = p[4];
    }

    (void)tp_read(0x01, &t->gesture, 1);          /* 手势寄存器，尽力而为 */
    return ESP_OK;
}
