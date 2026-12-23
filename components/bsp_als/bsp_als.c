#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "bsp_i2c.h"
#include "bsp_als.h"

static const char *TAG = "bh1750";

/*
 * BH1750 没有"寄存器地址"的概念：命令字节直接写、数据直接读，
 * 所以这里用 bsp_i2c_write() / bsp_i2c_read()（裸传输），不能用 *_reg 版本。
 */
#define BH_CMD_POWER_DOWN   0x00
#define BH_CMD_POWER_ON     0x01
#define BH_CMD_RESET        0x07
#define BH_CMD_CONT_H_RES   0x10   /* 连续 高分辨率模式，1 lx */
#define BH_CMD_ONE_H_RES    0x20   /* 单次 高分辨率模式（本驱动不用） */

#define BH_MEAS_TIME_MS     180    /* 高分辨率典型转换 120ms，留足余量 */

static bool s_present;

static esp_err_t bh_cmd(uint8_t cmd)
{
    return bsp_i2c_write(BSP_I2C_ADDR_BH1750, &cmd, 1, 100);
}

esp_err_t bsp_als_init(void)
{
    s_present = false;

    /* 总线可能还没建（触摸那边也会 init，函数是幂等的） */
    esp_err_t ret = bsp_i2c_init();
    if (ret != ESP_OK) return ret;

    if (!bsp_i2c_probe(BSP_I2C_ADDR_BH1750)) {
        ESP_LOGW(TAG, "总线上找不到 0x%02X —— 依次查：M5 排线是否插好 / DVI 是否被误接 GND / 是否 3.3V 供电",
                 BSP_I2C_ADDR_BH1750);
        return ESP_ERR_NOT_FOUND;
    }

    ret = bh_cmd(BH_CMD_POWER_ON);
    if (ret != ESP_OK) return ret;
    vTaskDelay(pdMS_TO_TICKS(10));

    ret = bh_cmd(BH_CMD_CONT_H_RES);
    if (ret != ESP_OK) return ret;

    vTaskDelay(pdMS_TO_TICKS(BH_MEAS_TIME_MS));   /* 等第一次转换完成 */

    s_present = true;
    ESP_LOGI(TAG, "BH1750 就绪（0x%02X，连续 H 分辨率 1lx）", BSP_I2C_ADDR_BH1750);
    return ESP_OK;
}

bool bsp_als_present(void)
{
    return s_present;
}

esp_err_t bsp_als_read_lux(float *lux)
{
    if (!lux) return ESP_ERR_INVALID_ARG;
    if (!s_present) return ESP_ERR_INVALID_STATE;

    uint8_t raw[2] = {0};
    esp_err_t ret = bsp_i2c_read(BSP_I2C_ADDR_BH1750, raw, 2, 100);
    if (ret != ESP_OK) return ret;

    uint16_t v = (uint16_t)((raw[0] << 8) | raw[1]);
    *lux = (float)v / 1.2f;      /* 数据手册：lux = raw / 1.2（H 分辨率模式） */
    return ESP_OK;
}

esp_err_t bsp_als_power_down(void)
{
    if (!s_present) return ESP_ERR_INVALID_STATE;
    return bh_cmd(BH_CMD_POWER_DOWN);
}
