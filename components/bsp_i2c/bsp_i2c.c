#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_rom_sys.h"      /* esp_rom_delay_us：硬恢复时发微秒级 SCL 脉冲 */

#include "driver/i2c_master.h"
#include "driver/gpio.h"      /* 读 SCL/SDA 实际电平：判断总线是否真的回到空闲 */
#include "bsp_pins.h"
#include "bsp_i2c.h"

static const char *TAG = "bsp_i2c";

#define BSP_I2C_SPEED_HZ     100000
#define BSP_I2C_TIMEOUT_MS   100
#define BSP_I2C_MAX_DEV      8      /* 够用：FT5426/BH1750/INA226/PY32 + 扩展 */

typedef struct {
    uint8_t                  addr;
    i2c_master_dev_handle_t  dev;
} dev_slot_t;

static i2c_master_bus_handle_t s_bus  = NULL;
static SemaphoreHandle_t       s_lock = NULL;
static dev_slot_t              s_slots[BSP_I2C_MAX_DEV];
static size_t                  s_slot_cnt = 0;

/* ---------------- 初始化 ---------------- */

esp_err_t bsp_i2c_init(void)
{
    if (s_bus) return ESP_OK;

    if (!s_lock) {
        /* ★必须是【递归】锁：休眠/唤醒握手要在"整段流程"外层持锁
           （CMD_SLEEP → 静默期 → probe → 放锁），而内部的 bsp_i2c_write_reg /
           bsp_i2c_probe 自己也会取锁。普通互斥锁在这里会自锁死。
           递归锁让同一任务可以重复进入，跨任务仍然是互斥的。 */
        s_lock = xSemaphoreCreateRecursiveMutex();
        if (!s_lock) return ESP_ERR_NO_MEM;
    }

    i2c_master_bus_config_t cfg = {
        .i2c_port          = BSP_I2C_PORT,
        .sda_io_num        = BSP_TP_SDA,
        .scl_io_num        = BSP_TP_SCL,
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority     = 0,
        .flags.enable_internal_pullup = false,   /* 板上 4.7k 上拉，全总线唯一一处 */
    };

    esp_err_t ret = i2c_new_master_bus(&cfg, &s_bus);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "i2c_new_master_bus 失败: %s", esp_err_to_name(ret));
        s_bus = NULL;
        return ret;
    }
    ESP_LOGI(TAG, "I2C0 就绪：SCL=IO%d SDA=IO%d %dkHz",
             (int)BSP_TP_SCL, (int)BSP_TP_SDA, BSP_I2C_SPEED_HZ / 1000);
    return ESP_OK;
}

void *bsp_i2c_bus_handle(void)
{
    return (void *)s_bus;
}

/* ---------------- 互斥 ---------------- */

bool bsp_i2c_lock(uint32_t timeout_ms)
{
    if (!s_lock) return true;                    /* init 之前的单线程阶段：直接放行 */
    return xSemaphoreTakeRecursive(s_lock, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

void bsp_i2c_unlock(void)
{
    if (s_lock) xSemaphoreGiveRecursive(s_lock);
}

/* ---------------- 从机设备句柄（按地址缓存） ---------------- */

static i2c_master_dev_handle_t dev_get(uint8_t addr7)
{
    for (size_t i = 0; i < s_slot_cnt; i++) {
        if (s_slots[i].addr == addr7) return s_slots[i].dev;
    }
    if (!s_bus || s_slot_cnt >= BSP_I2C_MAX_DEV) return NULL;

    i2c_device_config_t dcfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = addr7,
        .scl_speed_hz    = BSP_I2C_SPEED_HZ,
    };
    i2c_master_dev_handle_t dev = NULL;
    esp_err_t ret = i2c_master_bus_add_device(s_bus, &dcfg, &dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "add_device(0x%02X) 失败: %s", addr7, esp_err_to_name(ret));
        return NULL;
    }
    s_slots[s_slot_cnt].addr = addr7;
    s_slots[s_slot_cnt].dev  = dev;
    s_slot_cnt++;
    return dev;
}

/* ---------------- 读写 ---------------- */

esp_err_t bsp_i2c_read_reg(uint8_t addr7, uint8_t reg,
                           uint8_t *buf, size_t len, uint32_t timeout_ms)
{
    if (!buf || len == 0) return ESP_ERR_INVALID_ARG;
    if (!s_bus) return ESP_ERR_INVALID_STATE;

    i2c_master_dev_handle_t dev = dev_get(addr7);
    if (!dev) return ESP_ERR_NOT_FOUND;

    if (!bsp_i2c_lock(BSP_I2C_TIMEOUT_MS)) return ESP_ERR_TIMEOUT;
    esp_err_t ret = i2c_master_transmit_receive(dev, &reg, 1, buf, len,
                                                timeout_ms ? timeout_ms : BSP_I2C_TIMEOUT_MS);
    bsp_i2c_unlock();
    return ret;
}

esp_err_t bsp_i2c_write_reg(uint8_t addr7, uint8_t reg,
                            const uint8_t *data, size_t len, uint32_t timeout_ms)
{
    if (len > 30) return ESP_ERR_INVALID_ARG;
    if (!s_bus) return ESP_ERR_INVALID_STATE;

    i2c_master_dev_handle_t dev = dev_get(addr7);
    if (!dev) return ESP_ERR_NOT_FOUND;

    uint8_t frame[1 + 30];
    frame[0] = reg;
    if (data && len) memcpy(&frame[1], data, len);

    if (!bsp_i2c_lock(BSP_I2C_TIMEOUT_MS)) return ESP_ERR_TIMEOUT;
    esp_err_t ret = i2c_master_transmit(dev, frame, len + 1,
                                        timeout_ms ? timeout_ms : BSP_I2C_TIMEOUT_MS);
    bsp_i2c_unlock();
    return ret;
}

esp_err_t bsp_i2c_write(uint8_t addr7, const uint8_t *data, size_t len, uint32_t timeout_ms)
{
    if (!data || len == 0) return ESP_ERR_INVALID_ARG;
    if (!s_bus) return ESP_ERR_INVALID_STATE;

    i2c_master_dev_handle_t dev = dev_get(addr7);
    if (!dev) return ESP_ERR_NOT_FOUND;

    if (!bsp_i2c_lock(BSP_I2C_TIMEOUT_MS)) return ESP_ERR_TIMEOUT;
    esp_err_t ret = i2c_master_transmit(dev, data, len,
                                        timeout_ms ? timeout_ms : BSP_I2C_TIMEOUT_MS);
    bsp_i2c_unlock();
    return ret;
}

esp_err_t bsp_i2c_read(uint8_t addr7, uint8_t *buf, size_t len, uint32_t timeout_ms)
{
    if (!buf || len == 0) return ESP_ERR_INVALID_ARG;
    if (!s_bus) return ESP_ERR_INVALID_STATE;

    i2c_master_dev_handle_t dev = dev_get(addr7);
    if (!dev) return ESP_ERR_NOT_FOUND;

    if (!bsp_i2c_lock(BSP_I2C_TIMEOUT_MS)) return ESP_ERR_TIMEOUT;
    esp_err_t ret = i2c_master_receive(dev, buf, len,
                                       timeout_ms ? timeout_ms : BSP_I2C_TIMEOUT_MS);
    bsp_i2c_unlock();
    return ret;
}

/* ---------------- 探测 ---------------- */

bool bsp_i2c_probe(uint8_t addr7)
{
    if (!s_bus) return false;

    /* ★probe 也必须走锁。它是一次真实的 START+地址 事务：
       以前这里绕过了互斥，休眠握手的"静默窗口"里照样会往总线上打一拍 ——
       从机正等着 BUSY 清零好切高阻，这一拍就把它拖住。 */
    if (!bsp_i2c_lock(BSP_I2C_TIMEOUT_MS)) return false;
    esp_err_t ret = i2c_master_probe(s_bus, addr7, BSP_I2C_TIMEOUT_MS);
    bsp_i2c_unlock();
    return ret == ESP_OK;
}

/* 硬恢复：软件 reset 只重置主机状态机。一旦 SCL/SDA 被外设或从机钳住，
   它内部那 9 个脉冲根本发不出去（脉冲的前提是 SCL 能升高）。
   这里把总线整个拆掉 —— 引脚交还 GPIO，手工发 9 个 SCL + STOP，再重建。
   ★副作用：所有从机设备句柄失效，所以清空 s_slots（下次访问自动重新 add）。 */
static esp_err_t bus_hard_recover(void)
{
    i2c_master_bus_handle_t old = s_bus;
    if (!old) return ESP_ERR_INVALID_STATE;

    /* ★IDF 要求：删总线前必须把所有 device 摘掉，否则报
       "Cannot delete I2C bus(0): devices are still attached" ——
       硬恢复会完全失效（日志实证：两次都卡在这里，总线再也救不回来）。 */
    for (size_t i = 0; i < BSP_I2C_MAX_DEV; i++) {
        if (s_slots[i].dev) {
            (void)i2c_master_bus_rm_device(s_slots[i].dev);
            s_slots[i].dev = NULL;
        }
    }
    s_slot_cnt = 0;
    memset(s_slots, 0, sizeof(s_slots));

    if (i2c_del_master_bus(old) != ESP_OK) {
        ESP_LOGE(TAG, "拆总线失败，无法硬恢复");
        return ESP_FAIL;
    }
    s_bus      = NULL;
    s_slot_cnt = 0;
    memset(s_slots, 0, sizeof(s_slots));

    /* 两脚切成开漏 GPIO（内部上拉只是兜底，板上 4.7k 才是主上拉） */
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << BSP_TP_SCL) | (1ULL << BSP_TP_SDA),
        .mode         = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    gpio_set_level(BSP_TP_SDA, 1);
    gpio_set_level(BSP_TP_SCL, 1);
    esp_rom_delay_us(5);

    /* 9 个 SCL：让卡在"输出 0 位"或"等主机读"的从机把这一个字节走完 */
    for (int i = 0; i < 9; i++) {
        gpio_set_level(BSP_TP_SCL, 0);
        esp_rom_delay_us(5);
        gpio_set_level(BSP_TP_SCL, 1);
        esp_rom_delay_us(5);
    }

    /* STOP：SCL 保持高，SDA 低 → 高 */
    gpio_set_level(BSP_TP_SCL, 1);
    gpio_set_level(BSP_TP_SDA, 0);
    esp_rom_delay_us(5);
    gpio_set_level(BSP_TP_SDA, 1);
    esp_rom_delay_us(5);

    const int scl = gpio_get_level(BSP_TP_SCL);
    const int sda = gpio_get_level(BSP_TP_SDA);

    /* 重建总线：i2c_new_master_bus 会把两脚重新交给 I2C 外设 */
    const esp_err_t err = bsp_i2c_init();
    if (err != ESP_OK) return err;

    if (scl && sda) {
        ESP_LOGW(TAG, "总线硬恢复成功（拆总线 + 手工 9 脉冲 + STOP）");
        return ESP_OK;
    }
    ESP_LOGE(TAG, "硬恢复后仍被钳住：SCL=%d SDA=%d —— 有器件在物理上拉低，"
                  "必须让它断电或自己复位（PY32 v1.7 起会连续 5 次救不回后自动整片复位；"
                  "实在不行按舵机驱动板上的复位键）", scl, sda);
    return ESP_FAIL;
}

esp_err_t bsp_i2c_recover(void)
{
    if (!s_bus) return ESP_ERR_INVALID_STATE;

    /* 从机被切电的瞬间常把 SDA 钳在低电平，而此时主机还在发时钟 →
       总线卡死，之后所有事务（触摸/光感/电量/舵机）一起超时。
       这里复位主机状态机；调用方需先把从机电源恢复，否则复位也没用。

       ★i2c_master_bus_reset() 内部就是"总线恢复序列"：把 IO 从外设手里拿回来，
         手工发 9 个 SCL 脉冲（8 个走完从机可能卡在的那一字节 + 1 个兜底），
         再补一个 STOP 把总线送回空闲态。所以它是唤醒流程的第①步。 */
    if (s_lock) xSemaphoreTakeRecursive(s_lock, portMAX_DELAY);

    /* ★先等在途事务的 STOP 位真正发完，再复位。以前紧跟着 probe 就 reset，
       硬件 FIFO 里的 STOP 还没走完就被打断，SCL 会停在低 ——
       日志里"从机已进 STOP"紧接着"SCL=0"就是这么来的。 */
    vTaskDelay(pdMS_TO_TICKS(2));
    const esp_err_t ret = i2c_master_bus_reset(s_bus);
    if (s_lock) xSemaphoreGiveRecursive(s_lock);

    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "I2C 主机状态机复位失败: %s", esp_err_to_name(ret));
        return ret;
    }

    /* ★不能只看返回值：i2c_master_bus_reset() 只保证"主机侧状态机复位"，
       它内部那 9 个脉冲要求 SCL 能被拉高。如果从机正在做时钟延展、
       一直拉着 SCL（或正输出 SDA=0 的某一位），脉冲根本发不出去，
       函数照样返回 ESP_OK —— 以前日志里一直打"已复位"、probe 却仍然
       timeout，就是缺了这一步校验。 */
    vTaskDelay(pdMS_TO_TICKS(2));            /* 给 4.7k 上拉把线拉回去的时间 */
    const int scl = gpio_get_level(BSP_TP_SCL);
    const int sda = gpio_get_level(BSP_TP_SDA);

    if (scl && sda) {
        ESP_LOGI(TAG, "I2C 总线已恢复（9 脉冲 + STOP；SCL/SDA 均为高）");
        return ESP_OK;
    }

    ESP_LOGW(TAG, "软复位后 SCL=%d SDA=%d，转硬恢复…", scl, sda);
    return bus_hard_recover();
}
