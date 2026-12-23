/*
 * 总线舵机从机板驱动（PY32F030K28T6 @ I2C0 0x10）
 *
 * 只做"寄存器搬运"，不含任何策略：
 *   · 运动规划、限速、姿态 → main/app_servo.c
 *   · 位置闭环、堵转保护    → 从机 PY32 自己完成（2ms 节拍）
 *
 * 全部事务都走 bsp_i2c_read_reg / bsp_i2c_write_reg，它们内部已加总线锁，
 * 所以这里不需要自己 bsp_i2c_lock（除非将来要做跨寄存器的一致性读）。
 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_attr.h"       /* IRAM_ATTR */
#include "esp_log.h"

#include "driver/gpio.h"
#include "bsp_pins.h"
#include "bsp_i2c.h"
#include "bsp_servo.h"

static const char *TAG = "servo";

static volatile bool s_online;

static inline bool id_ok(bsp_servo_id_t id)
{
    return (int)id >= 0 && (int)id < BSP_SERVO_JOINT_NUM;
}

/* 读 2 字节小端量（POS / ADCRAW / STALL 共用） */
static esp_err_t read_u16(uint8_t base_reg, bsp_servo_id_t id, uint16_t *out)
{
    uint8_t b[2] = {0};
    esp_err_t err = bsp_i2c_read_reg(BSP_I2C_ADDR_PY32,
                                     (uint8_t)(base_reg + (int)id * 2),
                                     b, sizeof(b), BSP_SERVO_TIMEOUT_MS);
    if (err == ESP_OK) {
        *out = (uint16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
    }
    return err;
}

esp_err_t bsp_servo_init(void)
{
    esp_err_t err = bsp_i2c_init();     /* 幂等 */
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C 总线初始化失败: %s", esp_err_to_name(err));
        return err;
    }

    /* ① 找设备 -----------------------------------------------------------------
       PY32 被 5V 唤醒后要重配时钟+外设，15~20ms 内 I2C 完全不应答
       （技术方案 §2.6 要求重试 2~3 次，第一次失败属正常）。 */
    bool found = false;
    for (int i = 0; i < 3; i++) {
        if (bsp_i2c_probe(BSP_I2C_ADDR_PY32)) {
            found = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (!found) {
        ESP_LOGW(TAG, "0x%02X 无应答（舵机 5V 未开 / PY32 未上电 / 地址不符）",
                 BSP_I2C_ADDR_PY32);
        s_online = false;
        return ESP_ERR_NOT_FOUND;
    }

    /* ② 等它自报 INITED。地址能应答不等于就是我们那块板 ——
          万一 0x10 被别的芯片占了，这里会退出来。 */
    for (int i = 0; i < 3; i++) {
        uint8_t st = 0;
        if (bsp_servo_read_status(&st) == ESP_OK && (st & BSP_SERVO_ST_INITED)) {
            uint8_t ver = 0, ft = 0;
            bsp_servo_read_fault(&ft);      /* 读不到就当 0，不因此拒绝上线 */

            if (bsp_servo_read_version(&ver) == ESP_OK) {
                ESP_LOGI(TAG, "PY32 舵机板在线（FW 0x%02X，STATUS 0x%02X，5V_SENSE=%d，FAULT 0x%02X）",
                         ver, st, (st & BSP_SERVO_ST_5V_SENSE) ? 1 : 0, ft);

                /* ★ 版本比对：改了从机却没烧进去，以前只能靠"行为对不上"去猜 */
                if (ver != BSP_SERVO_FW_VERSION_EXPECT) {
                    ESP_LOGW(TAG, "★ 从机固件版本 0x%02X ≠ 期望 0x%02X —— 板上还是旧固件，"
                                  "角度单位(0.1°)与量程(0~3600)都对不上：T/P 会差 10 倍、"
                                  "负值会被从机夹到 0，请重新烧写 ServoBoard",
                             ver, BSP_SERVO_FW_VERSION_EXPECT);
                }
            } else {
                ESP_LOGI(TAG, "PY32 舵机板在线（STATUS 0x%02X，FAULT 0x%02X）", st, ft);
            }

            /* 从机侧初始化故障（从机不再挂死，而是把失败的那一步报上来） */
            if (ft) {
                ESP_LOGW(TAG, "从机自报故障 0x%02X：%s%s%s%s%s%s通信正常，但控制回路可能降级",
                         ft,
                         (ft & BSP_SERVO_FT_ADC_INIT)   ? "ADC初始化失败 " : "",
                         (ft & BSP_SERVO_FT_ADC_CAL)    ? "ADC未校准 "     : "",
                         (ft & BSP_SERVO_FT_I2C_OVF)    ? "I2C溢出 "       : "",
                         (ft & BSP_SERVO_FT_I2C_STUCK)  ? "总线卡死已释放 " : "",
                         (ft & BSP_SERVO_FT_IWDG_RESET) ? "上次被看门狗复位 " : "",
                         (ft & BSP_SERVO_FT_SW_RESET)   ? "上次自复位(总线救不回) " : "");
            }

            s_online = true;
            return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    ESP_LOGW(TAG, "0x%02X 有应答但未报 INITED（可能不是舵机板），按不可用处理",
             BSP_I2C_ADDR_PY32);
    s_online = false;
    return ESP_ERR_TIMEOUT;
}

bool bsp_servo_online(void)
{
    return s_online;
}

void bsp_servo_mark_offline(void)
{
    s_online = false;
}

esp_err_t bsp_servo_read_status(uint8_t *status)
{
    if (!status) return ESP_ERR_INVALID_ARG;
    return bsp_i2c_read_reg(BSP_I2C_ADDR_PY32, BSP_SERVO_REG_STATUS,
                            status, 1, BSP_SERVO_TIMEOUT_MS);
}

esp_err_t bsp_servo_read_version(uint8_t *ver)
{
    if (!ver) return ESP_ERR_INVALID_ARG;
    return bsp_i2c_read_reg(BSP_I2C_ADDR_PY32, BSP_SERVO_REG_VERSION,
                            ver, 1, BSP_SERVO_TIMEOUT_MS);
}

esp_err_t bsp_servo_read_fault(uint8_t *fault)
{
    if (!fault) return ESP_ERR_INVALID_ARG;
    return bsp_i2c_read_reg(BSP_I2C_ADDR_PY32, BSP_SERVO_REG_FAULT,
                            fault, 1, BSP_SERVO_TIMEOUT_MS);
}

esp_err_t bsp_servo_set_target(bsp_servo_id_t id, int16_t deg100)
{
    if (!id_ok(id)) return ESP_ERR_INVALID_ARG;

    /* 从机侧也会夹紧，这里先夹一次，避免把离谱的值写上去 */
    if (deg100 < BSP_SERVO_DEG_MIN) deg100 = BSP_SERVO_DEG_MIN;
    if (deg100 > BSP_SERVO_DEG_MAX) deg100 = BSP_SERVO_DEG_MAX;

    uint8_t d[2] = {
        (uint8_t)(deg100 & 0xFF),           /* 小端：低字节在前 */
        (uint8_t)((deg100 >> 8) & 0xFF),
    };
    return bsp_i2c_write_reg(BSP_I2C_ADDR_PY32,
                             (uint8_t)(BSP_SERVO_REG_TARGET + (int)id * 2),
                             d, sizeof(d), BSP_SERVO_TIMEOUT_MS);
}

esp_err_t bsp_servo_set_target_all(const int16_t deg100[BSP_SERVO_JOINT_NUM])
{
    if (!deg100) return ESP_ERR_INVALID_ARG;

    /* TARGET_1..5 = 0x10..0x19 连续 10 字节，一次事务写完。
       从机侧每收到 2 字节就解析对应关节，所以 5 个目标几乎同时到达 ——
       想让多关节同步起步时用这个，比逐关节写少 4 次总线事务。 */
    uint8_t d[BSP_SERVO_JOINT_NUM * 2];
    for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
        int16_t v = deg100[i];
        if (v < BSP_SERVO_DEG_MIN) v = BSP_SERVO_DEG_MIN;
        if (v > BSP_SERVO_DEG_MAX) v = BSP_SERVO_DEG_MAX;
        d[i * 2]     = (uint8_t)(v & 0xFF);             /* 小端：低字节在前 */
        d[i * 2 + 1] = (uint8_t)((v >> 8) & 0xFF);
    }
    return bsp_i2c_write_reg(BSP_I2C_ADDR_PY32, BSP_SERVO_REG_TARGET,
                             d, sizeof(d), BSP_SERVO_TIMEOUT_MS);
}

esp_err_t bsp_servo_read_pos(bsp_servo_id_t id, int16_t *deg100)
{
    if (!deg100 || !id_ok(id)) return ESP_ERR_INVALID_ARG;

    uint16_t u = 0;
    esp_err_t err = read_u16(BSP_SERVO_REG_POS, id, &u);
    if (err == ESP_OK) {
        *deg100 = (int16_t)u;
    }
    return err;
}

esp_err_t bsp_servo_read_adcraw(bsp_servo_id_t id, uint16_t *raw)
{
    if (!raw || !id_ok(id)) return ESP_ERR_INVALID_ARG;
    return read_u16(BSP_SERVO_REG_ADCRAW, id, raw);
}

esp_err_t bsp_servo_read_stall(bsp_servo_id_t id, uint16_t *count)
{
    if (!count || !id_ok(id)) return ESP_ERR_INVALID_ARG;
    return read_u16(BSP_SERVO_REG_STALL, id, count);
}

esp_err_t bsp_servo_clear_stall(bsp_servo_id_t id)
{
    if (!id_ok(id)) return ESP_ERR_INVALID_ARG;

    /* 写 0 → 从机清该关节的堵转标志+计数，并重新给一次 150ms 启动窗口 */
    const uint8_t d[2] = {0, 0};
    return bsp_i2c_write_reg(BSP_I2C_ADDR_PY32,
                             (uint8_t)(BSP_SERVO_REG_STALL + (int)id * 2),
                             d, sizeof(d), BSP_SERVO_TIMEOUT_MS);
}

/* ---------------- 运行期方向标定 / 开环测试 / 占空比回读 ---------------- */

esp_err_t bsp_servo_set_dir_mask(uint8_t mask)
{
    return bsp_i2c_write_reg(BSP_I2C_ADDR_PY32, BSP_SERVO_REG_DIR_MASK,
                             &mask, 1, BSP_SERVO_TIMEOUT_MS);
}

esp_err_t bsp_servo_read_dir_mask(uint8_t *mask)
{
    if (!mask) return ESP_ERR_INVALID_ARG;
    return bsp_i2c_read_reg(BSP_I2C_ADDR_PY32, BSP_SERVO_REG_DIR_MASK,
                            mask, 1, BSP_SERVO_TIMEOUT_MS);
}

esp_err_t bsp_servo_set_openloop(bsp_servo_id_t id, int16_t duty)
{
    if (!id_ok(id)) return ESP_ERR_INVALID_ARG;

    if (duty >  BSP_SERVO_DUTY_MAX) duty =  BSP_SERVO_DUTY_MAX;
    if (duty < -BSP_SERVO_DUTY_MAX) duty = -BSP_SERVO_DUTY_MAX;

    uint8_t d[2] = {
        (uint8_t)((uint16_t)duty & 0xFF),           /* 小端：低字节在前 */
        (uint8_t)(((uint16_t)duty >> 8) & 0xFF),
    };
    return bsp_i2c_write_reg(BSP_I2C_ADDR_PY32,
                             (uint8_t)(BSP_SERVO_REG_OPENDUTY + (int)id * 2),
                             d, sizeof(d), BSP_SERVO_TIMEOUT_MS);
}

esp_err_t bsp_servo_set_opl_ms(uint8_t x100ms)
{
    return bsp_i2c_write_reg(BSP_I2C_ADDR_PY32, BSP_SERVO_REG_OPL_MS,
                             &x100ms, 1, BSP_SERVO_TIMEOUT_MS);
}

esp_err_t bsp_servo_clear_openloop(void)
{
    const uint8_t cmd = BSP_SERVO_CMD_CLEAR_OPL;
    return bsp_i2c_write_reg(BSP_I2C_ADDR_PY32, BSP_SERVO_REG_CMD,
                             &cmd, 1, BSP_SERVO_TIMEOUT_MS);
}

/* 整块读 5 路 int16（POS / DUTY 共用；10 字节一次事务，寄存器自动递增） */
static esp_err_t read_block_i16(uint8_t base_reg, int16_t out[BSP_SERVO_JOINT_NUM])
{
    uint8_t b[BSP_SERVO_JOINT_NUM * 2];
    esp_err_t err = bsp_i2c_read_reg(BSP_I2C_ADDR_PY32, base_reg, b, sizeof(b),
                                     BSP_SERVO_TIMEOUT_MS);
    if (err != ESP_OK) return err;

    for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
        out[i] = (int16_t)((uint16_t)b[i * 2] | ((uint16_t)b[i * 2 + 1] << 8));
    }
    return ESP_OK;
}

/* 整块读 5 路 uint16（ADCRAW） */
static esp_err_t read_block_u16(uint8_t base_reg, uint16_t out[BSP_SERVO_JOINT_NUM])
{
    uint8_t b[BSP_SERVO_JOINT_NUM * 2];
    esp_err_t err = bsp_i2c_read_reg(BSP_I2C_ADDR_PY32, base_reg, b, sizeof(b),
                                     BSP_SERVO_TIMEOUT_MS);
    if (err != ESP_OK) return err;

    for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
        out[i] = (uint16_t)((uint16_t)b[i * 2] | ((uint16_t)b[i * 2 + 1] << 8));
    }
    return ESP_OK;
}

esp_err_t bsp_servo_read_pos_all(int16_t pos[BSP_SERVO_JOINT_NUM])
{
    if (!pos) return ESP_ERR_INVALID_ARG;
    return read_block_i16(BSP_SERVO_REG_POS, pos);
}

esp_err_t bsp_servo_read_adcraw_all(uint16_t raw[BSP_SERVO_JOINT_NUM])
{
    if (!raw) return ESP_ERR_INVALID_ARG;
    return read_block_u16(BSP_SERVO_REG_ADCRAW, raw);
}

esp_err_t bsp_servo_read_duty_all(int16_t duty[BSP_SERVO_JOINT_NUM])
{
    if (!duty) return ESP_ERR_INVALID_ARG;
    return read_block_i16(BSP_SERVO_REG_DUTY, duty);
}

esp_err_t bsp_servo_read_duty(bsp_servo_id_t id, int16_t *duty)
{
    if (!duty || !id_ok(id)) return ESP_ERR_INVALID_ARG;

    uint16_t u = 0;
    esp_err_t err = read_u16(BSP_SERVO_REG_DUTY, id, &u);
    if (err == ESP_OK) *duty = (int16_t)u;
    return err;
}

/* ---------------- 逐关节标定 / 位置可信 / CMD2 ---------------- */

/* 标定 6 项的寄存器基址，顺序与 bsp_servo_cal_t 字段一一对应 */
static const uint8_t s_cal_reg[6] = {
    BSP_SERVO_REG_CAL_ADC_MIN, BSP_SERVO_REG_CAL_ADC_MAX,
    BSP_SERVO_REG_CAL_DEG_MIN, BSP_SERVO_REG_CAL_DEG_MAX,
    BSP_SERVO_REG_LIM_DEG_MIN, BSP_SERVO_REG_LIM_DEG_MAX,
};

static esp_err_t write_cal_u16(uint8_t base_reg, bsp_servo_id_t id, uint16_t v)
{
    const uint8_t d[2] = {
        (uint8_t)(v & 0xFF),                /* 小端：低字节在前 */
        (uint8_t)((v >> 8) & 0xFF),
    };
    return bsp_i2c_write_reg(BSP_I2C_ADDR_PY32,
                             (uint8_t)(base_reg + (int)id * 2),
                             d, sizeof(d), BSP_SERVO_TIMEOUT_MS);
}

esp_err_t bsp_servo_read_cal(bsp_servo_id_t id, bsp_servo_cal_t *cal)
{
    if (!cal || !id_ok(id)) return ESP_ERR_INVALID_ARG;

    uint16_t v[6] = {0};
    for (int i = 0; i < 6; i++) {
        esp_err_t err = read_u16(s_cal_reg[i], id, &v[i]);
        if (err != ESP_OK) return err;
    }

    cal->adc_min = v[0];
    cal->adc_max = v[1];
    cal->deg_min = (int16_t)v[2];
    cal->deg_max = (int16_t)v[3];
    cal->lim_min = (int16_t)v[4];
    cal->lim_max = (int16_t)v[5];
    return ESP_OK;
}

esp_err_t bsp_servo_write_cal(bsp_servo_id_t id, const bsp_servo_cal_t *cal)
{
    if (!cal || !id_ok(id)) return ESP_ERR_INVALID_ARG;

    const uint16_t v[6] = {
        cal->adc_min, cal->adc_max,
        (uint16_t)cal->deg_min, (uint16_t)cal->deg_max,
        (uint16_t)cal->lim_min, (uint16_t)cal->lim_max,
    };

    /* 6 组寄存器不连续，只能一项一次事务。从机侧每收到 2 字节就落到 s_cal_*[]，
       所以中途失败会留下"部分更新"——调用方（NVS 下发流程）应把它当作整体失败，
       重新写一遍即可（写是幂等的）。 */
    for (int i = 0; i < 6; i++) {
        esp_err_t err = write_cal_u16(s_cal_reg[i], id, v[i]);
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}

esp_err_t bsp_servo_read_cal_flags(uint8_t *flags)
{
    if (!flags) return ESP_ERR_INVALID_ARG;
    return bsp_i2c_read_reg(BSP_I2C_ADDR_PY32, BSP_SERVO_REG_CAL_FLAGS,
                            flags, 1, BSP_SERVO_TIMEOUT_MS);
}

esp_err_t bsp_servo_set_cal_flags(uint8_t flags)
{
    const uint8_t v = (uint8_t)(flags & (uint8_t)((1u << BSP_SERVO_JOINT_NUM) - 1u));
    return bsp_i2c_write_reg(BSP_I2C_ADDR_PY32, BSP_SERVO_REG_CAL_FLAGS,
                             &v, 1, BSP_SERVO_TIMEOUT_MS);
}

esp_err_t bsp_servo_read_pos_valid(uint8_t *bits)
{
    if (!bits) return ESP_ERR_INVALID_ARG;
    return bsp_i2c_read_reg(BSP_I2C_ADDR_PY32, BSP_SERVO_REG_POS_VALID,
                            bits, 1, BSP_SERVO_TIMEOUT_MS);
}

esp_err_t bsp_servo_cmd2(uint8_t bits)
{
    /* 从机在 I2C 中断里只记请求、由主循环执行（RESYNC 要重读 ADC），
       所以写完立即返回，效果在下一个 2ms 节拍生效。 */
    return bsp_i2c_write_reg(BSP_I2C_ADDR_PY32, BSP_SERVO_REG_CMD2,
                             &bits, 1, BSP_SERVO_TIMEOUT_MS);
}

/* ==================== 事件中断（INT @ IO40） ====================
 *
 * 链路：从机 PY32 PA5（开漏、低有效）→ 本板 IO40（内部上拉 + 下降沿中断）
 *       → 信号量 → app_servo 的事件任务 → 读 0xCD / 清 0xCE
 *
 * ★为什么用信号量而不是在 ISR 里读 I2C：I2C 事务会阻塞（最长 100ms），
 *   绝不能放在 ISR 里；ISR 只做"给一次信号"。
 * ★为什么要 xSemaphoreTake(0) 清一次：从机的 INITED 事件在很早就可能拉低过线，
 *   开始监听时信号量里可能已经有残留，不清会让任务误以为"刚来事件"。
 */
static SemaphoreHandle_t s_int_sem;
static bool              s_int_started;

static void IRAM_ATTR servo_int_isr(void *arg)
{
    (void)arg;
    BaseType_t hp = pdFALSE;
    if (s_int_sem) {
        xSemaphoreGiveFromISR(s_int_sem, &hp);
    }
    if (hp == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

esp_err_t bsp_servo_int_start(void)
{
    if (s_int_started) return ESP_OK;

    if (s_int_sem == NULL) {
        s_int_sem = xSemaphoreCreateBinary();
        if (s_int_sem == NULL) {
            ESP_LOGE(TAG, "INT 信号量创建失败");
            return ESP_ERR_NO_MEM;
        }
    }

    /* ★内部上拉：本板 IO40 没有外部上拉，而从机是【开漏】输出 ——
       没有上拉这根线就是浮空的，既读不到高电平也产生不了下降沿。
       45kΩ 弱上拉配 73µA 的拉低电流足够，代价是边沿慢、抗噪差（见头文件说明）。 */
    const gpio_config_t io = {
        .pin_bit_mask = (1ULL << BSP_SERVO_INT),
        .mode         = GPIO_MODE_INPUT,
        /* ★必须是 GPIO_PULLUP_ENABLE（gpio_pullup_t）。
           写成 GPIO_PULLUP_ONLY 是另一个枚举（gpio_pull_mode_t），它的值 0
           等于 GPIO_PULLUP_DISABLE —— 编译不报错，但上拉根本没开，
           于是这根开漏线永远浮空、一次中断都不会来。 */
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_NEGEDGE,      /* 低有效：从机拉低那一刻 */
    };
    esp_err_t err = gpio_config(&io);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "INT 引脚配置失败: %s", esp_err_to_name(err));
        return err;
    }

    /* 别的驱动（触摸/按键）可能已经装过 ISR 服务：ESP_ERR_INVALID_STATE 视为正常 */
    err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "GPIO ISR 服务安装失败: %s", esp_err_to_name(err));
        return err;
    }

    err = gpio_isr_handler_add(BSP_SERVO_INT, servo_int_isr, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "INT 中断挂接失败: %s", esp_err_to_name(err));
        return err;
    }

    (void)xSemaphoreTake(s_int_sem, 0);    /* 丢掉"开始监听"之前可能残留的信号 */
    s_int_started = true;

    ESP_LOGI(TAG, "事件中断已启用（IO%d，内部上拉，下降沿）", (int)BSP_SERVO_INT);
    return ESP_OK;
}

bool bsp_servo_int_wait(uint32_t timeout_ms)
{
    if (s_int_sem == NULL) return false;
    return xSemaphoreTake(s_int_sem, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

esp_err_t bsp_servo_read_int_reason(uint8_t *bits)
{
    if (!bits) return ESP_ERR_INVALID_ARG;
    return bsp_i2c_read_reg(BSP_I2C_ADDR_PY32, BSP_SERVO_REG_INT_REASON,
                            bits, 1, BSP_SERVO_TIMEOUT_MS);
}

esp_err_t bsp_servo_clear_int(uint8_t bits)
{
    if (bits == 0) return ESP_OK;     /* 空写没有意义，还会白占一次事务 */
    return bsp_i2c_write_reg(BSP_I2C_ADDR_PY32, BSP_SERVO_REG_INT_CLEAR,
                             &bits, 1, BSP_SERVO_TIMEOUT_MS);
}

esp_err_t bsp_servo_read_int_cfg(uint8_t *mask)
{
    if (!mask) return ESP_ERR_INVALID_ARG;
    return bsp_i2c_read_reg(BSP_I2C_ADDR_PY32, BSP_SERVO_REG_INT_CFG,
                            mask, 1, BSP_SERVO_TIMEOUT_MS);
}

esp_err_t bsp_servo_set_int_cfg(uint8_t mask)
{
    return bsp_i2c_write_reg(BSP_I2C_ADDR_PY32, BSP_SERVO_REG_INT_CFG,
                             &mask, 1, BSP_SERVO_TIMEOUT_MS);
}

bool bsp_servo_int_asserted(void)
{
    /* 低有效 + 开漏：0 = 从机正在把线拉低（还有未清的事件） */
    return gpio_get_level(BSP_SERVO_INT) == 0;
}

/* ==================== 从机硬复位（IO41 → PY32 NRST） ====================
 *
 * 为什么用【开漏】：这根线直连 PY32 的 NRST，那一端本来就有上拉（PY32 内部）。
 *   我们只负责"拉低"，绝不去主动驱高 —— 万一将来板上加了外部复位源或调试器
 *   复位脚，推挽输出会跟它对着干。
 * 为什么开【内部上拉】：释放后立刻回到高电平，不留浮空窗口；与 NRST 自带的上拉
 *   并联只会让上升沿更快，没有副作用。
 */
static bool s_rst_started;

esp_err_t bsp_servo_reset_start(void)
{
    if (s_rst_started) return ESP_OK;

    /* ★先把输出锁存器写成"释放"（1 = 高阻）再切模式：
       复位值是 0，开漏下那就是"一直把 NRST 拉着"—— 从机会永远起不来。 */
    gpio_set_level(BSP_SERVO_RST, 1);

    const gpio_config_t io = {
        .pin_bit_mask = (1ULL << BSP_SERVO_RST),
        .mode         = GPIO_MODE_OUTPUT_OD,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&io);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NRST 复位脚(IO%d)配置失败: %s", (int)BSP_SERVO_RST, esp_err_to_name(err));
        return err;
    }

    gpio_set_level(BSP_SERVO_RST, 1);       /* 二次确保释放 */
    s_rst_started = true;
    return ESP_OK;
}

esp_err_t bsp_servo_reset_pulse(uint32_t low_ms)
{
    esp_err_t err = bsp_servo_reset_start();
    if (err != ESP_OK) return err;

    /* 复位一开始就把从机记为离线：后面任何一次 I2C 访问都不该再发出去 */
    bsp_servo_mark_offline();

    gpio_set_level(BSP_SERVO_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(low_ms));
    gpio_set_level(BSP_SERVO_RST, 1);

    ESP_LOGW(TAG, "已脉冲复位从机（IO%d 拉低 %ums → PY32 NRST）",
             (int)BSP_SERVO_RST, (unsigned)low_ms);
    return ESP_OK;
}
