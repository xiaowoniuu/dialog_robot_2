#pragma once

/*
 * I2C0 共享总线（唯一真源）
 *
 *   从机：FT5426 触摸 0x38 / BH1750 光感 0x23 / INA226 电量 0x41 / PY32 舵机板 0x10
 *   引脚：SCL=IO17, SDA=IO18（见 bsp_pins.h）
 *   速率：100kHz —— 总线跨板、线较长，先求稳；确认无误后可试 400kHz
 *   上拉：全总线仅 M1 一处 4.7k↑3V3，因此 enable_internal_pullup 必须关闭
 *
 * 多任务约定：多个驱动的读写序列可能交错，所有事务经内部互斥锁串行化；
 * 需要"读-改-写"原子性时（例如 PY32 的目标角度下发），用 bsp_i2c_lock() 包住整段。
 *
 * 说明：本组件使用 IDF 6.0 的新 I2C 主机驱动（driver/i2c_master.h）。
 *       参考工程（桌面机器人）用的是 legacy i2c_cmd_link_* API —— 该 API 在 v6.0
 *       已标记 EOL、计划 v7.0 移除，故此处直接改用新 API。
 */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_I2C_PORT        I2C_NUM_0
#define BSP_I2C_ADDR_FT5426 0x38
#define BSP_I2C_ADDR_BH1750 0x23
#define BSP_I2C_ADDR_PY32   0x10
/* ★v2：0x41（INA226 电量计）已随电池方案一起删除 —— 这条 I2C0 上现在只有
 *   触摸 0x38 / 光感 0x23 / 舵机板 0x10 三个从机。 */

/* 创建总线（幂等：重复调用直接返回 ESP_OK） */
esp_err_t bsp_i2c_init(void);

/* 总线句柄（懒创建从机设备时用；一般不需要直接使用） */
void *bsp_i2c_bus_handle(void);

/* 整段事务互斥。★是【递归锁】：同一任务可以重复进入，跨任务仍然互斥。
 * 为什么要递归：休眠/唤醒握手必须在"整段流程"外面持锁
 *   （CMD_SLEEP → 静默窗口 → probe 确认 → 才允许断电/上电），
 *   而内部的 bsp_i2c_write_reg / bsp_i2c_probe 自己也会取锁 ——
 *   用普通互斥锁会立刻自锁死。
 * 用法：bool ok = bsp_i2c_lock(ms); ...; if (ok) bsp_i2c_unlock();
 *       超时返回 false 时【不要】解锁。 */
bool bsp_i2c_lock(uint32_t timeout_ms);
void bsp_i2c_unlock(void);

/* 便捷读写（内部自动加锁）。reg 为 8 位寄存器地址。 */
esp_err_t bsp_i2c_read_reg(uint8_t addr7, uint8_t reg,
                           uint8_t *buf, size_t len, uint32_t timeout_ms);
esp_err_t bsp_i2c_write_reg(uint8_t addr7, uint8_t reg,
                            const uint8_t *data, size_t len, uint32_t timeout_ms);
esp_err_t bsp_i2c_write(uint8_t addr7, const uint8_t *data, size_t len, uint32_t timeout_ms);
esp_err_t bsp_i2c_read(uint8_t addr7, uint8_t *buf, size_t len, uint32_t timeout_ms);

/* 地址探测（True = 有 ACK）。上电自检用。 */
bool bsp_i2c_probe(uint8_t addr7);

/* 总线恢复序列 = 把 SCL/SDA 从外设手里拿回来，手工发 9 个 SCL 脉冲
 * （8 个走完从机可能卡住的那一字节 + 1 个兜底），再补一个 STOP 让总线回空闲。
 * 用于两种场景：
 *   · 从机掉电时把 SDA 拉死 → 电源恢复后调一次；
 *   · 休眠唤醒 → 在"给从机上电之前"先调一次（此时从机仍是高阻，最安全）。
 * 注意：这不是重连从机，只复位主机侧状态机 + 释放被钳住的总线。
 * ★返回值现在有意义了：ESP_OK = 脉冲发完后 SCL/SDA 都回到高（总线真的空闲）；
 *   ESP_FAIL = 线还被从机钳着（主机侧救不了，必须让从机自己重挂 I2C）。
 *   以前只看 esp_err_t，"已复位"打了一堆而 probe 仍 timeout —— 就是缺这个校验。 */
esp_err_t bsp_i2c_recover(void);

#ifdef __cplusplus
}
#endif
