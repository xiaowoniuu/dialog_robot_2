#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 最小测试体：只做 I2S1 输入 + AFE(WakeNet) 创建与喂数据，其它一切不启动。
 *
 * 用途 —— 区分两种可能：
 *   · 成功（内部 RAM 从 164KB 抬到约 340KB）→ 正式固件里是【内部 RAM 不够】，
 *     方向是给语音腾内部内存（把别的模块挪到 PSRAM / 提前释放）；
 *   · 仍崩在 create_from_config() → 与我们的其它模块无关，
 *     是 esp-sr/esp-dl + 该唤醒词模型 + IDF 6.0.3 的组合问题。
 *
 * 开关：main/app_config.h 的 APP_TEST_VOICE_ONLY（1=只跑它）。内部死循环。
 */
void test_voice_only(void);

#ifdef __cplusplus
}
#endif
