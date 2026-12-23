/*
 * minimp3 的"实现单元"。
 *
 * minimp3 是单头文件库（CC0 / 公有领域，见 minimp3.h 顶部声明）：
 * 头文件里已经写好了声明，实现必须【只在一个 .c 里】展开一次，
 * 否则每个包含它的文件都会生成一份函数体，链接时重复定义。
 *
 * 为什么需要它：
 *   阿里云 TTS 的 pcm 输出是 16k/16bit = 32KB/s，弱网下喂不满就会"一卡一卡"；
 *   同一句话用 mp3 只有 32kbps ≈ 4KB/s（实测 9.8 秒音频 39KB），
 *   带宽要求直接降到 1/8。代价是要在设备上解一层码 —— 就是这个文件。
 *
 * ★默认输出是 int16（不要定义 MINIMP3_FLOAT_OUTPUT）：
 *   解码结果直接进 I2S，省掉一次浮点转定点。
 */

#define MINIMP3_IMPLEMENTATION
#include "minimp3.h"
