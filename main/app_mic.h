#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 麦克风应用层（数据源：I2S1 ← ZTS6672 ×2，见 bsp_audio.h）
 *
 * 分工：
 *   bsp_audio 只负责"把 PCM 读出来"（含 24→16bit 的右移标定）；
 *   本模块负责"读出来的东西是什么意思"，给出三个结论：
 *     · 电平表（每声道 RMS / 峰值，dBFS）—— 判"麦响不响、左右一不一致"
 *     · VAD（带迟滞的能量判决）        —— 判"现在是不是有人在说话"
 *     · DOA（声源方位角）              —— 供"转头看谁在说话"用（方案 §4）
 *
 * ★为什么这里不做 FFT（方案 §4.5 给的是 GCC-PHAT 频域骨架）：
 *   两耳间距 10cm 的空间混叠上限是 f_alias = c/(2d) = 1715Hz，方案对它的
 *   第一条对策就是"把判决权重压在无混叠频段"。既然本来就要限带，
 *   那就不必为了"白化"再引入一次 FFT：把两路都限带到 1.7kHz 以下再做
 *   【时域互相关】，结论等价，而 512 点 / ±8 个时延的规模只有约 30k 次乘加
 *   （31 帧/秒 ≈ 1 Mops），对 S3 可以忽略，也省掉一个组件依赖。
 *   等接入 ESP-SR（它自带 FFT/AFE）后，这里再换成频域实现即可，
 *   对外接口（app_mic_get_stats）不用动。
 *
 * ★角度约定（与 §4.2 的 τ = d·cosθ/c 一致）：
 *       90° = 正前方（broadside，分辨率最优区间）
 *      <90° = 声源偏【左】    >90° = 偏【右】    0°/180° = 正左 / 正右
 *   若实测左右相反（两耳的 L/R 跳线焊反，方案 §4.3 ③，现象是"转头转反"），
 *   不要改硬件 —— 把 app_config.h 的 APP_MIC_DOA_MIRROR 置 1，
 *   或运行期调 app_mic_set_doa_mirror(true)。
 */

/* 状态快照：一次性取走整组数，避免使用方读到"半新半旧"的混合值 */
typedef struct {
    bool     running;       /* 采集任务是否在跑 */
    bool     inited;        /* I2S1 是否打开成功（false = 麦不可用，查接线） */
    uint8_t  mic_shift;     /* 当前 24→16bit 右移量（bsp_audio 的标定值） */

    float    rms_l_db;      /* 平滑后的 RMS 电平（dBFS，0 = 满量程） */
    float    rms_r_db;
    float    peak_l_db;     /* 峰值保持（每块自动衰减一点） */
    float    peak_r_db;
    uint8_t  level_l_pct;   /* 0..100（-60dBFS → 0%，0dBFS → 100%），给界面画条 */
    uint8_t  level_r_pct;
    uint8_t  clip_pct_l;    /* 本块削顶比例（%）：>0 说明移位量偏小、放大过头 */
    uint8_t  clip_pct_r;

    bool     voice;         /* VAD：当前是否判定有人在说话 */
    uint32_t voice_ms;      /* 本次语音已持续毫秒数（未说话为 0） */

    bool     doa_valid;     /* doa_deg 是否可用（相关度够高才算） */
    float    doa_deg;       /* 0..180，见上面的角度约定 */
    uint32_t doa_frames;    /* 累计算出有效角度的帧数（判断"到底有没有在工作"） */

    uint32_t blocks;        /* 累计处理的块数。★一直为 0 ⇒ 一帧都没读到，
                               大概率是 ZTS6672 的 SCK/WS/SD 或 L/R 跳线 */
} app_mic_stats_t;

/* 启动采集任务（幂等）。
   ★缺件容错：I2S1 打不开或没有麦时只告警并降级返回 ESP_OK ——
     与 app_als 一样，绝不因为一个外设缺件而挡住开机。 */
esp_err_t app_mic_start(void);

/* 暂停 / 继续采集（任务不销毁，恢复后继续）。用于省电或"要录音了先让路" */
void app_mic_pause(void);
void app_mic_resume(void);
bool app_mic_is_running(void);

/* 取状态快照（任意任务可调；内部加锁拷贝） */
void app_mic_get_stats(app_mic_stats_t *out);

/* 清峰值保持 */
void app_mic_clear_peak(void);

/* ---------------- 运行期标定（都不落 NVS，掉电回默认） ---------------- */

void  app_mic_set_vad_dbfs(float db);     /* VAD 门限 */
float app_mic_get_vad_dbfs(void);

void  app_mic_set_doa_mirror(bool mirror);/* 左右互换 */
bool  app_mic_get_doa_mirror(void);

void  app_mic_set_mic_dist(float meters); /* 两耳间距（米） */
float app_mic_get_mic_dist(void);

/* 方位角 → "LEFT" / "FRONT" / "RIGHT"（界面与 CLI 共用同一判据，
   免得两处阈值不一致，屏幕上写 LEFT、串口里写 RIGHT） */
const char *app_mic_doa_side_str(float deg);

#ifdef __cplusplus
}
#endif
