#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "bsp_audio.h"

#include "app_config.h"
#include "app_mic.h"

static const char *TAG = "mic";

/*
 * 帧长：512 帧 @16kHz = 32ms —— 与方案 §4.5 的 N=512 一致。
 * 再长则"一句话里角度变了好几次"会被平均掉；再短则相关峰不稳。
 */
#define MIC_BLOCK_FRAMES   512
#define MIC_STACK          4096
#define MIC_PRIO           4        /* 与 UI 同级：绝大部分时间阻塞在 I2S 读上 */
#define MIC_READ_TIMEOUT   200

/* ±8 个采样点 ≈ ±500µs，已覆盖 τ_max = d/c = 0.10/343 = 292µs（4.7 点）并留余量 */
#define MIC_MAX_LAG        8

/* 限带低通（两极点，-3dB 约 1.6kHz）。★空间混叠上限 1715Hz（10cm 间距，
   方案 §4.3 ①）—— 把相关运算压在这个频率以下，正是那条"频域加权"对策的
   时域等价做法：超过 1715Hz 的能量本来就会给出错误的角度，直接不让它参与。 */
#define MIC_LPF_A          0.47f

/* 相关峰归一化系数门限：太低说明这两路根本不是同一个声音（噪声/没说话），
   此时算出来的角度纯属随机数，宁可判"无效" */
#define MIC_CC_MIN         0.30f

/* 角度中值滤波窗口（方案 §4.5 ②：多帧中值 + 滑动平均） */
#define MIC_ANGLE_HIST     5

#define MIC_DB_FLOOR       (-90.0f)
#define MIC_LEVEL_FLOOR_DB (-60.0f)   /* 电平条 0% 对应的值 */

static volatile bool s_running;
static volatile bool s_inited;
static bool          s_task_up;

static int16_t s_l[MIC_BLOCK_FRAMES];
static int16_t s_r[MIC_BLOCK_FRAMES];
static int     s_ang_n;                             /* 角度中值窗口里的有效个数 */

#if APP_MIC_DOA_ENABLE
static float   s_hl[MIC_BLOCK_FRAMES];              /* 去均值 + 限带后的左路 */
static float   s_hr[MIC_BLOCK_FRAMES];
static float   s_cc[2 * MIC_MAX_LAG + 1];           /* 互相关，下标 0 → lag=-MAX_LAG */
static float   s_ang[MIC_ANGLE_HIST];
#endif

static portMUX_TYPE    s_lock = portMUX_INITIALIZER_UNLOCKED;
static app_mic_stats_t s_st;                        /* 受 s_lock 保护 */

static float s_vad_db = APP_MIC_VAD_DBFS;
static float s_dist_m = APP_MIC_MIC_DIST_M;
static bool  s_mirror = (APP_MIC_DOA_MIRROR != 0);

/* ==================== 小工具 ==================== */

/* 均方值(LSB²) → dBFS。低于 1 个 LSB 直接判静音，免得出 log(0) 或刷出 -140dB */
static float dbfs_from_msq(double msq)
{
    if (msq < 1.0) return MIC_DB_FLOOR;
    float db = 10.0f * log10f((float)(msq / (32768.0 * 32768.0)));
    return (db < MIC_DB_FLOOR) ? MIC_DB_FLOOR : db;
}

/* dBFS → 0..100（给电平条） */
static uint8_t pct_from_db(float db)
{
    if (db <= MIC_LEVEL_FLOOR_DB) return 0;
    if (db >= 0.0f) return 100;
    return (uint8_t)((db - MIC_LEVEL_FLOOR_DB) * 100.0f /
                     (0.0f - MIC_LEVEL_FLOOR_DB) + 0.5f);
}

#if APP_MIC_DOA_ENABLE
/* 5 个数的中位数（插入排序；n 很小，不值得上快排） */
static float median_of(const float *v, int n)
{
    float t[MIC_ANGLE_HIST];
    memcpy(t, v, sizeof(float) * (size_t)n);

    for (int i = 1; i < n; i++) {
        const float x = t[i];
        int j = i - 1;
        while (j >= 0 && t[j] > x) { t[j + 1] = t[j]; j--; }
        t[j + 1] = x;
    }
    return t[n / 2];
}
#endif  /* APP_MIC_DOA_ENABLE */

const char *app_mic_doa_side_str(float deg)
{
    if (deg < 90.0f - APP_MIC_FRONT_TOL_DEG) return "LEFT";
    if (deg > 90.0f + APP_MIC_FRONT_TOL_DEG) return "RIGHT";
    return "FRONT";
}

/* ==================== DOA：时域互相关 ==================== */

#if APP_MIC_DOA_ENABLE

/*
 * r[k] = Σ l[i]·r[i+k] / √(Σl²·Σr²)   （归一化互相关系数，-1..1）
 * 约定：k > 0 ⇒ 右路滞后 ⇒ 声源偏【左】（右耳离得远，声音到得晚）。
 *
 * 返回 true 表示这一帧的角度可用（相关峰够强）。
 */
static bool doa_from_block(const float *l, const float *r, size_t n, float *out_deg)
{
    int   best   = 0;
    float best_v = -2.0f;

    for (int k = -MIC_MAX_LAG; k <= MIC_MAX_LAG; k++) {
        /* 只累加两路都有效的重叠区（否则"补零"会把相关值拉低） */
        const size_t i0 = (k > 0) ? 0u : (size_t)(-k);
        const size_t i1 = (k > 0) ? (n - (size_t)k) : n;

        float cc = 0.0f;
        if (i1 > i0) {
            double sl = 0, sr = 0, sc = 0;
            for (size_t i = i0; i < i1; i++) {
                const double a = l[i], b = r[i + k];
                sl += a * a;
                sr += b * b;
                sc += a * b;
            }
            const double den = sqrt(sl * sr);
            if (den > 1e-6) cc = (float)(sc / den);
        }
        s_cc[k + MIC_MAX_LAG] = cc;
        if (cc > best_v) { best_v = cc; best = k; }
    }

    if (best_v < MIC_CC_MIN) return false;

    /* 峰值处抛物线插值：整数时延的分辨率只有 ±12°，
       插值到亚采样才够方案要求的 ±8°（§4.2） */
    float lagf = (float)best;
    if (best > -MIC_MAX_LAG && best < MIC_MAX_LAG) {
        const float y0 = s_cc[best - 1 + MIC_MAX_LAG];
        const float y1 = s_cc[best     + MIC_MAX_LAG];
        const float y2 = s_cc[best + 1 + MIC_MAX_LAG];
        const float den = y0 - 2.0f * y1 + y2;
        if (fabsf(den) > 1e-6f) {
            float d = 0.5f * (y0 - y2) / den;
            if (d >  1.0f) d =  1.0f;
            if (d < -1.0f) d = -1.0f;
            lagf += d;
        }
    }

    /* 时延 → 角度：τ = d·cosθ/c ⇒ θ = acos(τ·c/d)，0°=正左 90°=正前 180°=正右 */
    const float tau = lagf / (float)BSP_AUDIO_SAMPLE_RATE;
    float cs = tau * 343.0f / ((s_dist_m > 0.001f) ? s_dist_m : 0.001f);
    if (cs >  1.0f) cs =  1.0f;
    if (cs < -1.0f) cs = -1.0f;

    float deg = acosf(cs) * 180.0f / (float)M_PI;
    if (s_mirror) deg = 180.0f - deg;      /* L/R 跳线焊反时用这个，别改线 */

    *out_deg = deg;
    return true;
}

#endif  /* APP_MIC_DOA_ENABLE */

/* ==================== 采集任务 ==================== */

static void mic_task(void *arg)
{
    (void)arg;

    float lpf1_l = 0, lpf2_l = 0;          /* 两级低通状态 */
    float lpf1_r = 0, lpf2_r = 0;

    float rms_l = MIC_DB_FLOOR, rms_r = MIC_DB_FLOOR;
    float pk_l  = MIC_DB_FLOOR, pk_r  = MIC_DB_FLOOR;

    bool     voice    = false;
    int      on_cnt   = 0, off_cnt = 0;
    uint32_t voice_ms = 0, blocks = 0, doa_frames = 0;

    while (1) {
        if (!s_running) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        /* ---- 1. 读一整块（32ms） ---- */
        size_t    got = 0;
        esp_err_t err = bsp_audio_read_stereo(s_l, s_r, MIC_BLOCK_FRAMES, &got,
                                              MIC_READ_TIMEOUT);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "读麦克风失败：%s", esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(100));     /* 别把日志刷爆 */
            continue;
        }
        if (got == 0) continue;

        blocks++;

        /* ---- 2. 电平：用【原始】PCM 算，限带只服务于 DOA ---- */
        double acc_l = 0, acc_r = 0;
        uint32_t clip_l = 0, clip_r = 0;
        for (size_t i = 0; i < got; i++) {
            const int32_t vl = s_l[i], vr = s_r[i];
            acc_l += (double)vl * vl;
            acc_r += (double)vr * vr;
            if (vl >= 32767 || vl <= -32768) clip_l++;
            if (vr >= 32767 || vr <= -32768) clip_r++;
        }

        const float nl = dbfs_from_msq(acc_l / (double)got);
        const float nr = dbfs_from_msq(acc_r / (double)got);

        /* 快起慢落：说话的起始段要立刻看到，收尾不要"抖" */
        rms_l = (nl > rms_l) ? (rms_l * 0.25f + nl * 0.75f)
                             : (rms_l * 0.85f + nl * 0.15f);
        rms_r = (nr > rms_r) ? (rms_r * 0.25f + nr * 0.75f)
                             : (rms_r * 0.85f + nr * 0.15f);

        /* 峰值保持：每块掉 1.5dB（约 47dB/s），够看清"刚才最响到过多少" */
        pk_l = (nl > pk_l - 1.5f) ? nl : (pk_l - 1.5f);
        pk_r = (nr > pk_r - 1.5f) ? nr : (pk_r - 1.5f);

        /* ---- 3. VAD：带迟滞的能量判决（取两路里更响的那路） ---- */
        const float loud = (rms_l > rms_r) ? rms_l : rms_r;
        if (!voice) {
            if (loud > s_vad_db) {
                if (++on_cnt >= 2) { voice = true; voice_ms = 0; off_cnt = 0; }
            } else {
                on_cnt = 0;
            }
        } else {
            voice_ms += (uint32_t)((uint64_t)got * 1000u / BSP_AUDIO_SAMPLE_RATE);
            if (loud < s_vad_db - APP_MIC_VAD_HYST_DB) {
                if (++off_cnt >= 5) { voice = false; on_cnt = 0; }
            } else {
                off_cnt = 0;
            }
        }

        /* ---- 4. DOA：去均值 + 限带 + 互相关（只在说话时算，省 CPU） ---- */
        bool  doa_ok  = false;
        float doa_deg = 0.0f;

#if APP_MIC_DOA_ENABLE
        if (voice) {
            double sl = 0, sr = 0;
            for (size_t i = 0; i < got; i++) { sl += s_l[i]; sr += s_r[i]; }
            const float ml = (float)(sl / (double)got);
            const float mr = (float)(sr / (double)got);

            for (size_t i = 0; i < got; i++) {
                const float xl = (float)s_l[i] - ml;
                const float xr = (float)s_r[i] - mr;

                lpf1_l += MIC_LPF_A * (xl - lpf1_l);
                lpf2_l += MIC_LPF_A * (lpf1_l - lpf2_l);
                s_hl[i] = lpf2_l;

                lpf1_r += MIC_LPF_A * (xr - lpf1_r);
                lpf2_r += MIC_LPF_A * (lpf1_r - lpf2_r);
                s_hr[i] = lpf2_r;
            }

            float raw = 0.0f;
            if (doa_from_block(s_hl, s_hr, got, &raw)) {
                if (s_ang_n < MIC_ANGLE_HIST) {
                    s_ang[s_ang_n++] = raw;
                } else {
                    memmove(s_ang, s_ang + 1, sizeof(float) * (MIC_ANGLE_HIST - 1));
                    s_ang[MIC_ANGLE_HIST - 1] = raw;
                }
                doa_deg  = median_of(s_ang, s_ang_n);
                doa_ok   = true;
                doa_frames++;
            }
        } else {
            /* 静音段把历史清掉：否则下一次开口的头几帧会被"上一个人的角度"污染 */
            s_ang_n = 0;
        }
#else
        (void)lpf1_l; (void)lpf2_l; (void)lpf1_r; (void)lpf2_r;
#endif

        /* ---- 5. 发布快照 ---- */
        portENTER_CRITICAL(&s_lock);
        s_st.inited      = true;
        s_st.mic_shift   = bsp_audio_get_mic_shift();
        s_st.rms_l_db    = rms_l;
        s_st.rms_r_db    = rms_r;
        s_st.peak_l_db   = pk_l;
        s_st.peak_r_db   = pk_r;
        s_st.level_l_pct = pct_from_db(rms_l);
        s_st.level_r_pct = pct_from_db(rms_r);
        s_st.clip_pct_l  = (uint8_t)(clip_l * 100u / (unsigned)got);
        s_st.clip_pct_r  = (uint8_t)(clip_r * 100u / (unsigned)got);
        s_st.voice       = voice;
        s_st.voice_ms    = voice ? voice_ms : 0;
        s_st.doa_valid   = doa_ok;
        s_st.doa_deg     = doa_deg;
        s_st.doa_frames  = doa_frames;
        s_st.blocks      = blocks;
        portEXIT_CRITICAL(&s_lock);
    }
}

/* ==================== 对外的开关与标定 ==================== */

esp_err_t app_mic_start(void)
{
    if (s_task_up) { s_running = true; return ESP_OK; }

#if !APP_MIC_ENABLE
    ESP_LOGI(TAG, "麦克风应用层已关闭（APP_MIC_ENABLE=0）");
    return ESP_OK;
#else
    memset(&s_st, 0, sizeof(s_st));
    s_st.mic_shift = bsp_audio_get_mic_shift();
    s_ang_n = 0;

    /* 缺件容错：I2S1 打不开就降级（和 app_als 一个风格） */
    if (bsp_audio_in_init() != ESP_OK) {
        ESP_LOGW(TAG, "I2S1 打不开 → 麦克风功能降级（电平/VAD/DOA 全部不可用）");
        return ESP_OK;
    }
    s_inited = true;

    s_running = true;
    if (xTaskCreate(mic_task, "task_mic", MIC_STACK, NULL, MIC_PRIO, NULL) != pdPASS) {
        s_running = false;
        ESP_LOGE(TAG, "麦克风任务创建失败");
        return ESP_ERR_NO_MEM;
    }
    s_task_up = true;

    portENTER_CRITICAL(&s_lock);
    s_st.running = true;
    s_st.inited  = true;
    portEXIT_CRITICAL(&s_lock);

    ESP_LOGI(TAG, "麦克风已启动：%dHz 双声道 32ms/块，VAD 门限 %.1f dBFS（迟滞 %.1f），"
                  "两耳间距 %.3f m%s",
             BSP_AUDIO_SAMPLE_RATE, (double)s_vad_db, (double)APP_MIC_VAD_HYST_DB,
             (double)s_dist_m, s_mirror ? "（左右已镜像）" : "");
    ESP_LOGI(TAG, "★若 `mic st` 里 blocks 一直是 0：先查 ZTS6672 的 SCK/WS/SD 与 L/R 跳线");
    return ESP_OK;
#endif
}

void app_mic_pause(void)
{
    if (!s_running) return;
    s_running = false;
    portENTER_CRITICAL(&s_lock);
    s_st.running = false;
    portEXIT_CRITICAL(&s_lock);
    ESP_LOGI(TAG, "麦克风采集已暂停");
}

void app_mic_resume(void)
{
    if (!s_task_up || s_running) return;

    /* 暂停期间 I2S 时钟没停，DMA 里积了约 100ms 的旧数据 ——
       恢复后的头几块是"过去的声音"，会把角度中值窗口污染掉，先清空 */
    s_ang_n  = 0;
    s_running = true;

    portENTER_CRITICAL(&s_lock);
    s_st.running = true;
    portEXIT_CRITICAL(&s_lock);
    ESP_LOGI(TAG, "麦克风采集已恢复");
}

bool app_mic_is_running(void)
{
    return s_running && s_inited;
}

void app_mic_get_stats(app_mic_stats_t *out)
{
    if (!out) return;
    portENTER_CRITICAL(&s_lock);
    *out = s_st;
    portEXIT_CRITICAL(&s_lock);
}

void app_mic_clear_peak(void)
{
    portENTER_CRITICAL(&s_lock);
    s_st.peak_l_db = MIC_DB_FLOOR;
    s_st.peak_r_db = MIC_DB_FLOOR;
    portEXIT_CRITICAL(&s_lock);
}

void app_mic_set_vad_dbfs(float db)
{
    if (db > -6.0f)  db = -6.0f;       /* 再高就等于永远听不见 */
    if (db < -80.0f) db = -80.0f;
    s_vad_db = db;
    ESP_LOGI(TAG, "VAD 门限 → %.1f dBFS", (double)db);
}

float app_mic_get_vad_dbfs(void) { return s_vad_db; }

void app_mic_set_doa_mirror(bool mirror)
{
    s_mirror = mirror;
    s_ang_n  = 0;
    ESP_LOGI(TAG, "DOA 左右镜像 → %s", mirror ? "开（0/180 互换）" : "关");
}

bool app_mic_get_doa_mirror(void) { return s_mirror; }

void app_mic_set_mic_dist(float meters)
{
    if (meters < 0.01f) meters = 0.01f;
    if (meters > 0.50f) meters = 0.50f;
    s_dist_m = meters;
    s_ang_n  = 0;
    ESP_LOGI(TAG, "两耳间距 → %.3f m", (double)meters);
}

float app_mic_get_mic_dist(void) { return s_dist_m; }
