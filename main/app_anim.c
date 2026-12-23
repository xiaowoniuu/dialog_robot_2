/*
 * 示教录制 / 动画回放
 *
 * 核心难点不是录，而是【录的时候要让用户掰得动】：
 *   从机是位置闭环，只要"目标 ≠ 实际"就会出力。单纯 relax_all() 只把目标一次性
 *   同步到当前位置，手一掰位置变了、误差又出现，电机立刻跟你对抗。
 *   所以录制期间每帧都把目标重写成【刚读到的实际位置】——等效于"软伺服"：
 *   从机永远追着当前位置跑，误差≈0，输出≈0，手感是松弛的。
 *
 * 回放则相反：按录下来的时间轴逐帧把目标推过去。
 */

#include <string.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

#include "app_config.h"
#include "app_servo.h"
#include "app_anim.h"

static const char *TAG = "anim";

#define ANIM_NVS_NS   "anim"

typedef struct {
    int16_t  deg[BSP_SERVO_JOINT_NUM];
    uint16_t dt_ms;                 /* 距上一帧；首帧为 0 */
} anim_frame_t;

typedef struct {
    char     name[APP_ANIM_NAME_LEN];
    uint16_t frames;
    uint16_t duration_ms;
    uint8_t  loop;
    char     keyword[APP_ANIM_NAME_LEN];
} anim_meta_t;

/* 录制与回放共用这一块缓冲（省 7KB）：录完不保存就去播别的动画会被覆盖 */
static anim_frame_t s_frames[APP_ANIM_MAX_FRAMES];
static uint16_t     s_n;

static volatile bool s_rec_on;
static volatile bool s_play_on;
static volatile bool s_stop_req;
static TaskHandle_t  s_rec_task;
static TaskHandle_t  s_play_task;

static inline uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* 附加绑定（表情 + 应答话术）：★单独一套 key（x0..x7），不塞进 anim_meta_t。
 * 理由见 app_anim.h：meta_read() 用"长度必须完全相等"判断槽位是否存在，
 * 结构体加字段会让所有已录制的动画变成"不存在"。 */
typedef struct {
    uint8_t expr;                       /* face_expr_t；0xFF = 没绑 */
    uint8_t rsv;
    char    say[APP_ANIM_FX_SAY_LEN];   /* 空 = 没绑 */
} anim_fx_t;

#define ANIM_FX_NONE 0xFF

/* ---------------- 槽位 ---------------- */

static esp_err_t fx_read(int slot, anim_fx_t *f)
{
    if (slot < 0 || slot >= APP_ANIM_MAX_SLOTS || !f) return ESP_ERR_INVALID_ARG;
    memset(f, 0, sizeof(*f));
    f->expr = ANIM_FX_NONE;

    nvs_handle_t h;
    if (nvs_open(ANIM_NVS_NS, NVS_READONLY, &h) != ESP_OK) return ESP_ERR_NOT_FOUND;

    char k[4];
    snprintf(k, sizeof(k), "x%d", slot);

    size_t len = sizeof(*f);
    esp_err_t err = nvs_get_blob(h, k, f, &len);
    nvs_close(h);

    if (err != ESP_OK || len != sizeof(*f)) {
        memset(f, 0, sizeof(*f));
        f->expr = ANIM_FX_NONE;
        return ESP_ERR_NOT_FOUND;
    }
    f->say[sizeof(f->say) - 1] = '\0';  /* 坏数据兜底 */
    return ESP_OK;
}

static esp_err_t fx_write(int slot, const anim_fx_t *f)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(ANIM_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;

    char k[4];
    snprintf(k, sizeof(k), "x%d", slot);

    /* 两项都空 → 直接删掉这个 key，别在 24KB 的 NVS 里留垃圾 */
    if (f->expr == ANIM_FX_NONE && f->say[0] == '\0') {
        nvs_erase_key(h, k);
    } else {
        err = nvs_set_blob(h, k, f, sizeof(*f));
    }
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

static esp_err_t meta_read(int slot, anim_meta_t *m)
{
    if (slot < 0 || slot >= APP_ANIM_MAX_SLOTS || !m) return ESP_ERR_INVALID_ARG;

    nvs_handle_t h;
    if (nvs_open(ANIM_NVS_NS, NVS_READONLY, &h) != ESP_OK) return ESP_ERR_NOT_FOUND;

    char k[4];
    snprintf(k, sizeof(k), "m%d", slot);

    size_t len = sizeof(*m);
    esp_err_t err = nvs_get_blob(h, k, m, &len);
    nvs_close(h);

    if (err != ESP_OK || len != sizeof(*m)) return ESP_ERR_NOT_FOUND;
    return ESP_OK;
}

static int find_slot(const char *name)
{
    if (!name) return -1;
    for (int s = 0; s < APP_ANIM_MAX_SLOTS; s++) {
        anim_meta_t m;
        if (meta_read(s, &m) == ESP_OK && m.name[0] && strcmp(m.name, name) == 0) {
            return s;
        }
    }
    return -1;
}

static int empty_slot(void)
{
    for (int s = 0; s < APP_ANIM_MAX_SLOTS; s++) {
        anim_meta_t m;
        if (meta_read(s, &m) != ESP_OK || !m.name[0]) return s;
    }
    return -1;
}

/* ---------------- 录制 ---------------- */

static void anim_rec_task(void *arg)
{
    (void)arg;

    /* ★动作锁必须由"真正下发指令的这个任务"持有。
       原来是在 app_anim_record_start() 里取的（调用者通常是 CLI 或语音任务），
       而每帧的 app_servo_set_all() 在这里执行 —— s_motion 是【递归】锁，
       只对同一个任务可重入；跨任务取锁会等满 APP_SERVO_SET_LOCK_MS 再失败。
       后果：软伺服一次都没下发成功，每一帧都在"等锁 400ms → 超时 → 丢弃"，
       舵机目标停在松力瞬间的位置，手一掰就被顶回来 —— 这就是"录制时还有阻抗"。 */
    const bool locked = app_servo_motion_begin(APP_ANIM_LOCK_MS);
    if (!locked) {
        ESP_LOGW(TAG, "取动作锁超时 → 继续录制，但软伺服可能被别的动作打断");
    }

    TickType_t next = xTaskGetTickCount();
    uint32_t   prev = now_ms();

    while (s_rec_on) {
        int16_t pos[BSP_SERVO_JOINT_NUM];

        if (bsp_servo_read_pos_all(pos) == ESP_OK) {
            const uint32_t t = now_ms();

            if (s_n >= APP_ANIM_MAX_FRAMES) {
                ESP_LOGW(TAG, "缓冲满（%d 帧）→ 自动结束录制", APP_ANIM_MAX_FRAMES);
                s_rec_on = false;
                break;
            }

            anim_frame_t *f = &s_frames[s_n];
            memcpy(f->deg, pos, sizeof(f->deg));
            f->dt_ms = (s_n == 0) ? 0 : (uint16_t)(t - prev);
            prev = t;
            s_n++;

            /* ★软伺服：把目标写成"刚读到的位置"，误差≈0 → 从机不出力，手掰得动 */
            (void)app_servo_set_all(pos);
        }
        /* 读失败就跳过这一帧（保持时间连续性靠 prev 不更新） */

        next += pdMS_TO_TICKS(APP_ANIM_SAMPLE_MS);
        vTaskDelayUntil(&next, pdMS_TO_TICKS(APP_ANIM_SAMPLE_MS));
    }

    if (locked) app_servo_motion_end();

    ESP_LOGI(TAG, "录制结束：%u 帧", (unsigned)s_n);
    s_rec_task = NULL;
    vTaskDelete(NULL);
}

esp_err_t app_anim_record_start(void)
{
    if (s_rec_on) return ESP_ERR_INVALID_STATE;
    if (!app_servo_online()) return ESP_ERR_INVALID_STATE;
    if (s_play_on) {
        app_anim_stop();
        vTaskDelay(pdMS_TO_TICKS(60));
    }

    /* 先把 5 路目标同步到当前位置（不然后面第一帧就有大误差） */
    esp_err_t err = app_servo_relax_all();
    if (err != ESP_OK) return err;

    /* ★这里【不再】取动作锁：锁由 anim_rec_task 自己取（见该函数注释）。
       调用者取、另一个任务用，递归锁不会重入，等于软伺服全程失效。 */

    s_n        = 0;
    s_stop_req = false;
    s_rec_on   = true;

    if (xTaskCreate(anim_rec_task, "task_anim_rec", 3584, NULL, 4, &s_rec_task) != pdPASS) {
        s_rec_on = false;
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "录制开始：每 %dms 一帧，最多 %d 帧（%.0f 秒）—— 用手摆动机器人",
             APP_ANIM_SAMPLE_MS, APP_ANIM_MAX_FRAMES,
             (float)APP_ANIM_MAX_FRAMES * APP_ANIM_SAMPLE_MS / 1000.0f);
    return ESP_OK;
}

esp_err_t app_anim_record_stop(void)
{
    if (!s_rec_on) return ESP_ERR_INVALID_STATE;

    s_rec_on = false;
    /* 等录制任务退出，锁由它自己释放 —— 这里绝不能代劳：
       递归锁被非持有任务 give，会破坏内部计数，之后所有动作都取不到锁。 */
    for (int i = 0; i < 30 && s_rec_task; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return ESP_OK;
}

/* 清空录制缓冲。
 * ★为什么需要：s_n 是"缓冲区里录了多少帧"，和"存了几段动画"是两回事。
 *   保存或删除某一段动画都不会动 s_n，所以界面上会一直显示上次录的帧数。
 *   有了这条，用户想让计数归零就有明确的手段，而不是靠"再录一次"。 */
esp_err_t app_anim_record_clear(void)
{
    if (s_rec_on) return ESP_ERR_INVALID_STATE;   /* 录制中清会撕裂轨迹 */
    const uint16_t had = s_n;
    s_n = 0;
    if (had > 0) ESP_LOGI(TAG, "录制缓冲已清空（原有 %u 帧）", (unsigned)had);
    return ESP_OK;
}

bool app_anim_is_recording(void) { return s_rec_on; }

uint16_t app_anim_record_frames(void) { return s_n; }

uint16_t app_anim_record_ms(void)
{
    uint32_t sum = 0;
    for (uint16_t i = 0; i < s_n; i++) sum += s_frames[i].dt_ms;
    return (uint16_t)(sum > 0xFFFF ? 0xFFFF : sum);
}

esp_err_t app_anim_save(const char *name)
{
    if (!name || !name[0]) return ESP_ERR_INVALID_ARG;
    if (strlen(name) >= APP_ANIM_NAME_LEN) return ESP_ERR_INVALID_SIZE;
    if (s_rec_on) return ESP_ERR_INVALID_STATE;
    if (s_n < 2) return ESP_ERR_INVALID_STATE;

    int slot = find_slot(name);
    if (slot < 0) slot = empty_slot();
    if (slot < 0) {
        ESP_LOGW(TAG, "%d 个槽都满了，先 `svo anim del <名字>`", APP_ANIM_MAX_SLOTS);
        return ESP_ERR_NO_MEM;
    }

    anim_meta_t m;
    memset(&m, 0, sizeof(m));
    snprintf(m.name, sizeof(m.name), "%s", name);
    m.frames      = s_n;
    m.duration_ms = app_anim_record_ms();
    m.loop        = 1;

    /* 覆盖同名时保留原来的绑定词 */
    anim_meta_t old;
    if (meta_read(slot, &old) == ESP_OK && old.name[0] && strcmp(old.name, name) == 0) {
        memcpy(m.keyword, old.keyword, sizeof(m.keyword));
    }

    nvs_handle_t h;
    esp_err_t err = nvs_open(ANIM_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;

    char k[4];
    snprintf(k, sizeof(k), "a%d", slot);
    err = nvs_set_blob(h, k, s_frames, (size_t)s_n * sizeof(anim_frame_t));
    if (err == ESP_OK) {
        snprintf(k, sizeof(k), "m%d", slot);
        err = nvs_set_blob(h, k, &m, sizeof(m));
    }
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "已保存 \"%s\"：%u 帧 / %u ms（槽 %d）",
                 m.name, m.frames, m.duration_ms, slot);
    }
    return err;
}

/* ---------------- 回放 ---------------- */

static void anim_play_task(void *arg)
{
    (void)arg;

    if (!app_servo_motion_begin(APP_ANIM_LOCK_MS)) {
        s_play_on = false;
        s_play_task = NULL;
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "回放开始：%u 帧", (unsigned)s_n);

    for (uint16_t i = 0; i < s_n && !s_stop_req; i++) {
        if (s_frames[i].dt_ms) {
            vTaskDelay(pdMS_TO_TICKS(s_frames[i].dt_ms));
        }
        if (s_stop_req) break;
        (void)app_servo_set_all(s_frames[i].deg);
    }

    app_servo_motion_end();

    ESP_LOGI(TAG, "回放%s", s_stop_req ? "已中止" : "结束");
    s_play_on   = false;
    s_play_task = NULL;
    vTaskDelete(NULL);
}

esp_err_t app_anim_play(const char *name)
{
    if (!name || !name[0]) return ESP_ERR_INVALID_ARG;
    if (!app_servo_online()) return ESP_ERR_INVALID_STATE;
    if (s_rec_on) return ESP_ERR_INVALID_STATE;

    if (s_play_on) {
        app_anim_stop();
        vTaskDelay(pdMS_TO_TICKS(60));
    }

    const int slot = find_slot(name);
    if (slot < 0) return ESP_ERR_NOT_FOUND;

    anim_meta_t m;
    if (meta_read(slot, &m) != ESP_OK) return ESP_ERR_NOT_FOUND;
    if (m.frames < 2 || m.frames > APP_ANIM_MAX_FRAMES) return ESP_ERR_INVALID_SIZE;

    const size_t bytes = (size_t)m.frames * sizeof(anim_frame_t);

    nvs_handle_t h;
    esp_err_t err = nvs_open(ANIM_NVS_NS, NVS_READONLY, &h);
    if (err != ESP_OK) return err;

    char k[4];
    snprintf(k, sizeof(k), "a%d", slot);
    size_t len = bytes;
    err = nvs_get_blob(h, k, s_frames, &len);
    nvs_close(h);

    if (err != ESP_OK || len != bytes) {
        ESP_LOGE(TAG, "读动画数据失败：%s（len=%u/%u）", esp_err_to_name(err),
                 (unsigned)len, (unsigned)bytes);
        return ESP_ERR_INVALID_SIZE;
    }

    s_n        = m.frames;
    s_stop_req = false;
    s_play_on  = true;

    if (xTaskCreate(anim_play_task, "task_anim_play", 3072, NULL, 4, &s_play_task) != pdPASS) {
        s_play_on = false;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t app_anim_stop(void)
{
    if (!s_play_on) return ESP_ERR_INVALID_STATE;

    s_stop_req = true;
    for (int i = 0; i < 40 && s_play_task; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return ESP_OK;
}

bool app_anim_is_playing(void) { return s_play_on; }

/* ---------------- 管理 ---------------- */

int app_anim_list(app_anim_info_t *out, int max)
{
    if (!out || max <= 0) return 0;

    int n = 0;
    for (int s = 0; s < APP_ANIM_MAX_SLOTS && n < max; s++) {
        anim_meta_t m;
        if (meta_read(s, &m) != ESP_OK || !m.name[0]) continue;

        memset(&out[n], 0, sizeof(out[n]));
        snprintf(out[n].name, sizeof(out[n].name), "%s", m.name);
        snprintf(out[n].keyword, sizeof(out[n].keyword), "%s", m.keyword);
        out[n].frames      = m.frames;
        out[n].duration_ms = m.duration_ms;
        out[n].loop        = m.loop;
        n++;
    }
    return n;
}

esp_err_t app_anim_delete(const char *name)
{
    const int slot = find_slot(name);
    if (slot < 0) return ESP_ERR_NOT_FOUND;

    if (s_play_on) app_anim_stop();

    nvs_handle_t h;
    esp_err_t err = nvs_open(ANIM_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;

    char k[4];
    snprintf(k, sizeof(k), "a%d", slot);
    nvs_erase_key(h, k);
    snprintf(k, sizeof(k), "m%d", slot);
    nvs_erase_key(h, k);
    snprintf(k, sizeof(k), "x%d", slot);        /* 表情/话术绑定一起删，别留孤儿 */
    nvs_erase_key(h, k);

    err = nvs_commit(h);
    nvs_close(h);

    if (err == ESP_OK) ESP_LOGI(TAG, "已删除 \"%s\"", name);
    return err;
}

esp_err_t app_anim_bind(const char *name, const char *keyword)
{
    const int slot = find_slot(name);
    if (slot < 0) return ESP_ERR_NOT_FOUND;
    if (keyword && strlen(keyword) >= APP_ANIM_NAME_LEN) return ESP_ERR_INVALID_SIZE;

    anim_meta_t m;
    if (meta_read(slot, &m) != ESP_OK) return ESP_ERR_NOT_FOUND;

    memset(m.keyword, 0, sizeof(m.keyword));
    /* "-" 是从调试台传过来表示"解绑"的占位符（空参数不好从命令行传） */
    if (keyword && keyword[0] && strcmp(keyword, "-") != 0) {
        snprintf(m.keyword, sizeof(m.keyword), "%s", keyword);
    }

    nvs_handle_t h;
    esp_err_t err = nvs_open(ANIM_NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;

    char k[4];
    snprintf(k, sizeof(k), "m%d", slot);
    err = nvs_set_blob(h, k, &m, sizeof(m));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "\"%s\" 的触发词 = \"%s\"", m.name, m.keyword[0] ? m.keyword : "（无）");
    }
    return err;
}

bool app_anim_find_by_text(const char *text, app_anim_hit_t *hit)
{
    if (!text || !text[0]) return false;

    for (int s = 0; s < APP_ANIM_MAX_SLOTS; s++) {
        anim_meta_t m;
        if (meta_read(s, &m) != ESP_OK) continue;
        if (!m.name[0] || !m.keyword[0]) continue;
        if (strlen(m.keyword) < 2) continue;        /* 单字太容易误触发 */
        if (!strstr(text, m.keyword)) continue;

        if (hit != NULL) {
            memset(hit, 0, sizeof(*hit));
            snprintf(hit->name, sizeof(hit->name), "%s", m.name);
            hit->duration_ms = m.duration_ms;
            hit->expr        = FACE_COUNT;          /* 默认"没绑表情" */

            anim_fx_t f;
            if (fx_read(s, &f) == ESP_OK) {
                if (f.expr != ANIM_FX_NONE && f.expr < (uint8_t)FACE_COUNT) {
                    hit->expr = (face_expr_t)f.expr;
                }
                snprintf(hit->say, sizeof(hit->say), "%s", f.say);
            }
        }

        ESP_LOGI(TAG, "语音命中 \"%s\" → 动画 \"%s\"（%u ms，表情 %s，应答 \"%s\"）",
                 m.keyword, m.name, (unsigned)m.duration_ms,
                 (hit && hit->expr != FACE_COUNT) ? "已绑" : "未绑",
                 (hit && hit->say[0]) ? hit->say : "-");
        return true;
    }
    return false;
}

bool app_anim_play_by_text(const char *text)
{
    app_anim_hit_t hit;
    if (!app_anim_find_by_text(text, &hit)) return false;

    /* ★关键词命中就算"这句已经处理过了"，无论下面播成没播成都返回 true。
       否则播放失败（舵机离线 / 正在录制）会掉进 LLM 分支，
       用户看到"机器人答了一句无关的话"，比没反应还难排查。 */
    const esp_err_t e = app_anim_play(hit.name);
    if (e != ESP_OK) {
        ESP_LOGW(TAG, "动画 \"%s\" 没播成：%s（舵机离线？正在录制？）",
                 hit.name, esp_err_to_name(e));
    }
    return true;
}

/* ---------------- 绑定表情 / 应答话术 ---------------- */

esp_err_t app_anim_set_feel(const char *name, face_expr_t e)
{
    const int slot = find_slot(name);
    if (slot < 0) return ESP_ERR_NOT_FOUND;
    if ((int)e > (int)FACE_COUNT) return ESP_ERR_INVALID_ARG;

    anim_fx_t f;
    (void)fx_read(slot, &f);                    /* 读不到就用默认值，等于"新建" */

    f.expr = (e == FACE_COUNT) ? ANIM_FX_NONE : (uint8_t)e;

    const esp_err_t err = fx_write(slot, &f);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "\"%s\" 的表情 = %s", name,
                 (e == FACE_COUNT) ? "（解绑）" : "已设置");
    }
    return err;
}

esp_err_t app_anim_set_say(const char *name, const char *say)
{
    const int slot = find_slot(name);
    if (slot < 0) return ESP_ERR_NOT_FOUND;
    if (say && strlen(say) >= APP_ANIM_FX_SAY_LEN) return ESP_ERR_INVALID_SIZE;

    anim_fx_t f;
    (void)fx_read(slot, &f);

    memset(f.say, 0, sizeof(f.say));
    if (say && say[0] && strcmp(say, "-") != 0) {
        snprintf(f.say, sizeof(f.say), "%s", say);
    }

    const esp_err_t err = fx_write(slot, &f);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "\"%s\" 的应答话术 = \"%s\"", name, f.say[0] ? f.say : "（解绑）");
    }
    return err;
}

esp_err_t app_anim_get_fx(const char *name, face_expr_t *e, char *say, size_t say_n)
{
    const int slot = find_slot(name);
    if (slot < 0) return ESP_ERR_NOT_FOUND;

    anim_fx_t f;
    const esp_err_t err = fx_read(slot, &f);

    if (e != NULL) {
        *e = (err == ESP_OK && f.expr != ANIM_FX_NONE && f.expr < (uint8_t)FACE_COUNT)
             ? (face_expr_t)f.expr : FACE_COUNT;
    }
    if (say != NULL && say_n > 0) {
        snprintf(say, say_n, "%s", (err == ESP_OK) ? f.say : "");
    }
    return err;
}

/* ===================================================================== */
/* 关键帧编辑（与示教录制共用 s_frames，语义见 app_anim.h）                 */
/* ===================================================================== */

static esp_err_t kf_grab(int16_t out[BSP_SERVO_JOINT_NUM])
{
    if (!app_servo_online()) return ESP_ERR_INVALID_STATE;
    for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
        if (!app_servo_is_pos_valid((bsp_servo_id_t)i)) {
            ESP_LOGW(TAG, "J%d 位置不可信（POS_VALID=0）→ 抓不到关键帧", i + 1);
            return ESP_ERR_INVALID_STATE;
        }
        out[i] = app_servo_get_pos((bsp_servo_id_t)i);
    }
    return ESP_OK;
}

static esp_err_t kf_guard(void)
{
    if (s_rec_on)  return ESP_ERR_INVALID_STATE;   /* 录制中缓冲被占用 */
    if (s_play_on) return ESP_ERR_INVALID_STATE;   /* 回放中不许编辑 */
    return ESP_OK;
}

esp_err_t app_anim_kf_clear(void)
{
    const esp_err_t e = kf_guard();
    if (e != ESP_OK) return e;
    s_n = 0;
    ESP_LOGI(TAG, "关键帧缓冲已清空");
    return ESP_OK;
}

int app_anim_kf_count(void)
{
    return (int)s_n;
}

esp_err_t app_anim_kf_add(const int16_t deg[BSP_SERVO_JOINT_NUM], uint16_t transit_ms)
{
    esp_err_t e = kf_guard();
    if (e != ESP_OK) return e;
    if (s_n >= APP_ANIM_MAX_KF) {
        ESP_LOGW(TAG, "关键帧已满（%d 帧）", APP_ANIM_MAX_KF);
        return ESP_ERR_NO_MEM;
    }

    int16_t p[BSP_SERVO_JOINT_NUM];
    if (deg) {
        memcpy(p, deg, sizeof(p));
    } else {
        e = kf_grab(p);
        if (e != ESP_OK) return e;
    }

    memcpy(s_frames[s_n].deg, p, sizeof(p));
    s_frames[s_n].dt_ms = transit_ms ? transit_ms : APP_ANIM_KF_TRANSIT_MS;
    s_n++;
    return ESP_OK;
}

esp_err_t app_anim_kf_set(int idx, const int16_t deg[BSP_SERVO_JOINT_NUM], uint16_t transit_ms)
{
    esp_err_t e = kf_guard();
    if (e != ESP_OK) return e;
    if (idx < 0 || idx >= (int)s_n) return ESP_ERR_INVALID_ARG;

    if (deg) {
        memcpy(s_frames[idx].deg, deg, sizeof(s_frames[idx].deg));
    } else {
        e = kf_grab(s_frames[idx].deg);
        if (e != ESP_OK) return e;
    }
    if (transit_ms) s_frames[idx].dt_ms = transit_ms;
    return ESP_OK;
}

esp_err_t app_anim_kf_del(int idx)
{
    const esp_err_t e = kf_guard();
    if (e != ESP_OK) return e;
    if (idx < 0 || idx >= (int)s_n) return ESP_ERR_INVALID_ARG;

    if (idx < (int)s_n - 1) {
        memmove(&s_frames[idx], &s_frames[idx + 1],
                (size_t)(s_n - idx - 1) * sizeof(anim_frame_t));
    }
    s_n--;
    return ESP_OK;
}

esp_err_t app_anim_kf_get(int idx, int16_t out_deg[BSP_SERVO_JOINT_NUM], uint16_t *out_ms)
{
    if (idx < 0 || idx >= (int)s_n) return ESP_ERR_INVALID_ARG;
    if (out_deg) memcpy(out_deg, s_frames[idx].deg, sizeof(s_frames[idx].deg));
    if (out_ms)  *out_ms = s_frames[idx].dt_ms;
    return ESP_OK;
}

esp_err_t app_anim_kf_goto(int idx)
{
    esp_err_t e = kf_guard();
    if (e != ESP_OK) return e;
    if (idx < 0 || idx >= (int)s_n) return ESP_ERR_INVALID_ARG;

    if (!app_servo_motion_begin(APP_ANIM_LOCK_MS)) return ESP_ERR_TIMEOUT;
    e = app_servo_set_all(s_frames[idx].deg);
    app_servo_motion_end();
    return e;
}

/* 回放任务用：最小过渡时长（单帧覆盖值小于它时按它走） */
static uint16_t s_kf_min_ms;

static void anim_kf_play_task(void *arg)
{
    (void)arg;

    if (!app_servo_motion_begin(APP_ANIM_LOCK_MS)) {
        s_play_on   = false;
        s_play_task = NULL;
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "关键帧回放：%u 帧，最小过渡 %ums", (unsigned)s_n, (unsigned)s_kf_min_ms);

    for (uint16_t i = 0; i < s_n && !s_stop_req; i++) {
        uint32_t t = s_frames[i].dt_ms;
        if (t < s_kf_min_ms) t = s_kf_min_ms;
        /* ★段内线性插补：关键帧动画的观感全靠它。
           原来 app_anim_play 是"延时后硬切下一帧"，只适合 20Hz 连续录制。 */
        (void)app_servo_move_interp(s_frames[i].deg, t);
    }

    app_servo_motion_end();

    ESP_LOGI(TAG, "关键帧回放%s", s_stop_req ? "已中止" : "结束");
    s_play_on   = false;
    s_play_task = NULL;
    vTaskDelete(NULL);
}

esp_err_t app_anim_kf_play(uint16_t min_transit_ms)
{
    esp_err_t e = kf_guard();
    if (e != ESP_OK) return e;
    if (s_n == 0) return ESP_ERR_NOT_FOUND;
    if (!app_servo_online()) return ESP_ERR_INVALID_STATE;

    s_kf_min_ms = min_transit_ms ? min_transit_ms : APP_ANIM_KF_TRANSIT_MS;
    s_stop_req  = false;
    s_play_on   = true;

    if (xTaskCreate(anim_kf_play_task, "kfplay", 3072, NULL, 3, &s_play_task) != pdPASS) {
        s_play_on = false;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

esp_err_t app_anim_kf_save(const char *name, const char *keyword)
{
    esp_err_t e = kf_guard();
    if (e != ESP_OK) return e;
    if (!name || !name[0]) return ESP_ERR_INVALID_ARG;
    if (s_n == 0) return ESP_ERR_NOT_FOUND;

    /* 复用示教录制那条保存链路：同样的槽位、同样的 NVS key */
    e = app_anim_save(name);
    if (e != ESP_OK) return e;
    if (keyword && keyword[0]) return app_anim_bind(name, keyword);
    return ESP_OK;
}

esp_err_t app_anim_start(void)
{
    s_rec_on  = false;
    s_play_on = false;

    /* 打印一下现有动画，开机日志里就能看到有哪些可播 */
    app_anim_info_t info[APP_ANIM_MAX_SLOTS];
    const int n = app_anim_list(info, APP_ANIM_MAX_SLOTS);
    for (int i = 0; i < n; i++) {
        ESP_LOGI(TAG, "槽%d: \"%s\" %u 帧 / %u ms%s%s",
                 i, info[i].name, info[i].frames, info[i].duration_ms,
                 info[i].keyword[0] ? "，触发词=" : "",
                 info[i].keyword[0] ? info[i].keyword : "");
    }
    ESP_LOGI(TAG, "示教就绪（%d/%d 槽在用）", n, APP_ANIM_MAX_SLOTS);
    return ESP_OK;
}
