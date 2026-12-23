#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdarg.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_console.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"        /* pir watch 计时 */
#include "esp_heap_caps.h"    /* tts st：看内部 RAM 还够不够开第二张 TLS */
#include "driver/uart.h"      /* uart_is_driver_installed：判断 REPL 失败后还能不能打日志 */
#include "nvs.h"              /* svo nvs：空闲条目诊断 */

#include "st7789.h"           /* als 命令要读/写背光 */

#include "bsp_als.h"
#include "bsp_audio.h"
#include "bsp_i2c.h"
#include "bsp_pins.h"
#include "bsp_power.h"
#include "bsp_servo.h"

#include "app_config.h"
#include "app_idle.h"
#include "app_als.h"
#include "app_led.h"
#include "app_pir.h"
#include "app_anim.h"
#include "app_weather.h"
#include "app_llm.h"
#include "app_mic.h"
#include "app_net.h"
#include "app_nls.h"
#include "app_tts.h"
#include "app_say.h"
#include "app_gesture.h"
#include "app_react.h"
#include "app_servo.h"
#include "app_voice.h"
#include "app_usb.h"
#include "mood.h"
#include "app_cli.h"

static const char *TAG = "cli";

/* ===================================================================== */
/* 小工具                                                                */
/* ===================================================================== */

static void deg_str(int16_t v, char *out, size_t n)
{
    /* 0.1° 单位：1751 → "175.1"。v1.2 起是单圈绝对角 0~360.0°，
       正常不会出现负值 —— 保留符号只是为了把异常值原样显示，不掩盖问题。 */
    const int sign = (v < 0);
    int a = sign ? -v : v;
    snprintf(out, n, "%s%d.%d", sign ? "-" : "", a / 10, a % 10);
}

/* "1".."5" → BSP_SERVO_J1..J5 */
static bool parse_joint(const char *s, bsp_servo_id_t *out)
{
    if (s == NULL || s[0] < '1' || s[0] > '5' || s[1] != '\0') return false;
    *out = (bsp_servo_id_t)(s[0] - '1');
    return true;
}

/* 角度字符串（单位度，可带小数点）→ 0.1°，并按 0~360.0° 夹紧 */
static bool parse_deg(const char *s, int16_t *out)
{
    if (s == NULL || s[0] == '\0') return false;
    char *end = NULL;
    float d = strtof(s, &end);
    if (end == s) return false;
    if (d > 360.0f) d = 360.0f;
    if (d < 0.0f)   d = 0.0f;
    *out = (int16_t)(d * 10.0f + 0.5f);
    return true;
}

static bool parse_long(const char *s, long *out)
{
    if (s == NULL || s[0] == '\0') return false;
    char *end = NULL;
    long v = strtol(s, &end, 0);          /* 0 → 自动识别 0x 前缀 */
    if (end == s) return false;
    *out = v;
    return true;
}

/* 一次性抓齐现场数据（绕开 app_servo 的 200ms 缓存，命令行要的是"现在"）
   任一读失败都置 ok=false，但已拿到的那部分照样打印。 */
typedef struct {
    bool     ok;
    bool     online;
    uint8_t  status;
    uint8_t  fault;
    uint8_t  version;
    uint8_t  dir_mask;
    uint8_t  pos_valid;                 /* 0xCB：bit i = 关节 i 读数可信 */
    int16_t  pos[BSP_SERVO_JOINT_NUM];
    uint16_t adc[BSP_SERVO_JOINT_NUM];
    int16_t  duty[BSP_SERVO_JOINT_NUM];
} svo_snap_t;

static void snapshot(svo_snap_t *s)
{
    memset(s, 0, sizeof(*s));
    s->online = bsp_servo_online();
    if (!s->online) return;

    s->ok  = (bsp_servo_read_status(&s->status) == ESP_OK);
    s->ok &= (bsp_servo_read_fault(&s->fault) == ESP_OK);
    s->ok &= (bsp_servo_read_version(&s->version) == ESP_OK);
    s->ok &= (bsp_servo_read_dir_mask(&s->dir_mask) == ESP_OK);
    s->ok &= (bsp_servo_read_pos_valid(&s->pos_valid) == ESP_OK);
    s->ok &= (bsp_servo_read_pos_all(s->pos) == ESP_OK);
    s->ok &= (bsp_servo_read_adcraw_all(s->adc) == ESP_OK);
    s->ok &= (bsp_servo_read_duty_all(s->duty) == ESP_OK);
}

static void dump(const svo_snap_t *s)
{
    char t[16], p[16];

    if (!s->online) {
        printf("从机：**离线**（bsp_servo 未探测到 0x10）\n");
        return;
    }

    printf("从机：在线   VERSION=0x%02X%s   STATUS=0x%02X   FAULT=0x%02X   DIR_MASK=0x%02X\n",
           s->version,
           (s->version == BSP_SERVO_FW_VERSION_EXPECT) ? "" : " **与主机期望不符，请重烧 ServoBoard**",
           s->status, s->fault, s->dir_mask);
    printf("      STATUS: %s%s5V_SENSE=%d%s\n",
           (s->status & BSP_SERVO_ST_INITED) ? "INITED " : "**未INITED** ",
           (s->status & 0x3E) ? "有堵转位 " : "",
           (s->status & BSP_SERVO_ST_5V_SENSE) ? 1 : 0,
           (s->status & BSP_SERVO_ST_POS_UNKNOWN) ? "  **有位置未知的关节（看 POS_VALID 列）**" : "");

    printf("  J    T(deg)   P(deg)      ADC   POS_VALID  stall   duty\n");
    for (int j = 0; j < BSP_SERVO_JOINT_NUM; j++) {
        const bool pv = (s->pos_valid & (1u << j)) != 0;
        deg_str(app_servo_get_target((bsp_servo_id_t)j), t, sizeof(t));
        deg_str(s->pos[j], p, sizeof(p));
        printf("  J%d  %6s  %8s  %6u      %s     %s    %d%s\n",
               j + 1, t, p, (unsigned)s->adc[j],
               pv ? " 是" : "**否**",
               bsp_servo_status_stalled(s->status, (bsp_servo_id_t)j) ? "**是**" : "  否",
               (int)s->duty[j],
               (s->duty[j] == 0) ? " (未输出)" : "");
    }
    printf("        （T/P 单位 0.1°，单圈绝对角 0~360.0°；POS_VALID=否 → 从机判该路位置未知、已切断该路输出）\n");
}

/* ===================================================================== */
/* 命令：svo                                                             */
/* ===================================================================== */

/* 语音触发词的"非 ASCII 传递"编码。
 *
 * 上位机传 "@" + 连续十六进制，例："拍拍手" → @e68b8de68b8de6898b
 * 这里还原成原始 UTF-8 字节。
 *
 * ★为什么不用 "\xNN"（2026-10-21 实测教训）：
 *   esp_console_split_argv 自己会做反斜杠转义，"\x" 这两个字符在到达 argv
 *   之前就被吃掉了。剩下光秃秃的 "e68b8d..." 被当成普通文本存进 NVS，
 *   语音识别出"拍拍手"后 strstr 永远匹配不上 —— 表现就是"喊了没反应"。
 *
 * 为兼容旧写法仍接受 "\xNN"（若以后 console 解析行为变化）。
 * 非编码内容原样拷贝。 */
static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static void svo_unescape(const char *in, char *out, size_t out_n)
{
    size_t o = 0;
    if (!out || out_n == 0) return;

    /* ---- 首选：@ + 连续 hex ---- */
    if (in && in[0] == '@') {
        const char *p = in + 1;
        while (p[0] && p[1] && o + 1 < out_n) {
            const int hi = hex_nibble(p[0]);
            const int lo = hex_nibble(p[1]);
            if (hi < 0 || lo < 0) break;
            out[o++] = (char)((hi << 4) | lo);
            p += 2;
        }
        out[o] = '\0';
        return;
    }

    /* ---- 兼容：\xNN ---- */
    for (const char *p = in; p && *p && o + 1 < out_n; ) {
        if (p[0] == '\\' && p[1] == 'x') {
            const int hi = hex_nibble(p[2]);
            const int lo = hex_nibble(p[3]);
            if (hi >= 0 && lo >= 0) {
                out[o++] = (char)((hi << 4) | lo);
                p += 4;
                continue;
            }
        }
        out[o++] = *p++;
    }
    out[o] = '\0';
}

static void usage(void)
{
    printf(
        "用法：\n"
        "  svo                        本帮助 + 状态一览\n"
        "  svo st                     状态一览\n"
        "  svo nvs                    NVS 分区占用（空闲条目数，判断是否写满）\n"
        "  svo t  <j> <deg>           绝对角度（度，可小数，范围 0~360）例：svo t 3 175.5\n"
        "  svo rel <j> <ddeg>         相对当前【目标】的增量   例：svo rel 3 +5\n"
        "  svo tall <d1> <d2> <d3> <d4> <d5>\n"
        "  svo save                   把当前实际姿态存为【基本状态】（NVS，掉电不丢）\n"
        "  svo home                   一键归位：5 路同步插补，一起动、一起停\n"
        "  svo pose                   打印已保存的基本状态\n"
        "  svo rec start              示教录制开始（先松开 5 路，用手摆动机器人）\n"
        "  svo rec stop               录制结束\n"
        "  svo rec st                 录制状态\n"
        "  svo anim list              列出已保存的动画\n"
        "  svo anim save <名字>       把刚录的存成 <名字>（4 个槽）\n"
        "  svo anim play <名字>       回放\n"
        "  svo anim stop              中止回放\n"
        "  svo anim del <名字>        删除\n"
        "  svo anim bind <名字> <词>  绑定语音触发词（之后说 <词> 就播）\n"
        "  svo relax                  全部松开（目标=当前位置 → 从机输出 0）\n"
        "  svo sync                   同上\n"
        "  svo dir                    读 DIR_MASK\n"
        "  svo dir <0x00..0x1F>       写 DIR_MASK（运行期方向标定，掉电不保存）\n"
        "  svo dir <j> flip           翻转某一路方向       例：svo dir 3 flip\n"
        "  svo ol <j> <duty>          开环测试（±%d）  例：svo ol 3 600\n"
        "  svo olms <n>               开环时长 x100ms（0 = 从机默认 2s）\n"
        "  svo olclear                结束全部开环测试\n"
        "  svo duty                   整块读 5 路【实际输出】占空比\n"
        "  svo stall                  堵转位 + 累计次数\n"
        "  svo clr <j|all>            清堵转（从机重新给 150ms 启动窗口）\n"
        "  svo cal <j>                读该关节标定（ADC 段 / 角度段 / 软限位）\n"
        "  svo cal <j> <amin> <amax> <dmin> <dmax> [lmin lmax]\n"
        "                             写标定：ADC 原始码 0..4095，角度用度（0~360）\n"
        "  svo calflags [0x00..0x1F]  读/写 CAL_FLAGS（bit0..4 → J1..J5）\n"
        "  svo calreset               恢复出厂默认标定并清 CAL_FLAGS\n"
        "  svo calsave / calpush      标定存 NVS / 重新下发（每次上线会自动做）\n"
        "  svo resync                 位置重读 + 目标同步为当前位置\n"
        "  svo autohome [<秒>|save|load] 空闲 N 秒自动回初始态（0=关）\n"
        "                             数字=临时生效，save 才存 Flash，load 撤销\n"
        "  svo kf ...                 关键帧动画（`svo kf` 单独看子命令）\n"
        "  svo slaverst               切 5V 重连从机（不复位 PY32）\n"
        "  svo hwrst                  拉 IO41→NRST 硬复位从机（5V 不断，不掉力）\n"
        "  svo wake                   让从机上线（APP_SERVO_PROBE_AT_BOOT=0 时手动触发）\n"
        "  svo pwr <0|1>              舵机 +5V 通断\n"
        "  bus                        I2C 扫描\n",
        BSP_SERVO_DUTY_MAX);
}

static int cmd_svo_impl(int argc, char **argv);

/* 表情名 → 枚举。定义在文件后半段（s_face_tab 旁边），
   这里前置声明是因为 `svo anim feel <名字> <表情>` 要用到它。 */
static bool face_expr_from_name(const char *name, face_expr_t *out);

/* ★帧尾哨兵：servo_tuner.py 靠这一行判断"本次回显结束了"。
 *
 * 板上日志（ui alive / servo ADC / batt）与 esp_console 共用同一个 UART0，
 * 调试台上位机没有这行就只能靠"静默 80ms"猜结束 ——
 * 一旦 svo st 的回显被日志打断，猜错就等满 800ms 超时。
 * 而命令队列是串行的，这一堵，拖动滑块（svo t）要排在后面，手感直接崩掉。
 * （2026-10-21 现场：拖一下滑块，电机过半秒才动。）
 *
 * 所有 return 都会经过这里，所以任何子命令都有哨兵。 */
static int cmd_svo(int argc, char **argv)
{
    const int rc = cmd_svo_impl(argc, argv);
    printf("###END %d###\n", rc);
    return rc;
}

static int cmd_svo_impl(int argc, char **argv)
{
    svo_snap_t s;

    /* ---- svo / svo help ---- */
    if (argc < 2 || strcmp(argv[1], "help") == 0) {
        usage();
        if (argc < 2) { snapshot(&s); dump(&s); }
        return 0;
    }

    const char *sub = argv[1];

    /* ---- 状态 ---- */
    if (strcmp(sub, "st") == 0) {
        snapshot(&s);
        dump(&s);
        return 0;
    }

    /* ---- NVS 占用诊断 ----
       ★本工程 NVS 分区只有 0x6000 = 24KB（见 partitions.csv）。
         一个 600 帧的示教动画（600×12B = 7.2KB）就要吃掉约 200 个条目，
         8 个槽全存满时长动画会把 24KB 撑爆，之后所有 NVS 写入（含初始态、
         空闲归位、触摸校准）都会失败。这条命令用来一眼看出还剩多少。 */
    if (strcmp(sub, "nvs") == 0) {
        nvs_stats_t st;
        const esp_err_t e = nvs_get_stats(NULL, &st);
        if (e != ESP_OK) {
            printf("NVS 统计失败：%s\n", esp_err_to_name(e));
            return 1;
        }
        printf("NVS 分区统计：\n");
        printf("  命名空间   %u 个\n", (unsigned)st.namespace_count);
        printf("  总条目     %u\n", (unsigned)st.total_entries);
        printf("  已用       %u\n", (unsigned)st.used_entries);
        printf("  空闲       %u%s\n", (unsigned)st.free_entries,
               (st.free_entries < 20) ? "   ★快满了，删几个动画腾地方" : "");
        return 0;
    }

    /* ---- 目标角度 ---- */
    if (strcmp(sub, "t") == 0 || strcmp(sub, "rel") == 0) {
        bsp_servo_id_t j;
        int16_t v;
        if (argc < 4 || !parse_joint(argv[2], &j) || !parse_deg(argv[3], &v)) {
            printf("用法：svo %s <1..5> <deg>\n", sub);
            return 1;
        }
        if (strcmp(sub, "rel") == 0) {
            int32_t nv = (int32_t)app_servo_get_target(j) + v;
            if (nv >  BSP_SERVO_DEG_MAX) nv =  BSP_SERVO_DEG_MAX;
            if (nv <  BSP_SERVO_DEG_MIN) nv =  BSP_SERVO_DEG_MIN;
            v = (int16_t)nv;
        }
        esp_err_t err = app_servo_set_angle(j, v);
        char d[16];
        deg_str(v, d, sizeof(d));
        if (err != ESP_OK) {
            printf("下发失败：%s（从机离线？）\n", esp_err_to_name(err));
            return 1;
        }
        printf("J%d 目标 = %s deg\n", (int)j + 1, d);
        return 0;
    }

    if (strcmp(sub, "tall") == 0) {
        if (argc < 7) { printf("用法：svo tall <d1> <d2> <d3> <d4> <d5>\n"); return 1; }
        int16_t d[BSP_SERVO_JOINT_NUM];
        for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
            if (!parse_deg(argv[2 + i], &d[i])) { printf("第 %d 个角度不合法\n", i + 1); return 1; }
        }
        esp_err_t err = app_servo_set_all(d);
        printf("%s\n", (err == ESP_OK) ? "已一次事务下发 5 个关节" : esp_err_to_name(err));
        return (err == ESP_OK) ? 0 : 1;
    }

    /* ---- 基本姿态（Home）---- */
    if (strcmp(sub, "save") == 0) {
        esp_err_t err = app_servo_home_save();
        if (err == ESP_OK) {
            printf("已把当前姿态存为基本状态（NVS %s/%s）。以后 `svo home` 一键归位。\n",
                   APP_SERVO_HOME_NVS_NS, APP_SERVO_HOME_NVS_KEY);
        } else {
            printf("保存失败：%s（位置不可信 / 从机离线 / NVS 写失败）\n", esp_err_to_name(err));
        }
        return (err == ESP_OK) ? 0 : 1;
    }

    if (strcmp(sub, "home") == 0) {
        printf("归位中（%s）...\n", APP_SERVO_SYNC_ENABLE ? "同步插补" : "直接下发终态");
        esp_err_t err = app_servo_go_home();
        if (err == ESP_OK) {
            printf("已归位：5 路都在容差内到位\n");
        } else if (err == ESP_ERR_NOT_FOUND) {
            printf("还没有基本状态：先把机器人摆成想要的样子，执行 `svo save`\n");
        } else {
            printf("归位未完成：%s\n", esp_err_to_name(err));
        }
        return (err == ESP_OK) ? 0 : 1;
    }

    if (strcmp(sub, "pose") == 0) {
        int16_t h[BSP_SERVO_JOINT_NUM];
        if (!app_servo_home_get(h)) {
            printf("还没有保存基本状态（`svo save`）\n");
            return 1;
        }
        for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
            char d[16];
            deg_str(h[i], d, sizeof(d));
            printf("  J%d  基本角 = %s deg\n", i + 1, d);
        }
        return 0;
    }

    /* ---- 示教录制 ---- */
    if (strcmp(sub, "rec") == 0) {
        const char *op = (argc >= 3) ? argv[2] : "st";

        if (strcmp(op, "start") == 0) {
            esp_err_t err = app_anim_record_start();
            if (err != ESP_OK) {
                printf("录制启动失败：%s（从机离线 / 正在回放 / 取动作锁超时）\n",
                       esp_err_to_name(err));
                return 1;
            }
            printf("录制中：用手摆动机器人（5 路已松开），最多 %d 帧；结束后 `svo rec stop`\n",
                   APP_ANIM_MAX_FRAMES);
            return 0;
        }

        if (strcmp(op, "stop") == 0) {
            if (app_anim_record_stop() != ESP_OK) {
                printf("当前没有在录制\n");
                return 1;
            }
            printf("录制结束：%u 帧 / %u ms。`svo anim save <名字>` 保存\n",
                   (unsigned)app_anim_record_frames(),
                   (unsigned)app_anim_record_ms());
            return 0;
        }

        if (strcmp(op, "clear") == 0) {
            if (app_anim_record_clear() != ESP_OK) {
                printf("正在录制，先 `svo rec stop` 再清空\n");
                return 1;
            }
            printf("录制缓冲已清空（frames=0）\n");
            return 0;
        }

        if (strcmp(op, "st") == 0 || strcmp(op, "status") == 0) {
            /* ★tools/servo_tuner.py 的解析锚点 */
            printf("anim: rec=%d frames=%u dur=%ums playing=%d\n",
                   app_anim_is_recording() ? 1 : 0,
                   (unsigned)app_anim_record_frames(),
                   (unsigned)app_anim_record_ms(),
                   app_anim_is_playing() ? 1 : 0);
            return 0;
        }

        printf("用法：svo rec start | stop | clear | st\n");
        return 1;
    }

    /* ---- 动画：保存 / 回放 / 列表 / 绑定 ---- */
    if (strcmp(sub, "anim") == 0) {
        const char *op = (argc >= 3) ? argv[2] : "list";

        if (strcmp(op, "list") == 0) {
            app_anim_info_t info[APP_ANIM_MAX_SLOTS];
            const int n = app_anim_list(info, APP_ANIM_MAX_SLOTS);
            if (n == 0) {
                printf("（还没有保存的动画：`svo rec start` → 摆动 → `svo anim save <名字>`）\n");
                return 0;
            }
            /* ★servo_tuner.py 的解析锚点，一行一个 */
            for (int i = 0; i < n; i++) {
                printf("anim: slot=%d name=%s frames=%u dur=%ums kw=%s\n",
                       i, info[i].name,
                       (unsigned)info[i].frames, (unsigned)info[i].duration_ms,
                       info[i].keyword[0] ? info[i].keyword : "-");
            }
            return 0;
        }

        if (strcmp(op, "st") == 0 || strcmp(op, "status") == 0) {
            printf("anim: rec=%d frames=%u dur=%ums playing=%d\n",
                   app_anim_is_recording() ? 1 : 0,
                   (unsigned)app_anim_record_frames(),
                   (unsigned)app_anim_record_ms(),
                   app_anim_is_playing() ? 1 : 0);
            return 0;
        }

        if (strcmp(op, "save") == 0) {
            if (argc < 4) { printf("用法：svo anim save <名字>\n"); return 1; }
            esp_err_t err = app_anim_save(argv[3]);
            if (err == ESP_OK) {
                printf("已保存 \"%s\"（%u 帧）。`svo anim play %s` 回放\n",
                       argv[3], (unsigned)app_anim_record_frames(), argv[3]);
            } else {
                printf("保存失败：%s（没录够 2 帧 / 4 个槽已满 / NVS 写失败）\n",
                       esp_err_to_name(err));
            }
            return (err == ESP_OK) ? 0 : 1;
        }

        if (strcmp(op, "play") == 0) {
            if (argc < 4) { printf("用法：svo anim play <名字>\n"); return 1; }
            esp_err_t err = app_anim_play(argv[3]);
            if (err == ESP_OK) {
                printf("开始回放 \"%s\"（期间语音动作会排队）\n", argv[3]);
            } else {
                printf("回放失败：%s\n", esp_err_to_name(err));
            }
            return (err == ESP_OK) ? 0 : 1;
        }

        if (strcmp(op, "stop") == 0) {
            esp_err_t err = app_anim_stop();
            printf("%s\n", (err == ESP_OK) ? "已中止回放" : "当前没有在回放");
            return 0;
        }

        if (strcmp(op, "del") == 0) {
            if (argc < 4) { printf("用法：svo anim del <名字>\n"); return 1; }
            esp_err_t err = app_anim_delete(argv[3]);
            printf("%s\n", (err == ESP_OK) ? "已删除" : esp_err_to_name(err));
            return (err == ESP_OK) ? 0 : 1;
        }

        /* ★P8：给动画绑"表情"，命中触发词时脸也跟着动 */
        if (strcmp(op, "feel") == 0) {
            if (argc < 5) {
                printf("用法：svo anim feel <名字> <表情>   （none = 解绑，`face` 看可选值）\n");
                return 1;
            }
            face_expr_t e = FACE_COUNT;
            if (strcmp(argv[4], "none") != 0 && strcmp(argv[4], "-") != 0) {
                if (!face_expr_from_name(argv[4], &e)) {
                    printf("没有这个表情：%s（打 `face` 看全部）\n", argv[4]);
                    return 1;
                }
            }
            const esp_err_t err = app_anim_set_feel(argv[3], e);
            if (err == ESP_OK) {
                printf("已绑定：动画 \"%s\" → 表情 %s\n",
                       argv[3], (e == FACE_COUNT) ? "（解绑）" : argv[4]);
            } else {
                printf("绑定失败：%s（动画不存在？）\n", esp_err_to_name(err));
            }
            return (err == ESP_OK) ? 0 : 1;
        }

        /* ★P8：给动画绑"应答话术"。★值是 app_say 的短句名（ok/got/nod/move），
           写别的文本也行 —— 那样会退回云端 TTS（慢 1 秒左右）。 */
        if (strcmp(op, "say") == 0) {
            if (argc < 5) {
                printf("用法：svo anim say <名字> <短句名|文本>   （- = 解绑）\n");
                printf("  本地预烘的短句：ok got nod move ei（见 app_say.h）\n");
                return 1;
            }
            char txt[APP_ANIM_FX_SAY_LEN];
            svo_unescape(argv[4], txt, sizeof(txt));
            const esp_err_t err = app_anim_set_say(argv[3], txt);
            if (err == ESP_OK) {
                printf("已绑定：动画 \"%s\" 的应答 = \"%s\"\n", argv[3], txt);
            } else {
                printf("绑定失败：%s\n", esp_err_to_name(err));
            }
            return (err == ESP_OK) ? 0 : 1;
        }

        /* 看某段动画绑了什么（表情 + 话术 + 触发词） */
        if (strcmp(op, "show") == 0) {
            if (argc < 4) { printf("用法：svo anim show <名字>\n"); return 1; }
            face_expr_t e = FACE_COUNT;
            char say[APP_ANIM_FX_SAY_LEN] = "";
            const esp_err_t err = app_anim_get_fx(argv[3], &e, say, sizeof(say));

            app_anim_info_t info[APP_ANIM_MAX_SLOTS];
            const int n = app_anim_list(info, APP_ANIM_MAX_SLOTS);
            const char *kw = "-";
            for (int i = 0; i < n; i++) {
                if (strcmp(info[i].name, argv[3]) == 0) { kw = info[i].keyword; break; }
            }

            printf("动画 \"%s\"：触发词=%s 表情=%s 应答=\"%s\"%s\n",
                   argv[3], kw,
                   (e == FACE_COUNT) ? "未绑" : "已绑",
                   say[0] ? say : "-",
                   (err == ESP_OK) ? "" : "（没有任何扩展绑定）");
            return 0;
        }

        if (strcmp(op, "bind") == 0) {
            if (argc < 5) {
                printf("用法：svo anim bind <名字> <触发词>   （触发词留空 = 解绑）\n");
                return 1;
            }
            /* 中文触发词用 \xNN 转义传进来（esp_console 只收 ASCII） */
            char kw[APP_ANIM_NAME_LEN];
            svo_unescape(argv[4], kw, sizeof(kw));
            if (kw[0] == '\0') {
                printf("触发词为空（转义没还原出字节？）\n");
                return 1;
            }
            esp_err_t err = app_anim_bind(argv[3], kw);
            if (err == ESP_OK) {
                printf("已绑定：说 \"%s\" → 播放 \"%s\"\n", kw, argv[3]);
            } else {
                printf("绑定失败：%s\n", esp_err_to_name(err));
            }
            return (err == ESP_OK) ? 0 : 1;
        }

        printf("用法：svo anim list | save|play|del|bind <名字> | stop | st\n");
        printf("       svo anim feel <名字> <表情>   ← 命中时摆什么脸\n");
        printf("       svo anim say  <名字> <短句|文本>  ← 命中时说什么\n");
        printf("       svo anim show <名字>          ← 看绑了什么\n");
        return 1;
    }

    /* ---- 松开 ---- */
    if (strcmp(sub, "relax") == 0 || strcmp(sub, "sync") == 0) {
        esp_err_t err = app_servo_relax_all();
        printf("%s\n", (err == ESP_OK) ? "已把 5 个目标同步为当前位置（输出=0）"
                                       : esp_err_to_name(err));
        return (err == ESP_OK) ? 0 : 1;
    }

    /* ---- 方向标定 ---- */
    if (strcmp(sub, "dir") == 0) {
        uint8_t mask = 0;

        if (argc == 2) {                                  /* 读 */
            if (bsp_servo_read_dir_mask(&mask) != ESP_OK) {
                printf("读 DIR_MASK 失败（从机离线？）\n");
                return 1;
            }
            printf("DIR_MASK = 0x%02X  （bit0..bit4 → J1..J5，1 = 该路取反）\n", mask);
            return 0;
        }

        if (argc == 4 && strcmp(argv[3], "flip") == 0) {   /* 翻转单路 */
            bsp_servo_id_t j;
            if (!parse_joint(argv[2], &j)) { printf("关节号必须是 1..5\n"); return 1; }
            if (bsp_servo_read_dir_mask(&mask) != ESP_OK) {
                printf("读 DIR_MASK 失败（从机离线？）\n");
                return 1;
            }
            mask ^= (uint8_t)(1u << (int)j);
        } else {                                           /* 写整个 mask */
            long v;
            if (!parse_long(argv[2], &v) || v < 0 || v > 0x1F) {
                printf("用法：svo dir <0x00..0x1F> | svo dir <j> flip\n");
                return 1;
            }
            mask = (uint8_t)v;
        }

        if (bsp_servo_set_dir_mask(mask) != ESP_OK) {
            printf("写 DIR_MASK 失败（从机离线？）\n");
            return 1;
        }
        /* ★写成功立刻存 NVS：从机上电只回编译期的 SERVO_MOTOR_DIR_MASK，
           不存的话每次重启都得重新翻一遍，而翻之前那几路是正反馈 ——
           给个目标就往碳膜端点冲，POS_VALID=0 直接断力，看起来"调不动"。 */
        const esp_err_t derr = app_servo_dir_save();
        if (derr == ESP_OK) {
            printf("DIR_MASK = 0x%02X 已生效并存入 NVS（重启后自动下发，不用再翻）\n", mask);
        } else {
            printf("DIR_MASK = 0x%02X 已生效，但存 NVS 失败：%s（重启会丢）\n",
                   mask, esp_err_to_name(derr));
        }
        return 0;
    }

    /* ---- 开环测试 ---- */
    if (strcmp(sub, "ol") == 0) {
        bsp_servo_id_t j;
        long duty;
        if (argc < 4 || !parse_joint(argv[2], &j) || !parse_long(argv[3], &duty)) {
            printf("用法：svo ol <1..5> <duty ±%d>   （写 0 结束该路）\n", BSP_SERVO_DUTY_MAX);
            return 1;
        }
        if (duty >  BSP_SERVO_DUTY_MAX) duty =  BSP_SERVO_DUTY_MAX;
        if (duty < -BSP_SERVO_DUTY_MAX) duty = -BSP_SERVO_DUTY_MAX;
        esp_err_t err = bsp_servo_set_openloop(j, (int16_t)duty);
        printf("%s\n", (err == ESP_OK) ? "已启动开环测试（duty 会被从机夹到 ±2399）"
                                       : esp_err_to_name(err));
        return (err == ESP_OK) ? 0 : 1;
    }

    if (strcmp(sub, "olms") == 0) {
        long n;
        if (argc < 3 || !parse_long(argv[2], &n) || n < 0 || n > 255) {
            printf("用法：svo olms <0..255>  （单位 x100ms，0 = 从机默认 2s）\n");
            return 1;
        }
        esp_err_t err = bsp_servo_set_opl_ms((uint8_t)n);
        printf("%s\n", (err == ESP_OK) ? "已设置开环时长" : esp_err_to_name(err));
        return (err == ESP_OK) ? 0 : 1;
    }

    if (strcmp(sub, "olclear") == 0) {
        esp_err_t err = bsp_servo_clear_openloop();
        printf("%s\n", (err == ESP_OK) ? "已结束全部开环测试" : esp_err_to_name(err));
        return (err == ESP_OK) ? 0 : 1;
    }

    /* ---- 占空比（判断"到底有没有在驱动"的唯一硬证据） ---- */
    if (strcmp(sub, "duty") == 0) {
        int16_t duty[BSP_SERVO_JOINT_NUM];
        if (bsp_servo_read_duty_all(duty) != ESP_OK) {
            printf("读 DUTY 失败（从机离线？）\n");
            return 1;
        }
        for (int j = 0; j < BSP_SERVO_JOINT_NUM; j++) {
            printf("J%d duty = %6d%s\n", j + 1, (int)duty[j],
                   (duty[j] == 0) ? "   (未输出)" : "");
        }
        return 0;
    }

    /* ---- 堵转 ---- */
    if (strcmp(sub, "stall") == 0) {
        uint8_t status = 0;
        if (bsp_servo_read_status(&status) != ESP_OK) {
            printf("读 STATUS 失败（从机离线？）\n");
            return 1;
        }
        for (int j = 0; j < BSP_SERVO_JOINT_NUM; j++) {
            uint16_t cnt = 0;
            bsp_servo_read_stall((bsp_servo_id_t)j, &cnt);
            printf("J%d %s  累计堵转 %u 次\n", j + 1,
                   bsp_servo_status_stalled(status, (bsp_servo_id_t)j) ? "**堵转**" : "正常  ",
                   (unsigned)cnt);
        }
        return 0;
    }

    if (strcmp(sub, "clr") == 0) {
        if (argc < 3) { printf("用法：svo clr <1..5|all>\n"); return 1; }
        if (strcmp(argv[2], "all") == 0) {
            for (int j = 0; j < BSP_SERVO_JOINT_NUM; j++) {
                bsp_servo_clear_stall((bsp_servo_id_t)j);
            }
            printf("已清全部堵转\n");
            return 0;
        }
        bsp_servo_id_t j;
        if (!parse_joint(argv[2], &j)) { printf("关节号必须是 1..5 或 all\n"); return 1; }
        esp_err_t err = bsp_servo_clear_stall(j);
        printf("%s\n", (err == ESP_OK) ? "已清堵转" : esp_err_to_name(err));
        return (err == ESP_OK) ? 0 : 1;
    }

    /* ---- 逐关节标定（0x70..0xC9 / 0xCA）----
       ★为什么必须逐关节：5 路的碳膜段端点各不相同。用一组全局值必然有路
         读数落在段外 → 从机判"位置未知"并切断该路输出，看起来就像"电机坏了"。 */
    if (strcmp(sub, "cal") == 0) {
        bsp_servo_id_t j;
        if (argc < 3 || !parse_joint(argv[2], &j)) {
            printf("用法：\n"
                   "  svo cal <j>                                     读该关节标定\n"
                   "  svo cal <j> <adc_min> <adc_max> <deg_min> <deg_max> [lim_min lim_max]\n"
                   "        ADC 用原始码 0..4095；角度用【度】（可小数，范围 0~360）\n"
                   "        省略软限位时 = 与角度段相同（不额外限制行程）\n");
            return 1;
        }

        if (argc == 3) {                                        /* 读 */
            bsp_servo_cal_t c;
            if (bsp_servo_read_cal(j, &c) != ESP_OK) {
                printf("读标定失败（从机离线？）\n");
                return 1;
            }
            char a1[16], a2[16], b1[16], b2[16];
            deg_str(c.deg_min, a1, sizeof(a1));
            deg_str(c.deg_max, a2, sizeof(a2));
            deg_str(c.lim_min, b1, sizeof(b1));
            deg_str(c.lim_max, b2, sizeof(b2));

            uint8_t fl = 0;
            bsp_servo_read_cal_flags(&fl);

            printf("J%d 标定：ADC %u..%u → 角度 %s..%s°   软限位 %s..%s°   CAL_FLAGS bit=%d\n",
                   (int)j + 1, (unsigned)c.adc_min, (unsigned)c.adc_max, a1, a2, b1, b2,
                   (fl >> (int)j) & 1);
            return 0;
        }

        if (argc < 7) {
            printf("参数不足：需要 <adc_min> <adc_max> <deg_min> <deg_max>\n");
            return 1;
        }

        long amin = 0, amax = 0;
        int16_t dmin = 0, dmax = 0;
        if (!parse_long(argv[3], &amin) || !parse_long(argv[4], &amax) ||
            amin < 0 || amin > 4095 || amax < 0 || amax > 4095) {
            printf("ADC 端点必须是 0..4095\n");
            return 1;
        }
        if (!parse_deg(argv[5], &dmin) || !parse_deg(argv[6], &dmax)) {
            printf("角度不合法（用度，如 0 360）\n");
            return 1;
        }

        bsp_servo_cal_t c = {
            .adc_min = (uint16_t)amin,
            .adc_max = (uint16_t)amax,
            .deg_min = dmin,
            .deg_max = dmax,
            .lim_min = dmin,            /* 不给软限位时 = 整段可用 */
            .lim_max = dmax,
        };

        if (argc >= 9) {
            int16_t lmin = 0, lmax = 0;
            if (!parse_deg(argv[7], &lmin) || !parse_deg(argv[8], &lmax)) {
                printf("软限位角度不合法\n");
                return 1;
            }
            c.lim_min = lmin;
            c.lim_max = lmax;
        }

        if (bsp_servo_write_cal(j, &c) != ESP_OK) {
            printf("写标定失败（从机离线？）\n");
            return 1;
        }

        /* 置 CAL_FLAGS 对应位（读-改-写，别把别路的位清掉） */
        uint8_t fl = 0;
        if (bsp_servo_read_cal_flags(&fl) == ESP_OK) {
            bsp_servo_set_cal_flags((uint8_t)(fl | (1u << (int)j)));
        }

        char a1[16], a2[16], b1[16], b2[16];
        deg_str(c.deg_min, a1, sizeof(a1));
        deg_str(c.deg_max, a2, sizeof(a2));
        deg_str(c.lim_min, b1, sizeof(b1));
        deg_str(c.lim_max, b2, sizeof(b2));

        printf("J%d 标定已写入：ADC %ld..%ld → %s..%s°，软限位 %s..%s°，CAL_FLAGS 已置位\n",
               (int)j + 1, amin, amax, a1, a2, b1, b2);

        /* ★从机是纯 RAM（复位回出厂默认 = 限位不设防）→ 立刻在主机存一份。
           之后每次上线（开机 / 重连 / 开 5V / 从机 IWDG 复位）都会自动重新下发。 */
        const esp_err_t se = app_servo_cal_save();
        printf("%s\n", (se == ESP_OK)
                       ? "已存入 NVS：以后每次上线自动下发，不必重复标定"
                       : "⚠ 存 NVS 失败：本次已生效，重启后从机会回出厂默认");
        return (se == ESP_OK) ? 0 : 1;
    }

    if (strcmp(sub, "calflags") == 0) {
        if (argc >= 3) {
            long v;
            if (!parse_long(argv[2], &v) || v < 0 || v > 0x1F) {
                printf("用法：svo calflags [0x00..0x1F]\n");
                return 1;
            }
            esp_err_t err = bsp_servo_set_cal_flags((uint8_t)v);
            printf("%s\n", (err == ESP_OK) ? "CAL_FLAGS 已写入" : esp_err_to_name(err));
            return (err == ESP_OK) ? 0 : 1;
        }
        uint8_t fl = 0;
        if (bsp_servo_read_cal_flags(&fl) != ESP_OK) {
            printf("读 CAL_FLAGS 失败（从机离线？）\n");
            return 1;
        }
        printf("CAL_FLAGS = 0x%02X  （bit0..4 → J1..J5，1 = 该路允许闭环输出）\n", fl);
        return 0;
    }

    if (strcmp(sub, "calreset") == 0) {
        esp_err_t err = bsp_servo_cmd2(BSP_SERVO_CMD2_CAL_RESET);
        printf("%s\n", (err == ESP_OK)
                       ? "已下发 CAL_RESET：从机恢复出厂默认标定【并清 CAL_FLAGS】——\n"
                         "  未重新标定并置位的关节将判为位置未知、输出恒 0"
                       : esp_err_to_name(err));
        return (err == ESP_OK) ? 0 : 1;
    }

    if (strcmp(sub, "calsave") == 0) {
        const esp_err_t err = app_servo_cal_save();
        printf("%s\n", (err == ESP_OK) ? "5 路标定 + CAL_FLAGS 已存入 NVS"
                                      : esp_err_to_name(err));
        return (err == ESP_OK) ? 0 : 1;
    }

    if (strcmp(sub, "calpush") == 0) {
        const esp_err_t err = app_servo_cal_push();
        printf("%s\n", (err == ESP_OK)           ? "标定已下发到从机"
                     : (err == ESP_ERR_NOT_FOUND) ? "NVS 里没有标定（先在调试台标定一次，或用 svo cal）"
                                                  : esp_err_to_name(err));
        return (err == ESP_OK) ? 0 : 1;
    }

    if (strcmp(sub, "resync") == 0) {
        esp_err_t err = bsp_servo_cmd2(BSP_SERVO_CMD2_RESYNC);
        printf("%s\n", (err == ESP_OK) ? "已下发 RESYNC：位置重读 + 目标同步为当前位置"
                                      : esp_err_to_name(err));
        return (err == ESP_OK) ? 0 : 1;
    }

    /* ---- 空闲自动归位 ----
       ★两步走：数字 = 临时生效（不写 Flash）；save = 落盘。
         调试台据此区分"界面待应用 / 已保存到设备"。 */
    if (strcmp(sub, "autohome") == 0) {
        if (argc < 3) {
            const uint16_t cur   = app_servo_auto_home_s();
            const uint16_t saved = app_servo_auto_home_saved_s();
            printf("空闲归位 = %u 秒%s", (unsigned)cur, cur ? "" : "（关闭）");
            if (cur != saved) {
                printf("（★未保存，设备里存的是 %u 秒）", (unsigned)saved);
            } else {
                printf("（已保存）");
            }
            printf("\n");
            return 0;
        }

        if (strcmp(argv[2], "save") == 0) {
            const esp_err_t err = app_servo_save_auto_home_s();
            if (err == ESP_OK) {
                printf("已保存到设备：%u 秒（重启不丢）\n",
                       (unsigned)app_servo_auto_home_s());
            } else {
                printf("保存失败：%s\n", esp_err_to_name(err));
            }
            return (err == ESP_OK) ? 0 : 1;
        }

        if (strcmp(argv[2], "load") == 0) {
            (void)app_servo_home_load();
            printf("已丢弃临时改动，从设备重新读取：%u 秒\n",
                   (unsigned)app_servo_auto_home_s());
            return 0;
        }

        long sec;
        if (!parse_long(argv[2], &sec) || sec < 0 || sec > APP_SERVO_AUTO_HOME_MAX_S) {
            printf("用法：svo autohome [<0..%d>|save|load]   0 = 关闭\n",
                   APP_SERVO_AUTO_HOME_MAX_S);
            return 1;
        }
        const esp_err_t err = app_servo_set_auto_home_s((uint16_t)sec);
        if (err == ESP_OK) {
            printf("空闲归位已【临时】设为 %ld 秒（%s）\n"
                   "* 还没写 Flash：确认后执行 `svo autohome save`\n",
                   sec, sec ? "启用" : "关闭");
        } else {
            printf("设置失败：%s\n", esp_err_to_name(err));
        }
        return (err == ESP_OK) ? 0 : 1;
    }

    /* ---- 关键帧编辑 ---- */
    if (strcmp(sub, "kf") == 0) {
        if (argc < 3) {
            printf("用法：\n"
                   "  svo kf list                 列出所有关键帧\n"
                   "  svo kf add [<ms>]           把 5 路当前姿态追加为一帧（默认 %dms）\n"
                   "  svo kf addv <d1..d5> [<ms>] 按指定角度追加一帧（上位机生成动画用）\n"
                   "  svo kf set <i> [<ms>]       用当前姿态覆盖第 i 帧（i 从 0 起）\n"
                   "  svo kf del <i>              删除第 i 帧\n"
                   "  svo kf goto <i>             预览第 i 帧（无插补）\n"
                   "  svo kf play [<min_ms>]      带插补整段回放\n"
                   "  svo kf clear                清空关键帧缓冲\n"
                   "  svo kf save <名字> [<触发词>]  存成动画（8 个槽位，掉电不丢）\n",
                   APP_ANIM_KF_TRANSIT_MS);
            return 1;
        }
        const char *op = argv[2];

        if (strcmp(op, "clear") == 0) {
            const esp_err_t err = app_anim_kf_clear();
            printf("%s\n", (err == ESP_OK) ? "关键帧缓冲已清空" : esp_err_to_name(err));
            return (err == ESP_OK) ? 0 : 1;
        }

        if (strcmp(op, "addv") == 0) {
            /* svo kf addv <d1> <d2> <d3> <d4> <d5> [<ms>]
               ★与 add 的区别：add 抓"当前实际位置"，addv 直接给 5 个角度。
                 上位机生成示例动画（例如拍拍手）时必须用这个 —— 它没法把
                 机械臂摆到指定角度再抓，只能直接算好坐标下发。 */
            if (argc < 8) {
                printf("用法：svo kf addv <d1> <d2> <d3> <d4> <d5> [<ms>]   角度 0~360\n");
                return 1;
            }
            int16_t d[BSP_SERVO_JOINT_NUM];
            for (int i = 0; i < BSP_SERVO_JOINT_NUM; i++) {
                if (!parse_deg(argv[3 + i], &d[i])) {
                    printf("第 %d 个角度不合法（0~360）\n", i + 1);
                    return 1;
                }
            }
            long ms = APP_ANIM_KF_TRANSIT_MS;
            if (argc >= 9 && !parse_long(argv[8], &ms)) {
                printf("过渡时长不合法\n");
                return 1;
            }
            const esp_err_t err = app_anim_kf_add(d, (uint16_t)ms);
            if (err == ESP_OK) {
                printf("已追加第 %d 帧（过渡 %ldms）\n", app_anim_kf_count(), ms);
            } else {
                printf("追加失败：%s（录制或回放中 / 已满 %d 帧）\n",
                       esp_err_to_name(err), APP_ANIM_MAX_KF);
            }
            return (err == ESP_OK) ? 0 : 1;
        }

        if (strcmp(op, "list") == 0) {
            const int n = app_anim_kf_count();
            printf("关键帧 %d 个（上限 %d）：\n", n, APP_ANIM_MAX_KF);
            for (int i = 0; i < n; i++) {
                int16_t d[BSP_SERVO_JOINT_NUM];
                uint16_t ms = 0;
                if (app_anim_kf_get(i, d, &ms) != ESP_OK) continue;

                char b[64];
                int  u = 0;
                b[0] = '\0';
                for (int k = 0; k < BSP_SERVO_JOINT_NUM && u < (int)sizeof(b) - 8; k++) {
                    u += snprintf(b + u, sizeof(b) - (size_t)u, "%s%.1f",
                                  (k > 0) ? " " : "", d[k] / 10.0);
                }
                /* ★servo_tuner.py 的解析锚点，一行一个，别改格式 */
                printf("kf: idx=%d ms=%u deg=%s\n", i, (unsigned)ms, b);
            }
            return 0;
        }

        if (strcmp(op, "add") == 0) {
            long ms = APP_ANIM_KF_TRANSIT_MS;
            if (argc >= 4 && !parse_long(argv[3], &ms)) {
                printf("过渡时长不合法\n");
                return 1;
            }
            const esp_err_t err = app_anim_kf_add(NULL, (uint16_t)ms);
            if (err == ESP_OK) {
                printf("已追加第 %d 帧（过渡 %ldms）\n", app_anim_kf_count(), ms);
            } else {
                printf("追加失败：%s（位置不可信 / 录制或回放中 / 已满 %d 帧）\n",
                       esp_err_to_name(err), APP_ANIM_MAX_KF);
            }
            return (err == ESP_OK) ? 0 : 1;
        }

        if (strcmp(op, "set") == 0) {
            long idx, ms = 0;
            if (argc < 4 || !parse_long(argv[3], &idx)) {
                printf("用法：svo kf set <i> [<ms>]\n");
                return 1;
            }
            if (argc >= 5 && !parse_long(argv[4], &ms)) {
                printf("过渡时长不合法\n");
                return 1;
            }
            const esp_err_t err = app_anim_kf_set((int)idx, NULL, (uint16_t)ms);
            printf("%s\n", (err == ESP_OK) ? "已用当前姿态更新该帧" : esp_err_to_name(err));
            return (err == ESP_OK) ? 0 : 1;
        }

        if (strcmp(op, "del") == 0) {
            long idx;
            if (argc < 4 || !parse_long(argv[3], &idx)) {
                printf("用法：svo kf del <i>\n");
                return 1;
            }
            const esp_err_t err = app_anim_kf_del((int)idx);
            printf("%s\n", (err == ESP_OK) ? "已删除" : esp_err_to_name(err));
            return (err == ESP_OK) ? 0 : 1;
        }

        if (strcmp(op, "goto") == 0) {
            long idx;
            if (argc < 4 || !parse_long(argv[3], &idx)) {
                printf("用法：svo kf goto <i>\n");
                return 1;
            }
            const esp_err_t err = app_anim_kf_goto((int)idx);
            printf("%s\n", (err == ESP_OK) ? "已到位" : esp_err_to_name(err));
            return (err == ESP_OK) ? 0 : 1;
        }

        if (strcmp(op, "play") == 0) {
            long ms = APP_ANIM_KF_TRANSIT_MS;
            if (argc >= 4 && !parse_long(argv[3], &ms)) {
                printf("过渡时长不合法\n");
                return 1;
            }
            const esp_err_t err = app_anim_kf_play((uint16_t)ms);
            printf("%s\n", (err == ESP_OK) ? "开始回放关键帧（带插补）" : esp_err_to_name(err));
            return (err == ESP_OK) ? 0 : 1;
        }

        if (strcmp(op, "save") == 0) {
            if (argc < 4) {
                printf("用法：svo kf save <名字> [<触发词>]\n");
                return 1;
            }
            /* 触发词可能是中文：上位机用 \xNN 转义，这里还原 */
            char kwbuf[APP_ANIM_NAME_LEN];
            const char *kw = NULL;
            if (argc >= 5) {
                svo_unescape(argv[4], kwbuf, sizeof(kwbuf));
                kw = kwbuf;
            }
            const esp_err_t err = app_anim_kf_save(argv[3], kw);
            if (err == ESP_OK) {
                printf("已保存 \"%s\"（%d 帧）%s%s\n", argv[3], app_anim_kf_count(),
                       (kw && kw[0]) ? "，语音触发词 = " : "", (kw && kw[0]) ? kw : "");
            } else {
                printf("保存失败：%s\n", esp_err_to_name(err));
            }
            return (err == ESP_OK) ? 0 : 1;
        }

        printf("未知子命令：svo kf %s（不带参数看用法）\n", op);
        return 1;
    }

    /* ---- 手动上线 ---- */
    if (strcmp(sub, "wake") == 0) {
        /* 开机不探测舵机时（APP_SERVO_PROBE_AT_BOOT=0）用这个把 0x10 叫起来。
           ★总线已被钳住时不要反复试：那只会让钳制更久，先拔插排线。 */
        printf("让舵机从机上线（探测 0x10）…\n");
        const esp_err_t err = app_servo_power_on_safe();
        if (err == ESP_OK) {
            printf("舵机在线（`svo st` 看状态）\n");
            return 0;
        }
        printf("未上线：%s（可用 `svo hwrst` 拉 NRST 硬复位从机；再不行查排线/固件）\n",
               esp_err_to_name(err));
        return 1;
    }

    /* ---- 电源 / 睡眠 ---- */
    if (strcmp(sub, "pwr") == 0) {
        long on;
        if (argc < 3 || !parse_long(argv[2], &on)) {
            printf("用法：svo pwr <0|1>   当前舵机 5V = %s\n", bsp_power_servo_is_on() ? "开" : "关");
            return 1;
        }
        /* 关：IO42 拉低；开：上电 → 等启动 → init + RESYNC */
        const esp_err_t perr = on ? app_servo_power_on_safe()
                                  : app_servo_power_off_safe();
        if (perr != ESP_OK) {
            printf("舵机 +5V %s失败：%s\n", on ? "打开" : "关闭", esp_err_to_name(perr));
            return 1;
        }
        printf("舵机 +5V → %s（已走睡眠/唤醒握手）\n", on ? "开" : "关");
        return 0;
    }

    if (strcmp(sub, "slaverst") == 0) {
        /* 断电 150ms 再上电，制造 +5V_SERVO 下降沿/上升沿。
           ★只在总线健康时执行（内部会用触摸 0x38 判断），
             否则会把整条 I2C 拉死 —— 这比"从机不应答"严重得多。
           ★别被老文案误导：PY32 由舵机排线上的常开 +3V3 供电，
             切 +5V_SERVO 只是给它一个"电机电源没了"的信号，**不等于复位芯片**，
             也不等于"拔插舵机线"。想真正复位芯片请用 `svo hwrst`。 */
        printf("切 +5V_SERVO 重连从机…（PY32 由常开 3V3 供电，这不会复位它）\n");
        const esp_err_t err = app_servo_power_cycle_slave();
        if (err == ESP_OK) {
            printf("从机已应答（已 RESYNC；芯片并未复位）\n");
            return 0;
        }
        printf("失败：%s\n", esp_err_to_name(err));
        if (err == ESP_ERR_INVALID_STATE) {
            printf("  → 触摸也不应答，说明总线已被拉死：整机断电一次再上电\n");
        } else {
            printf("  → 断电重启后 0x10 仍不应答：查 PY32 固件/地址/排线\n");
        }
        return 1;
    }

    if (strcmp(sub, "hwrst") == 0) {
        /* ★硬复位：IO41 → PY32 NRST（低有效，2026-11-10 硬件确认）。
           5V 不断 → 电机保持力矩、机械臂不下垂，这是"按驱动板复位键"的电气等价。
           ⚠️ NRST 会清掉从机 RAM 标定 —— app_servo_reset_slave() 内部已补发
              标定 + RESYNC，所以这里不用再手动补。 */
        printf("拉低 IO41(NRST) 硬复位从机…（5V 不断，力矩保持）\n");
        const esp_err_t err = app_servo_reset_slave();
        if (err == ESP_OK) {
            printf("从机已重启并应答（NVS 标定已补发 + RESYNC）\n");
            return 0;
        }
        if (err == ESP_ERR_INVALID_STATE) {
            printf("被拒绝：正在上电窗口内，或距上次硬复位不足 %d ms\n",
                   APP_SERVO_HW_RESET_MIN_GAP_MS);
            return 1;
        }
        printf("失败：%s → 硬复位后 0x10 仍不应答，查排线 / PY32 固件 / 从机地址\n",
               esp_err_to_name(err));
        return 1;
    }

    printf("未知子命令 '%s'，打 `svo help`\n", sub);
    return 1;
}

/* ★v2 删除了 `batt` 命令：DC 供电没有电池，INA226 与 app_batt 都已移除。
   想看整机供电请直接量适配器输出，或用 spk/led 等命令观察负载表现。 */

/* ===================================================================== */
/* 命令：weather —— 和风天气：状态 / 立刻抓一次 / 配 Key                 */
/* ===================================================================== */

static int cmd_weather(int argc, char **argv)
{
    const char *sub = (argc > 1) ? argv[1] : "st";

    if (strcmp(sub, "st") == 0) {
        app_weather_stats_t s;
        app_weather_get_stats(&s);

        printf("模块   ：%s\n", s.started ? "已启动" : "**没起来（看开机日志）**");
#if APP_WEATHER_SOURCE == 1
        printf("数据源 ：中国天气网实况（免 Key，HTTP）\n");
#else
        printf("数据源 ：和风天气（需 Key，HTTPS）\n");
#endif
        printf("Key    ：%s\n", !s.need_key ? "不需要（当前数据源免 Key）"
                            : s.has_key ? "已配置（不回显）"
                                        : "**没有** → `weather key <key>`");
#if APP_WEATHER_SOURCE == 1
        printf("城市   ：%s（城市代码 %s）\n", s.city, s.loc);
#else
        printf("城市   ：%s（LocationID %s）\n", s.city, s.loc);
#endif
        if (s.has_data) {
            printf("缓存   ：%s %d°C 湿度 %d%%，%s（%u 秒前抓的，TTL %d 秒）\n",
                   s.text, s.temp_c, s.humi, s.fresh ? "有效" : "**已过期**",
                   (unsigned)s.age_s, APP_WEATHER_TTL_S);
        } else {
            printf("缓存   ：没有任何数据 → `weather now` 抓一次\n");
        }
        if (s.fc_has) {
            printf("预报   ：今天 %d~%d°C，空气质量%s（AQI %d）；明天 %s %d~%d°C\n",
                   s.low, s.high, s.quality[0] ? s.quality : "?", s.aqi,
                   s.tm_text[0] ? s.tm_text : "?", s.tm_low, s.tm_high);
        } else {
            printf("预报   ：没有数据（只影响温区/AQI/明天；实况照常）\n");
        }
        printf("抓取   ：%u 次（成功 %u / 失败 %u），上次 HTTP %d，耗时 %u ms\n",
               (unsigned)s.fetches, (unsigned)s.ok, (unsigned)s.err,
               s.last_http, (unsigned)s.last_ms);
        return 0;
    }

    /* 忽略 TTL 强制抓一次：调缓存逻辑时用 */
    if (strcmp(sub, "now") == 0) {
        if (!app_weather_available()) {
#if APP_WEATHER_SOURCE == 1
            printf("模块没起来（中国天气网源不需要 Key，看开机日志）\n");
#else
            printf("还没有 Key → `weather key <key>`\n");
#endif
            return 1;
        }
        if (!app_weather_refresh()) {
            printf("已有抓取在进行 / 模块没起来\n");
            return 1;
        }
        printf("已提交抓取，看后面的 `本地直答（天气）：…`\n");
        return 0;
    }

    if (strcmp(sub, "say") == 0) {
        char phrase[192];
        if (!app_weather_phrase(phrase, sizeof(phrase))) {
            printf("没有缓存 → 先 `weather now` 抓一次\n");
            return 1;
        }
        printf("播报：%s\n", phrase);
        if (!app_tts_available()) {
            printf("（TTS 未使能 → 只打印）\n");
            return 1;
        }
        return app_tts_speak(phrase) ? 0 : 1;
    }

    if (strcmp(sub, "key") == 0 && argc > 2) {
        return (app_weather_set_key(argv[2]) == ESP_OK) ? 0 : 1;
    }

    /* 换城市：中文名或 LocationID 都认（后台走 GeoAPI 查标准名 + ID）。
       不带参数 = 恢复 app_config.h 里的默认城市。 */
    if (strcmp(sub, "city") == 0) {
        const char *arg = (argc > 2) ? argv[2] : NULL;
        if (app_weather_set_city(arg) != ESP_OK) {
            printf("提交失败：模块没起来 / 上一次任务还没结束\n");
            return 1;
        }
        printf("已提交：%s（看后面的 `城市已设置：…`）\n",
               arg ? arg : "恢复默认城市");
        return 0;
    }

    if (strcmp(sub, "clear") == 0) {
        return (app_weather_clear_key() == ESP_OK) ? 0 : 1;
    }

    printf("用法：weather st               状态 + 缓存 + 抓取统计\n");
    printf("      weather now              立刻抓一次（几百字节，约 1 秒）\n");
    printf("      weather say              用云端 TTS 念当前缓存\n");
#if APP_WEATHER_SOURCE == 1
    printf("      weather city <代码>      换城市，如 `weather city 101210301`\n");
    printf("      weather city <中文名>    查代码再换，如 `weather city 秀洲`\n");
#else
    printf("      weather city <名或ID>    换城市，如 `weather city 嘉兴`\n");
#endif
    printf("      weather city             恢复固件默认城市\n");
    printf("      weather key <key>        保存和风天气 Key（当前数据源不需要）\n");
    printf("      weather clear            清除 Key\n");
    return 1;
}

/* ===================================================================== */
/* 命令：bus —— I2C 扫描                                                 */
/* ===================================================================== */

static int cmd_bus(int argc, char **argv)
{
    (void)argc; (void)argv;

    const char *sc = (BSP_TP_SCL == GPIO_NUM_17) ? "IO17" : "?";
    const char *sd = (BSP_TP_SDA == GPIO_NUM_18) ? "IO18" : "?";

    printf("I2C0 扫描（SCL=%s SDA=%s，100kHz，仅 M1 一处 4.7k 上拉）\n", sc, sd);

    if (bsp_i2c_init() != ESP_OK) {
        printf("**总线打不开** —— 这不是“某器件不在”，是总线本身的问题\n");
        return 1;
    }

    int found = 0;
    for (uint8_t a = 0x08; a <= 0x77; a++) {
        if (!bsp_i2c_probe(a)) continue;
        found++;
        const char *who = "";
        switch (a) {
        case BSP_I2C_ADDR_PY32:   who = " ← PY32 舵机板"; break;
        case BSP_I2C_ADDR_FT5426: who = " ← FT5426 触摸"; break;
        case BSP_I2C_ADDR_BH1750: who = " ← BH1750 光感"; break;
        default: break;
        }
        printf("  0x%02X ACK%s\n", a, who);
    }
    printf("共 %d 个器件应答\n", found);
    if (found == 0) {
        printf("**一个都没有** —— 查上拉电阻 / SDA-SCL 是否被某块板拉死\n");
    } else if (found < 3) {
        printf("注意：应有 3 个（0x10 舵机 / 0x23 光感 / 0x38 触摸）。缺谁就查谁\n");
    }
    return 0;
}

/* ===================================================================== */
/* 命令：led —— WS2812 灯环（8 颗 @ IO39）                               */
/* ===================================================================== */

/* 0~255 的十进制/十六进制解析（"0x40" 也认） */
static bool arg_u8(const char *s, uint8_t *out)
{
    char *end = NULL;
    long v = strtol(s, &end, 0);
    if (!s || end == s || *end != '\0' || v < 0 || v > 255) return false;
    *out = (uint8_t)v;
    return true;
}

static void led_usage(void)
{
    printf(
        "用法：\n"
        "  led                        本帮助 + 当前状态\n"
        "  led status                 状态（效果/颜色/亮度/电源/灯珠数）\n"
        "  led on | off               常亮（用当前颜色） / 全灭并断电\n"
        "  led color <R> <G> <B>      设基色（0~255）并切到常亮\n"
        "  led fill  <R> <G> <B>      整环填色（手动模式）\n"
        "  led pixel <i> <R> <G> <B>  单颗点控（i=0~7，手动模式）\n"
        "  led bright <0~100>         软件亮度（8 颗全白 ~0.5A，慎用 100）\n"
        "  led effect <off|solid|breath|rainbow|chase>\n"
        "  led scene [名称]           看/切场景联动（不带参数=查看）\n"
        "      名称：idle listen think speak wake happy sad angry | none\n"
        "      none = 退出场景层，交回手动设置\n"
        "\n"
        "示例：led effect rainbow / led bright 25 / led pixel 0 255 0 0\n"
        "      led scene think（模拟云端识别中）/ led scene none\n"
        "上位机：python tools/periph_tuner.py（灯环 / 光感 / 喇叭 三页）\n");
}

static void led_print_status(void)
{
    app_led_status_t st;
    app_led_get_status(&st);
    /* ★这行是 tools/periph_tuner.py 的解析锚点，改格式请同步改 Python。
       scene 追加在行尾：Python 用的是 re.search（不要求整行），
       新增字段不会破坏 RE_LED_STATUS 的匹配。 */
    printf("led: effect=%s bright=%u r=%u g=%u b=%u power=%d ready=%d count=%u scene=%s\n",
           app_led_effect_name(st.effect), (unsigned)st.bright,
           (unsigned)st.r, (unsigned)st.g, (unsigned)st.b,
           st.power ? 1 : 0, st.ready ? 1 : 0, (unsigned)st.count,
           app_led_scene_name(st.scene));
}

static int cmd_led(int argc, char **argv)
{
    if (argc < 2 || !strcmp(argv[1], "help")) {
        led_usage();
        led_print_status();
        return 0;
    }

    const char *sub = argv[1];

    if (!strcmp(sub, "status")) {
        led_print_status();
        return 0;
    }

    if (!strcmp(sub, "on")) {
        app_led_set_effect(APP_LED_SOLID);
        led_print_status();
        return 0;
    }
    if (!strcmp(sub, "off")) {
        app_led_set_effect(APP_LED_OFF);
        printf("led: effect=off（已清灯珠并断 +5V_LED）\n");
        return 0;
    }

    if (!strcmp(sub, "color") || !strcmp(sub, "fill")) {
        uint8_t r, g, b;
        if (argc < 5 || !arg_u8(argv[2], &r) || !arg_u8(argv[3], &g) || !arg_u8(argv[4], &b)) {
            printf("用法：led %s <R> <G> <B>（0~255）\n", sub);
            return 1;
        }
        if (!strcmp(sub, "color")) {
            app_led_set_color(r, g, b);
            app_led_set_effect(APP_LED_SOLID);
            printf("led: effect=solid r=%u g=%u b=%u\n",
                   (unsigned)r, (unsigned)g, (unsigned)b);
        } else {
            app_led_fill(r, g, b);
            printf("led: effect=manual fill r=%u g=%u b=%u\n",
                   (unsigned)r, (unsigned)g, (unsigned)b);
        }
        return 0;
    }

    if (!strcmp(sub, "pixel")) {
        uint8_t i, r, g, b;
        if (argc < 6 || !arg_u8(argv[2], &i) || !arg_u8(argv[3], &r) ||
            !arg_u8(argv[4], &g) || !arg_u8(argv[5], &b) || i >= APP_LED_COUNT) {
            printf("用法：led pixel <0~%d> <R> <G> <B>\n", APP_LED_COUNT - 1);
            return 1;
        }
        app_led_set_pixel(i, r, g, b);
        printf("led: effect=manual idx=%u r=%u g=%u b=%u\n",
               (unsigned)i, (unsigned)r, (unsigned)g, (unsigned)b);
        return 0;
    }

    if (!strcmp(sub, "bright")) {
        uint8_t pct;
        if (argc < 3 || !arg_u8(argv[2], &pct) || pct > 100) {
            printf("用法：led bright <0~100>（当前 %u）\n",
                   (unsigned)app_led_get_brightness());
            return 1;
        }
        app_led_set_brightness(pct);
        printf("led: bright=%u\n", (unsigned)pct);
        return 0;
    }

    if (!strcmp(sub, "effect")) {
        app_led_effect_t e;
        if (argc < 3 || !app_led_effect_from_name(argv[2], &e) || e == APP_LED_MANUAL) {
            printf("用法：led effect <off|solid|breath|rainbow|chase>\n");
            return 1;
        }
        app_led_set_effect(e);
        printf("led: effect=%s\n", app_led_effect_name(e));
        return 0;
    }

    if (!strcmp(sub, "scene")) {
        if (argc < 3) {
            printf("led: scene=%s（idle/listen/think/speak/wake/happy/sad/angry/none）\n",
                   app_led_scene_name(app_led_scene_get()));
            return 0;
        }
        if (!strcmp(argv[2], "none")) {
            app_led_scene_release();
            printf("led: scene=none（场景层不再接管，后续对话事件不会改灯）\n");
            return 0;
        }
        app_led_scene_t sc;
        if (!app_led_scene_from_name(argv[2], &sc) || sc == APP_LED_SCENE_NONE) {
            printf("未知场景 '%s'，打 `led help`\n", argv[2]);
            return 1;
        }
        app_led_scene_set(sc);
        printf("led: scene=%s effect=%s（会按该场景的保持时长自动回落）\n",
               app_led_scene_name(sc), app_led_effect_name(app_led_get_effect()));
        return 0;
    }

    printf("未知子命令 '%s'，打 `led help`\n", sub);
    return 1;
}

/* ===================================================================== */
/* 命令：pir —— 人体红外（HC-SR501 类 @ IO4）                            */
/* ===================================================================== */

static void pir_usage(void)
{
    printf(
        "用法：\n"
        "  pir                    本帮助 + 当前状态\n"
        "  pir status             一行状态（tools/pir_tuner.py 按这个解析）\n"
        "  pir watch [秒]         连续打印电平变化（默认 10 秒）\n"
        "  pir on | off           迎宾事件开关（关掉仍然统计）\n"
        "  pir clear              统计清零\n"
        "\n"
        "判读：手在模块前晃动 → level=1；保持多久由模块上的【延时】电位器决定。\n"
        "      两次迎宾至少间隔 %d 秒（%s），但 triggers 照常累加。\n"
        "      一直 level=0 且 triggers=0 → 先查 VCC/GND 与 OUT 是否接 IO4。\n",
        APP_PIR_COOLDOWN_MS / 1000, "APP_PIR_COOLDOWN_MS");
}

static void pir_print_status(void)
{
    app_pir_stats_t st;
    app_pir_get_stats(&st);

    /* ★tools/pir_tuner.py 的解析锚点，改格式请同步改 Python。
       last=-1 表示"还没触发过"（内部是 0xFFFFFFFF，这里换成更好读的 -1）。 */
    printf("pir: level=%d enabled=%d triggers=%u edges=%u busy=%ums total=%ums last=%dms cool=%ums\n",
           st.level, st.enabled ? 1 : 0,
           (unsigned)st.triggers, (unsigned)st.edges,
           (unsigned)st.busy_ms, (unsigned)st.high_total_ms,
           (st.last_trig_ms == 0xFFFFFFFFu) ? -1 : (int)st.last_trig_ms,
           (unsigned)st.cooldown_ms);
}

/* 连续观察：只在电平变化时打印，比 50ms 刷一行好用得多 */
static void pir_watch(int seconds)
{
    const int64_t t0 = esp_timer_get_time();
    int  last    = -1;
    int  changes = 0;

    printf("pir: watch %d 秒（手在模块前晃动，看 level 变化）\n", seconds);

    while ((esp_timer_get_time() - t0) < (int64_t)seconds * 1000000) {
        app_pir_stats_t st;
        app_pir_get_stats(&st);
        if (st.level != last) {
            printf("pir: t=%ums level=%d%s\n",
                   (unsigned)((esp_timer_get_time() - t0) / 1000), st.level,
                   (last < 0) ? "（初始）" : "");
            last = st.level;
            changes++;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    printf("pir: watch 结束（%d 秒，%d 次变化）\n", seconds, changes);
}

static int cmd_pir(int argc, char **argv)
{
    if (argc < 2 || !strcmp(argv[1], "help")) {
        pir_usage();
        pir_print_status();
        return 0;
    }

    const char *sub = argv[1];

    if (!strcmp(sub, "status")) {
        pir_print_status();
        return 0;
    }

    if (!strcmp(sub, "watch")) {
        int sec = 10;
        if (argc >= 3) {
            char *end = NULL;
            const long v = strtol(argv[2], &end, 10);
            if (!end || *end != '\0' || v <= 0 || v > 120) {
                printf("用法：pir watch <1~120 秒>\n");
                return 1;
            }
            sec = (int)v;
        }
        pir_watch(sec);
        return 0;
    }

    if (!strcmp(sub, "on") || !strcmp(sub, "off")) {
        app_pir_enable(!strcmp(sub, "on"));
        pir_print_status();
        return 0;
    }

    if (!strcmp(sub, "clear")) {
        app_pir_clear();
        pir_print_status();
        return 0;
    }

    printf("未知子命令 '%s'，打 `pir help`\n", sub);
    return 1;
}

/* ===================================================================== */
/* 命令：als —— BH1750 光感 / 自动背光                                    */
/* ===================================================================== */

static void als_usage(void)
{
    printf(
        "用法：\n"
        "  als                        本帮助 + 当前状态\n"
        "  als status                 present/auto/lux/backlight\n"
        "  als read                   立刻读一次（不等 1s 采样周期）\n"
        "  als auto <0|1>             关闭/打开自动背光（0=手动，仍继续采样）\n"
        "  als bl <0~100>             手动背光（会自动关掉 auto，避免被抢回去）\n"
        "\n"
        "分级映射：<10lx→8%%  10~100→30%%  100~1000→60%%  >1000→100%%（±20%% 迟滞）\n");
}

static void als_print_status(void)
{
    printf("als: present=%d auto=%d lux=%.1f bl=%u%%\n",
           app_als_is_present() ? 1 : 0, app_als_is_auto() ? 1 : 0,
           app_als_last_lux(), (unsigned)st7789_backlight_get());
}

static int cmd_als(int argc, char **argv)
{
    if (argc < 2 || !strcmp(argv[1], "help")) {
        als_usage();
        als_print_status();
        return 0;
    }

    const char *sub = argv[1];

    if (!strcmp(sub, "status")) {
        als_print_status();
        return 0;
    }

    if (!strcmp(sub, "read")) {
        if (!app_als_is_present()) {
            printf("als: present=0（BH1750 不在总线上，先 `bus` 扫一遍）\n");
            return 1;
        }
        float lux = 0;
        esp_err_t err = bsp_als_read_lux(&lux);
        if (err != ESP_OK) {
            printf("als: read failed (%s)\n", esp_err_to_name(err));
            return 1;
        }
        /* ★periph_tuner.py 的解析锚点 */
        printf("als: lux=%.1f\n", lux);
        return 0;
    }

    if (!strcmp(sub, "auto")) {
        if (argc < 3) {
            printf("用法：als auto <0|1>\n");
            return 1;
        }
        const bool on = (atoi(argv[2]) != 0);
        app_als_set_auto(on);
        printf("als: auto=%d\n", on ? 1 : 0);
        return 0;
    }

    if (!strcmp(sub, "bl")) {
        uint8_t pct;
        if (argc < 3 || !arg_u8(argv[2], &pct) || pct > 100) {
            printf("用法：als bl <0~100>\n");
            return 1;
        }
        app_als_set_auto(false);            /* 手动优先，否则下一轮就被抢回去 */
        st7789_backlight_set(pct);
        printf("als: auto=0 bl=%u%%\n", (unsigned)pct);
        return 0;
    }

    printf("未知子命令 '%s'，打 `als help`\n", sub);
    return 1;
}

/* ===================================================================== */
/* 命令：spk —— MAX98357A 功放 / 喇叭                                    */
/* ===================================================================== */

static void spk_print_status(void)
{
    /* ★periph_tuner.py 的解析锚点（追加字段在行尾，re.search 仍能匹配）
       amp = 软件记录的 SD 状态；sd = IO7 的【真实电平】；tx = I2S0 是否就绪。
       ★v2 去掉了 5v= 字段：DC 直供后没有可切的 5V 轨，功放永远有电。 */
    printf("spk: amp=%d vol=%.1fdB rate=%d tx=%d sd=%d\n",
           bsp_audio_amp_is_enabled() ? 1 : 0,
           bsp_audio_get_volume_db(), BSP_AUDIO_SAMPLE_RATE,
           bsp_audio_out_is_ready() ? 1 : 0,
           bsp_audio_amp_gpio_level());
}

static void spk_usage(void)
{
    printf(
        "用法：\n"
        "  spk                        本帮助 + 当前状态\n"
        "  spk status                 amp / 音量 / 采样率 / SD 电平 / 5V 轨\n"
        "  spk tone <Hz> <ms> [amp]   单频正弦（amp 0~1，默认 0.3）\n"
        "  spk sweep <f0> <f1> <ms>   线性扫频（100~6000Hz 扫一遍最直观）\n"
        "  spk vol <dB>               软件音量（-40~+12）\n"
        "  spk on | off               功放 SD 使能（低=静音，会有一声轻响）\n"
        "\n"
        "注：MAX98357A 走 I2S0（16kHz/16bit/STEREO，L/R 复制），无 codec、无硬件音量。\n"
        "    没有声音时依次查：spk status 的 amp=1 / 5V 轨是否开 / SD(IO7) 电平。\n");
}

static int cmd_spk(int argc, char **argv)
{
    if (argc < 2 || !strcmp(argv[1], "help")) {
        spk_usage();
        spk_print_status();
        return 0;
    }

    const char *sub = argv[1];

    if (!strcmp(sub, "status")) {
        spk_print_status();
        return 0;
    }

    if (!strcmp(sub, "tone")) {
        if (argc < 4) {
            printf("用法：spk tone <Hz> <ms> [amp]\n");
            return 1;
        }
        const float f  = (float)atof(argv[2]);
        const long  ms = strtol(argv[3], NULL, 0);
        const float a  = (argc >= 5) ? (float)atof(argv[4]) : 0.3f;
        if (ms <= 0 || ms > 10000) {
            printf("ms 取 1~10000\n");
            return 1;
        }
        esp_err_t err = bsp_audio_tone(f, (uint32_t)ms, a);
        if (err != ESP_OK) {
            printf("spk: tone failed (%s)\n", esp_err_to_name(err));
            return 1;
        }
        printf("spk: tone %.0fHz %ldms done\n", f, ms);
        return 0;
    }

    if (!strcmp(sub, "sweep")) {
        if (argc < 5) {
            printf("用法：spk sweep <f0> <f1> <ms>\n");
            return 1;
        }
        const float f0 = (float)atof(argv[2]);
        const float f1 = (float)atof(argv[3]);
        const long  ms = strtol(argv[4], NULL, 0);
        if (ms <= 0 || ms > 10000 || f0 < 20 || f1 < 20) {
            printf("参数越界（Hz>=20，ms 1~10000）\n");
            return 1;
        }

        /* 20ms 一段，频率线性插值：足够听出扫频方向，又不需要新接口 */
        enum { SEG_MS = 20 };
        const int segs = (int)(ms / SEG_MS);
        for (int i = 0; i < segs; i++) {
            const float f = f0 + (f1 - f0) * (float)i / (float)(segs > 1 ? segs - 1 : 1);
            if (bsp_audio_tone(f, SEG_MS, 0.25f) != ESP_OK) break;
        }
        printf("spk: sweep %.0f→%.0fHz %ldms done\n", f0, f1, ms);
        return 0;
    }

    if (!strcmp(sub, "vol")) {
        if (argc < 3) {
            printf("用法：spk vol <dB>（当前 %.1f）\n", bsp_audio_get_volume_db());
            return 1;
        }
        bsp_audio_set_volume_db((float)atof(argv[2]));
        printf("spk: vol=%.1fdB\n", bsp_audio_get_volume_db());
        return 0;
    }

    if (!strcmp(sub, "on") || !strcmp(sub, "off")) {
        const bool on = !strcmp(sub, "on");
        bsp_audio_amp_enable(on);
        printf("spk: amp=%d\n", on ? 1 : 0);
        return 0;
    }

    printf("未知子命令 '%s'，打 `spk help`\n", sub);
    return 1;
}

/* ===================================================================== */
/* 命令：mic —— 麦克风电平 / VAD / 声源定位                              */
/* ===================================================================== */

/*
 * 这一条命令的存在理由与 svo 一样：触摸屏只是"看"，命令行才是"量"。
 * 特别是标定 ZTS6672 的移位量、VAD 门限，必须一边说话一边看数，
 * 而串口可以在电脑上留日志。
 */

/* 20 格文本电平条（CLI 没有图形，用 # / . 表意） */
static void mic_bar(char *out, uint8_t pct)
{
    const int cells = 20;
    int fill = (int)((pct * (unsigned)cells + 50u) / 100u);
    if (fill > cells) fill = cells;

    for (int i = 0; i < cells; i++) out[i] = (i < fill) ? '#' : '.';
    out[cells] = '\0';
}

static void mic_usage(void)
{
    printf(
        "用法：\n"
        "  mic                        本帮助 + 当前状态\n"
        "  mic st                     当前状态（电平条 / VAD / 方位角）\n"
        "  mic level [秒]             连续打印电平（默认 5 秒；写 0 = 一直打，按 RESET 退出）\n"
        "  mic doa   [秒]             连续打印方位角 —— 站在【左侧】拍手应显示 LEFT\n"
        "  mic shift <0..24>          24→16bit 右移量（默认 16；越小越响，越容易削顶）\n"
        "  mic vad <dBFS>             设 VAD 门限（当前 %.1f；静音电平 +12dB 左右合适）\n"
        "  mic dist <米>              设两耳间距（当前 %.3f m，结构定稿 0.10）\n"
        "  mic mirror <0|1>           左右镜像（两耳的 L/R 跳线焊反了用这个，别改线）\n"
        "  mic peakclr                清峰值保持\n"
        "  mic selftest [秒]          录 N 秒（默认 3）打印 raw 峰值/RMS/削顶\n"
        "\n"
        "角度约定：0°=正左  90°=正前方（分辨率最优）  180°=正右\n"
        "判读顺序：① 先看 blocks 是否为 0（0 = 接线问题，后面的数都没意义）\n"
        "          ② 再看静音时的电平（应低于 -55dB）→ 据此定 VAD 门限\n"
        "          ③ 最后才看 DOA（要先能稳定判出 VOICE，角度才有意义）\n",
        (double)app_mic_get_vad_dbfs(), (double)app_mic_get_mic_dist());
}

static void mic_status(void)
{
    app_mic_stats_t s;
    app_mic_get_stats(&s);

    char bl[24], br[24];
    mic_bar(bl, s.level_l_pct);
    mic_bar(br, s.level_r_pct);

    printf("麦克风：%s\n",
           !s.inited ? "**不可用（I2S1 打开失败）**"
                     : (s.running ? "运行中" : "已暂停"));
    printf("  参数：右移量=%u  VAD门限=%.1f dBFS  两耳间距=%.3f m  左右镜像=%s\n",
           (unsigned)s.mic_shift, (double)app_mic_get_vad_dbfs(),
           (double)app_mic_get_mic_dist(), app_mic_get_doa_mirror() ? "开" : "关");

    printf("  左耳 [%s] %6.1f dB  峰值 %6.1f dB  削顶 %u%%\n",
           bl, (double)s.rms_l_db, (double)s.peak_l_db, (unsigned)s.clip_pct_l);
    printf("  右耳 [%s] %6.1f dB  峰值 %6.1f dB  削顶 %u%%\n",
           br, (double)s.rms_r_db, (double)s.peak_r_db, (unsigned)s.clip_pct_r);

    if (s.voice) printf("  VAD ：说话中（已持续 %.1f s）\n", (double)s.voice_ms / 1000.0);
    else         printf("  VAD ：静音\n");

    if (s.doa_valid) {
        printf("  DOA ：%s %.1f°  有效帧 %u\n",
               app_mic_doa_side_str(s.doa_deg), (double)s.doa_deg,
               (unsigned)s.doa_frames);
    } else {
        printf("  DOA ：无（相关度不足 / 没在说话）  有效帧 %u\n", (unsigned)s.doa_frames);
    }

    if (s.blocks == 0) {
        printf("  ★累计 0 块：一帧都没读到 —— 查 ZTS6672 的 SCK/WS/SD 与 L/R 跳线\n");
    } else {
        printf("  累计 %u 块\n", (unsigned)s.blocks);
    }
}

/* 连续观察。seconds <= 0 表示一直打（Ctrl+C / RESET 停） */
static int mic_watch(bool want_doa, int seconds)
{
    app_mic_stats_t s;
    const int ticks = (seconds > 0) ? seconds * 10 : 0;    /* 100ms 一次 */

    for (int i = 0; ticks == 0 || i < ticks; i++) {
        app_mic_get_stats(&s);

        if (want_doa) {
            if (s.doa_valid) {
                printf("DOA  %s %5.1f°   (L%6.1f R%6.1f dB)%s\n",
                       app_mic_doa_side_str(s.doa_deg), (double)s.doa_deg,
                       (double)s.rms_l_db, (double)s.rms_r_db,
                       s.voice ? "" : "  [非语音帧，仅供参考]");
            } else {
                printf("DOA  --      (L%6.1f R%6.1f dB)  %s\n",
                       (double)s.rms_l_db, (double)s.rms_r_db,
                       s.voice ? "语音中但相关度不足" : "静音（先说话/拍手）");
            }
        } else {
            char bl[24], br[24];
            mic_bar(bl, s.level_l_pct);
            mic_bar(br, s.level_r_pct);
            printf("L[%s]%6.1f dB  R[%s]%6.1f dB  %s\n",
                   bl, (double)s.rms_l_db, br, (double)s.rms_r_db,
                   s.voice ? "VOICE" : "     ");
        }

        fflush(stdout);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    return 0;
}

static int cmd_mic(int argc, char **argv)
{
    /* ---- mic / mic help ---- */
    if (argc < 2 || strcmp(argv[1], "help") == 0) {
        mic_usage();
        if (argc < 2) mic_status();
        return 0;
    }

    const char *sub = argv[1];

    if (strcmp(sub, "st") == 0) {
        mic_status();
        return 0;
    }

    if (strcmp(sub, "level") == 0 || strcmp(sub, "doa") == 0) {
        long sec = 5;
        if (argc >= 3 && strcmp(argv[2], "0") == 0) sec = 0;      /* 0 = 一直打 */
        else if (argc >= 3 && !parse_long(argv[2], &sec)) {
            printf("用法：mic %s [秒]（0 = 一直打）\n", sub);
            return 1;
        }
        printf("开始打印 %s（每秒 10 行%s）\n",
               strcmp(sub, "doa") == 0 ? "方位角" : "电平",
               (sec == 0) ? "，按 RESET 或掉电才停" : "");
        return mic_watch(strcmp(sub, "doa") == 0, (int)sec);
    }

    if (strcmp(sub, "shift") == 0) {
        long v;
        if (argc < 3 || !parse_long(argv[2], &v) || v < 0 || v > 24) {
            printf("用法：mic shift <0..24>   当前 = %u\n",
                   (unsigned)bsp_audio_get_mic_shift());
            return 1;
        }
        bsp_audio_set_mic_shift((uint8_t)v);
        printf("右移量 → %ld（越小越响，也越容易削顶；用 `mic st` 看削顶比例）\n", v);
        return 0;
    }

    if (strcmp(sub, "vad") == 0) {
        char *end = NULL;
        if (argc < 3) {
            printf("用法：mic vad <dBFS>   当前 = %.1f\n", (double)app_mic_get_vad_dbfs());
            return 1;
        }
        float db = strtof(argv[2], &end);
        if (end == argv[2]) {
            printf("不是合法数字：%s\n", argv[2]);
            return 1;
        }
        app_mic_set_vad_dbfs(db);
        return 0;
    }

    if (strcmp(sub, "dist") == 0) {
        char *end = NULL;
        if (argc < 3) {
            printf("用法：mic dist <米>   当前 = %.3f\n", (double)app_mic_get_mic_dist());
            return 1;
        }
        float m = strtof(argv[2], &end);
        if (end == argv[2]) {
            printf("不是合法数字：%s\n", argv[2]);
            return 1;
        }
        app_mic_set_mic_dist(m);
        return 0;
    }

    if (strcmp(sub, "mirror") == 0) {
        long v;
        if (argc < 3 || !parse_long(argv[2], &v)) {
            printf("用法：mic mirror <0|1>   当前 = %s\n",
                   app_mic_get_doa_mirror() ? "1（左右已互换）" : "0");
            return 1;
        }
        app_mic_set_doa_mirror(v != 0);
        printf("DOA 左右镜像 → %s\n", v ? "开" : "关");
        return 0;
    }

    if (strcmp(sub, "peakclr") == 0) {
        app_mic_clear_peak();
        printf("峰值保持已清零\n");
        return 0;
    }

    if (strcmp(sub, "selftest") == 0) {
        long sec = 3;
        if (argc >= 3 && (!parse_long(argv[2], &sec) || sec < 1 || sec > 30)) {
            printf("用法：mic selftest [1..30]（秒）\n");
            return 1;
        }
        bsp_audio_mic_selftest((int)sec);
        return 0;
    }

    printf("未知子命令 '%s'，打 `mic help`\n", sub);
    return 1;
}

/* ===================================================================== */
/* 命令：voice —— 语音唤醒（esp-sr AFE + WakeNet）                        */
/* ===================================================================== */

/*
 * 这一条的关键作用是【把"识别"、"会话"、"执行"三段分开看】：
 *   voice st      只能证明"采集与识别"这一半
 *   voice trig    只能证明"转头与眨眼"那一半
 *   voice listen  只能证明"应答音 → 录音 → 句尾判决"这一段（不经过识别）
 * 喊不醒时先看 st 里的 feed_blocks（不涨 → 采集问题），
 * 能唤醒但没反应时敲 trig（有反应 → 问题在识别阈值/唤醒词），
 * 能唤醒也能动、但录不到话时敲 listen（能录到 → 问题在唤醒后的时序）。
 */

static void voice_usage(void)
{
    printf(
        "用法：\n"
        "  voice                      本帮助 + 当前状态\n"
        "  voice st                   状态（电平 / 已喂帧数 / 唤醒次数 / 会话 / AEC）\n"
        "  voice listen               手动开始一轮会话（应答音 → 录一句 → 结束音）\n"
        "  voice follow               手动开一个免唤醒续听窗口（不播提示音，直接说话）\n"
        "  voice echo [秒]            回声消除自检：播 N 秒噪声（默认 6），打印抑制量\n"
        "  voice refdelay <ms>        参考信号延迟（默认 %.0f；抑制量不够时微调，改完复测）\n"
        "  voice peakclr              清电平峰值保持（清零后说一句话，再看 voice st）\n"
        "  voice trig                 手动触发一次唤醒动作（转头 + 眨眼），不依赖识别\n"
        "  voice off                  暂停语音前端，把 I2S1 还给 [MIC] 页\n"
        "  voice on                   恢复语音前端（重新接管 I2S1）\n"
        "\n"
        "★唤醒后会发生什么（会话窗口）：应答音（上行两声）→ 录你说的这一句 →\n"
        "  说完静音 %d ms → 结束音（下行两声），串口打出这一句的时长/样本数/峰值。\n"
        "  提示音是播完才开录的 —— 听到\"叮\"之后再开口，别抢。\n"
        "\n"
        "★唤醒之后只说一句话：录到静音收尾 → 整句 PCM 送云端识别（app_nls）。\n"
        "  离线命令词、命令动作、本地意图、离线语音包都已删除 ——\n"
        "  设备不会自己动、也不会自己回答，只打一行\"识别结果（…）：xxx\"，\n"
        "  回答交给云端（PC 调试台看到这行才会去问大模型）。\n"
        "\n"
        "★回声消除（AEC）：本项目没有 codec、没有硬件回采，所以播放的 PCM 由软件\n"
        "  复制一份当参考喂回 AFE。`voice echo` 就是量它到底消掉了多少 dB：\n"
        "  麦克风原始电平 - AFE 输出电平。≥15dB 算良好；不够就先调 refdelay。\n"
        "\n"
        "★AFE 与 [MIC] 页（app_mic）都读 I2S1，是【互斥】的：\n"
        "  语音开着时 [MIC] 页的能量条是冻住的（app_mic 被暂停），这是设计如此，\n"
        "  不代表麦克风坏。要用 [MIC] 页看电平/DOA，先 `voice off`。\n"
        "\n"
        "★唤不醒时按这个顺序查（voice st 里三项就够）：\n"
        "  ① feed_blocks 一直是 0      → 采集卡住：I2S1 的问题，不是识别问题\n"
        "  ② 电平峰值一直 < -80 dBFS   → 麦克风全静音：查 ZTS6672 供电/接线/L-R 跳线\n"
        "  ③ 唤醒词那行显示 无(0)      → AFE 没启用 WakeNet：查 menuconfig / model 分区\n"
        "  ④ 能唤醒但一直\"没听到有效说话\" → 提示音后开口太晚，或麦克风增益太低\n",
        (double)bsp_audio_get_ref_delay_ms(), APP_VOICE_END_SILENCE_MS);
}

static void voice_status(void)
{
    app_voice_stats_t s;
    app_voice_get_stats(&s);

    printf("语音前端：%s\n",
           !s.afe_ok ? "**未启动（AFE 创建失败：查 model 分区/内存）**"
                     : (s.running ? "运行中" : "已暂停"));
    printf("  唤醒词：期望 \"%s\"  实际模型：%s  输入格式：%s\n",
           s.wake_word, s.wake_model, s.input_format);
    printf("  命中次数：%u", (unsigned)s.wake_count);
    if (s.wake_count) printf("（最近一次：%.1f 秒前）", (double)s.last_wake_ms / 1000.0);
    printf("\n");

    /* ---- 采集与电平（判断"到底是没声音还是识别不出来"的关键三项之一） ---- */
    printf("  采集：已喂 %u 帧，失败 %u 次；AFE 已吐出 %u 帧\n",
           (unsigned)s.feed_blocks, (unsigned)s.feed_errs, (unsigned)s.fetch_blocks);
    /* 回答 "Ringbuffer of AFE(FEED) is full"：AFE 丢帧 = 采集数据真被丢了；
       fetch 间隔 = 这个任务有没有被别的活挤住（正常就是一帧）。 */
    printf("  实时性：AFE 丢帧 %u 次，AFE 无输出 %u 次，fetch 迟到 %u 次"
           "（最大间隔 %u ms / 最近 %u ms，ringbuf %.2f）\n",
           (unsigned)s.feed_drops, (unsigned)s.fetch_nulls, (unsigned)s.fetch_late,
           (unsigned)s.fetch_max_gap_ms, (unsigned)s.fetch_gap_ms,
           (double)s.ringbuf_pct);
    /* ★这一行是"唤不醒"的机械原因：afe_feed() 里同步跑 DPS，超预算就没救 */
    printf("  加工耗时：最近 %u ms / 峰值 %u ms（预算 %u ms/帧，超预算 %u 帧）%s\n",
           (unsigned)s.feed_proc_ms, (unsigned)s.feed_proc_max_ms,
           (unsigned)s.feed_budget_ms, (unsigned)s.feed_over_budget,
           (s.feed_budget_ms && s.feed_proc_max_ms > s.feed_budget_ms)
               ? "  ★余量不足 → 随时掉帧" : "");
    printf("  电平：L 当前 %6.1f / 峰值 %6.1f dBFS    R 当前 %6.1f / 峰值 %6.1f dBFS"
           "   （左右差 %.1f dB）\n",
           (double)s.mic_live_l_db, (double)s.mic_peak_l_db,
           (double)s.mic_live_r_db, (double)s.mic_peak_r_db, (double)s.lr_diff_db);
    printf("  麦克风增益：移位量 %u", (unsigned)s.mic_shift);
    if (s.shift_tip > 0) {
        printf("  ★建议改成 %d（约 +%d dB）—— 唤醒灵敏度最大的一个旋钮\n",
               s.shift_tip, (int)(s.mic_shift - (uint8_t)s.shift_tip) * 6);
    } else if (s.shift_tip == 0) {
        printf("  （峰值已在 -18~-12dBFS 的合理区间）\n");
    } else {
        printf("  （峰值在地板上 → 不是增益问题，先查有没有音频进来）\n");
    }

    /* ---- AFE 模块开关 ---- */
    printf("  AFE 模块：唤醒词=%s(%d)  AEC=%d  SE=%d  NS=%d  VAD=%d\n",
           s.wakenet_model ? s.wakenet_model : "无", (int)s.wakenet_init,
           (int)s.aec_init, (int)s.se_init, (int)s.ns_init, (int)s.vad_init);

    /* ---- 回声消除（AEC）：回答"机器人自己说话时会不会被自己吵到" ---- */
    if (!s.ref_on) {
        printf("  回声消除：**参考回灌不可用** → 没有 AEC（输入格式 %s，看开机日志）\n",
               s.input_format);
    } else if (!s.aec_init) {
        printf("  回声消除：**未启用**（输入格式 %s）→ 喇叭一出声就会被当成说话\n",
               s.input_format);
    } else {
        printf("  回声消除：已启用（输入 %s，参考延迟 %.1f ms）\n",
               s.input_format, (double)s.ref_delay_ms);
        if (s.playing) {
            const float mic = (s.mic_live_l_db > s.mic_live_r_db)
                            ? s.mic_live_l_db : s.mic_live_r_db;
            printf("            **正在放音**：麦克风 %.1f / AFE 输出 %.1f → 抑制 %.1f dB\n",
                   (double)mic, (double)s.afe_out_db, (double)s.aec_att_db);
        } else {
            printf("            （此刻没在放音，抑制量没有意义）实测用 `voice echo 6`\n");
        }
    }

    /* ---- 会话窗口（唤醒后的一轮：应答音 → 录一句 → 结束音） ---- */
    if (!s.session_ok) {
        printf("  会话窗口：**不可用**（录音缓冲分配失败 → 只有唤醒；看开机日志确认）\n");
    } else {
        static const char *sess_name[] = { "待机", "播应答音", "在听（录音中）",
                                           "播报中（TTS 阶段）" };
        const int si = ((int)s.session >= 0 && (int)s.session <= 3) ? (int)s.session : 0;
        printf("  会话窗口：%s   已完成 %u 轮\n", sess_name[si], (unsigned)s.session_count);
        if (s.session == APP_VOICE_SESSION_LISTEN) {
            printf("            本轮已录 %u ms / %u 样本，实时峰值 %.1f dBFS%s\n",
                   (unsigned)s.utt_ms, (unsigned)s.utt_samples, (double)s.utt_peak_db,
                   app_voice_followup_active() ? "（免唤醒续听中）" : "");
        }
        if (s.last_utt_ms >= 0) {
            printf("            上一句：%d ms / %d 样本 / 峰值 %.1f dBFS\n",
                   s.last_utt_ms, s.last_utt_samples, (double)s.last_utt_peak_db);
        } else {
            printf("            还没录到过一整句（喊一次唤醒词，或直接 `voice listen`）\n");
        }
    }

    printf("  唤醒动作：%s%s\n", s.turn_enable ? "转头 + 眨眼" : "只眨眼",
           s.turn_enable ? "" : "（APP_VOICE_TURN_ENABLE=0）");
    if (s.turn_enable) printf("  转头关节：J%d（约 ±%d 度摆幅）\n", s.turn_joint,
                              (int)(APP_VOICE_TURN_DEG100 / 10));
    printf("  当前表情系统：好感度=%d\n", mood_value());

    /* ---- 结论式提示：直接把"下一步该干什么"说出来 ---- */
    if (s.feed_budget_ms && s.feed_proc_max_ms > s.feed_budget_ms) {
        printf("  ★结论：单帧加工峰值 %u ms，而一帧只有 %u ms 的预算（超预算 %u 帧）。\n"
               "    afe_feed() 是【同步】跑 AEC/SE/WakeNet 的（AEC 的 FFT 是大头）。\n"
               "    贴着预算跑就意味着：UI 一重绘、日志一多，这一帧就算不完，\n"
               "    音频开始断续 → 唤醒变钝（症状：能唤醒，但说话常常没录到）。\n"
               "    → 留 20%% 余量才稳，每次只改一项再测：\n"
               "      APP_VOICE_AEC_FILTER_LEN 8→4 ／ 单麦时 APP_VOICE_SE_ENABLE=0 ／\n"
               "      APP_VOICE_WN_AGGRESSIVE 0（DET_MODE_90）／ 最后手段 APP_VOICE_AEC_ENABLE=0\n",
               (unsigned)s.feed_proc_max_ms, (unsigned)s.feed_budget_ms,
               (unsigned)s.feed_over_budget);
    } else if (s.afe_ok && s.fetch_nulls > 0) {
        printf("  ★结论：AFE 有 %u 次等满 200 ms 都没吐出数据 → 内部 DSP 流水线被卡住了，\n"
               "    采集到的音频根本没被处理，唤醒必然是死的。这是算力/调度问题，\n"
               "    不是麦克风与唤醒词的问题：先看上面的 fetch 最大间隔，\n"
               "    再考虑给 AFE 减一项负载（AEC 滤波器长度 / SE）。\n",
               (unsigned)s.fetch_nulls);
    } else if (s.afe_ok && s.feed_drops > 0) {
        printf("  ★结论：AFE 的输入缓冲被顶满过 %u 次 → 采集数据真被丢了"
               "（串口那句 Ringbuffer of AFE(FEED) is full 就是它）。\n"
               "    fetch 最大间隔 %u ms（正常一帧 32ms）——这个数变大就是 fetch 任务\n"
               "    被别的活挤住了：先看 UI 是否在重绘、串口是否在刷屏日志、\n"
               "    以及 APP_VOICE_AEC_FILTER_LEN / SE 是不是可以减一项。\n",
               (unsigned)s.feed_drops, (unsigned)s.fetch_max_gap_ms);
    } else if (s.afe_ok && s.fetch_late > 0) {
        printf("  ★结论：fetch 迟到过 %u 次（最大间隔 %u ms），但还没丢数据 ——\n"
               "    AFE 的缓冲余量快用完了，再挤一点就会开始丢采集数据。\n",
               (unsigned)s.fetch_late, (unsigned)s.fetch_max_gap_ms);
    } else if (s.afe_ok && s.running && s.feed_blocks == 0) {
        printf("  ★结论：一帧都没喂进去 → I2S1 采集卡住（与识别无关）。\n"
               "    先 `voice off` 再用 `mic st` 复核麦克风本身\n");
    } else if (s.afe_ok && s.feed_blocks > 0 && !s.wakenet_init) {
        printf("  ★结论：AFE 里 WakeNet 没启用 → 永远唤不醒。\n"
               "    查 menuconfig 的 SR_WN_* 与 model 分区里的 srmodels.bin\n");
    } else if (s.afe_ok && s.feed_blocks > 0 &&
               s.mic_peak_l_db < -80.0f && s.mic_peak_r_db < -80.0f) {
        printf("  ★结论：麦克风是【全静音】（峰值在地板上）→ 没有音频数据。\n"
               "    查 ZTS6672 供电/接线（SCK=IO47 WS=IO38 SD=IO48）/L-R 跳线；\n"
               "    也可试着降移位量加大增益：`mic shift 14`\n");
    } else if (APP_VOICE_MIC_NUM >= 2 && s.lr_diff_db > 20.0f) {
        printf("  ★结论：左右麦峰值差 %.0f dB → 有一路麦没信号，而 MIC_NUM 配的是双麦。\n"
               "    阵列处理(SE)会把声音抵消，唤醒就变得很不灵：\n"
               "    只接一只麦 → APP_VOICE_MIC_NUM 改成 1；\n"
               "    两只都接了 → 用 `mic st` 查差的那一侧接线与 L/R 跳线\n", (double)s.lr_diff_db);
    } else if (s.shift_tip > 0) {
        printf("  ★结论：灵敏度不足 —— 语音峰值只有 %.1f dBFS（WakeNet 期望 -30~-12）。\n"
               "    执行 `mic shift %d`（约 +%d dB，立即生效，不用重编），\n"
               "    然后说一句话再看本命令：峰值进到 -30dB 以内就对了\n",
               (double)((s.mic_peak_l_db > s.mic_peak_r_db) ? s.mic_peak_l_db : s.mic_peak_r_db),
               s.shift_tip, (int)(s.mic_shift - (uint8_t)s.shift_tip) * 6);
    } else if (s.afe_ok && s.feed_blocks > 0 && s.wake_count == 0) {
        printf("  ★结论：数据链路与电平都正常、唤醒词也已启用 → 问题在【识别】这一步。\n"
               "    ① 喊的是不是 \"Hey Ivy\"（内置模型不是 \"Hi EVE\"）② 靠近到 30cm 内、放慢\n"
               "    ③ 模型是 _tts2（合成语音训练，对真人声音偏严），可考虑换 wn10 系的模型\n");
    } else if (s.afe_ok && s.wakenet_init && s.session_ok && s.wake_count > 0 &&
               s.session_count == 0) {
        /* 能唤醒、但一句都没录下来 —— 这是"会话窗口"这一段独有的症状。
           与识别无关，所以单列一条，别让它混在识别问题里查。 */
        printf("  ★结论：能唤醒，但一句有效语音都没录到 → 问题在【会话窗口】这一段，\n"
               "    与唤醒词/识别无关。按顺序查：\n"
               "    ① 听到\"叮\"之后才开口（提示音没播完就说话会被当成噪声丢掉）\n"
               "    ② `voice listen` 手动跑一轮，同时盯着本命令的\"本轮已录\"是否在涨\n"
               "       （不涨 = 采集没到 fetch 任务；在涨但峰值 < -60dBFS = 麦克风太轻）\n"
               "    ③ 说话别太短：短于 APP_VOICE_MIN_SPEECH_MS(%d ms) 的响动不算一句话\n",
               APP_VOICE_MIN_SPEECH_MS);
    }
}

static int cmd_voice(int argc, char **argv)
{
    if (argc < 2 || strcmp(argv[1], "help") == 0) {
        voice_usage();
        if (argc < 2) voice_status();
        return 0;
    }

    const char *sub = argv[1];

    if (strcmp(sub, "st") == 0) {
        voice_status();
        return 0;
    }

    if (strcmp(sub, "peakclr") == 0) {
        app_voice_clear_peak();
        printf("已清零。现在对着麦克风说一句话，再 `voice st` —— "
               "峰值若仍在地板(-90dBFS)就是麦克风没送数据\n");
        return 0;
    }

    if (strcmp(sub, "trig") == 0) {
        app_voice_trigger_action();
        printf("已触发唤醒动作（转头 + 眨眼）—— 若没动：查舵机在线与 J%d，"
               "屏幕不动则查 UI 事件队列\n", APP_VOICE_TURN_JOINT);
        return 0;
    }

    if (strcmp(sub, "listen") == 0) {
        app_voice_session_begin();
        printf("已发起一轮会话：听到上行两声\"叮\"之后开口说一句话，\n"
               "说完停 %.1f 秒会自动收尾并打出这一句的时长/样本数/峰值。\n"
               "过程中可以另开一行敲 `voice st` 看\"本轮已录\"是否在涨\n",
               (double)APP_VOICE_END_SILENCE_MS / 1000.0);
        return 0;
    }

    if (strcmp(sub, "follow") == 0) {
        if (!app_voice_followup_begin()) {
            printf("开不了续听窗口（语音前端没跑 / 已在一轮会话里 / 队列忙）→ `voice st` 看状态\n");
            return 1;
        }
        printf("免唤醒续听窗口已发起：%.1f 秒内直接说话即可（不用喊唤醒词），\n"
               "说完静音 %.1f 秒自动收尾。窗口内没人说话就安静退出。\n",
               (double)APP_VOICE_FOLLOWUP_MS / 1000.0,
               (double)APP_VOICE_END_SILENCE_MS / 1000.0);
        return 0;
    }


    if (strcmp(sub, "off") == 0) {
        app_voice_pause();
        printf("语音前端已暂停 —— 现在可以用 `mic st` / `mic doa` 看电平与方位角\n");
        return 0;
    }

    if (strcmp(sub, "echo") == 0) {
        long sec = 6;
        if (argc >= 3 && (!parse_long(argv[2], &sec) || sec < 2 || sec > 30)) {
            printf("用法：voice echo [2..30]（秒，默认 6）\n");
            return 1;
        }
        printf("接下来 %ld 秒会播放噪声 —— 请【保持安静】，听结果里的「抑制量」\n", sec);
        printf("（≥15dB 良好；不够就先 `voice refdelay 20/40/60` 每档复测一次）\n");
        app_voice_echo_test((int)sec);
        return 0;
    }

    if (strcmp(sub, "refdelay") == 0) {
        char *end = NULL;
        if (argc < 3) {
            printf("用法：voice refdelay <0..300>（ms）    当前 = %.1f ms\n"
                   "  0 = 用最新写入 I2S 的样本（默认；参考偏「超前」，安全）\n"
                   "  调大 = 让参考变旧；超过 TX DMA 队列深度（约 90ms）后参考会滞后于\n"
                   "  真实回声，AEC 反而失效 —— 所以小步调、每次都用 `voice echo` 复测\n",
                   (double)bsp_audio_get_ref_delay_ms());
            return 1;
        }
        float ms = strtof(argv[2], &end);
        if (end == argv[2] || ms < 0.0f || ms > 300.0f) {
            printf("用法：voice refdelay <0..300>（ms）\n");
            return 1;
        }
        bsp_audio_set_ref_delay_ms(ms);
        printf("参考延迟 → %.1f ms。现在跑 `voice echo 6` 看抑制量的变化\n", (double)ms);
        return 0;
    }

    if (strcmp(sub, "on") == 0) {
        app_voice_resume();
        printf("语音前端已恢复 —— [MIC] 页这时没有数据，属正常（I2S1 归 AFE 了）\n");
        return 0;
    }

    printf("未知子命令 '%s'，打 `voice help`\n", sub);
    return 1;
}

/* ===================================================================== */
/* net：联网（阶段 7）                                                    */
/* ===================================================================== */

static void net_usage(void)
{
    printf("用法：net <子命令>\n");
    printf("  net st                 状态：SSID / IP / RSSI / 重连次数 / 时间同步 / 剩余内存\n");
    printf("  net ssid <名字>        保存 WiFi 名称到 NVS（不立即连接；含空格请加引号）\n");
    printf("  net pass <密码>        保存密码到 NVS\n");
    printf("  net conn               用 NVS 里的凭据连接（并开启自动重连）\n");
    printf("  net off                断开并关闭自动重连\n");
    printf("  net clear              清除 NVS 里的凭据\n");
    printf("\n★ESP32-S3 只支持 2.4GHz：连 5G 热点会一直断开（reason=201）。\n");
    printf("★HTTPS 需要时间正确：连上会自动 SNTP 对时，用 `net st` 看\"时间\"那一栏。\n");
    printf("★凭据存在 NVS，掉电重启会自动重连，不用重复配置。\n");
}

static int cmd_net(int argc, char **argv)
{
    if (argc < 2 || strcmp(argv[1], "help") == 0) {
        net_usage();
        return 0;
    }

    if (strcmp(argv[1], "st") == 0) {
        app_net_stats_t s;
        app_net_get_stats(&s);

        char rssi[24];
        if (s.connected) snprintf(rssi, sizeof(rssi), "%d dBm", (int)s.rssi);
        else             snprintf(rssi, sizeof(rssi), "—");

        printf("网络栈：%s\n", s.started ? "已启动" : "**未启动（看开机日志）**");
        if (s.configured) {
            printf("  凭据  ：已保存，SSID=\"%s\"\n", s.ssid);
        } else {
            printf("  凭据  ：**没有** → `net ssid <名字>` + `net pass <密码>`\n");
        }
        printf("  连接  ：%s\n", s.connected ? "已拿到 IP" : "未连接");
        printf("  IP    ：%s\n", s.ip_str[0] ? s.ip_str : "—");
        printf("  信号  ：%s\n", rssi);
        printf("  重连  ：%u 次%s\n", (unsigned)s.retries,
               (s.retries > 3) ? "  ← 一直涨说明连不上：名字/5G/距离，看日志里的 reason" : "");
        printf("  时间  ：%s%s\n", s.time_str,
               s.time_synced ? "" : "  ← 没对时的话 HTTPS 一定失败（证书时间校验）");
        printf("  内存  ：%u 字节（内部 RAM）\n", (unsigned)s.heap_free);
        return 0;
    }

    if (strcmp(argv[1], "ssid") == 0) {
        if (argc < 3 || !argv[2][0]) {
            printf("用法：net ssid <名字>（含空格请加引号）\n");
            return 1;
        }
        return (app_net_set_credentials(argv[2], NULL) == ESP_OK) ? 0 : 1;
    }

    if (strcmp(argv[1], "pass") == 0) {
        if (argc < 3) {
            printf("用法：net pass <密码>\n");
            return 1;
        }
        app_net_stats_t s;
        app_net_get_stats(&s);
        if (!s.ssid[0]) {
            printf("还没有 WiFi 名字 → 先 `net ssid <名字>`\n");
            return 1;
        }
        return (app_net_set_credentials(s.ssid, argv[2]) == ESP_OK) ? 0 : 1;
    }

    if (strcmp(argv[1], "conn") == 0) {
        esp_err_t err = app_net_connect();
        if (err != ESP_OK) {
            printf("发起连接失败：%s\n", esp_err_to_name(err));
            return 1;
        }
        printf("已发起连接，2~8 秒后用 `net st` 看结果（连不上看日志里的 reason）\n");
        return 0;
    }

    if (strcmp(argv[1], "off") == 0) {
        app_net_disconnect();
        return 0;
    }

    if (strcmp(argv[1], "clear") == 0) {
        return (app_net_clear_credentials() == ESP_OK) ? 0 : 1;
    }

    printf("未知子命令：%s\n", argv[1]);
    net_usage();
    return 1;
}

/* ===================================================================== */
/* nls：云端语音识别（阶段 8 · P2/P3，阿里云 NLS 一句话识别）              */
/* ===================================================================== */

static void nls_usage(void)
{
    printf("用法：nls <子命令>\n");
    printf("  nls st                    状态：appkey / AK(掩码) / SK / Token / 上次识别结果\n");
    printf("  nls appkey <appkey>       保存项目 AppKey（★不是密钥，可以写进固件）\n");
    printf("  nls ak <AccessKeyId>      保存 AK（存 NVS，不进固件）\n");
    printf("  nls sk <AccessKeySecret>  保存 SK（存 NVS，永不回显）\n");
    printf("  nls token                 换 Token（立即换新的，旧 Token 作废）\n");
    printf("  nls asr                   用【上一句】录音识别一次并打印结果\n");
    printf("  nls tls [host]            HTTPS 握手自检（默认 www.baidu.com），带 mbedtls 详细日志\n");
    printf("  nls clear                 清除 AK/SK（appkey 保留）\n");
    printf("\n★前提：`net st` 显示已拿到 IP 且\"时间\"已同步 —— Timestamp 是签名字段，\n");
    printf("   没对时的话签名一定失败（表现是 InvalidSignature / 404 一类，很容易误判）。\n");
    printf("★AK/SK 请用 RAM 子用户（只给 AliyunNLSFullAccess），不要用主账号的钥匙。\n");
    printf("★语音会话录完一句会自动上传识别，不需要敲 asr；asr 只是手动重放上一句。\n");
}

static int cmd_nls(int argc, char **argv)
{
    if (argc < 2 || strcmp(argv[1], "help") == 0) {
        nls_usage();
        return 0;
    }

    if (strcmp(argv[1], "st") == 0) {
        app_nls_stats_t s;
        app_nls_get_stats(&s);

        app_net_stats_t n;
        app_net_get_stats(&n);

        printf("云端识别（阿里云 NLS）：%s\n", s.started ? "已启动" : "**未启动（看开机日志）**");
        printf("  appkey  ：%s\n", s.appkey[0] ? s.appkey : "**没有** → `nls appkey <值>`");
        printf("  AK      ：%s\n", s.ak_mask[0] && s.ak_mask[0] != '-'
                                     ? s.ak_mask : "**没有** → `nls ak <AccessKeyId>`");
        printf("  SK      ：%s\n", s.has_sk ? "已保存（不回显）"
                                          : "**没有** → `nls sk <AccessKeySecret>`");

        printf("  Token   ：");
        if (s.token_expire > 0) {
            const long left = (long)(s.token_expire - (long)time(NULL));
            printf("%s（剩约 %ld 分钟，共换了 %u 次）\n",
                   s.token_valid ? "有效" : "已过期/即将过期 → `nls token`",
                   left / 60, (unsigned)s.token_reqs);
        } else {
            printf("还没有 → `nls token`\n");
        }

        printf("  上次识别：");
        if (s.asr_reqs == 0) {
            printf("还没跑过（喊一句唤醒词后会自动跑）\n");
        } else {
            printf("HTTP=%d status=%d 耗时 %u ms 音频 %u 样本\n",
                   s.last_http, s.last_status, (unsigned)s.last_ms,
                   (unsigned)s.last_samples);
            if (s.last_text[0]) printf("            \"%s\"\n", s.last_text);
        }
        printf("  累计    ：%u 次（成功 %u / 失败 %u）\n",
               (unsigned)s.asr_reqs, (unsigned)s.asr_ok, (unsigned)s.asr_err);

        if (!n.connected) {
            printf("  ★网络没连上 → 先 `net conn`\n");
        } else if (!n.time_synced) {
            printf("  ★时间没同步 → 签名会失败，等几秒再 `nls token`\n");
        }
        return 0;
    }

    if (strcmp(argv[1], "appkey") == 0) {
        if (argc < 3 || !argv[2][0]) {
            printf("用法：nls appkey <appkey>\n");
            return 1;
        }
        return (app_nls_set_appkey(argv[2]) == ESP_OK) ? 0 : 1;
    }

    if (strcmp(argv[1], "ak") == 0) {
        if (argc < 3 || !argv[2][0]) {
            printf("用法：nls ak <AccessKeyId>\n");
            return 1;
        }
        return (app_nls_set_ak(argv[2]) == ESP_OK) ? 0 : 1;
    }

    if (strcmp(argv[1], "sk") == 0) {
        if (argc < 3 || !argv[2][0]) {
            printf("用法：nls sk <AccessKeySecret>\n");
            return 1;
        }
        return (app_nls_set_sk(argv[2]) == ESP_OK) ? 0 : 1;
    }

    if (strcmp(argv[1], "clear") == 0) {
        return (app_nls_clear_secret() == ESP_OK) ? 0 : 1;
    }

    if (strcmp(argv[1], "tls") == 0) {
        /* 通用 HTTPS 握手自检：区分"本机 TLS 栈坏了"还是"阿里云配置问题"。
           不传参数就试 www.baidu.com（国内可达、证书链短、不依赖账号）。 */
        const char *host = (argc >= 3 && argv[2][0]) ? argv[2] : "www.baidu.com";

        if (!app_nls_tls_probe(host)) {
            printf("识别任务正忙（上一句还在传）→ 等几秒再来\n");
            return 1;
        }
        printf("已提交 TLS 探测（%s），结果马上会打在日志里（含 mbedtls 详细握手过程）\n", host);
        return 0;
    }

    if (strcmp(argv[1], "token") == 0) {
        /* 命令行是显式动作，直接换一张新的（否则 token 还有效时什么都不会发生） */
        const bool force = true;

        app_nls_stats_t before;
        app_nls_get_stats(&before);

        /* ★只投递，不在这里做 TLS：本任务栈只有 4KB，握手会爆栈。
           真正的网络往返在 nls 任务里（栈在 PSRAM，10KB）。 */
        if (!app_nls_token_begin(force)) {
            printf("识别任务正忙（上一句还在传）→ 等几秒再来\n");
            return 1;
        }

        printf("已提交换 Token，等结果…\n");

        app_nls_stats_t now = before;
        for (int i = 0; i < 200; i++) {          /* 最多等 20 秒 */
            vTaskDelay(pdMS_TO_TICKS(100));
            app_nls_get_stats(&now);
            if (now.token_attempts != before.token_attempts && !now.busy) break;
        }

        if (now.token_attempts == before.token_attempts) {
            printf("超时：20 秒没有结果（网络/时间同步？先 `net st`）\n");
            return 1;
        }
        if (now.token_valid && now.token_err == 0) {
            const long left = (long)(now.token_expire - (long)time(NULL));
            printf("Token 已就绪，剩约 %ld 分钟 → 现在可以 `nls asr` 或直接说话\n", left / 60);
            return 0;
        }
        printf("换 Token 失败：错误码 %d（看上面日志里的 Code/Message）\n", now.token_err);
        return 1;
    }

    if (strcmp(argv[1], "asr") == 0) {
        const int16_t *pcm = NULL;
        uint32_t       n   = 0;

        if (!app_voice_last_utterance(&pcm, &n)) {
            printf("还没有可用的录音 → 先 `voice listen` 说一句（或喊唤醒词）\n");
            return 1;
        }

        app_nls_stats_t before;
        app_nls_get_stats(&before);

        if (!app_nls_submit(pcm, n)) {
            printf("提交失败（模块没起来 / 上一句还在识别）→ `nls st` 看状态\n");
            return 1;
        }

        printf("已提交 %u 样本（%.1f 秒），等结果…\n", (unsigned)n, (double)n / 16000.0);

        /* ★在命令行任务里只【等】，不自己跑 TLS：握手要几 KB 栈，
           而 REPL 任务栈默认 4KB，容易直接栈溢出重启。上传在 nls 任务里做。 */
        app_nls_stats_t now = before;
        for (int i = 0; i < 400; i++) {          /* 最多等 40 秒 */
            vTaskDelay(pdMS_TO_TICKS(100));
            app_nls_get_stats(&now);
            if (now.asr_reqs != before.asr_reqs && !now.busy) break;
        }

        if (now.asr_reqs == before.asr_reqs) {
            printf("超时：40 秒没等到结果（网络/Token 问题，看日志）\n");
            return 1;
        }
        if (now.last_status == 20000000 && now.last_text[0]) {
            printf("识别结果：%s\n", now.last_text);
            return 0;
        }
        printf("识别失败：HTTP=%d status=%d → 看上面日志里的 Code/Message\n",
               now.last_http, now.last_status);
        return 1;
    }

    printf("未知子命令：%s\n", argv[1]);
    nls_usage();
    return 1;
}

/* ===================================================================== */
/* llm：云端对话（阶段 8 · P4，DeepSeek）                                 */
/* ===================================================================== */

static void llm_usage(void)
{
    printf("用法：llm <子命令>\n");
    printf("  llm st                    状态：有没有 key / 上次提问与回复 / 耗时\n");
    printf("  llm key <sk-xxxx>         保存 DeepSeek API Key（存 NVS，永不回显）\n");
    printf("  llm ask <文本>            问一句（非流式：等模型把整段生成完）\n");
    printf("  llm askf <文本>           问一句但【不等】结果（问答期间 REPL 不卡死）\n");
    printf("  llm hist                  看最近记住的几轮对话（默认 4 轮）\n");
    printf("  llm reset                 清空对话记忆（下一句从新话题开始）\n");
    printf("  llm clear                 清除 API Key\n");
    printf("★会自动记住最近 %d 轮问答；超过 2 分钟没说话就当新话题。\n",
           APP_LLM_HIST_TURNS);
    printf("\n★key 在 platform.deepseek.com 创建，按 token 计费；别长期用主账号的 key。\n");
    printf("★这一步只做「文字 → 文字」。整条对话链是：\n");
    printf("   唤醒说一句 → `nls` 识别成文字 →【llm ask】→ 回复文字 → TTS 念出来。\n");
    printf("★命令行按空格切词，`llm ask 今天 天气 怎么样` 会拼成一句完整的提问。\n");
}

/* 把 argv[from..] 用空格拼回一句：命令行按空格切词，提问本身也可能带空格 */
static void llm_join_args(char *dst, size_t cap, int argc, char **argv, int from)
{
    size_t o = 0;
    if (cap == 0) return;
    dst[0] = '\0';
    for (int i = from; i < argc && o + 1 < cap; i++) {
        const int wrote = snprintf(dst + o, cap - o, "%s%s",
                                   (i > from) ? " " : "", argv[i]);
        if (wrote < 0) break;
        o += (size_t)wrote;
    }
}

/* ---------------- face：手动切表情 ---------------- */

static const struct { const char *name; face_expr_t e; } s_face_tab[] = {
    { "neutral",    FACE_NEUTRAL    },
    { "happy",      FACE_HAPPY      },
    { "bliss",      FACE_BLISS      },
    { "smug",       FACE_SMUG       },
    { "confused",   FACE_CONFUSED   },
    { "suspicious", FACE_SUSPICIOUS },
    { "surprised",  FACE_SURPRISED  },
    { "shocked",    FACE_SHOCKED    },
    { "sleepy",     FACE_SLEEPY     },
    { "sleep",      FACE_SLEEP      },
    { "angry",      FACE_ANGRY      },
    { "sad",        FACE_SAD        },
    { "pout",       FACE_POUT       },
    { "grit",       FACE_GRIT       },
    { "idea",       FACE_IDEA       },
    { "dizzy",      FACE_DIZZY      },
    { "love",       FACE_LOVE       },
    { "enjoy",      FACE_ENJOY      },
    { "sparkle",    FACE_SPARKLE    },   /* 星星眼：位图帧动画（30 帧 / 2 秒循环） */
};

/* 表情名 → 枚举。`face` 与 `svo anim feel` 共用同一张表，避免两处名字对不上。 */
static bool face_expr_from_name(const char *name, face_expr_t *out)
{
    const size_t n = sizeof(s_face_tab) / sizeof(s_face_tab[0]);
    if (name == NULL) return false;

    for (size_t i = 0; i < n; i++) {
        if (strcmp(name, s_face_tab[i].name) == 0) {
            if (out) *out = s_face_tab[i].e;
            return true;
        }
    }
    return false;
}

static int cmd_face(int argc, char **argv)
{
    const size_t n = sizeof(s_face_tab) / sizeof(s_face_tab[0]);

    /* 看固件里编进去的"对话触发词"（tools/expression_studio.py 生成）
       和 `llm ask ...` 时塞进系统提示词的是同一份表 */
    if (argc >= 2 && strcmp(argv[1], "kw") == 0) {
        char buf[256] = "";
        const int len = face_keyword_list(buf, sizeof(buf));
        if (len > 0) {
            printf("对话触发词（%d 字节）：\n  %s\n", len, buf);
            printf("模型写 [neutral|<词>] 就等于写对应的 ASCII 表情名。\n");
        } else {
            printf("固件里没有触发词表（main/expr_keywords.h 为空）\n");
        }
        printf("词 → 表情的对应关系见 main/expr_keywords.h；\n");
        printf("改词：tools/expression_studio.py 的「对话触发词」→ 保存并生成表 → 重新编译\n");
        return 0;
    }

    if (argc < 2 || strcmp(argv[1], "help") == 0) {
        printf("当前表情：%d（编号见下）\n", (int)face_get_expression());
        printf("用法：\n");
        printf("  face <名字>            临时切过去，保持 6 秒（老行为）\n");
        printf("  face <名字> <毫秒>     临时切过去，保持指定时长\n");
        printf("  face <名字> hold       锁住不放（表情调试台联动用的就是这个）\n");
        printf("  face auto              解除锁定，回到情绪系统的正常表情\n");
        printf("例：face sparkle（星星眼帧动画）、face sad hold\n");
        printf("可用：");
        for (size_t i = 0; i < n; i++) {
            printf("%s%s", s_face_tab[i].name, (i + 1 == n) ? "\n" : " ");
        }
        return 0;
    }

    /* ★解除锁定：调试台断开联动时发这个，别让设备一直停在调试选的那张脸 */
    if (strcmp(argv[1], "auto") == 0 || strcmp(argv[1], "release") == 0) {
        mood_hold_clear();
        printf("已解除表情锁定 → 回到情绪系统（好感度基础表情）\n");
        return 0;
    }

    face_expr_t e;
    if (face_expr_from_name(argv[1], &e)) {
        /* face <名字> hold —— 锁定，不自己过期。
           表情调试台（tools/expression_studio.py）点缩略图时发的就是这条：
           临时表情 6 秒就掉回去了，对照调表情时根本不够看。 */
        if (argc >= 3 && strcmp(argv[2], "hold") == 0) {
            mood_hold(e);
            printf("表情 → %s（锁定，`face auto` 解除）\n", argv[1]);
            return 0;
        }

        /* face <名字> <毫秒> —— 指定保持时长；给不出合法值就按老行为 6 秒 */
        uint32_t hold_ms = 6000;
        if (argc >= 3) {
            const long v = strtol(argv[2], NULL, 10);
            if (v > 0 && v <= 3600000L) hold_ms = (uint32_t)v;
        }
        /* 走 mood_feel：临时表情优先于好感度基础表情，到时自动回落 */
        mood_feel(e, hold_ms);
        printf("表情 → %s（保持 %u 毫秒）\n", argv[1], (unsigned)hold_ms);
        return 0;
    }

    printf("没有这个表情：%s（打 `face` 看全部）\n", argv[1]);
    return 1;
}

/* ---------------- react：反应编排（阶段 8 · P8） ----------------
 *
 * 这个命令存在的意义是"把状态和表情分开看"：
 *   react st 告诉你"现在在哪一步、挂起的表情是什么"，
 *   而眼睛看到的表情由 mood 决定 —— 两者对不上时，一眼就知道卡在哪。
 */
static int cmd_react(int argc, char **argv)
{
    if (argc >= 2 && strcmp(argv[1], "st") == 0) {
        app_react_stats_t s;
        app_react_get_stats(&s);

        printf("react: started=%d state=%s pending=%d/%d user=%s speaks=%u cmds=%u fb=%u\n",
               s.started ? 1 : 0,
               app_react_state_name(s.state),
               s.pending_on ? 1 : 0, (int)s.pending,
               app_react_mood_name(s.user_mood),
               (unsigned)s.speaks, (unsigned)s.cmds, (unsigned)s.say_fallbacks);

        app_tts_state_t ts = app_tts_get_state();
        printf("  tts    : %s（playing=%d）\n",
               (ts == APP_TTS_STATE_PLAY) ? "PLAY" :
               (ts == APP_TTS_STATE_SYNTH) ? "SYNTH" : "IDLE",
               app_tts_is_playing() ? 1 : 0);
        printf("  mood   : temp/state 由 mood 决定，当前表情编号 = %d\n",
               (int)face_get_expression());
        printf("  gesture: %s\n", app_gesture_is_running() ? "running" : "idle");
        printf("  last   : cmd=%s\n", s.last_cmd ? s.last_cmd : "-");
        return 0;
    }

    /* 手动切状态：验证"聆听/思考/说话"三种底噪表情长什么样 */
    if (argc >= 2 && strcmp(argv[1], "state") == 0) {
        if (argc < 3) { printf("用法：react state idle|wake|listen|think\n"); return 1; }
        app_react_state_t st;
        if      (strcmp(argv[2], "idle")   == 0) st = APP_REACT_IDLE;
        else if (strcmp(argv[2], "wake")   == 0) st = APP_REACT_WAKE;
        else if (strcmp(argv[2], "listen") == 0) st = APP_REACT_LISTEN;
        else if (strcmp(argv[2], "think")  == 0) st = APP_REACT_THINK;
        else { printf("没有这个状态：%s\n", argv[2]); return 1; }

        app_react_set_state(st);
        printf("状态 → %s\n", app_react_state_name(st));
        return 0;
    }

    printf("用法：react st                       状态/挂起表情/TTS/手势\n");
    printf("      react state idle|wake|listen|think\n");
    printf("说明：回答表情在【TTS 出声那一刻】才切（日志 tag=react），\n");
    printf("      所以 `llm ask ...` 之后应该先看到 think，再看到\"出声 → 表情生效\"。\n");
    return 0;
}

/* ---------------- gesture：说话手势（阶段 8 · P8） ---------------- */
static int cmd_gesture(int argc, char **argv)
{
    const char *sub = (argc >= 2) ? argv[1] : "help";

    if (strcmp(sub, "st") == 0) {
        app_gesture_stats_t g;
        app_gesture_get_stats(&g);
        printf("gesture: started=%d running=%d kind=%s beats=%u moves=%u skips=%u runs=%u last=%ums\n",
               g.started ? 1 : 0, g.running ? 1 : 0, app_gesture_name(g.kind),
               (unsigned)g.beats, (unsigned)g.moves, (unsigned)g.skips,
               (unsigned)g.runs, (unsigned)g.last_ms);
        return 0;
    }

    if (strcmp(sub, "stop") == 0) {
        app_gesture_stop();
        printf("手势：已请求停止（会平滑回位）\n");
        return 0;
    }

    if (strcmp(sub, "talk") == 0 || strcmp(sub, "happy") == 0 || strcmp(sub, "listen") == 0) {
        const app_gesture_t k = (strcmp(sub, "happy") == 0)  ? APP_GESTURE_HAPPY
                              : (strcmp(sub, "listen") == 0) ? APP_GESTURE_LISTEN
                                                             : APP_GESTURE_TALK;
        int sec = 10;
        if (argc >= 3) {
            sec = atoi(argv[2]);
            if (sec <= 0 || sec > (int)(APP_GESTURE_MAX_MS / 1000)) {
                printf("秒数要在 1..%d 之间\n", (int)(APP_GESTURE_MAX_MS / 1000));
                return 1;
            }
        }
        const esp_err_t err = app_gesture_start_kind(k, (uint32_t)sec * 1000u);
        if (err != ESP_OK) {
            printf("启动失败：%s（舵机离线？模块没起来？）\n", esp_err_to_name(err));
            return 1;
        }
        printf("手势 %s 开始，%d 秒（J%d/J%d/J%d，小幅摆动）\n",
               app_gesture_name(k), sec,
               APP_GESTURE_JOINT_ARM_L, APP_GESTURE_JOINT_ARM_R, APP_GESTURE_JOINT_HEAD);
        return 0;
    }

    printf("用法：gesture st | stop | talk [秒] | happy [秒] | listen [秒]\n");
    printf("说明：说话手势在 TTS 出声时自动开始、播完自动停，这条命令只用于单测。\n");
    return 0;
}

static int cmd_llm(int argc, char **argv)
{
    if (argc < 2 || strcmp(argv[1], "help") == 0) {
        llm_usage();
        return 0;
    }

    if (strcmp(argv[1], "st") == 0) {
        app_llm_stats_t s;
        app_llm_get_stats(&s);

        app_net_stats_t n;
        app_net_get_stats(&n);

        printf("云端对话（DeepSeek）：%s\n", s.started ? "已启动" : "**未启动（看开机日志）**");
        printf("  API Key ：%s\n", s.has_key ? "已保存（不回显）"
                                             : "**没有** → `llm key sk-xxxx`");
        printf("  模型    ：%s\n", APP_LLM_MODEL);

        if (s.reqs == 0) {
            printf("  上次问答：还没跑过 → `llm ask 你好` 试一句\n");
        } else {
            printf("  上次问答：HTTP=%d 耗时 %u ms\n",
                   s.last_http, (unsigned)s.last_ms);
            if (s.last_q[0])     printf("            问：%s\n", s.last_q);
            if (s.last_reply[0]) printf("            答：%s\n", s.last_reply);
        }
        printf("  累计    ：%u 次（成功 %u / 失败 %u）\n",
               (unsigned)s.reqs, (unsigned)s.ok, (unsigned)s.err);
        printf("  对话记忆：%d/%d 轮（`llm hist` 看内容，`llm reset` 清空）\n",
               app_llm_history_turns(), APP_LLM_HIST_TURNS);

        if (!n.connected) {
            printf("  ★网络没连上 → 先 `net conn`\n");
        } else if (!n.time_synced) {
            printf("  ★时间没同步 → TLS 校验证书会失败，等几秒再试\n");
        }
        return 0;
    }

    if (strcmp(argv[1], "key") == 0) {
        if (argc < 3 || !argv[2][0]) {
            printf("用法：llm key <sk-xxxx>\n");
            return 1;
        }
        return (app_llm_set_key(argv[2]) == ESP_OK) ? 0 : 1;
    }

    if (strcmp(argv[1], "clear") == 0) {
        return (app_llm_clear_key() == ESP_OK) ? 0 : 1;
    }

    if (strcmp(argv[1], "hist") == 0) {
        const int n = app_llm_history_turns();
        printf("对话记忆：%d/%d 轮（超过 2 分钟没说话自动清空）\n", n, APP_LLM_HIST_TURNS);
        if (n == 0) {
            printf("  还没有上下文 → `llm ask 你好` 说两句就有了\n");
            return 0;
        }
        char q[APP_LLM_Q_MAX];
        char a[APP_LLM_TEXT_MAX];
        for (int i = 0; i < n; i++) {
            if (!app_llm_history_get(i, q, sizeof(q), a, sizeof(a))) break;
            printf("  %d. 问：%s\n", i + 1, q);
            printf("     答：%s\n", a);
        }
        return 0;
    }

    if (strcmp(argv[1], "reset") == 0) {
        app_llm_clear_history();
        printf("对话记忆已清空\n");
        return 0;
    }

    if (strcmp(argv[1], "ask") == 0) {
        if (argc < 3) {
            printf("用法：llm ask <文本>\n");
            return 1;
        }

        char q[APP_LLM_Q_MAX];
        llm_join_args(q, sizeof(q), argc, argv, 2);

        app_llm_stats_t before;
        app_llm_get_stats(&before);

        /* ★只提交，不在这里做 TLS：REPL 任务栈只有 4KB，握手会爆栈。
           网络往返在 llm 任务里（栈 10KB 且在 PSRAM）。 */
        if (!app_llm_ask(q)) {
            printf("提交失败（没配 key / 上一问还没回 / 模块没起来）→ `llm st` 看状态\n");
            return 1;
        }

        printf("已提交，等回复…（最多 %d 秒）\n", APP_LLM_HTTP_TIMEOUT_MS / 1000);

        app_llm_stats_t now = before;
        const int rounds = APP_LLM_HTTP_TIMEOUT_MS / 100 + 30;
        for (int i = 0; i < rounds; i++) {
            vTaskDelay(pdMS_TO_TICKS(100));
            app_llm_get_stats(&now);
            if (now.reqs != before.reqs && !now.busy) break;
        }

        if (now.reqs == before.reqs) {
            printf("超时：没等到结果（网络/时间同步？看日志）\n");
            return 1;
        }
        if (now.last_http == 200 && now.last_reply[0]) {
            printf("AI：%s\n", now.last_reply);
            return 0;
        }
        printf("失败：HTTP=%d → 看上面日志里的原因\n", now.last_http);
        return 1;
    }

    /* ★askf = fire-and-forget：只提交，立刻返回。
       为什么必须有：`llm ask` 会在这条 REPL 任务里最多等 120 秒，等待期间
       【整条串口命令行都不再解析任何命令】—— 调试台上先敲了一句问题，
       紧接着敲 `idle deep` / `svo st`，表现就是"命令完全没反应"，
       而换到 idf.py monitor 又能用（其实是那会儿 REPL 已经空闲了）。
       回复照样由 llm 任务打「AI 回复（… ms）：…」，PC 调试台靠那一行出声。 */
    if (strcmp(argv[1], "askf") == 0) {
        if (argc < 3) {
            printf("用法：llm askf <文本>（只提交，不等待）\n");
            return 1;
        }
        char q[APP_LLM_Q_MAX];
        llm_join_args(q, sizeof(q), argc, argv, 2);
        if (!app_llm_ask(q)) {
            printf("提交失败（没配 key / 上一问还没回 / 模块没起来）\n");
            return 1;
        }
        printf("已提交（不等结果，回答见日志「AI 回复（… ms）：…」）\n");
        return 0;
    }

    printf("未知子命令：%s\n", argv[1]);
    llm_usage();
    return 1;
}

/* ===================================================================== */
/* tts：云端语音合成（阶段 8 · P5a，阿里云 NLS 短文本）                     */
/* ===================================================================== */

static void tts_usage(void)
{
    printf("用法：tts <子命令>\n");
    printf("  tts st                 状态：上次合成/播放的耗时与字节数\n");
    printf("  tts last               念「上一次识别的文字」（nls 的识别结果，中文）\n");
    printf("  tts ai                 念「上一次 AI 回复」（llm 的回复，中文）\n");
    printf("  tts fmt [mp3|pcm]      码流格式：mp3≈4KB/s 需设备端解码 / pcm 32KB/s 直出\n");
    printf("  tts rate [8000|16000]  采样率：8000 = 码率减半（≈2.2KB/s，弱网救星）\n");
    printf("  tts prebuf [ms]        预缓冲 250~4000 ms：越大越抗抖动，但开口越慢\n");
    printf("  tts <文本>             直接念（★串口只收 ASCII，中文请用上面两条）\n");
    printf("\n★为什么中文要用 last/ai：esp-console 读行时会丢弃非可打印 ASCII 字节，\n");
    printf("  在终端里敲中文会被吃掉。last/ai 取的是内存里的 UTF-8，没有这个限制。\n");
    printf("★合成与识别共用同一张 Token（`nls st` 里能看到）；不用另配任何凭证。\n");
    printf("★输出统一是 16k 单声道；mp3 在设备端解成 PCM 再进 I2S，pcm 直接进。\n");
    printf("★卡不卡看 `tts st` 后那行「实测 X KB/s，需要 Y KB/s」：实测低于需要就是带宽不够。\n");
}

static int cmd_tts(int argc, char **argv)
{
    if (argc < 2 || strcmp(argv[1], "help") == 0) {
        tts_usage();
        return 0;
    }

    if (strcmp(argv[1], "fmt") == 0) {
        if (argc < 3) {
            printf("当前格式：%s（mp3 ≈4KB/s 需解码 / pcm 32KB/s 直出）\n",
                   app_tts_use_mp3() ? "mp3" : "pcm");
            printf("用法：tts fmt mp3|pcm（下一次播报生效）\n");
            return 0;
        }
        if (strcmp(argv[2], "mp3") == 0) { app_tts_set_mp3(true);  return 0; }
        if (strcmp(argv[2], "pcm") == 0) { app_tts_set_mp3(false); return 0; }

        printf("未知格式：%s（可选 mp3 / pcm）\n", argv[2]);
        return 1;
    }

    if (strcmp(argv[1], "rate") == 0) {
        if (argc < 3) {
            const int hz = app_tts_get_rate();
            printf("当前采样率：%d Hz（%s）\n", hz,
                   (hz == 8000) ? "码率减半 ≈2.2KB/s，设备端升到 16k 再播"
                                : "云端原生 ≈4.4KB/s");
            printf("用法：tts rate 8000|16000（下一次播报生效）\n");
            printf("★8000 是用来救弱网的：需要量砍半，实测单流 2.6~4.7KB/s 也喂得满。\n");
            return 0;
        }
        const int hz = atoi(argv[2]);
        if (hz != 8000 && hz != 16000) {
            printf("只支持 8000 / 16000（收到 %s）\n", argv[2]);
            return 1;
        }
        app_tts_set_rate(hz);
        return 0;
    }

    if (strcmp(argv[1], "prebuf") == 0) {
        if (argc < 3) {
            printf("当前预缓冲：%d ms（≈ %u 字节 PCM）\n", app_tts_get_prebuf_ms(),
                   (unsigned)(app_tts_get_prebuf_ms() * 32));
            printf("用法：tts prebuf 250~4000（毫秒，下次播报生效）\n");
            printf("★越大越抗抖动，但「说完话到听见第一个字」等得越久。\n");
            printf("  1000（默认）= 说话后半秒到一秒出声；2000 更稳但明显变慢。\n");
            printf("★它只保开头：中途缓冲被抽干后不会再重新攒，所以不是「越大越不卡」。\n");
            return 0;
        }
        const int ms = atoi(argv[2]);
        if (ms < 250 || ms > 4000) {
            printf("只支持 250~4000 ms（收到 %s）\n", argv[2]);
            return 1;
        }
        app_tts_set_prebuf_ms(ms);
        return 0;
    }

    if (strcmp(argv[1], "st") == 0) {
        app_tts_stats_t s;
        app_tts_get_stats(&s);

        printf("语音合成（阿里云 NLS）：%s\n", s.started ? "已启动" : "**未启动（看开机日志）**");
        printf("  发音人  ：%s（音量 %d）\n", APP_TTS_VOICE, APP_TTS_VOLUME);
        printf("  采样率  ：%d Hz（%s）\n", app_tts_get_rate(),
               (app_tts_get_rate() == 8000) ? "码率减半 ≈2.2KB/s"
                                            : "云端原生 ≈4.4KB/s");
        printf("  预缓冲  ：%d ms（开口前先攒这么多，`tts prebuf` 可调）\n",
               app_tts_get_prebuf_ms());

        if (s.reqs == 0) {
            printf("  上次播报：还没跑过 → `tts ai` 或 `tts last`\n");
        } else {
            printf("  上次播报：HTTP=%d 耗时 %u ms，收到 %u 字节（%s 码流）\n",
                   s.last_http, (unsigned)s.last_ms, (unsigned)s.last_bytes,
                   app_tts_use_mp3() ? "mp3" : "pcm");
            if (s.last_text[0]) printf("            内容：%s\n", s.last_text);
        }
        printf("  累计    ：%u 次（成功 %u / 失败 %u）\n",
               (unsigned)s.reqs, (unsigned)s.ok, (unsigned)s.err);

        printf("  并发    ：关闭（单路串行，整句一次请求）\n");

        printf("  内存    ：内部 RAM 最大块 %u / 剩余 %u，PSRAM 剩余 %u\n",
               (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
               (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
               (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

        app_net_stats_t n;
        app_net_get_stats(&n);
        if (!n.connected) printf("  ★网络没连上 → 先 `net conn`\n");
        else if (!n.time_synced) printf("  ★时间没同步 → TLS 会失败，等几秒\n");
        return 0;
    }

    char text[APP_TTS_TEXT_MAX] = "";

    if (strcmp(argv[1], "last") == 0) {
        app_nls_stats_t s;
        app_nls_get_stats(&s);
        snprintf(text, sizeof(text), "%s", s.last_text);
        if (!text[0]) {
            printf("还没有识别结果 → 喊唤醒词说一句，或 `nls asr`（重放上一句）\n");
            return 1;
        }
    } else if (strcmp(argv[1], "ai") == 0) {
        app_llm_stats_t s;
        app_llm_get_stats(&s);
        /* 回复缓冲(384)比播报缓冲(320)大，用精度截断避免 -Wformat-truncation */
        snprintf(text, sizeof(text), "%.*s", (int)sizeof(text) - 1, s.last_reply);
        if (!text[0]) {
            printf("还没有 AI 回复 → 先 `llm ask hello`\n");
            return 1;
        }
    } else {
        /* 允许带空格：argv[1..] 用空格拼回去（只可能是 ASCII，中文在终端就被吃掉了） */
        size_t o = 0;
        for (int i = 1; i < argc && o + 1 < sizeof(text); i++) {
            const int wrote = snprintf(text + o, sizeof(text) - o, "%s%s",
                                       (i > 1) ? " " : "", argv[i]);
            if (wrote < 0) break;
            o += (size_t)wrote;
        }
    }

    app_tts_stats_t before;
    app_tts_get_stats(&before);

    /* ★只提交：TLS 与播放都在 tts 任务里（栈 10KB 且在 PSRAM） */
    if (!app_tts_speak(text)) {
        printf("提交失败（正在播上一句 / 模块没起来）→ `tts st` 看状态\n");
        return 1;
    }

    printf("已提交，合成并播放中…（Ctrl+C 不管用，等它读完）\n");

    /* 等：网络往返 + 播放时长。60 字约 20 秒音频，给 90 秒上限。 */
    app_tts_stats_t now = before;
    for (int i = 0; i < 900; i++) {
        vTaskDelay(pdMS_TO_TICKS(100));
        app_tts_get_stats(&now);
        if (now.reqs != before.reqs && !now.busy) break;
    }

    if (now.reqs == before.reqs) {
        printf("超时：没等到结果（网络/Token？看日志）\n");
        return 1;
    }
    if (now.last_http == 200 && now.last_bytes > 0) {
        /* ★mp3 不能按 32000 字节/秒折算：32kbps 下 59040 字节 ≈ 13 秒，
           按 PCM 算会谎报成 1.8 秒（以前这里就是这么骗人的）。 */
        if (app_tts_use_mp3()) {
            printf("播放完成：%u 字节 mp3（真实时长见上面「≈ N ms 音频」那行）\n",
                   (unsigned)now.last_bytes);
        } else {
            printf("播放完成：%u 字节 PCM（≈ %.1f 秒）\n",
                   (unsigned)now.last_bytes, (double)now.last_bytes / 32000.0);
        }
        return 0;
    }
    printf("失败：HTTP=%d → 看上面日志里的 status/message\n", now.last_http);
    return 1;
}


/* ===================================================================== */
/* 启动                                                                  */
/* ===================================================================== */

/* ---------------- idle：空闲省电 ---------------- */

static int cmd_idle(int argc, char **argv)
{
    const char *sub = (argc >= 2) ? argv[1] : "status";

    if (strcmp(sub, "status") == 0) {
        const char *st = app_idle_is_deep_sleep() ? "二级省电（停 I2S / 断 WiFi）"
                       : app_idle_is_asleep()    ? "一级省电（从机 STOP / 熄屏，语音+WiFi 保持）"
                                                 : "运行中";
        printf("省电状态：%s\n", st);
#if APP_IDLE_DEEP_ENABLE
        printf("  已空闲 %u ms / 一级超时 %d ms（%d 分钟）→ 二级再等 %d 秒\n",
               (unsigned)app_idle_idle_ms(), (int)APP_IDLE_SLEEP_MS,
               (int)(APP_IDLE_SLEEP_MS / 60000),
               (int)(APP_IDLE_LOW_TO_SLEEP_MS / 1000));
        printf("  唤醒方式：一级＝触摸/语音；二级＝触摸\n");
#else
        printf("  已空闲 %u ms / 一级超时 %d ms（%d 分钟）→ ★二级已禁用（插电版）\n",
               (unsigned)app_idle_idle_ms(), (int)APP_IDLE_SLEEP_MS,
               (int)(APP_IDLE_SLEEP_MS / 60000));
        printf("  唤醒方式：触摸/语音（语音前端全程保持，不会\"喊不醒\"）\n");
#endif
        printf("  一级关断：IO42（舵机）/IO5（灯带）/背光/面板/功放 SD"
               "（5V 直供，无可切的总轨）\n");
#if APP_IDLE_DEEP_ENABLE
        printf("  二级关断：语音/I2S%s\n",
               APP_IDLE_CUT_WIFI ? "/WiFi" : "");
#else
        printf("  二级关断：—（APP_IDLE_DEEP_ENABLE=0，本版不执行）\n");
#endif
        return 0;
    }
    if (strcmp(sub, "sleep") == 0) {
#if APP_IDLE_DEEP_ENABLE
        printf("立即进入一级省电（从机 STOP + 熄屏，%d 秒后转二级）…\n",
               (int)(APP_IDLE_LOW_TO_SLEEP_MS / 1000));
#else
        printf("立即进入一级省电（从机 STOP + 熄屏；二级已禁用，不会自动加深）…\n");
#endif
        app_idle_sleep_now();
        return 0;
    }
    if (strcmp(sub, "deep") == 0) {
#if APP_IDLE_DEEP_ENABLE
        printf("立即进入二级省电（先走完一级断电，再停 I2S/断 WiFi）…\n");
        app_idle_deep_sleep_now();
#else
        printf("二级省电已禁用（APP_IDLE_DEEP_ENABLE=0），本次不执行；"
               "一级省电下语音唤醒随时可用\n");
#endif
        return 0;
    }
    if (strcmp(sub, "wake") == 0) {
        app_idle_note_activity();
        app_idle_wake();
        printf("已请求唤醒\n");
        return 0;
    }
    printf("用法：idle [status|sleep|deep|wake]\n");
    return 1;
}


/* ---------------- say：本地应答音（唤醒时那声"诶"） ---------------- */

static void say_usage(void)
{
    printf("\nsay —— 本地应答音（唤醒应答那声\"诶\"）\n"
           "  say            播一次（阻塞到播完，打印实际耗时）\n"
           "  say st         状态：开关 / 是否在播 / 次数 / 上一段耗时 / 当前音量\n"
           "  say on|off     运行时开关（不重启、不改固件）\n"
           "\n★素材是 main/say_pcm.c 里的 const 数组，直接躺在 flash 里：\n"
           "  不挂载文件系统、不联网、不解码 —— 所以唤醒那一刻几毫秒就能出声，\n"
           "  才赶得上和转头/摇头同步。\n"
           "★换声音：16kHz / 单声道 / 16bit 的 wav 放到 tools/say/ei.wav，\n"
           "  跑 python tools/say/say_build.py，再重新编译烧录。\n"
           "★它和唤醒走同一条路：这里没声，唤醒时也不会有声（先去查功放/音量）。\n");
}

static void say_status(void)
{
    app_say_stats_t s;
    app_say_get_stats(&s);

    printf("模块：%s   开关：%s   当前：%s\n",
           s.started ? "就绪" : "未启动",
           s.enabled ? "开" : "关",
           s.playing ? "正在播" : "空闲");
    printf("次数：请求 %u / 播完 %u / 丢弃 %u；上一段耗时 %u ms\n",
           (unsigned)s.plays, (unsigned)s.played, (unsigned)s.dropped,
           (unsigned)s.last_ms);
    printf("\"诶\"长度：%u ms（16kHz 单声道）；全局音量 %.1f dB\n",
           (unsigned)app_say_ms(APP_SAY_EI), (double)s.volume_db);
}

static int cmd_say(int argc, char **argv)
{
    if (argc >= 2) {
        if (strcmp(argv[1], "help") == 0) { say_usage();  return 0; }
        if (strcmp(argv[1], "st") == 0)   { say_status(); return 0; }
        if (strcmp(argv[1], "on") == 0)   { app_say_set_enable(true);  return 0; }
        if (strcmp(argv[1], "off") == 0)  { app_say_set_enable(false); return 0; }
        printf("未知子命令 \"%s\"\n", argv[1]);
        say_usage();
        return 1;
    }

    const uint32_t t0 = (uint32_t)(esp_timer_get_time() / 1000);
    const esp_err_t err = app_say_play_blocking(APP_SAY_EI);
    const uint32_t ms = (uint32_t)(esp_timer_get_time() / 1000) - t0;

    if (err != ESP_OK) {
        printf("播放失败：%s（正在播 / 模块没起来？先 `say st`）\n", esp_err_to_name(err));
        return 1;
    }
    printf("播完：实际 %u ms（音频 %u ms + TX DMA 排空）\n",
           (unsigned)ms, (unsigned)app_say_ms(APP_SAY_EI));
    return 0;
}

/* ===================================================================== */
/* 命令：usb —— USB 2:1 通路（PC 侧 / 相机侧）                           */
/* ===================================================================== */

static void usb_usage(void)
{
    printf(
        "用法：\n"
        "  usb                         本帮助 + 当前状态\n"
        "  usb status                  模式 / SEL / 相机 5V / Host / UVC / 出帧统计\n"
        "  usb debug                   切到 PC 侧（SEL=0，相机断电；烧录/日志可用）\n"
        "  usb camera                  切到相机侧（SEL=1，相机上电 + 枚举 + 开流）\n"
        "\n"
        "注：debug 模式下 IO19/20 归 USB-Serial-JTAG，与 OTG 互斥，同一时刻只能跑一套。\n"
        "    切到 camera 之后 Type-C ② 的日志/烧录就没了；切回来请在本串口\n"
        "    （UART0 = IO43/44）打 `usb debug`，或按 RESET。\n"
        "    时序：camera = SEL→10ms→CAM 5V→150ms→装 Host/UVC→开流\n"
        "          debug  = 停流→卸 UVC/Host→CAM 断电→50ms→SEL\n");
}

static void usb_print_status(void)
{
    app_usb_stats_t s;
    app_usb_get_stats(&s);

    /* ★periph_tuner.py / 现场排查的解析锚点：一行拿全"电"与"流"的状态 */
    printf("usb: mode=%s sel=%d cam5v=%d host=%d uvc=%d stream=%d\n",
           app_usb_mode_name(s.mode), s.sel_camera ? 1 : 0, s.cam_power ? 1 : 0,
           s.host_installed ? 1 : 0, s.uvc_installed ? 1 : 0, s.streaming ? 1 : 0);

    printf("     frames=%u errors=%u res=%ux%u fps<=%u last_bytes=%u\n",
           (unsigned)s.frames, (unsigned)s.errors,
           (unsigned)s.h_res, (unsigned)s.v_res, (unsigned)s.fps,
           (unsigned)s.last_bytes);

    if (s.last_ms) {
        printf("     最后一帧：%u ms 前\n",
               (unsigned)((uint32_t)(esp_timer_get_time() / 1000) - s.last_ms));
    } else if (s.switching) {
        printf("     相机任务已启动，还在枚举/开流…\n");
    }
}

static int cmd_usb(int argc, char **argv)
{
    if (argc < 2 || !strcmp(argv[1], "help")) {
        usb_usage();
        usb_print_status();
        return 0;
    }

    const char *sub = argv[1];

    if (!strcmp(sub, "status")) {
        usb_print_status();
        return 0;
    }

    if (!strcmp(sub, "debug") || !strcmp(sub, "camera")) {
        const bool cam = !strcmp(sub, "camera");
        const esp_err_t err = cam ? app_usb_set_camera() : app_usb_set_debug();
        if (err != ESP_OK) {
            printf("usb: 切换失败（%s）—— 检查 app_config.h 的 APP_USB_ENABLE\n",
                   esp_err_to_name(err));
            return 1;
        }
        /* 回执走 UART0（与 REPL 同一个口），所以 camera 模式下也照样看得到 */
        printf("usb: 已切到 %s 模式\n", cam ? "camera" : "debug");
        usb_print_status();
        return 0;
    }

    printf("未知子命令 '%s'，打 `usb help`\n", sub);
    return 1;
}

static const esp_console_cmd_t s_cmds[] = {
    {
        .command = "svo",
        .help    = "关节舵机调试（目标/回读/方向标定/开环测试）",
        .hint    = "打 `svo help` 看全部子命令",
        .func    = cmd_svo,
    },
    {
        .command = "mic",
        .help    = "麦克风电平/VAD/声源定位（双麦 I2S1）",
        .hint    = "打 `mic help` 看全部子命令",
        .func    = cmd_mic,
    },
    {
        .command = "voice",
        .help    = "语音唤醒（AFE+WakeNet）：状态 / 手动触发动作 / 与 [MIC] 页切换",
        .hint    = "打 `voice help` 看全部子命令",
        .func    = cmd_voice,
    },
    {
        .command = "face",
        .help    = "表情：列出全部 / 手动切换 / 锁定（`face sparkle hold`，`face auto` 解除）",
        .hint    = "face | face sparkle | face sad hold",
        .func    = cmd_face,
    },
    {
        .command = "react",
        .help    = "反应编排：唤醒/聆听/思考/出声的状态与挂起表情（P8）",
        .hint    = "react st | react state listen",
        .func    = cmd_react,
    },
    {
        .command = "gesture",
        .help    = "说话手势：手动跑一段/停止（TTS 出声时会自动跑）（P8）",
        .hint    = "gesture st | gesture talk 10 | gesture stop",
        .func    = cmd_gesture,
    },
    {
        .command = "say",
        .help    = "本地应答音（唤醒时那声\"诶\"）：试听 / 状态 / 开关",
        .hint    = "say | say st | say on|off",
        .func    = cmd_say,
    },
    {
        .command = "net",
        .help    = "联网（WiFi STA + SNTP）：凭据存 NVS，断线自动重连",
        .hint    = "打 `net help` 看全部子命令",
        .func    = cmd_net,
    },
    {
        .command = "nls",
        .help    = "云端语音识别（阿里云 NLS）：配 AK/SK、换 Token、识别上一句",
        .hint    = "打 `nls help` 看全部子命令",
        .func    = cmd_nls,
    },
    {
        .command = "llm",
        .help    = "云端对话（DeepSeek）：配 API Key、问一句、看状态",
        .hint    = "打 `llm help` 看全部子命令",
        .func    = cmd_llm,
    },
    {
        .command = "tts",
        .help    = "云端语音合成（阿里云 NLS）：念上一次识别/回复，或直接念一段",
        .hint    = "打 `tts help` 看全部子命令",
        .func    = cmd_tts,
    },
    {
        .command = "idle",
        .help    = "空闲省电（10 分钟→一级：从机 STOP + 熄屏；再 3 分钟→二级停 I2S/断网）",
        .hint    = "idle status | idle sleep | idle deep | idle wake",
        .func    = cmd_idle,
    },
    {
        .command = "led",
        .help    = "WS2812 灯环（8 颗 @ IO39）：颜色/亮度/呼吸/彩虹/追逐/逐颗点控",
        .hint    = "led status | led effect rainbow | led color 255 0 0 | led bright 40",
        .func    = cmd_led,
    },
    {
        .command = "pir",
        .help    = "人体红外（HC-SR501 @ IO4）：电平 / 边沿统计 / 迎宾事件开关",
        .hint    = "pir status | pir watch 10 | pir on|off | pir clear",
        .func    = cmd_pir,
    },
    {
        .command = "als",
        .help    = "BH1750 光感：读数 / 自动背光开关 / 手动背光",
        .hint    = "als status | als read | als auto 0|1 | als bl 40",
        .func    = cmd_als,
    },
    {
        .command = "spk",
        .help    = "MAX98357A 功放：正弦/扫频测试、音量、SD 使能",
        .hint    = "spk status | spk tone 1000 300 | spk sweep 200 4000 1500 | spk vol -6",
        .func    = cmd_spk,
    },
    {
        .command = "weather",
        .help    = "和风天气：状态 / 立刻抓一次 / 配 Key / 念当前缓存",
        .hint    = "weather st | now | say | key <key> | clear",
        .func    = cmd_weather,
    },
    {
        .command = "usb",
        .help    = "USB 2:1 通路：debug（PC 侧 / 烧录日志）或 camera（相机侧 / OTG）",
        .hint    = "usb status | usb debug | usb camera",
        .func    = cmd_usb,
    },
    {
        .command = "bus",
        .help    = "I2C0 地址扫描（区分总线坏 / 器件不在）",
        .func    = cmd_bus,
    },
};

esp_err_t app_cli_start(void)
{
    esp_console_repl_t *repl = NULL;

    esp_console_repl_config_t repl_cfg = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_cfg.prompt = "spark>";
    repl_cfg.max_cmdline_length = 256;
    /* ★栈保持默认（4KB）——绝对不能调大。
       内部 RAM 已经很紧，8KB 的连续块拿不到会让 esp_console_new_repl_uart()
       失败，而它失败时会把 UART0 驱动删掉；之后任何一条日志都会走
       console_write → uart_write_bytes(驱动为空) → ESP_LOGE → 再走一遍，
       无限递归爆栈（症状：assert pxQueue->uxItemSize == 0 + 反复重启）。
       需要大栈的活儿（TLS 握手）已经挪到栈在 PSRAM 的 nls 任务里了。 */

    /* 用 IDF 默认 console 配置 = CONFIG_ESP_CONSOLE_UART_NUM(=0) @ 115200，
       也就是 IO43(TXD)/IO44(RXD)，与烧录、日志同一个口。 */
    esp_console_dev_uart_config_t uart_cfg = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();

    esp_err_t err = esp_console_new_repl_uart(&uart_cfg, &repl_cfg, &repl);
    if (err != ESP_OK) {
        /* ★这里【绝对不能】无条件打日志。
           esp_console_new_repl_uart() 失败时会把 UART0 驱动删掉
           （esp_console_repl_chip.c 的 _exit 分支里调 uart_driver_delete），
           之后任何 ESP_LOG/printf 都走 console_write → uart_write_bytes
           （驱动已为空 → ESP_RETURN_ON_FALSE 报错）→ 又打一条日志 → 再走一遍，
           变成无限递归直到爆栈。实测症状就是：
             assert failed: xQueueSemaphoreTake (pxQueue->uxItemSize == 0)
           然后屏幕一闪一闪、反复重启。所以先确认驱动还在，再决定能不能说话。 */
        if (uart_is_driver_installed(UART_NUM_0)) {
            ESP_LOGE(TAG, "无法在 UART0 上建立 REPL：%s", esp_err_to_name(err));
        }
        return ESP_FAIL;
    }

    for (size_t i = 0; i < sizeof(s_cmds) / sizeof(s_cmds[0]); i++) {
        ESP_RETURN_ON_FALSE(esp_console_cmd_register(&s_cmds[i]) == ESP_OK,
                            ESP_FAIL, TAG, "注册命令 %s 失败", s_cmds[i].command);
    }

    ESP_RETURN_ON_FALSE(esp_console_start_repl(repl) == ESP_OK,
                        ESP_FAIL, TAG, "REPL 启动失败");

    ESP_LOGI(TAG, "命令行就绪（UART0 115200）：`svo help` 舵机，`voice help` 语音，"
                  "`net help` 联网，`nls help` 云端识别，`bus` 扫描 I2C");
    return ESP_OK;
}
