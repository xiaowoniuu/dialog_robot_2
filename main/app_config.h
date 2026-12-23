#pragma once

/*
 * 全局编译开关（main.c / app_ui.c 等共用，只写一处，避免两边不一致）
 * 来源：桌面机器人工程的 app_config.h，已去掉摄像头相关项
 */

/* 1 = 演示模式：表情自动轮播全部 18 种表情（评审表情用）
   0 = 正常模式：表情由情绪系统（mood.c）/ 将来的 app_emotion 统一分发驱动
   ⚠️ 目前为 0：进入「只验证舵机」阶段，动画表情（自动轮播）全部关掉 */
#define APP_SHOWCASE_DEMO     0

/* 显示区圆角半径（像素），四角保持全黑 */
#define APP_CORNER_RADIUS     50

/*
 * 屏幕方向：0=竖屏 170x320  1=横屏 320x170  2=竖屏180°  3=横屏270°
 *
 * 默认 1（横屏）：移植过来的这套表情资产（face.c）是按 320x170 横屏调出来的
 *   —— 眼睛间距 = 0.215*w、嘴在 0.74*h，竖屏下会显得"两眼挤在一起、嘴偏下"。
 * 两个工程用的是同一块 1.9" ST7789V2 170x320 面板，所以想要"和桌面机器人一样"就保持 1。
 * 若结构上必须竖屏安装（170 宽），改成 0 即可 —— 触摸校准会自动适配分辨率。
 */
#define APP_SCREEN_ROTATION   1

/* 开机背光亮度（0..100）。后续由 app_als(BH1750) 自动调节 */
#define APP_BL_DEFAULT_PCT    80

/* 启动时打印芯片/内存/复位原因（定位问题时很有用） */
#define APP_LOG_BOOT_INFO     1

/* ---------------- ★诊断开关：只跑屏幕（硬件 vs 软件 分诊） ----------------
 * 1 = app_main() 一进来就只初始化 ST7789 + 背光，然后死循环做显示测试
 *     （纯色 → 彩条 → 边框/角标 → 移动方块 → 背光扫），
 *     NVS / 表情 / 触摸 / 音频 / 语音 / WiFi / 任务 一个都不启动。
 *
 * 判据：
 *   · 本模式仍反复重启 / 白屏 / 花屏  → 屏幕、排线、供电（硬件）方向；
 *   · 本模式稳定，换回正式固件就崩在 app_voice_start()
 *     → 上层软件写坏了堆（TLSF 的 block_trim_free 断言只是替罪羊）。
 *
 * ★验证完必须改回 0，否则整机功能都不启动（固件会一直跑显示测试）。 */
#define APP_TEST_LCD_ONLY     0

/* ---------------- ★诊断开关：只跑语音前端（内存 vs esp-sr 分诊） ----------------
 * 1 = app_main() 只做 I2S1 输入 + AFE(WakeNet) 创建/喂数据，其余全不启动。
 *     内部 RAM 会从 164KB 抬到约 340KB。
 *   · 这次能创建成功 → 正式固件的问题是【内部 RAM 不够】，要给语音腾内存；
 *   · 仍在 create_from_config() 里崩 → 与我们的其它模块无关，
 *     是 esp-sr/esp-dl + 该唤醒词模型 + IDF 版本组合本身的问题。
 * 0 = 关闭（正常整机启动）。
 * ★两个 TEST_* 不能同时为 1（LCD 分支在前，会先返回）。 */
#define APP_TEST_VOICE_ONLY   0

/* ---------------- ★诊断开关：启动链堆哨兵 ----------------
 * 1 = app_main() 每个初始化阶段之后都做一次全堆完整性校验，日志形如
 *       I (xxx) app: [HP] ST7789    内部 free=214775 min=... | PSRAM=... | 完整 OK
 *     第一个变成 "★★★ 损坏 ★★★" 的阶段，就是元凶所在的那一段
 *     （见 main/heap_diag.h：TLSF 断言只是第一个发现者，不是元凶）。
 * 0 = 关闭（正式固件用）。
 * 代价：每次校验要把所有堆（含 8MB PSRAM）走一遍，单次十几毫秒。 */
#define APP_DIAG_HEAP_TRACE   1

/* ---------------- 音频（阶段五） ---------------- */

/* 初始化 I2S0 输出（功放）+ I2S1 输入（双麦） */
#define APP_AUDIO_ENABLE      1

/* 开机音量（dB）。无 codec ⇒ 这是软件增益，0dB = 原始电平，上限 +12dB */
#define APP_AUDIO_VOLUME_DB   0.0f

/* 开机播一声 1kHz/120ms 短提示音 —— 用来一眼确认"功放→喇叭"通路是否通 */
#define APP_AUDIO_BOOT_BEEP   1

/* 开机做 3 秒麦克风自检并打印左右声道峰值/RMS（标定 ZTS6672 位移量时打开）
   ⚠️ 它只打印一次原始数据；要【持续】看电平/方位角请看 mic 命令行或 [MIC] 页 */
#define APP_AUDIO_SELFTEST    1

/* ---------------- 人体感应 PIR（⑥-b，HC-SR501 类 @ IO4） ----------------
 *
 * 硬件：高有效、外部 100k↓GND（见 bsp_pins.h 的 BSP_PIR_OUT）。
 * 模块上的两个电位器：灵敏度（探测距离 3~7m）与延时（输出高电平保持 0.3~18s），
 * 都是【硬件行为】，固件只能观测，不能改 —— 调试时用 `pir watch` 看边沿。
 *
 * 固件做的事：轮询电平 → 去抖确认 → 统计边沿/占空 → 上升沿发 EV_PIR_WAKE。
 * 冷却不是给传感器用的（它自己会保持高电平），而是防止"人在前面走动"时
 * 每 3 秒触发一次迎宾动作。 */
#define APP_PIR_ENABLE          1
#define APP_PIR_POLL_MS         50      /* 采样周期 */
#define APP_PIR_DEBOUNCE_MS     100     /* 变化后等待这么久再确认，滤掉电源毛刺 */
#define APP_PIR_COOLDOWN_MS     30000   /* 两次 EV_PIR_WAKE 的最小间隔 */

/* ---------------- 麦克风应用层（电平 / VAD / 声源定位） ---------------- */

/* 1 = 启动 app_mic：持续读 I2S1（双麦），出三个结论 —— 电平、有没有人说话、声源方位。
   0 = 完全不碰 I2S1（bsp_audio 的裸读接口仍可用，mic 命令行失效） */
#define APP_MIC_ENABLE        1

/* VAD 门限（dBFS，0 = 满量程）。★必须按实测调：
   安静房间的底噪通常在 -60dBFS 以下，正常说话约 -35~-15dBFS。
   太灵敏（越接近 0）= 一直判成"在说话"；太钝 = 说话判不出来。
   判断依据用 `mic st`：看静音时的电平，门限取"静音电平 + 12dB"左右 */
#define APP_MIC_VAD_DBFS      (-45.0f)

/* VAD 迟滞（dB）：门限以下这么多才算"说完了"，避免临界值反复跳 */
#define APP_MIC_VAD_HYST_DB   6.0f

/* 1 = 计算声源方位角（DOA）。0 = 只出电平与 VAD，省下每帧约 30k 次乘加 */
#define APP_MIC_DOA_ENABLE    1

/* 两耳麦克风的间距（米）。★2026-09-14 结构确认 10cm（方案 §4.3 ①）。
   它直接决定角度换算：τ = d·cosθ/c —— 填错等于角度整体缩放，标定表也会跟着错 */
#define APP_MIC_MIC_DIST_M    0.10f

/* 1 = 左右镜像输出。两耳的 L/R 跳线焊反了（方案 §4.3 ③：只表现为"转头转反"），
   改这里即可，不必拆硬件改线 */
#define APP_MIC_DOA_MIRROR    0

/* 声源角度小于多少度算"正前方"（用于界面/CLI 的文字标签，只是显示用） */
#define APP_MIC_FRONT_TOL_DEG 10.0f

/* ---------------- 麦克风界面（触屏，验证用） ---------------- */

/* 1 = 提供 [MIC] 页：表情页【左上角】入口，页内两条电平条 + VAD + 方位角 */
#define APP_MIC_UI_ENABLE     1

/* ---------------- 语音前端：唤醒词 / 声源交互（esp-sr） ----------------
 *
 * ★esp-sr 的模型必须落在独立的 model 分区里，见工程根目录 partitions.csv；
 *   依赖在 main/idf_component.yml（espressif/esp-sr ^2.6.0）。
 */

/* 1 = 启动 app_voice（AFE + WakeNet 唤醒词）。
 * ⚠️ 打开后 AFE 会成为 I2S1 的唯一消费者，app_mic（电平/VAD/DOA）会被自动暂停
 *    —— 两者都能读，但同时读会把 DMA 帧撕开（见 app_voice.c 顶部说明）。 */
#define APP_VOICE_ENABLE      1

/* 我们希望机器人叫这个名字（只用于日志/显示） */
#define APP_VOICE_WAKE_WORD   "你好小智"

/* ★当前真正在跑的唤醒词模型：wn9 代（对应 menuconfig 里的
 *   CONFIG_SR_WN_WN9_NIHAOXIAOZHI_TTS）。
 *
 * ★为什么不是 wn10_nihaoxiaozhi（2026-11-16 实测结论）：
 *   wn10 在 IDF 6.0.3 + esp-sr 2.6.0 + esp-dl 3.3.15 下【必然崩溃】——
 *   app_voice_start() → afe_create_from_config() → afe_init_wn() →
 *   wakenetx_create() → dl::Model 构造函数第一行就断言：
 *       assert failed: block_trim_free (block must be free)
 *   已排除的因素：内存（把内部 RAM 从 164KB 抬到 315KB、关掉其它所有模块复现）、
 *   我们的启动链（每个阶段前都做过全堆完整性校验，均为 "完整 OK"）、硬件
 *   （只跑屏幕的固件连跑十几分钟零重启）。
 *   换成同一唤醒词的 wn9 模型后一切正常（AFE 创建成功、长期喂帧堆不漂移）。
 *   结论：esp-sr 2.6.0 里 wn10 那条实现与 IDF 6.0.3 不兼容。
 *
 * ★将来要用真正的 "Hi EVE" / wn10：
 *   ① 等 esp-sr/esp-dl 更新修掉该崩溃后再切回，并回来改这一行；
 *   ② 或走乐鑫"唤醒词定制"拿到 wn9_xxxx.bin → 放工程 models/ 目录，
 *      打开 CONFIG_ESP_SR_EXTERNAL_MODEL_PATH 指向它（不动 managed_components）。 */
#define APP_VOICE_WAKE_MODEL  "wn9_nihaoxiaozhi_tts"

/* ---------------- 阶段 6i：AEC（回声消除） ----------------
 *
 * 1 = 把播放的 PCM 复制一份作为"参考通道"喂给 AFE（输入格式变 "MMR"），
 *     让 AFE 能把喇叭发出来的声音从麦克风里减掉。
 * 0 = 不做回声消除（格式 "MM"）—— 喇叭一出声就会被当成"有人说话"，
 *     机器人播 TTS 时必然自唤醒/把自己说的录进去。
 *
 * 为什么必须做：本项目没有 codec、没有硬件回采，参考信号只能由软件喂。
 *   实现在 bsp_audio（写 I2S 的同时把同一份样本写进环形缓冲），
 *   时间对齐的坑见 bsp_audio.h 的"播放参考（AEC 用）"说明。
 *
 * 验收：`voice echo [秒]` —— 播一段噪声，同时打印麦克风原始电平与
 *   AFE 输出电平，差就是抑制量（没做 AEC 时这个差≈0）。
 */
#define APP_VOICE_AEC_ENABLE   1

/* AEC 自适应滤波器长度（单位≈16ms）。参考信号相对真实回声会【超前】0~90ms
 * （TX 的 DMA 队列深度，见 bsp_audio.h），这段超前要靠滤波器学出来，
 * 所以留够余量。0 = 不改，用 AFE 的默认值（esp-sr 文档推荐值是 4，约 64ms）。
 * ★这是"抑制量不够"时第二个该调的地方（第一个是 `voice refdelay`）。 */
/* ★2026-10-20 实测：8 时 AFE 单帧要 90ms（预算 32ms 一帧），
 *   task_vfeed 把 core0 吃满、IDLE0 被饿死 → task_wdt 反复报。
 *   降到 4（≈64ms 覆盖）后 AEC 的 FFT 规模大约减半。
 *   如果 `voice echo` 测出的抑制量因此变差，再往回调到 6。 */
#define APP_VOICE_AEC_FILTER_LEN  4

/* AEC 参考的取音延迟（ms）。
 *   0 = 取"最新写进 I2S 的样本"（默认）。因为写进 TX 的样本还要过一段 DMA 队列
 *   （约 90ms）才真正从喇叭放出来，所以 0 意味着参考【超前】真实回声 ——
 *   这个方向是安全的：AEC 的滤波器只能补正延迟，超前它学得出来，滞后它没辙。
 * ★只在实测抑制量不足（`voice echo` 显示 <10dB）时才小步调这个值，
 *   每调一次都用 `voice echo` 复测；调过头（参考滞后于回声）会直接失效。 */
#define APP_VOICE_REF_DELAY_MS    0.0f

/* AFE 输入格式（决定 AFE 认为有几路输入数据）：
 *   "MM"  —— 2 路麦克风（双麦；或单麦时把同一路复制到两个通道，见下面 MIC_NUM）
 *   "MMR" —— 2 路麦 + 1 路播放参考（做 AEC 用）
 * ★不用 "M"（单路）这种写法 —— 官方文档只举了 RM/MR/MMNR，
 *   实测配 "M" 之后一次都唤不醒。这里改用【固定双麦 + 软件复制通道】，
 *   既不依赖未文档化的格式串，也天然规避了阵列处理的坑。
 * ★别手改这个宏 —— 它是 APP_VOICE_AEC_ENABLE 的派生结果，
 *   改前者一处即可（app_voice.c / app_cli.c 都读它）。 */
#if APP_VOICE_AEC_ENABLE
#define APP_VOICE_INPUT_FORMAT "MMR"
#else
#define APP_VOICE_INPUT_FORMAT "MM"
#endif

/* ★实际接了几只麦克风：1 = 单麦，2 = 双麦（左右耳都接齐）。
 * 单麦时 app_voice 会把【有信号的那一路复制进两个通道】再喂给 AFE，原因：
 *   ① 只接一只麦却让一个通道恒 0，阵列处理会判定两路相关性极差 →
 *      输出严重衰减，症状就是"喊很多次偶尔才中一次"，调增益完全没用；
 *   ② 复制以后两路完全一致，波束成形变成相干叠加（+6dB），
 *      而且 AFE 无论挑哪一路做输出都拿得到声音；
 *   ③ "有信号的那一路"是自动挑的（按能量），所以麦板 L/R 跳线
 *      跳 GND（左）还是 3V3（右）都能用，不用改代码。
 * 接上第二只麦后：把本项改成 2、INPUT_FORMAT 保持 "MM"，SE 可开。 */
#define APP_VOICE_MIC_NUM     1

/* AFE 的 SE（麦克风阵列处理：波束成形 + 降噪）。
 * ★真的有两个物理麦（间距 10cm）时才打开；单麦时留着也无害
 *   （因为两路数据是一样的 → 相干叠加），但没有指向性收益。 */
/* ★单麦（APP_VOICE_MIC_NUM=1）时 SE 没有任何指向性收益，却照样跑一遍
 *   波束成形 + 降噪的 DSP。实测它和 AEC3 一起把单帧推到 90ms。
 *   单麦先关；接上第二只麦并把 MIC_NUM 改成 2 之后再打开。 */
#define APP_VOICE_SE_ENABLE   0

/* AFE 工作模式。
 *   1 = AFE_MODE_LOW_COST：AEC2 + 轻量 SE，算力约为 HIGH_PERF 的 1/3
 *   0 = AFE_MODE_HIGH_PERF：AEC3（FP32），抑制更好但很吃 CPU
 * ★本机是 ESP32-S3 单核跑 WiFi + AFE，HIGH_PERF 实测单帧 90ms > 32ms 预算，
 *   采集永久落后 → 唤醒和命令词都会失灵。先用 LOW_COST 保证能用；
 *   若以后腾出算力（关 WiFi 省电模式 / 换双核分工），再回来试 HIGH_PERF。 */
#define APP_VOICE_AFE_LOW_COST  1

/* 唤醒词的判决模式：
 *   0 = DET_MODE_90 常规（误唤醒低）
 *   1 = DET_MODE_95 激进（命中率明显更高，误唤醒略增；仅 wn10 系模型支持）
 * ★2026-11-16：当前模型换成 wn9_nihaoxiaozhi_tts（wn9 系【不支持】95），
 *   所以这里必须是 0。将来若换回 wn10 系再考虑改回 1。 */
#define APP_VOICE_WN_AGGRESSIVE  0

/* 期望的【语音峰值】电平（dBFS）。
 * 自检与 `voice st` 会拿它和实测峰值相比，直接算出"mic 移位量该改成多少"：
 *   每降 1 个移位量 ≈ +6dB 增益（>>1 就是 -6dB，反过来就是 +6dB）
 * 取值口径与 bsp_audio.c 的标定说明一致 —— 那里写的是
 * "正常说话 RMS 约 1000~6000"（= -30 ~ -15 dBFS RMS），
 * 语音的峰值通常比 RMS 高 10~12dB，所以峰值目标取 -15dBFS
 * （≈ RMS 1450，落在范围内；离满量程还有 15dB 余量，不容易削顶）。
 * 依据：ZTS6672 是 94dBSPL 时约 -26dBFS（与原 INMP441 相同），
 *       30cm 正常说话的峰值只有 -45dB 上下，
 *       而移位量 16 = "24bit→16bit 等量映射、不放大"，于是就低了 20~30dB。 */
#define APP_VOICE_GAIN_TARGET_DBFS  (-15.0f)

/* 唤醒后的"打个招呼"动作：转头 + 眨眼（眨眼由 UI 任务负责，见 app_ui.c）。
 * 0 = 只眨眼不转头（头部行程还没标定时用这个最安全） */
#define APP_VOICE_TURN_ENABLE 1

/* 转头用哪个关节：1..5。★按方案 §2.6 的关节表，J3 = 头部 pan（左右转）。
 *   如果你的从机固件里关节编号不是这个顺序，改这一行即可 */
#define APP_VOICE_TURN_JOINT  3

/* 转头摆幅（0.1°，相对当前角度的增量）。250 = 25°，一次唤醒左右交替 */
#define APP_VOICE_TURN_DEG100 250

/* 单拍换向的等待上限（ms）：既是"等到位"的窗口，也是硬天花板。
   ★原先单拍等的是 APP_SERVO_ARRIVE_MS(900ms)，而位置缓存 200ms 才刷新一次，
     每拍实际多耗 0~200ms 再加 120ms 顶点停顿 → 一次唤醒拖到 1 秒以上，显得迟钝。
     现在单拍最多等这么久，等不到也换方向：节奏优先，不让慢舵机拖住动作。 */
#define APP_VOICE_TURN_MS     250

/* 转到顶点后停一下（ms）：给动作一点"节奏"，不然像抽了一下。
   60ms 已经足够形成节奏；原来 120ms 在单拍里占比过高，两拍就是 240ms 白等。 */
#define APP_VOICE_TURN_HOLD_MS  60

/* 取动作锁的等待上限（ms）：拿不到说明别的动作还在跑 → 这次只眨眼不转头 */
#define APP_VOICE_TURN_LOCK_MS  600

/* 左右摇摆次数（和"诶"同步的那个动作）：
 *   1 = 往一侧摆一下再回正（每次唤醒左右交替）★当前采用：最快、最干脆
 *   2 = 左右各摆一下，最后回正 —— 更像"诶？"的应答，但耗时整整翻倍
 * ★原先取 2 拍 + 每拍等到位 + 120ms 停顿，实测整体接近 1 秒，
 *   主观上就是"迟钝"。改回 1 拍后与应答音（约 280ms）同步得刚好。 */
#define APP_VOICE_SWAY_BEATS    2

/* ---------------- 唤醒应答音：“诶”（本地 PCM，阶段 8 · P5b） ----------------
 *
 * 为什么本地：云端 TTS 一次往返 300~800ms 才出声，"诶"就废了 ——
 *   它必须和转头同时发生才像"被叫醒后应了一声"。
 *   所以是一段 16k / 单声道 / int16 的 const 数组，直接躺在 flash 里
 *   （main/say_pcm.c，由 tools/say/say_build.py 生成，8.6KB）。
 *
 * ★声音就是阿里云 TTS 的 APP_TTS_VOICE（aitong）—— 和机器人平时说话同一个人。
 *   只是提前合成好、烘进固件，免得唤醒时等网络。
 *   重新生成：python tools/say/make_aliyun.py && python tools/say/say_build.py
 *
 * ★它走的也是 bsp_audio_write_mono()，所以播放样本会自动回灌成 AEC 参考：
 *   播"诶"时麦克风里的回声会被消掉，不会自激、也不会把自己当唤醒词。
 */
#define APP_VOICE_SAY_ENABLE      1

/* 用"诶"代替唤醒后上行两声提示音：
 *   1 = 只剩"诶"（唤醒后约 380ms 就能开口，最自然也最快）
 *   0 = "诶"之后再叮咚两声（更明确"现在请说"，但整体慢 280ms）
 * ★两种情况都会先等"诶"播完才开录音 —— 否则句首会把它收进录音里。 */
#define APP_VOICE_SAY_REPLACE_CUE 1

/* 等应答音播完的上限（ms）：超时就照常开录，绝不把一轮会话卡死 */
#define APP_VOICE_SAY_WAIT_MS     800

/* ---------------- 语音交互：唤醒后的一轮"会话窗口"（阶段 6h） ----------------
 *
 * 唤醒只证明"听懂了叫它"，唤醒之后【要能听清一整句话】才叫语音交互。
 * 一轮的样子：唤醒命中 → 播应答音（上行两声"叮"）→ 录用户说的话 →
 *            说话结束后静音一段时间 → 播结束音（下行两声）→ 上报这一句的时长/峰值。
 *
 * ★为什么提示音要播在录音之前：
 *   本项目还没有 AEC（APP_VOICE_INPUT_FORMAT 仍是 "MM"），喇叭的声音会被麦克风
 *   原样收进来。所以只能用【时序】躲：先播完提示音，再开始录。
 *   等做了 6i 的参考回灌（"MMR"）之后，这一条才能放宽。
 */
#define APP_VOICE_SESSION_ENABLE   1

/* 1 = 播提示音；0 = 静音录音（只听不说，排查"是不是提示音把自己弄醒了"时用） */
#define APP_VOICE_TONE_ENABLE      1

/* 提示音电平（dB，纯波形系数，不动全局音量）。太大会和后面 TTS 的音量打架 */
#define APP_VOICE_TONE_VOL_DB      (-6.0f)

/* 判定"说完了"的静音时长（ms）：语音开始之后，连续静音超过它就收尾。
 *   太小 → 句子中间的停顿被当成说完（话被截断）
 *   太大 → 机器人反应迟钝。600~1000 之间合适 */
#define APP_VOICE_END_SILENCE_MS   700

/* 一句话最长录多久（ms）：到点强制收尾，防止背景噪声一直"说话"把缓冲占满 */
#define APP_VOICE_MAX_UTT_MS       8000

/* 唤醒后多久都没听到有效语音就放弃（ms）：用户只是路过喊了一声，不是要对话 */
#define APP_VOICE_NO_SPEECH_MS     2000

/* 判定"有效一句话"所需的最短语音时长（ms）：短于此的响动（咳嗽/敲桌子）不算一句 */
#define APP_VOICE_MIN_SPEECH_MS    250

/* 预卷（ms）：用户开口前保留的最后一段静音。
 * ★为什么需要：录音缓冲只有 APP_VOICE_MAX_UTT_MS（8 秒）。以前从"开始听"
 *   就一路往缓冲里写，用户在 6 秒免唤醒窗口里犹豫 4 秒才开口，就只剩 4 秒
 *   可用空间 —— 一句长话会被硬截断。现在语音没开始时只保留最近这么多，
 *   缓冲几乎全留给真正的人声（同时保证不削掉字头）。 */
#define APP_VOICE_PREROLL_MS       300

/* 上一轮结束后多久才允许开新一轮（ms）：躲开结束音的尾音与 AFE 流水线里的残留 */
#define APP_VOICE_SESSION_REARM_MS 600

/* ---------------- 连续对话（免唤醒续听，阶段 8 · P6） ----------------
 *
 * 机器人把回答念完之后，不立刻回到"只听唤醒词"，而是再开一个聆听窗口：
 * 用户在这段时间里【直接说话】就能接着聊，不用每次都喊唤醒词。
 *
 *   唤醒 → 问 → 答（TTS 播完）→ 免唤醒窗口 → 用户接话 → 再答 → 再开窗口 …
 *
 * ★为什么只在 TTS 播完之后开：那时用户刚听完回答，是最可能接话的时刻；
 *   平时（待机）仍然只听唤醒词，不会把环境噪声当提问。
 * ★窗口内一直没人说话就安静退出（不播"没听清"提示音），不会自言自语。
 * ★APP_VOICE_FOLLOWUP_MS 必须 ≤ APP_VOICE_MAX_UTT_MS，否则会被"最长录音"
 *   先截断（那种情况下窗口实际只有 MAX_UTT_MS）。
 */
#define APP_VOICE_FOLLOWUP_ENABLE    1

/* 免唤醒窗口长度（ms）：播完之后这么多毫秒内开口都算接着聊。 */
#define APP_VOICE_FOLLOWUP_MS        6000

/* 播完到开听之间等多久（ms）：躲开扬声器尾音和 I2S DMA 里的残留，
 * 否则会把自己的最后半个字当成用户开口。250~400 比较稳。 */
#define APP_VOICE_FOLLOWUP_DELAY_MS  300

/* ---------------- 停止口令（说一句就结束这轮对话） ----------------
 *
 * 连续对话把"答完自动开 6 秒免唤醒窗口"做成了默认行为，好处是不用反复喊唤醒词，
 * 代价是：环境噪音被 VAD 判成"有人接话"时，会一轮接一轮识别下去，
 * 用户手里没有刹车 —— 只能等它自己超时。
 *
 * 这里给一个刹车：说到下面这些词，就把这一轮彻底收掉。
 *   ① 立刻结束当前聆听（丢掉正在录的音频，不上传）
 *   ② 拒绝下一次自动续听窗口（TTS 的收尾音念完也不会再开）
 *   ③ 播一声本地应答（app_say，"嗯嗯"/"好的"，几毫秒出声，不走网络）
 *   ④ 本句不送大模型
 *
 * ★词表在 app_nls.c 的 s_stop_phrases[]，改词只改那里，不用改这里。
 * ★匹配是"包含即命中"，所以词不能太短太常见（"好""行""嗯"绝对不要放）。
 * ★生效范围：唤醒后的聆听 + 免唤醒续听窗口。
 *   TTS 正在大声播报时 AFE 被让出（APP_TTS_PAUSE_VOICE=1），那几秒喊什么都听不见。
 */
#define APP_VOICE_STOP_PHRASE_ENABLE  1

/* 停止口令的"拒绝续听"有效期（ms）。
 * ★为什么要有效期而不是一次性的：命中口令后提示音可能播失败，
 *   app_voice_followup_begin() 就不会被调用，一个纯一次性标志会一直挂着，
 *   把下一次正常回答的续听也一起拒掉。超过这个时长自动作废。 */
#define APP_VOICE_STOP_BLOCK_MS       10000

/* AFE 没启用 VAD 时的兜底能量门限（dBFS）。有 VAD 时这项不参与 */
#define APP_VOICE_VAD_DBFS         (-45.0f)

/* ---------------- 阶段 7：联网（WiFi STA + SNTP） ----------------
 *
 * 云端对话的第一步。凭据不写在这里，而是存 NVS（用命令行配一次）：
 *     net ssid 你的WiFi名
 *     net pass 你的密码
 *     net conn
 * 但 SSID/密码也可以先填在这里当"出厂默认"——留空表示不预置。
 * ★ESP32-S3 只支持 2.4GHz。
 */
#define APP_NET_ENABLE        1

/* 断线重连间隔（ms）。太短会刷日志、太大会让"路由器重启后恢复"变慢 */
#define APP_NET_RETRY_MS      3000

/* NTP 服务器：★TLS 校验证书要用当前时间，没对时的话 HTTPS 一定失败。
 * 阿里云 NTP 国内可达性好；换 cn.pool.ntp.org 也行。 */
#define APP_NET_NTP_SERVER    "ntp.aliyun.com"

/* ---------------- 阶段 8 · P2/P3：云端语音识别（阿里云 NLS 一句话识别） ----------------
 *
 * 链路：语音会话录到一句 → 上传 PCM → 得到文字 → 串口打印。
 * 之后 P4 把这段文字交给 DeepSeek，P5 再把回答合成语音播出来。
 *
 * ★参数不是一套：阿里云只有 appkey + AccessKeyId + AccessKeySecret 三件，
 *   没有华为云的 project_id / region 参数（"地域"只体现为域名）。
 *   appkey 是【项目标识】不是凭证，单靠它调不通接口。
 *
 * ★AK/SK 不写在这里（写进固件等于随 bin 泄露）。只存 NVS，用串口配一次：
 *       nls appkey <appkey>
 *       nls ak     <AccessKeyId>
 *       nls sk     <AccessKeySecret>
 *       nls token
 *   ★强烈建议用 RAM 子用户（只给 AliyunNLSFullAccess）的 AK。
 *
 * ★鉴权是两跳：AK/SK →（HMAC-SHA1 签名）→ CreateToken → Token（约 24h）
 *   → 用 Token 调识别。所以 Timestamp 是签名字段：**必须先 SNTP 对时**。
 */
#define APP_NLS_ENABLE          1

/* 地域：只影响下面两个域名。上海 = cn-shanghai（当前选用） */
#define APP_NLS_REGION          "cn-shanghai"

/* NLS 网关（识别接口）与元数据网关（换 Token） */
#define APP_NLS_ENDPOINT        "nls-gateway-cn-shanghai.aliyuncs.com"
#define APP_NLS_META_ENDPOINT   "nls-meta.cn-shanghai.aliyuncs.com"

/* 项目 AppKey。★这不是密钥，可以写在固件里（控制台随手能看）。
 * 留空也可以，用 `nls appkey <值>` 写进 NVS 覆盖它。
 *
 * ★具体值不入库：复制 main/secrets.example.h 为 main/secrets.h 再填
 *   （secrets.h 已进 .gitignore）；没有 secrets.h 时回退为空串，
 *   设备端仍可用 `nls appkey <值>` 写 NVS 覆盖。
 *   新增 secrets.h 时 CMake 不会自动重编，手动 touch 本文件或 `idf.py fullclean`。 */
#if __has_include("secrets.h")
#include "secrets.h"
#endif
#ifndef SECRET_NLS_APPKEY
#define SECRET_NLS_APPKEY       ""
#endif
#define APP_NLS_APPKEY          SECRET_NLS_APPKEY

/* 单次 HTTPS 往返超时（ms）。8 秒录音约 256KB，家用 WiFi 下 2~4 秒足够；
 * 给到 15 秒是为了容忍信号差的时候，别因为一次抖动就丢掉整句话。 */
#define APP_NLS_HTTP_TIMEOUT_MS 15000

/* Token 提前多久算"该换了"（秒）。ExpireTime 是【到期时刻】不是时长，
 * 留 5 分钟余量，避免"刚好在过期那一刻发请求"这种偶发失败。 */
#define APP_NLS_TOKEN_MARGIN_S  300

/* ---------------- 阶段 8 · P5a：云端语音合成（阿里云 NLS · 短文本） ----------------
 *
 * 位置：DeepSeek 出回复之后、喇叭播放之前。
 *
 *   "今天多云，最高 26 度。"（LLM 回复文字）
 *        ↓  POST /stream/v1/tts（appkey + token + text + voice）
 *   单声道 / int16 裸 PCM（采样率 = APP_TTS_SAMPLE_RATE，8k 或 16k）
 *        ↓  bsp_audio_write_mono() 分块播放（8k 时先就地升到 16k）
 *   喇叭出声（同时把同一份数据喂给 AEC 当参考，避免自己的声音被当成说话）
 *
 * ★为什么 format 选 pcm 而不是 mp3：
 *   bsp_audio_write_mono() 吃的就是 16bit PCM，PCM 可以直接播；
 *   mp3 还得带一个解码器（占 Flash 和 RAM，还多一次转换）。
 * ★Token 与 ASR 共用（app_nls_token_get），不需要第二套凭证。
 * ★RESTful 接口的 text 上限约 300 字符，所以 LLM 的回复被限制在 60 字内。
 */
#define APP_TTS_ENABLE          1

/* DeepSeek 的回复要不要在【设备端】合成并播出来？
 *   1 = 要（装上喇叭后的正常形态）：回复拿到就自动合成 → 喇叭出声
 *   0 = 不要：只打一行「AI 回复：…」，由 PC 调试台读那行再合成（没喇叭时的旧方案）
 * ★改成 1 之后，PC 调试台（tools/voice_console.py）要把 tts_target 改成 device，
 *   否则设备念一遍、PC 再补一遍，听起来像回音。 */
#define APP_TTS_AUTO_FROM_LLM   1

/* TTS 音频格式：
 *   1 = mp3（默认）：32kbps ≈ 4KB/s。弱网也能喂满，这是"一句话卡断好几次"的解法
 *   0 = pcm：16k/16bit = 32KB/s，要 32KB/s 才不卡（只在排查解码问题时退回）
 * ★实测同一段 9.8 秒的话：pcm 313KB，mp3 39KB。
 * ★mp3 走设备端 minimp3 解码（main/minimp3_impl.c），解出来就是 16k/单声道，
 *   直接进 I2S，不需要重采样。 */
#define APP_TTS_FORMAT_MP3      1

/* 播报期间要不要把语音前端（AFE）让出来？
 *   1 = 让（默认）。AFE 的 feed 单帧实测 63 ms，而预算是 32 ms —— core0 长期超载，
 *       它抢 CPU 的直接后果就是收流任务被饿死（实测 2.9 KB/s，RSSI 却是 -37dBm）。
 *       机器人正在说话时本来也听不清唤醒词，让出来代价最小；播完自动恢复。
 *       代价：播报那几秒里喊唤醒词无效。
 *   0 = 不让（播报期间仍可唤醒，但可能继续卡）。 */
#define APP_TTS_PAUSE_VOICE     1

/* 与一句话识别同一个网关，只是路径不同（/stream/v1/asr vs /stream/v1/tts） */
#define APP_TTS_ENDPOINT        APP_NLS_ENDPOINT

/* 发音人。aitong = 艾彤（童声 / 儿童音 / 普通话），适合陪伴型机器人；
 * 其它可选：xiaoyun(标准女声)、aixia(艾夏·女童)、xiaogang(男) 等，
 * 以控制台"发音人列表"里的【voice 参数】为准（不是控制台显示的"名称"）。
 * ★若返回 40000000 / "voice not found"，说明该发音人未在控制台开通
 *   （有的发音人是独立商品，需要单独购买后才会生效）。 */
#define APP_TTS_VOICE           "aitong"

/* 语速 / 语调（-500 ~ 500，0 = 不变）。与控制台那两栏一一对应。
 * ★童声本身基频高，语调再拉高容易刺耳，保持 0 最稳；
 *   嫌念得慢就调 speech_rate（如 +100 ≈ 稍快）。 */
#define APP_TTS_SPEECH_RATE     0
#define APP_TTS_PITCH_RATE      0

/* 音量 0~100。★这是【云端合成时的音量】，与 bsp_audio 的软件音量叠加，
 * 所以这里给 50（留出上下调整的余地），真机嫌小再调 bsp_audio_set_volume_db。 */
#define APP_TTS_VOLUME          50

/* 合成采样率（Hz）。合法值 8000 / 16000。
 * ★16000：童声的齿音/sibilance（s、sh、x）主要在 4k~8k，
 *   8k 采样会把这段直接切掉，听起来"发闷、像电话里的孩子"，所以童声建议 16k。
 *   代价是流量翻倍：一句 5 秒的播报约 160KB，弱网（7~14 KB/s）光收流就要 10~20 秒。
 * ★8000：字节数减半，人声仍可懂，适合网络很差时回退。
 * ★改这里不用动别处：app_tts.c 按这个宏自动决定"要不要升采样"（见 play_pcm_stream）。
 * ★I2S 播放链路固定 16k：8k 数据在播放前就地复制成 16k；16k 直接播，最省事。 */
#define APP_TTS_SAMPLE_RATE     16000

/* 合成请求超时（ms）：服务端要边生成边回传，长句会比短句慢 */
#define APP_TTS_HTTP_TIMEOUT_MS 15000

/* ---------------- 阶段 8 · P4：云端对话（DeepSeek） ----------------
 *
 * 位置：ASR 出文字之后、TTS 播报之前。整条链路是
 *   PCM → NLS 一句话识别 → 文字 →【DeepSeek】→ 回复文字 → NLS 合成 → 喇叭
 *
 * ★为什么直连 api.deepseek.com，不经过阿里云：
 *   DeepSeek 是"OpenAI 兼容"的接口，设备端一个 HTTPS POST 就够；
 *   走阿里云的"百炼"之类的中间层只会多一段计费和一层鉴权。
 *
 * ★API Key 不写在这里（写进固件等于随 bin 泄露）。只存 NVS，串口配一次：
 *       llm key sk-xxxxxxxx
 *
 * ★为什么要 time_synced：TLS 校验证书要拿当前时间去比对有效期，
 *   没对时的设备会遇到 "certificate is not yet valid" 一类握手失败。
 */
#define APP_LLM_ENABLE          1

#define APP_LLM_HOST            "api.deepseek.com"
#define APP_LLM_PATH            "/chat/completions"

/* deepseek-reasoner = 带思考过程的推理模型。
 * ★它先吐 reasoning_content（思考），再吐 content（回答）；思考长度实测
 *   130~1400 汉字，所以响应缓冲必须留大（见 app_llm.c 的 resp）。
 * ★max_tokens 只限制 content，不限制思考，所以「深度思考 + 短回答」是可行的。 */
#define APP_LLM_MODEL           "deepseek-reasoner"

/* 单轮【回答】的 token 上限（不含思考）。60~100 汉字约 150~250 token，
 * 给 512 留足余量；给太大反而会让模型啰嗦，播报时间拉长。 */
#define APP_LLM_MAX_TOKENS      512

/* 系统提示词：把回答约束成"能直接念出来"的样子。
 * ★不要 Markdown（TTS 会把 ** 念成"星号星号"），不要列表，控制长度。
 * ★与 PC 端 voice_console.json 的 system_prompt 保持同一口径，
 *   否则同一句话在两条链路上的回答长度会明显不同。 */
#define APP_LLM_SYSTEM_PROMPT   "你是桌面机器人小智，性格温和。" \
                                "用口语回答，不要用 Markdown、不要分点列举。" \
                                "回答不超过 100 个汉字，说清楚就停，不要为了凑长度加废话。"

/* 单次问答的 HTTPS 超时（ms）。非流式要等模型把思考 + 回答全部生成完，
 * 实测思考 1300 字时约 4 秒，加上 TLS 建连与网络抖动，给 40 秒。 */
#define APP_LLM_HTTP_TIMEOUT_MS 40000

/* 识别完一句话就自动交给本机 DeepSeek 吗？
 * 1 = 自动问答（回答从串口打「AI 回复（… ms）：…」；谁出声由
 *     APP_TTS_AUTO_FROM_LLM 决定：设备端念（默认）或 PC 调试台补播）
 * 0 = 只识别不回答（等价于移植前的行为）
 * ★没配 key 时 app_llm_available() 为假，这里自动跳过，不会报错。 */
#define APP_LLM_AUTO_FROM_ASR   1

/* 回答配表情（阶段 8 · P7）：让模型在回答开头给一个情绪标记，如 [happy]。
 *   1 = 在 system 里要求标记 → 设备端剥离后 mood_feel() 切表情（推荐）
 *   0 = 不改提示词，只按关键词兜底（准确度低，但零侵入）
 * ★标记在设备端剥离，不会进入播报文本，也不会进 NVS / `llm st` 的正文。 */
#define APP_LLM_EXPR_TAG        1

/* 标记格式（阶段 8 · P8）：1 = 让模型同时给"用户情绪|回答情绪"（形如 [sad|smile]）。
 *   0 = 退回单标记 [happy]（老提示词，只在出问题时用）
 * ★为什么值得多这几个字节：设备端只有"回答情绪"时，只能决定自己摆什么脸；
 *   拿到"用户情绪"之后，动作幅度、语速、共情话术都能跟着变 —— 而且不增加任何
 *   一次额外请求（还是同一次 chat/completions，只是多十来个 token）。
 * ★deepseek-reasoner 的思考在 reasoning_content 里，标记要求写在正文 content 开头；
 *   万一它把标记写进思考里（正文没有），设备端会自动退回关键词兜底，不会没反应。 */
#define APP_LLM_EXPR_TAG2       1

/* ---------------- 反应编排（阶段 8 · P8） ----------------
 *
 * app_react 是"表情 + 动作 + 声音"的唯一编排层，输入是对话状态机的几个事件：
 *   唤醒 → 聆听 → 思考 → 出声 → 收尾 / 命令命中
 *
 * ★它解决的两件事：
 *   ① 表情切换的时机。以前表情在【收到回复】的一瞬间就变了，而 TTS 还要
 *      合成 + 预缓冲 1.5~2.5 秒才出声 —— 用户看到"脸变了但没声"，天然的割裂感。
 *      现在回答表情先"挂起"，TTS 真正写出第一帧时才切。
 *   ② 各处零散地调 mood_feel()。统一收口后，优先级只在一个地方定义。
 */

/* 聆听 / 思考时的底噪表情（face_expr_t 的数值，见 face.h）：
 *   FACE_ENJOY = 微笑专注（在听），FACE_IDEA = 有主意（在等云端回答）。
 * ★只在"临时表情"没占着的时候生效，不会盖掉唤醒那一瞬间的惊讶。 */
#define APP_REACT_LISTEN_EXPR   17      /* FACE_ENJOY */
#define APP_REACT_THINK_EXPR    14      /* FACE_IDEA  */

/* 命令命中、且动画里没绑表情时用哪个 */
#define APP_REACT_CMD_EXPR      1       /* FACE_HAPPY */

/* 命令命中时说哪句本地应答音（见 app_say.h / tools/say）：
 *   空 = 不发声；名字必须是已烘进固件的短句名（ok / got / nod / move） */
#define APP_REACT_CMD_SAY       "ok"

/* ---------------- 说话手势（"手舞足蹈"） ----------------
 *
 * 说什么就动什么：TTS 出声那一刻起，手臂/头部做小幅碎动作，播完立刻停并回位。
 *
 * ★为什么不复用 app_anim 的示教动画：那边回放要【整段持有动作锁】，
 *   一播 10 秒就没人能动 —— 会挡住唤醒转头。手势这边是"每拍取一次锁、
 *   拿不到就跳过这一拍"，随时可以被别的动作插队。
 *
 * ★幅度必须小。一是看起来才像"说话时的小动作"而不是抽筋；
 *   二是舵机和 TTS 抢 5V，幅度大容易 brownout（见 main.c 的复位原因日志）。
 */
#define APP_GESTURE_ENABLE      1

/* 手势用哪几个关节（1..5）。★本工程只确认了 J3 = 头部 pan；
 *   其余按你的机械结构改 —— 改错了最多是"动错地方"，不会损坏（幅度很小）。 */
#define APP_GESTURE_JOINT_ARM_L 1
#define APP_GESTURE_JOINT_ARM_R 2
#define APP_GESTURE_JOINT_HEAD  3
#define APP_GESTURE_USE_BODY    0      /* 1 = 再带一个 J4（腰部/身体）一起晃 */
#define APP_GESTURE_JOINT_BODY  4

/* 摆幅（0.1°，相对起手姿态的增量）：150 = 15°。
 * ★第一版给的是 100（10°）、一拍 320ms —— 实测肉眼几乎看不出来，
 *   像"抖了一下"。15° + 400ms 才像"说话时的手势"。
 *   如果动作还是太小就再加到 200~250；变"抽筋"或听见舵机嗡嗡响就往下调。 */
#define APP_GESTURE_ARM_DEG100  150
#define APP_GESTURE_HEAD_DEG100 80
#define APP_GESTURE_BODY_DEG100 80

/* 一拍 = 移动 + 停顿（ms）。节拍太快像震动，太慢像慢动作，400 最像说话。
 * ★400 也是为了让 200ms 的位置轮询至少采到一次"走出去"的位置（见 s_peak） */
#define APP_GESTURE_BEAT_MS     400
#define APP_GESTURE_HOLD_MS     160

/* 一次手势最长持续（ms）：TTS 回调丢失 / 卡住时自动收工，绝不动个不停 */
#define APP_GESTURE_MAX_MS      30000

/* 手势任务：★优先级必须低于 tts(3) 与 ui(4)，它只是锦上添花，
 *   绝不能和收流抢 CPU（实测抢了就会"一卡一卡"）。 */
#define APP_GESTURE_TASK_STACK  3072
#define APP_GESTURE_TASK_PRIO   2

/* ---------------- 灯环（⑥-a，WS2812B × 8 @ IO39） ---------------- */

/* 总开关。0 = 不初始化 RMT、不建灯效任务（IO5 仍可用触屏 [LED] 页手动上电） */
#define APP_LED_ENABLE          1

/* 灯珠数量（圆环 8 颗）。
   ⚠️ 改了这里还要确认 IO39 上确实挂了这么多颗：多发数据不会坏，
      少发则会留下上一帧的残色。 */
#define APP_LED_COUNT           8

/* 默认亮度（%）。8 颗全白 ≈ 0.5A，会拽跌 5V/3V3 并连累 SPI/I2C，
   所以默认给 40%，调试全白时再手动往上加。 */
#define APP_LED_BRIGHT_DEFAULT  40

/* 开机灯效：0=off 1=solid 2=breath 3=rainbow 4=chase
   ★默认 off：灯环属于"锦上添花"，开机先不亮，避免与屏幕/音频抢电。 */
#define APP_LED_BOOT_EFFECT     0

/* 开机颜色（R,G,B）。青色 #00C8FF 与 UI 的 [LED] 页同色系 */
#define APP_LED_BOOT_R          0
#define APP_LED_BOOT_G          200
#define APP_LED_BOOT_B          255

/* 灯效刷新率。25fps 足够顺滑；50fps 会明显增加 RMT 与 CPU 占用 */
#define APP_LED_FPS             25

/* ---- 场景联动（情绪 / 对话）----
 *
 * 对话链路里每个阶段给灯环一个"语义场景"（待机/唤醒/聆听/思考/说话），
 * 情绪事件（开心/生气/难过/低电）再叠一层。场景只改 app_led 的状态，
 * 由它自己的任务统一送帧 —— 调用者绝不碰 RMT，也绝不阻塞。
 *
 * 0 = 关闭联动：灯环只认 CLI / 上位机的手动设置（排查灯效时用）。
 * 硬件没接灯环时也可以留着 1：app_led 初始化失败会直接降级。 */
#define APP_LED_SCENE_ENABLE    1

/* 各场景主色（R,G,B）。亮度仍由 APP_LED_BRIGHT_DEFAULT / `led bright` 决定，
   场景不自己改亮度 —— 否则用户调好的亮度会被对话事件反复覆盖。 */
#define APP_LED_IDLE_R          0
#define APP_LED_IDLE_G          200
#define APP_LED_IDLE_B          255

#define APP_LED_WAKE_R          120
#define APP_LED_WAKE_G          255
#define APP_LED_WAKE_B          255

#define APP_LED_LISTEN_R        0
#define APP_LED_LISTEN_G        80
#define APP_LED_LISTEN_B        255

#define APP_LED_THINK_R         150
#define APP_LED_THINK_G         0
#define APP_LED_THINK_B         255

#define APP_LED_SPEAK_R         0
#define APP_LED_SPEAK_G         255
#define APP_LED_SPEAK_B         120

#define APP_LED_SAD_R           0
#define APP_LED_SAD_G           40
#define APP_LED_SAD_B           120

#define APP_LED_ANGRY_R         255
#define APP_LED_ANGRY_G         0
#define APP_LED_ANGRY_B         0

/* 场景自动回落（ms）。0 = 一直保持到下一次切换。
 * ★THINK/SPEAK 也给了兜底值：云端卡死、TTS 失败时不能把灯永远留在紫/绿。 */
#define APP_LED_HOLD_WAKE_MS     800
#define APP_LED_HOLD_EMOTION_MS  2500
#define APP_LED_HOLD_THINK_MS    30000
#define APP_LED_HOLD_SPEAK_MS    60000

/* ---------------- 电源 / USB 通路（v2：DC 5V 直供） ----------------
 *
 * v1 的软开关宏（APP_POWER_KEY_OFF_HOLD_MS / APP_POWER_EN_5V_AT_BOOT）已随
 * PWR_HOLD、TPS61088 一起删除：适配器插着就有电，没有"1.6s 内抢电源"的窗口，
 * 也没有任何"软件断电"可做 —— 真关机 = 拔适配器（或关排插）。
 *
 * 现在固件能控制的只剩两条独立【支路】：+5V_LED(IO5)、+5V_SERVO(IO42)，
 * 外加 +5V_USB_A（相机）——后者与 USB 2:1 的 S 共用 IO1，不是独立支路。
 * 5V 总轨本身不可控，所以省电只能停外设、不能停轨。 */

/* ---- USB 2:1 切换（TS3USB221A）+ 摄像头 5V（MT9700）——两者共用 IO1 ---- */

/* 1 = 启用 USB 子系统（SEL / 相机 5V 的时序与 CLI 命令）；0 = 完全不碰 IO1 */
#define APP_USB_ENABLE              1

/* ★IO1 同时驱动 TS3USB221A 的 S 和 MT9700 的 EN：切 SEL 就等于给相机上电，
   "先切再上电"的两步时序在硬件上已经不存在了。下面三个延时仍保留，
   因为它们各自对应真实的物理过程（触点稳定 / 相机自检 / VBUS 放电）。 */

/* IO1 拉高后等多久（ms）：TS3USB221A 的切换 + 触点稳定 */
#define APP_USB_SWITCH_SETTLE_MS    10

/* 相机上电后等多久再装 USB Host（ms）：
   相机自己的上电自检 + VBUS 建立，太短会枚举失败/认不到设备 */
#define APP_USB_CAM_SETTLE_MS       150

/* 相机断电后等多久（ms）：让 VBUS 放干净，别在 D± 还带电时去卸 Host */
#define APP_USB_DEBUG_SETTLE_MS     50

/* ---- UVC 取流（usb_host + usb_host_uvc） ---- */

/* 1 = camera 模式真的去枚举相机并开流；0 = 只切 SEL / 相机电（纯硬件验证） */
#define APP_USB_HOST_ENABLE         1

/* 相机任务栈（UVC 的 open 里有控制传输 + 描述符解析，4KB 不够） */
#define APP_USB_CAM_TASK_STACK      6144

/* 等相机枚举的超时（ms）：插着相机但一直不上报时，5 秒足够判断"没认到" */
#define APP_USB_CAM_OPEN_TIMEOUT_MS 5000

/* 请求的分辨率 / 帧率 / 编码。相机不支持时由驱动协商就近值，
   实际值看日志里"相机出帧：WxH …"那一行。 */
#define APP_USB_CAM_H_RES           640
#define APP_USB_CAM_V_RES           480
#define APP_USB_CAM_FPS             15
/* 1 = MJPEG（绝大多数 UVC 摄像头默认支持，带宽友好）；0 = 设备默认格式 */
#define APP_USB_CAM_MJPEG           1

/* 帧缓冲：2 块就够"一边收一边处理"。帧大于 FRAME_SIZE 会被丢弃并报 overflow。 */
#define APP_USB_CAM_FRAME_BUFFERS   2
#define APP_USB_CAM_FRAME_SIZE      (48 * 1024)
/* 1 = 帧缓冲放 PSRAM（省内部 RAM）；0 = 内部 RAM（更稳，但 640x480 很吃紧） */
#define APP_USB_CAM_FRAME_IN_PSRAM  1

/* URB：3 个 × 4KB 是 esp-usb 示例推荐的"三缓冲"取值 */
#define APP_USB_CAM_URBS            3
#define APP_USB_CAM_URB_SIZE        (4 * 1024)

/* 灯带电源（阶段六接上 WS2812 后才真正有用）
 *
 * ★2026-10-19 改成 0：极性修正（EN_LED_PWR_ACTIVE_LOW=0）之后这一路是
 *   "真的通电"了，而 WS2812 驱动还没接、BSP_LED_DATA(IO39) 悬空 ——
 *   灯珠收到噪声会乱亮甚至全白，峰值电流可达安培级，把 5V/3.3V 拉跌后
 *   会连累 SPI（开机灰屏）和 I2C（probe 超时）。
 *   等 ⑥-a 驱动接好再改回 1。 */
#define APP_POWER_EN_LED_AT_BOOT   0

/* 舵机电源：开机是否立刻给 +5V_SERVO
 *
 * ★2026-10-19 改成 1（原来 0）。原因见 py32 的唤醒电路：
 *   +5V_SERVO 经 R4/R5 分压 → SERVO_5V_SENSE 给 PY32 判断"电机电源在不在"，
 *   5V 不在它就进 STOP。而窗口越长（老配置要等 app_servo_start() 才上电，
 *   约 2.2 秒），PY32 越容易在这个空窗里睡下去，之后再上电它醒不过来，
 *   SDA 被保持低 → 整条 I2C 死锁（触摸一起挂）。
 *   放到这里（bsp_power_init() 之后 ~1130ms）可以把空窗压到最短。
 *   代价：这期间舵机"有电无指令"，若实测抖动明显，说明 PY32 上电默认输出
 *   不是 0，需要从从机固件侧把上电初值改成不驱动。 */
#define APP_POWER_EN_SERVO_AT_BOOT 1

/* ---------------- 5V 支路控制界面（触屏开关） ----------------
 *
 * ★v2 删掉了 [5V] 总轨页（APP_PWR_UI_ENABLE）：DC 直供后没有 TPS61088，
 *   也就没有"整条 5V 可切"这件事。下面两页切的是【支路】，继续保留。 */

/* 1 = 提供【舵机 +5V】控制页：表情页右上角 [SRV] 入口，页内一个大开关。
   为什么单独一页：上面那个 5V 开关切的是 IO40（TPS61088 的 EN，整条 5V 轨），
   而 EN 拉低后 TPS61088 输出端仍有残压 —— 仅靠它关不掉电机（"有电无指令"误触发）。
   真正把电机断电的是 IO42（U10 P-MOS → +5V_SERVO），就是这一页。
   两路是串联关系：IO40 通 + IO42 通，电机才有电。 */
#define APP_SRVPWR_UI_ENABLE   1

/* 1 = 提供【灯带 +5V】控制页：表情页右上角 [LED] 入口（排在 [SRV] 下方），
   页内一个大开关，切的是 IO5 使能脚（M2 的 U11 灯带 P-MOS → +5V_LED）——
   与 [SRV] 页是同一版面、同一种操作。
   用途跟 [SRV] 页一样，先是【标定这一路的极性】：LED 这路与舵机同拓扑，
   而舵机实测为高有效，所以这里也留一个手动开关 + 实测电平显示，方便万用表核对。 */
#define APP_LEDPWR_UI_ENABLE   1

/* ---------------- 关节舵机（⑥-d，总线舵机板 PY32F030 @ I2C0 0x10） ---------------- */

/* 1 = 启动关节子系统（开舵机电源 → 等从机起来 → 探测 → 周期回读位置/状态）
   0 = 完全不碰舵机电源，也不占用 I2C 时间 */
#define APP_SERVO_ENABLE        1

/* 位置/状态轮询周期（ms）。闭环在从机侧（2ms 节拍），主板只下发目标 + 回读，
   所以不用快；把总线带宽留给触摸（50Hz）和电量 */
#define APP_SERVO_PERIOD_MS     200

/* 上电给从机板的启动时间（ms）：5V 建立 + PY32 重配时钟与外设，
   期间 0x10 完全不应答。给太短会误判成"缺件"而关掉舵机电源 */
#define APP_SERVO_BOOT_MS       300

/* 开机探测从机的窗口：总次数 + 每次之间的间隔（ms）。
   ⚠️ 探测失败【不再关 5V、也不再放弃】：从机的 I2C 与 5V 强相关（历史原因），
   一旦关掉 5V 又没人再来叫它，就只能重启整机才恢复。所以这里给足窗口重试，
   失败后也照样建轮询任务继续重连（见 app_servo.c 的 app_servo_start） */
#define APP_SERVO_PROBE_TRIES   4
#define APP_SERVO_PROBE_GAP_MS  150

/* ★开机静默窗口（ms）：这段时间【一次都不碰 0x10】。
 * 实测（2026-10-21）：开机约 2.4s 的那次 probe 0x10 会把 PY32 打进
 * "按住 SDA" 的死锁，整条 I2C（触摸 0x38 / 电量 0x41）一起失联。
 * 而 PY32 由舵机排线上的常开 +3V3 供电，软件断不了它的电。
 * （v1.8 起有 IO41 → NRST 可以硬复位，但那属于"事后救场"，
 *   这一窗口的目的一开始就别惹它：先让触摸正常跑起来，再单独去找 0x10。） */
#define APP_SERVO_BOOT_QUIET_MS 3000

/* 总线已被钳住时的冷却时间（ms）：这段时间不做任何 probe/recover，
 * 也不重建 I2C（重建会让触摸设备句柄全部失效）。等人拔插排线后自动恢复。 */
#define APP_SERVO_BUS_DEAD_COOLDOWN_MS 60000

/* 开机是否主动探测舵机（0x10）。
 * 1 = 开机静默窗口结束后探一次（默认，正常使用）
 * 0 = 开机完全不碰 0x10，等 `svo wake` 手动上线
 *     ★排查"开机总线被钳死"时改成 0：如果这时触摸一整天都正常，
 *       就证明是探测动作本身惹的祸，而不是别的器件把线拉死的。 */
#define APP_SERVO_PROBE_AT_BOOT 1

/* 连续读失败多少次判定从机离线（离线后任务会周期性尝试重连） */
#define APP_SERVO_FAIL_LIMIT    3

/* ---- 从机事件中断（INT @ IO40，从机固件 v1.8+） ----
 *
 * 1 = 启用"从机主动上报"：堵转 / 到位 / 位置丢失·恢复 / 5V 变化 / 故障 /
 *     开环结束 / 从机复位（INITED）发生的那一刻，从机把 IO40 拉低，
 *     servo_int_task 立即（ms 级）读 0xCD 并刷新 STATUS/POS/POS_VALID；
 *     从机复位（IWDG/软件复位）还能立刻补发 NVS 标定，不用等 1s 的诊断轮询。
 * 0 = 完全不碰 IO40，退回纯轮询（从机固件 < v1.8 或没接这根线时必须为 0）。
 *
 * ★200ms 的位置/状态轮询【继续保留】—— 它是兜底，也是"边沿日志 + 慢速诊断"
 *   （ADCRAW/FAULT）的唯一来源。INT 只是把"发现"变快，不替代它。
 * ★从机固件版本对不上（< 0x18）时也不会出问题：没有 INT 线就是永远等超时，
 *   每次超时什么都不做（1 秒一次的空唤醒，开销可忽略）。 */
/* ★★ 2026-11-18 临时置 0：现场"碰电机线就抖/跳动"，怀疑 IO40 被电机 PWM 线耦合
 *   出假下降沿，进而把 CPU 拖进中断风暴、干扰整机调试。两侧同时关：
 *     · ESP32（本宏）：不配 IO40、不建 servo_int_task，纯 200ms 轮询；
 *     · 从机（servo_app.h 的 SERVO_INT_ENABLE）：PA5 保持未用，不再驱动这根线。
 *   代价：堵转/到位/位置丢失的发现延迟从 1~2ms 变成最多 200ms（APP_SERVO_PERIOD_MS）。
 *   验证正常后若要恢复，先改从机为推挽（SERVO_INT_OPEN_DRAIN=0）或给 IO40 加 RC。 */
#define APP_SERVO_INT_ENABLE      0
#define APP_SERVO_INT_TASK_STACK  3072
#define APP_SERVO_INT_TASK_PRIO   4     /* 高于 servo_task(3)：事件要尽快处理。
                                           与 ui(4) 同级 —— 它每次只做几次 I2C 事务
                                           （≈1~2ms），且事件是稀疏的，不会拖界面 */

/* ---- 从机硬复位（IO41 → PY32 NRST，2026-11-10 硬件确认） ----
 *
 * 1 = 总线卡死（连触摸 0x38 都不应答 = 从机把 SDA 钳住了）时，自动脉冲一次 NRST。
 *     这是"按驱动板复位键"的电气等价：
 *       · 不是 I2C 事务，不会像 probe / 9 个恢复脉冲那样把钳制拖得更久；
 *       · 不断 5V，电机保持力矩，机械臂不会因为掉力而下垂（断 5V 的代价见
 *         app_servo_power_cycle_slave 的注释）。
 * 0 = 只用软件恢复，救不回来就等人工按复位键 / 拔插排线。
 * ★NRST 复位会清从机 RAM 标定（限位回出厂默认、目标回 0），
 *   所以 app_servo_reset_slave() 内部一定紧跟"补标定 + RESYNC"，不要绕过它直接调 BSP。
 */
#define APP_SERVO_AUTO_HW_RESET        1
#define APP_SERVO_HW_RESET_LOW_MS      20     /* NRST 低电平宽度（1~20ms 都稳） */
#define APP_SERVO_HW_RESET_MIN_GAP_MS  3000   /* 两次硬复位的最小间隔（防上层循环里狂调） */
#define APP_SERVO_HW_RESET_FAILS       3      /* 总线活着、只有 0x10 不应答时：
                                                 连续失败这么多次就复位一次（从机
                                                 可能被叫进过 STOP 或卡在死循环） */

/* ★断电重启从机（2026-10-20）：PY32 在 STOP 里只认 +5V_SERVO 的【上升沿】
 *   （PA7 EXTI）来唤醒；而 bsp_power_enable_servo() 在状态没变时直接 return，
 *   不产生任何 GPIO 边沿。
 *   于是出现这种"重启都救不回来"的状态：ESP32 重启时 5V_SERVO 没掉过，
 *   从机一直睡着 → 0x10 永远不应答 → 只能拔插舵机线（那才有一次真实断电）。
 *
 *   开机时无条件做一次 断电→上电；重连连续失败 APP_SERVO_POWER_CYCLE_FAILS 次
 *   后再做一次。这是"拔插舵机线"的电气等价操作。
 *   副作用：断电那一瞬间电机失去力矩，机械臂可能轻微下垂 —— 所以间隔要短。 */
/* ⚠️ 默认【关闭】。实测开启后（在从机还握着总线时切 5V）会让整条 I2C
 *   进入 probe timeout，触摸和电量计一起失联，比原来的问题更严重。
 *   只有在确认"总线健康、仅 0x10 不应答"（servo_power_cycle 内部会用
 *   触摸 0x38 做这个判断）时才会真正执行，但依旧建议先保持关闭。 */
#define APP_SERVO_AUTO_POWER_CYCLE     0
#define APP_SERVO_POWER_CYCLE_OFF_MS   150
#define APP_SERVO_POWER_CYCLE_FAILS    3

/* 1 = 开机做一次轻微摆动自检（全体 ±SELFTEST_DEG 摆一下再回原位）
   ⚠️ 只在机械行程已知、确认不会撞限位时才开；默认关闭 */
#define APP_SERVO_SELFTEST      0
#define APP_SERVO_SELFTEST_DEG  150     /* 0.1° 单位 → 15.0°。
                                           注意现在是 0~3600 单圈绝对角：若基准位置小于本值，
                                           负半程会被从机夹到 0（摆幅不对称），仅作参考 */
#define APP_SERVO_SELFTEST_MS   600

/* ---------------- 舵机调试界面（触屏，⑥-d 验证用） ---------------- */

/* 1 = 提供舵机调试页：表情页右上角 [SVO] 入口，页内 5 个关节逐个 ±步进微调 */
#define APP_SERVO_UI_ENABLE     1

/* 1 = 开机直接进舵机调试页（「只验证舵机」阶段的临时开关）
   0 = 正常从表情界面启动，靠 [SVO] 入口进去
   ★2026-10-18 改为 0：验舵阶段结束，开机/唤醒都停在表情页 */
#define APP_SERVO_UI_BOOT       0

/* 调试页每点一次的调整步长（0.1°）：50 = 5.0° */
#define APP_SERVO_UI_STEP_DEG   50

/* ---- 动作串行化（⑥-b 起用于语音动作）----
 *
 * 为什么需要：目标下发只写寄存器，从机自己按 2ms 节拍闭环。主板上"一套动作"
 * 其实是"下发 → 等 → 下发"，如果两次下发之间没有到位确认，后一条指令会在
 * 电机还没走完时就把它掉头；更糟的是 I2C 写失败一次（总线被触摸/电量轮询挤掉）
 * 就再也没人补发，头会停在半路，直到下一次事件才"自己摆正"。
 */

/* 到位判定容差（0.1°）。从机死区 ±1.0°，再叠加 200ms 位置回读的滞后，
   给到 4.0° 才不会"永远判不到"；判宽了也没关系，动作本来就不需要亚度精度。 */
#define APP_SERVO_ARRIVE_TOL_DEG     40

/* 到位等待上限（ms）。等不到就继续下一步 —— 绝不无限阻塞动作任务。 */
#define APP_SERVO_ARRIVE_MS          900

/* 下发目标时取动作锁的超时（ms）：另一套动作正在跑时，这一次下发直接失败，
   由调用方决定跳过还是重发，不把 UI/CLI 任务拖住。 */
#define APP_SERVO_SET_LOCK_MS        400

/* ---------------- 基本姿态（Home）与同步归位 ----------------
 *
 * "基本状态/初始态"就是 5 个关节的一组角度。不需要预先在代码里写死：
 * 用手把机器人摆成想要的样子，执行 `svo save` 存进 NVS 即可。
 *
 * 同步：从机各自闭环，"一次事务下发 5 个目标"只能保证同时【起步】，
 * 不能保证同时【到位】（行程不同）。要用插补把 5 路按同一进度拉过去，
 * 总时长由行程最大的那一路决定 → 视觉上一起动、一起停。
 */
#define APP_SERVO_HOME_NVS_NS        "servo"
#define APP_SERVO_HOME_NVS_KEY       "home"     /* int16[5]，0.1° */

/* ---------------- 空闲自动归位 ----------------
 *
 * 最后一次【成功下发目标】之后 N 秒内没有任何新动作 → 自动回初始态。
 * 出厂默认 0 = 关闭（2026-10-21 定案：功能做好但不默认启用，由调试台/`svo autohome` 打开）。
 *
 * 生效前提（缺一不可，见 app_servo.c 的 auto_home_task / servo_task）：
 *   保存过初始态 · 秒数>0 · 从机在线 · 非省电（5V 断着归位没意义）·
 *   非动画回放（动作锁会打架）· 拿得到动作锁
 */
#define APP_SERVO_AUTO_HOME_MS       0
#define APP_SERVO_AUTO_HOME_MAX_S    3600
#define APP_SERVO_AUTO_HOME_NVS_KEY  "autohome_s"   /* uint16，秒；与 Home 共用命名空间 */

/* 逐关节标定（从机 0x70..0xCA）的 NVS 副本。
 * ★从机的标定是纯 RAM，复位就回出厂默认（200/3900 ↔ 0~360，限位 0..360 = 不设防）；
 *   而"目标越过碳膜端点 → 进缺口 → POS_VALID=0 → 断力卡死"正是这么来的。
 *   所以由主机存一份，每次上线（开机 / 重连 / 手动开 5V / IWDG 复位后）重新下发。 */
#define APP_SERVO_CAL_NVS_NS         "servo"    /* 与 Home 共用命名空间 */
#define APP_SERVO_CAL_NVS_KEY        "cal"      /* { bsp_servo_cal_t[5]; uint8_t flags; } */

/* 运行期方向掩码（从机 0x04）的 NVS 副本。
 * ★从机上电回编译期 SERVO_MOTOR_DIR_MASK，而"哪几路电机极性反"跟具体批次的电机/
 *   驱动接线有关，现场翻转完必须能记住 —— 否则每次重启都要重新翻一遍，
 *   翻之前电机是正反馈，一给目标就冲到碳膜端点（POS_VALID=0 断力）。
 *   与标定同一套路：主机存一份，每次上线（开机/重连/硬复位/开 5V）自动补发。 */
#define APP_SERVO_DIR_NVS_KEY        "dir_mask"  /* uint8，bit0..bit4 → J1..J5，1 = 取反 */

/* 归位整套动作取锁的等待上限（ms） */
#define APP_SERVO_HOME_LOCK_MS       1200

/* 1 = 同步插补（推荐）；0 = 只下发一次终态，各关节按自己的行程跑 */
#define APP_SERVO_SYNC_ENABLE        1

/* 插补帧周期（ms）。25ms ≈ 40 帧/秒，I2C 一次事务 10 字节 ≈ 1.5ms，够用 */
#define APP_SERVO_SYNC_FRAME_MS      25

/* 归位总时长（ms）的上下限：太快会甩、太慢像卡住 */
#define APP_SERVO_SYNC_MIN_MS        350
#define APP_SERVO_SYNC_MAX_MS        1600

/* 插补基准速度（0.1°/s）：1200 = 120°/s。
   仅当行程最大那一路超过 350ms 时才用它算总时长。 */
#define APP_SERVO_SYNC_DEG_PER_S     1200

/* ---------------- 示教录制 / 动画回放（⑥-e） ----------------
 *
 * 用手掰着机器人走一遍，按 20Hz 记下 5 路角度；回放时按同一时间轴推回去。
 * 采样直接读寄存器（不走 200ms 的位置缓存），否则录出来是阶梯状的。
 */
#define APP_ANIM_SAMPLE_MS           50     /* 20Hz；再高也只是重复值，人的手没那么快 */
#define APP_ANIM_LOCK_MS             2500   /* 录制/回放取动作锁的等待上限 */

/* ---------------- 调试命令行（UART0 REPL，替代触摸屏调试） ---------------- */

/* 1 = 在 UART0（IO43/IO44，与烧录/日志同一个口 @115200）上开一个命令行，
       提供 svo / bus 命令：目标角度、位置回读、方向标定(DIR_MASK)、开环测试、
       堵转清除、舵机 5V 通断、I2C 扫描。
   用途：触摸屏失灵时仍能完整调试 5 个关节，也是"标定方向"的唯一入口。
   代价：REPL 与 ESP_LOG 共用 UART0，日志会插进命令行中间（IDF 标准形态）。 */
#define APP_CLI_ENABLE          1

/* ---------------- 环境光 / 自动背光（⑥-c，BH1750 @0x23） ---------------- */

/* 总开关。关掉则沿用 APP_BL_DEFAULT_PCT 的固定亮度 */
#define APP_ALS_ENABLE          1

/* 采样周期（方案 §2.7 ①：1~2s） */
#define APP_ALS_PERIOD_MS       1000

/* 连续 N 次同档才切换（方案 §2.7 ③：迟滞 ±20% + 连续 3 次同档） */
#define APP_ALS_SWITCH_SAMPLES  3

/* 光感缺件时的降级亮度（方案 §2.7：降级为固定亮度，绝不卡死） */
#define APP_ALS_FALLBACK_PCT    60

/* ★v2：电量子系统（INA226 @0x41 + app_batt）整体删除 ——
 *   DC 适配器供电，没有电池曲线、没有 SOC、没有低电告警、没有自动关机。
 *   原来的 APP_BATT_* 宏、EV_BATTERY_* 事件、UI 电量图标、`batt` 命令一并去掉。 */

/* ---------------- 天气（和风天气 QWeather） ----------------
 *
 * 链路：识别到"天气/几度/下雨" → 缓存新鲜就念缓存（0 次网络）
 *                          → 过期/为空就抓一次（HTTPS）→ 念 → 缓存 1 小时
 *
 * ★城市用和风的 LocationID（不是中文名），查法：和风控制台 → 城市搜索。
 *   常用：北京 101010100、上海 101020100、广州 101280101、深圳 101280601、
 *         杭州 101210101、成都 101270101。
 *   APP_WEATHER_CITY_NAME 只是"念出来的名字"，必须和 LOCATION 对上。
 *
 * ★和风 2024 年后新账号会分配专属 API Host（形如 abcdefg.re.qweatherapi.com）。
 *   如果日志里出现 HTTP 403，先把 Host 换成你自己的那个域名。
 *
 * ★Key 存 NVS：`weather key <key>`，不写进固件。
 */
#define APP_WEATHER_ENABLE        1

/* 数据源（二选一）：
 *   0 = 和风天气 QWeather：HTTPS + 需要 Key（免费额度 5 万次/月）
 *       ★新账号必须在控制台「设置」里拿专属 API Host（形如 abcdef.xy.qweatherapi.com），
 *         继续用 devapi.qweather.com 会一律 403。
 *   1 = 中国天气网实况页数据（默认）：HTTP + 免 Key，一次只回 ~400 字节。
 *       ★它要求 Referer: http://www.weather.com.cn/，否则 403/空响应；
 *       ★它是页面自用接口，字段可能变，解析失败时日志会打响应开头，便于定位。 */
#define APP_WEATHER_SOURCE        1
#define APP_WEATHER_CN_REFERER    "http://www.weather.com.cn/"

/* 预报 / 空气质量（免 Key，纯 HTTP JSON）：
 *   http://t.weather.itboy.net/api/weather/city/<9 位代码>
 * 一次返回：wendu/shidu/quality/pm25 + forecast[15]（high/low/type/aqi）
 * ★它是第三方聚合站（数据源仍是气象局），可用性不由我们控制：
 *   抓不到只影响"今天温区/明天/空气质量"，实况照常播报。 */
#define APP_WEATHER_FC_HOST       "t.weather.itboy.net"
/* 预报刷新周期（秒）：一天最多 8 次，比实况的 1 小时宽松得多 */
#define APP_WEATHER_FC_TTL_S      10800

#define APP_WEATHER_HOST          "devapi.qweather.com"
/* 中国天气网的 9 位城市代码（不是和风的 LocationID）：
 * 嘉兴 101210301、秀洲区可查 `toy1.weather.com.cn/search?cityname=秀洲`。
 * 运行时用 `weather city 101210301` 改，存 NVS，不用重烧。 */
#define APP_WEATHER_LOCATION      "101210301"
#define APP_WEATHER_CITY_NAME     "嘉兴"

/* 缓存有效期（秒）：问一次抓一次既慢又费免费额度，1 小时 = 一天最多 24 次 */
#define APP_WEATHER_TTL_S         3600

/* 抓取超时（ms）：只是 GET 一个几百字节的 JSON，10 秒足够 */
#define APP_WEATHER_HTTP_TIMEOUT_MS 10000

/* 直答的声音从哪出：
 * 0 = 只打「本地直答（天气）：…」日志，由 PC 出声（喇叭还没装时用这个）
 * 1 = 设备自己调阿里云 TTS 合成并播到喇叭
 * ★2026-10-23：喇叭装好了，改成 1。 */
#define APP_WEATHER_VOICE_ANSWER  1

/* ---------------- 空闲省电（分级：10 分钟 → 一级，再 3 分钟 → 二级） ----------------
 *
 * 一级（ST_LOW，`idle_enter_low()`）：
 *   断 IO42（舵机）→ 断 IO5（灯带）→ 熄背光 + 面板 SLPIN → 功放静音。
 *   ★语音前端 / 麦克风 / I2S / WiFi 全部保持 —— 喊唤醒词、触摸都能立刻唤醒。
 *   ★v2：DC 直供，没有"5V 总轨"可断，所以这一级不再碰任何会扰动 I2C 的动作。
 *
 * 二级（ST_SLEEP，`idle_enter_sleep()`）：
 *   停 I2S（in/out deinit）+ 断 WiFi，即原来那套"深度省电"。
 *   此后只有【触摸】能唤醒（不再有电源键）。
 */

/* 1 = 启用空闲省电；0 = 完全关闭（行为与旧固件一致） */
#define APP_IDLE_ENABLE             1

/* 无互动多久进【一级】省电（ms）。互动 = 触摸 / 语音唤醒与命令 / 正在放音 */
#define APP_IDLE_SLEEP_MS           (10 * 60 * 1000)

/* 一级省电持续多久后转【二级】（ms）。默认 3 分钟：
 * 留给用户"刚黑屏又想用"的快速回弹，也留给语音通道被关前的最后观察窗口。 */
#define APP_IDLE_LOW_TO_SLEEP_MS    (3 * 60 * 1000)

/* ★二级休眠总开关（插电版用）。
 *   1 = 一级满 APP_IDLE_LOW_TO_SLEEP_MS 后转二级：
 *       停 I2S（in/out 都 deinit）+ 断 WiFi，此后【只剩触摸】能唤醒。
 *   0 = 永不进二级，一级常驻：
 *       熄屏 + 断舵机/灯带仍然生效，但【语音前端 / 麦克风 / I2S / WiFi 全程保持】，
 *       随时可以语音唤醒，不会再出现"喊不醒"。
 *
 * ★为什么插电版要关掉二级：
 *   二级会 bsp_audio_in_deinit()，唤醒词的输入链路直接没了 —— 语音唤醒在这个档位
 *   上是不可能保留的。插电设备没有续航压力，一级的"熄屏 + 断支路"已经足够省电降温。
 */
#define APP_IDLE_DEEP_ENABLE        0

/* 计时检查周期（ms）：越小唤醒越快，本身开销可忽略 */
#define APP_IDLE_CHECK_MS           200

/* 1 = 【二级】省电时断开 WiFi 并关自动重连（省 20~30mA，唤醒后要 1~3s 重连）
   0 = 保持连接（唤醒即时可用，但射频仍在耗电）
   ★一级省电不动 WiFi —— 这一级就是要"黑屏之后系统仍然全活"，便于自愈。 */
#define APP_IDLE_CUT_WIFI           1

/* 1 = 省电时把舵机 +5V_SERVO（IO42）拉低。
 *
 * ★v2 起这是"一级省电里唯一还能真正断电的一路"：适配器直供 5V 总轨，
 *   没有 TPS61088 可关（APP_IDLE_CUT_5V 已随 IO40 一起删除），所以：
 *     背光 → PWM 置 0 + 面板 SLPIN
 *     功放 → SD(IO7) 静音
 *     灯带 → IO5 断支路
 *     舵机 → IO42 断支路（本宏）
 *   顺带消掉了 v1 的老坑："断 5V 会把 I2C 一起拉死、回滚也救不回来"。 */
#define APP_IDLE_CUT_SERVO          1

/* 唤醒时的两个延时：
 *   ON_DELAY  ：放到恢复流程【最后】才给舵机上电，让屏幕/语音/网络先恢复。
 *   ON_SETTLE ：init + RESYNC 之后等它把位置重读完再继续。 */
#define APP_IDLE_SERVO_ON_DELAY_MS    500
#define APP_IDLE_SERVO_ON_SETTLE_MS   200

/* 唤醒后等触摸应答：次数 × 间隔（总预算 ≈ 1s）。
   ★一级省电已经不再断电，理论上触摸不会掉线；保留这一小段探测只是为了
     在"唤醒后点不动"时能给出明确日志，而不是靠猜。 */
#define APP_IDLE_WAKE_PROBE_TRIES   5
#define APP_IDLE_WAKE_PROBE_MS      200

/* 触摸控制器地址（FT5426 @0x38）。只用地址做"总线是否活着"的探针，
   所以不引 ft5426.h，避免 app_idle 与 panel 组件耦合。 */
#define APP_IDLE_TOUCH_PROBE_ADDR   0x38
