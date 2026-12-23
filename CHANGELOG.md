# 更新日志

本文件记录项目的主要变更。格式参考 [Keep a Changelog](https://keepachangelog.com/zh-CN/1.1.0/)，
版本号遵循 [语义化版本](https://semver.org/lang/zh-CN/)。

## [1.0.0] - 2026-12-23

首个公开版本（v2 · DC 供电版）。

### 新增

- **语音对话链路**：本地唤醒（esp-sr AFE + WakeNet `wn9_nihaoxiaozhi_tts`）→ 阿里云 NLS 一句话识别 → DeepSeek（`deepseek-reasoner`）→ 阿里云 TTS（mp3 流，设备端 `minimp3` 边解边播）。
- **表情与 UI**：无 LVGL 自绘 UI（1.9" ST7789V2 170×320 横屏）；几何表情 + 帧动画（独立 `anim` 分区，`mmap` 直读）；多页面、触摸手势、情绪仲裁。
- **5 关节舵机**：PY32F030 总线舵机板（I2C `0x10`）；位置/ADC/堵转回读、标定与软限位、堵转保护、示教录制与回放、自动归位。
- **外设与灯效**：FT5426 触摸、BH1750 自动背光、PIR 迎宾、WS2812 ×8 场景联动、天气抓取（1 小时缓存）。
- **USB 子系统**：IO1 复用为 USB 2:1 切换（TS3USB221A）+ 相机 5V 使能（MT9700）；`usb debug` / `usb camera` 切换与 UVC 取流。
- **上位机工具**：`servo_tuner.py`（舵机调试台）、`anim_studio.py`（动画工作室）、`expression_studio.py`（表情工作室）、`view3d.py`（浏览器 STEP/STL 3D 查看器）。
- **开源工程文件**：`README.md`、`LICENSE`（MIT）、`CONTRIBUTING.md`、`CODE_OF_CONDUCT.md`、Issue 模板、`AGENTS.md`、`.editorconfig`、`.gitattributes`、`.gitignore`、`tools/requirements.txt`、`main/secrets.example.h`。

### 变更（相对 v1）

- **供电**：18650 电池 → DC 5V 适配器；删除软开关、5V 升压、`app_batt`、`bsp_ina226` 及电量相关 UI/CLI。
- **引脚**：删除 `PWR_HOLD(IO1)`、`PWR_KEY(IO2)`、`EN_5V(IO40)`；IO1 改为 `USB_MUX_SEL` + `CAM_PWR_EN`（同一根线），IO40 改为 `SERVO_INT`，IO41 改为 `SERVO_RST`；IO2 空置。
- **麦克风**：INMP441 → ZTS6672（I2S1，引脚不变）。
- **NTP / 天气**：NTP 改用 `ntp.aliyun.com`；天气默认中国天气网（免 Key），和风天气为可选数据源。
- **动画数据**：表情像素从 `.rodata` 拆出到独立 `anim` 分区，改表情无需重编固件。

### 安全

- 硬编码的阿里云 NLS AppKey 移出源码，改由 `main/secrets.h` 提供（已 `.gitignore`）；其余凭据只存设备 NVS。
- 清理编译产物、备份文件与临时脚本；`build/`、`sdkconfig`、`managed_components/`、`.vscode/`、`docs/video/out/` 等已加入忽略规则。

### 已知限制

- USB 摄像头画面尚未上屏（已完成枚举 + 稳定收帧，解码推屏属于后续 UI 工作）。
- 一级省电（P4）与上板验证清单仍待实测，详见 `docs/02-v2改动清单.md`。
- 舵机板固件位于 `Bus servo controller board/`（Keil MDK-ARM 工程），不参与 ESP-IDF 构建。
