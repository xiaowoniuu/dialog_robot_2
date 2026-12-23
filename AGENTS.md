# AGENTS.md · 项目约定（给 AI 助手 / 新人）

本文件说明这个仓库的结构、硬约束与常见坑。动手改代码前请先读一遍。

## 项目是什么

`dialog_robot_2`：ESP32-S3 桌面对话机器人固件（v2 · DC 供电版）+ Python 上位机工具 + PY32F030 舵机板固件（Keil MDK-ARM 工程）。

- 固件框架：**ESP-IDF v6.0.x**（实测 6.0.3），目标 `esp32s3`，无 LVGL、无 cJSON 依赖。
- 应用层在 `main/`（`app_*.c/.h`），硬件封装在 `components/bsp_*` 与 `components/panel`。
- 引脚唯一真源：`components/bsp_pins/include/bsp_pins.h`，**禁止在别处硬编码 GPIO 号**。
- 全局配置：`main/app_config.h`（编译开关、参数、默认值都放这里）。
- 本机密钥：`main/secrets.h`（不入库；模板 `main/secrets.example.h`）。

## 构建与检查

```bash
idf.py set-target esp32s3     # 首次；sdkconfig 不入库
idf.py build                  # 必须 0 新增告警
idf.py -p COMx flash monitor
python tools/servo_tuner.py --selftest   # 上位机解析器自测（无需硬件）
python -m pip install -r tools/requirements.txt
```

- `tools/anim_pack.py` 在构建时由 `main/CMakeLists.txt` 自动调用，把 `main/anim/*.h` 打包成 `anim.bin` 烧进 `anim` 分区。
- 新增 `.c` 文件必须加进 `main/CMakeLists.txt` 的 `SRCS`。
- 改动 `partitions.csv` 后 NVS 可能失效（当前 nvs 在 0x9000 未动），并需要重新校准触摸。

## 硬件硬约束（改动前务必读 `bsp_pins.h` 顶部注释）

1. `LCD_MOSI(11)` / `LCD_SCLK(12)` 是 FSPI IO_MUX 专用脚，`spi_bus_config_t` 的 `miso/quadwp/quadhd` 必须为 `-1`，否则回落 GPIO 矩阵（≤40 MHz）。
2. 深睡唤醒源必须在 RTC 域（IO0–21）。
3. 禁用：IO3 / IO45 / IO46（strapping）、IO26–37（Octal PSRAM）、IO19/20（USB）。
4. IO1 同时驱动 `USB_MUX_SEL` 与 `CAM_PWR_EN`，只能通过 `app_usb_set_debug()` / `app_usb_set_camera()` 操作。
5. ESP32-S3 只支持 2.4 GHz WiFi；HTTPS 需要 SNTP 先对时。

## 模块与启动顺序

- `main.c` 的初始化顺序不可随意调整：屏幕 → 显存 → 表情；NVS → 触摸校准；mic → voice；tts/gesture → react。
- 模块通过 `app_events` 事件队列解耦，不要在驱动里直接调用业务函数。
- 内部 RAM 紧张（约 67 KB 富余），不要新增长期持有的大块内存；启动链的堆哨兵见 `APP_DIAG_HEAP_TRACE`（`app_config.h` 默认 1，正式发布前按需关闭）与 `main/heap_diag.h`。
- 语音前端（esp-sr）与 USB Host 都吃 CPU/RAM，新增任务注意优先级与栈。

## 敏感信息

- 不要提交：`main/secrets.h`、`.env*`、`*.key`、`*.pem`（例外：`main/aliyun_ca.pem` 是公开根证书）、`build/`、`sdkconfig*`、`managed_components/`、`.vscode/`、`docs/video/out/`、`*.bak`。
- 云服务凭据只存设备 NVS（`net` / `nls` / `llm` / `weather` 串口命令），不要写进任何源文件或注释。
- 串口日志与截图在发 Issue 前要打码。

## 上位机工具约定

- `tools/servo_tuner.py`：舵机调试台（滑块按身体部位摆放；`servo_tuner_prefs.json` 是运行生成的本机数据，不入库）。
- `tools/anim_studio.py` / `expression_studio.py`：动画/表情工作室（依赖 pillow、numpy）。
- `tools/anim_pack.py`：仅标准库，负责 `anim/*.h → anim.bin`。
- `tools/view3d.py` + `tools/view3d/`：浏览器 3D 查看器（three.js + occt-import-js，通过 unpkg CDN 加载），只依赖 Python 标准库。

## 舵机板固件

- `Bus servo controller board/` 是 PY32F030 的 Keil MDK-ARM 工程，独立于 ESP-IDF 构建；`MDK-ARM/` 下的 `Objects/`、`Listings/`、`*.uvguix.*` 等产物已被忽略，不要提交。
- 与主机的协议与标定定义见 `main/app_servo.h` / `components/bsp_servo`。

## 提交规范

- 提交信息用约定式前缀：`feat:` / `fix:` / `docs:` / `refactor:` / `chore:`。
- 一次提交只做一件事；`main` 保持可编译。
- 文档（`docs/`）里的日期与结论是历史记录，不要为了让代码"看起来一致"而改写历史记录。
