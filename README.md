# dialog_robot_2 · 桌面对话机器人（v2 · DC 供电版）

基于 **ESP32-S3** 的桌面 AI 对话机器人固件：本地唤醒 → 云端语音识别 → 大模型对话 → 语音合成，配有 1.9 英寸表情屏、5 关节舵机、灯效、环境感知与 USB 摄像头通路切换；附带一整套 Python 上位机调试工具（舵机调试台、动画/表情工作室、3D 模型查看器）。

<p align="center">
  <img src="docs/hardware/power_board_diagram.png" alt="电源主板系统框图" width="720">
</p>

> 这是项目的 **v2（DC 5V 供电）** 版本。硬件改动与迁移记录见 [docs/02-v2改动清单.md](docs/02-v2改动清单.md)，v1 基线见 [docs/01-v1项目梳理.md](docs/01-v1项目梳理.md)。

---

## 特性

- **端到端语音对话**：esp-sr AFE + WakeNet 本地唤醒（`wn9_nihaoxiaozhi_tts`）→ 阿里云 NLS 一句话识别 → DeepSeek（`deepseek-reasoner`）→ 阿里云 TTS（mp3 流，设备端 `minimp3` 边解边播，不卡顿）。
- **表情与交互**：无 LVGL、全自绘 UI（1.9" ST7789V2，170×320 横屏）；几何表情 + 帧动画（独立 `anim` 分区，`mmap` 直读，改表情不用重编固件）；触摸页面 / 手势 / 情绪仲裁。
- **5 关节舵机**：PY32F030 总线舵机板（I2C 从机 `0x10`）；位置/ADC/堵转回读、标定与软限位、堵转保护、示教录制与回放、自动归位。
- **环境与灯效**：BH1750 自动背光、PIR 迎宾、WS2812 ×8 场景联动、天气抓取（1 小时缓存）。
- **USB 子系统**：IO1 复用为 USB 2:1 切换（TS3USB221A）+ 相机 5V 使能（MT9700），`usb debug`（PC 烧录/日志）↔ `usb camera`（UVC 取流）一键切换。
- **上位机工具**：
  | 工具 | 作用 |
  |---|---|
  | `tools/servo_tuner.py` | 舵机调试台：按身体位置摆滑块，标定/限位/回读一站完成 |
  | `tools/anim_studio.py` | 动画时间轴工作室（表情帧动画编辑、打包部署） |
  | `tools/expression_studio.py` | 表情工作室 |
  | `tools/view3d.py` | 浏览器 3D 查看器：拖入 STEP / STL，鼠标拖动旋转 |

## 硬件要求

| 项 | 型号 / 规格 |
|---|---|
| 主控 | ESP32-S3-WROOM-1-N16R8（16 MB Flash + 8 MB Octal PSRAM） |
| 屏幕 | 1.9" ST7789V2，170×320，SPI2（40 MHz，`bsp_pins.h` 可调） |
| 触摸 | FT5426 @ I2C0（`0x38`），四点校准存 NVS |
| 音频输出 | MAX98357A（I2S0，无 codec） |
| 麦克风 | ZTS6672 数字 MEMS 麦（I2S1，与 INMP441 协议等价、脚位不同） |
| 语音前端 | esp-sr 2.6.0（AFE + WakeNet） |
| 执行器 | PY32F030 总线舵机板（I2C 从机 `0x10`），5 关节 |
| 灯效 | WS2812 ×8（RMT） |
| 传感器 | PIR（IO4）、BH1750 环境光（`0x23`） |
| USB | TS3USB221A（2:1 切换）+ MT9700（相机 5V 开关）+ USBLC6-2SC6（ESD） |
| 供电 | **DC 5V 适配器** → 3.3V buck（v2 已移除电池、软开关、INA226） |
| 烧录/日志 | USB Type-C（USB-Serial-JTAG，GPIO19/20）或 UART0（IO43/44） |

> 引脚唯一真源是 [`components/bsp_pins/include/bsp_pins.h`](components/bsp_pins/include/bsp_pins.h)，业务代码不硬编码 GPIO。

## 接线说明

- 引脚总表：见下方或 [`components/bsp_pins/include/bsp_pins.h`](components/bsp_pins/include/bsp_pins.h)（含每条线的硬约束）。
- 电路图与电源框图：`docs/hardware/`（含 v1/v2 电源与 USB 子系统资料）
  - [电源主板系统框图](docs/hardware/power_board_diagram.svg)
  - [TPS631000 3V3](docs/hardware/tps631000-3v3-buckboost.svg) · [TPS61023 5V 升压](docs/hardware/tps61023-5v-boost.svg)
  - [TS3USB221A 摄像头/USB 切换](docs/hardware/ts3usb221a_camera_mux.svg) · [USBLC6-2SC6 接线](docs/hardware/usblc6_2sc6_wiring.svg)
  - [MT9700 摄像头电源开关](docs/hardware/mt9700_camera_power_switch.svg) · [ZTS6672 电路](docs/hardware/zts6672_circuit.svg)

**v2 引脚表（GPIO）**

| 功能 | 引脚 | 备注 |
|---|---|---|
| LCD_DC / MOSI / SCLK / CS / RST | 10 / 11 / 12 / 13 / 14 | MOSI/SCLK 是 FSPI IO_MUX 专用脚，不可挪 |
| LCD_BL | 6 | 低电平点亮（P-MOS） |
| TP_SCL / SDA / RST / INT | 17 / 18 / 8 / 9 | INT 在 RTC 域，可作唤醒源 |
| I2S0 WS/BCLK/DOUT、AMP_EN | 15 / 16 / 21、7 | → MAX98357A |
| I2S1 WS/BCLK/DIN | 38 / 47 / 48 | ← ZTS6672 |
| LED_DATA / LED_PWR_EN | 39 / 5 | 高电平通电 |
| SERVO_PWR_EN / SERVO_INT / SERVO_RST | 42 / 40 / 41 | 5V 开关 / 从机事件中断（开漏低有效）/ 从机硬复位 |
| PIR_OUT | 4 | RTC 域，高有效 |
| USB_MUX_SEL = CAM_PWR_EN | 1 | 同一根线：0=PC 侧+相机断电，1=相机侧+相机上电 |
| BOOT | 0 | strapping |
| UART0 TXD / RXD | 43 / 44 | 日志 + REPL |
| USB D- / D+ | 19 / 20 | USB-Serial-JTAG |

## 软件环境

- **ESP-IDF v6.0.x**（实测 6.0.3）
- 托管组件（见 [`main/idf_component.yml`](main/idf_component.yml) 与 [`dependencies.lock`](dependencies.lock)）：
  - `espressif/esp-sr` ^2.6.0（AFE + WakeNet，需独立 `model` 分区）
  - `espressif/usb_host_uvc` ^2（连带 `espressif/usb`）
  - `espressif/esp-dl` ==3.3.15（与 esp-sr 预编译库匹配，勿随意升级）
- 没有 LVGL、没有直接使用 cJSON（JSON 靠字符串拼接）。
- 上位机工具：Python 3.9+，依赖见 [`tools/requirements.txt`](tools/requirements.txt)（pillow、numpy、pyserial）。
- 3D 查看器（`tools/view3d.py`）只依赖 Python 标准库；浏览器需能访问 `unpkg.com`（首次加载 STEP 时下载 three.js 与 occt-import-js 的 WASM）。

## 快速开始

```bash
# 1) 克隆
git clone https://github.com/<your-account>/dialog_robot_2.git
cd dialog_robot_2

# 2) 本地密钥（可选）—— 不填也能跑，先用串口命令写 NVS
cp main/secrets.example.h main/secrets.h        # Windows: copy main\secrets.example.h main\secrets.h
#    编辑 main/secrets.h 填入自己的 AppKey

# 3) 构建（sdkconfig 不入库，首次会自动生成）
idf.py set-target esp32s3
idf.py build

# 4) 烧录 + 看日志（COMx 换成你的串口）
idf.py -p COMx flash monitor
```

首次烧录后，用串口 REPL 配置（**凭据只存设备 NVS，不随固件泄露**）：

```text
net ssid <你的WiFi名>
net pass <WiFi密码>
net conn

nls appkey <AppKey>            # 阿里云智能语音交互项目 AppKey（也可以写在 secrets.h）
nls ak <AccessKeyId>           # 建议用只授予 AliyunNLSFullAccess 的 RAM 子用户
nls sk <AccessKeySecret>
nls token

llm key <sk-xxxx>              # DeepSeek API Key
```

> 改分区表或换动画数据后：`idf.py flash` 会自动重烧 `anim` 分区与语音模型分区；若 NVS 丢失需重新做一次触摸校准（开机 4 秒内长按屏幕 3 秒）。

### 上位机工具

```bash
python -m pip install -r tools/requirements.txt
python tools/servo_tuner.py        # 舵机调试台
python tools/anim_studio.py        # 动画工作室
python tools/expression_studio.py  # 表情工作室
python tools/view3d.py             # 3D 查看器（也可在调试台点「3D 模型」）
```

## 目录结构

```text
dialog_robot_2/
├── main/                        ESP-IDF 主组件（应用层，业务逻辑都在这里）
│   ├── anim/                    帧动画源数据（*.h，打包进 anim 分区，不随固件链接）
│   ├── anim_store.c             anim 分区 mmap → 帧动画
│   ├── app_*.c / .h             各业务模块（语音、对话、UI、舵机、网络、CLI…）
│   ├── app_config.h             全局编译开关与参数（唯一配置入口）
│   ├── bsp 相关宏               → components/bsp_*
│   └── secrets.example.h        本机密钥模板（复制为 secrets.h）
├── components/                  BSP 组件（bsp_pins / bsp_i2c / bsp_audio / bsp_power /
│                                bsp_servo / bsp_led / bsp_als / panel）
├── Bus servo controller board/  PY32F030 舵机板固件（Keil MDK-ARM 工程，Core/ + Drivers/）
├── tools/                       上位机 Python 工具与启动脚本
│   ├── servo_tuner.py           舵机调试台
│   ├── anim_studio.py           动画工作室
│   ├── expression_studio.py     表情工作室
│   ├── anim_pack.py             anim/*.h → anim.bin（构建时自动调用）
│   └── view3d.py + view3d/      浏览器 3D 查看器（three.js + occt-import-js）
├── docs/                        文档与图纸
│   ├── 01-v1项目梳理.md         v1 基线（架构/引脚/电源/电池）
│   ├── 02-v2改动清单.md         v2 改动记录与迁移步骤
│   ├── hardware/                电路图（SVG/PNG）
│   └── video/                   介绍视频素材（卡片、口播稿、字幕、脚本）
├── .github/ISSUE_TEMPLATE/      Issue 模板
├── CMakeLists.txt               工程定义
├── partitions.csv               16 MB Flash 分区表（factory/model/storage/anim）
├── sdkconfig.defaults           关键配置默认值（sdkconfig 不入库）
├── dependencies.lock            组件版本锁定文件
├── StartAnimStudio.bat / StartExpressionStudio.bat   双击启动上位机工具
├── AGENTS.md                    项目约定（给 AI 助手 / 新人）
├── CHANGELOG.md                 版本记录
└── CONTRIBUTING.md              贡献指南
```

## 参与贡献

欢迎提 Issue / PR，请先阅读 [CONTRIBUTING.md](CONTRIBUTING.md)；社区行为准则见 [CODE_OF_CONDUCT.md](CODE_OF_CONDUCT.md)。
提交前请确认没有把 `secrets.h`、`.env`、密钥或编译产物带进仓库。

## 许可证

本项目基于 [MIT License](LICENSE) 开源。

第三方组件与资源归各自作者所有：Espressif（esp-sr / esp-dl / usb_host_uvc / esp_new_jpeg / cjson）、minimp3（CC0）、three.js（MIT）、occt-import-js（MIT）、Puya PY32F0 系列 HAL 驱动；云端服务由阿里云、DeepSeek、中国天气网提供。
