# 贡献指南

感谢愿意改进这个项目！在提交 Issue 或 PR 之前，请花两分钟看完下面几条。

## 提交 Issue

- **Bug 报告**：使用 `.github/ISSUE_TEMPLATE/bug_report.md`，尽量给出：
  - 硬件版本（v1/v2、主控板、舵机板）、`idf.py --version`、`git describe --tags`
  - 复现步骤与串口日志（`idf.py -p COMx monitor` 的关键行）
  - 现象与期望行为的差异
- **功能建议**：使用 `.github/ISSUE_TEMPLATE/feature_request.md`，说明使用场景与期望接口。
- 提交前先搜一下是否已有同类 Issue。

> ⚠️ **不要在 Issue / PR / 截图中贴任何密钥**：WiFi 密码、阿里云 AccessKey、DeepSeek API Key、NLS Token 等。日志里出现请先打码。

## 提交 PR

1. 从 `main` 拉分支：`git checkout -b feature/简短说明`。
2. 遵循项目约定（细节见 [AGENTS.md](AGENTS.md)）：
   - 引脚只从 `components/bsp_pins/include/bsp_pins.h` 取，**不要硬编码 GPIO**；
   - 全局开关/参数放 `main/app_config.h`；
   - 业务代码用 `app_*.c/.h`，BSP 封装放 `components/bsp_*`；
   - 注释用中文，说明「为什么」而不只是「做什么」。
3. 提交前自检：
   - `idf.py build` 通过、无新增告警（ESP-IDF v6.0.x，目标 `esp32s3`）；
   - 改了上位机工具的话，跑一下对应脚本（如 `python tools/servo_tuner.py --selftest`）；
   - 不要提交 `build/`、`sdkconfig`、`managed_components/`、`main/secrets.h`、`*.pem`（`main/aliyun_ca.pem` 除外）、`*.bak` 等（`.gitignore` 已覆盖，`git status` 确认）；
   - 如果改了 `partitions.csv` 或硬件相关宏，请在 PR 描述里注明，**硬件改动需要人工复核并上板验证**。
4. 提交信息用约定式前缀：`feat:` / `fix:` / `docs:` / `refactor:` / `chore:`，一次提交只做一件事。
5. 在 PR 描述中写清：改了什么、为什么、如何验证（最好附日志或截图）。

## 代码风格

- C 代码 4 空格缩进、UTF-8、LF 换行；Python 同上。
- 遵循 `.editorconfig` 与 `.gitattributes`。
- 不引入 LVGL、不使用动态内存做长期持有（内部 RAM 很紧张，注意 `heap_diag.h` 的哨兵）。
- 新增源文件记得加进 `main/CMakeLists.txt` 的 `SRCS`。

## 分支与版本

- `main` 保持可编译、可上板。
- 新功能走 `feature/xxx`，修复走 `fix/xxx`。
- 版本号用语义化版本，改动同步记入 `CHANGELOG.md`。

## 许可证

提交 PR 即表示你同意将贡献以 [MIT License](LICENSE) 授权并入本项目。
