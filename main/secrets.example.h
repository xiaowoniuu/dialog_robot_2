/*
 * 本机私有配置 —— 模板文件
 *
 * 用法：复制本文件为 main/secrets.h，再把下面的空串换成自己的值。
 *       secrets.h 已在 .gitignore 里，不会被提交。
 *
 * 注意：secrets.h 属于"新增文件"，CMake 不一定重新编译 app_config.h，
 *       填完后手动 touch 一下 main/app_config.h 或跑 `idf.py fullclean`。
 *
 * 提醒：真正敏感的凭据（阿里云 AccessKey、DeepSeek API Key、WiFi 密码、天气 Key）
 *       本来就只存在设备 NVS 里，用串口命令写一次即可，不要写进任何源文件：
 *           net ssid <名> / net pass <密码> / net conn
 *           nls ak <AccessKeyId> / nls sk <AccessKeySecret> / nls token
 *           llm key <sk-xxx>
 *           天气 key <key>
 *       这里只放"能随固件公开"的项目标识（AppKey 本身不是密钥）。
 */

/* 阿里云智能语音交互（NLS）项目 AppKey —— 控制台 → 项目 → 基本信息。
 * 留空也行：设备上执行 `nls appkey <值>` 写进 NVS 覆盖。 */
#define SECRET_NLS_APPKEY       ""
