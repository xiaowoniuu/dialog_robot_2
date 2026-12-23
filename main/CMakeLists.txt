idf_component_register(
    SRCS
        "main.c"
        "test_lcd.c"
        "test_voice.c"
        "app_ui.c"
        "app_input.c"
        "app_events.c"
        "app_idle.c"
        "gfx.c"
        "face.c"
        "anim_store.c"
        "mood.c"
        "touch_cal.c"
        "app_als.c"
        "app_led.c"
        "app_pir.c"
        "app_anim.c"
        "app_servo.c"
        "app_mic.c"
        "app_voice.c"
        "app_cmd.c"
        "app_net.c"
        "app_nls.c"
        "app_llm.c"
        "app_weather.c"
        "app_tts.c"
        "app_say.c"
        "app_gesture.c"
        "app_react.c"
        "say_pcm.c"
        "minimp3_impl.c"
        "app_text.c"
        "app_usb.c"
        "app_cli.c"
        "ui_font.c"
        "ui_font8x16.c"
    INCLUDE_DIRS "."
    REQUIRES panel bsp_pins bsp_i2c bsp_audio bsp_power bsp_als bsp_servo bsp_led
    PRIV_REQUIRES nvs_flash esp_driver_gpio esp_driver_uart esp_timer freertos log console
                  esp_wifi esp_netif esp_event
                  esp_http_client mbedtls

    # ★把阿里云 NLS 的两条根证书嵌进固件（≈3.2KB）。
    #   为什么要甩掉 esp_crt_bundle_attach：那个 bundle 里有 100+ 条根证书，
    #   每次握手都要逐条 parse + 匹配，实测"建连+握手"要 1.8 秒 ——
    #   一句话才 15 秒，光握手就吃掉 12%。改成只认这两条，握手降到 ~0.2 秒。
    #   两条分别来自（2026-10-23 抓取，会随阿里云换 CA 而失效）：
    #     nls-gateway-cn-shanghai.aliyuncs.com → DigiCert Global Root G2
    #     nls-meta.cn-shanghai.aliyuncs.com    → GlobalSign Root R46
    #   ★换证时重新抓：openssl s_client -showcerts -connect <host>:443
    EMBED_TXTFILES "aliyun_ca.pem"
)

# ============================================================================
# 帧动画数据 → 独立的 anim 分区
# ============================================================================
# 表情像素以前是 static const 编进 .rodata 的，8 个表情就吃掉 1.7MB app 分区
# （factory 撑爆，只能扩分区），改一个表情还要重编整个固件。
#
# 现在：tools/anim_pack.py 把 anim/*.h 打包成 anim.bin，随 flash 烧进 anim 分区，
# 设备端由 anim_store.c 用 esp_partition_mmap 直接映射读取。于是
#   ① app 分区瘦掉 1.7MB，以后加多少表情都不影响固件；
#   ② 改表情只需重烧 anim 分区（约 2.7MB），app 不变、不用重编；
#   ③ face.c 不再 include 那 18MB 头文件文本，汇编器也不会再崩。
#
# ★anim/*.h 仍然保留：它们退化成"源文件"，只有打包脚本读，不参与编译。
#   调试台的"装入"照旧往这里写，之后 `idf.py flash` 会自动重打包。
# ============================================================================
set(ANIM_SRC_DIR  "${CMAKE_CURRENT_LIST_DIR}/anim")
set(ANIM_PACK_PY  "${CMAKE_CURRENT_LIST_DIR}/../tools/anim_pack.py")
set(ANIM_BIN      "${CMAKE_CURRENT_BINARY_DIR}/anim.bin")

file(GLOB ANIM_SRC_HDRS CONFIGURE_DEPENDS "${ANIM_SRC_DIR}/*.h")

idf_build_get_property(python PYTHON)

if(ANIM_SRC_HDRS)
    add_custom_command(
        OUTPUT  "${ANIM_BIN}"
        COMMAND ${python} "${ANIM_PACK_PY}" --out "${ANIM_BIN}"
        DEPENDS ${ANIM_SRC_HDRS} "${ANIM_PACK_PY}"
        COMMENT "打包表情帧数据 → anim.bin"
        VERBATIM)

    add_custom_target(anim_bin ALL DEPENDS "${ANIM_BIN}")
    add_dependencies(${COMPONENT_LIB} anim_bin)

    # 让 `idf.py flash` 自动把 anim.bin 写到 anim 分区（偏移由分区表查出来）
    esptool_py_flash_to_partition(flash "anim" "${ANIM_BIN}")
else()
    message(STATUS "main/anim 里没有表情素材 → 跳过 anim.bin（全部表情走几何绘制）")
endif()
