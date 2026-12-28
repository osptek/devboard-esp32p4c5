# SPDX-FileCopyrightText: 2026 Stephen Cox
# SPDX-License-Identifier: Apache-2.0

idf_component_register(
    SRCS
        "app_main.c"
        "ethernet_init.c"
        "camera_init.c"
        "h264_encoder.c"
        "rtsp_server.c"
        "web_server.c"
        "audio_init.c"
        "usb_camera.c"
        "log_buffer.c"
        "ota_update.c"
        "isp_tuning.c"
        "presets.c"
        "network.c"
    INCLUDE_DIRS "."
    REQUIRES
        nvs_flash
        esp_event
        esp_netif
        esp_eth
        esp_wifi
        esp_http_server
        espressif__cjson
        esp_driver_i2c
        esp_driver_i2s
        esp_driver_gpio
        esp_hal_wdt
        esp_timer
        esp_mm
        app_update
        usb
        lwip
        log
        espressif__esp_video
        espressif__esp_ipa
        espressif__esp_h264
        espressif__esp_codec_dev
        espressif__usb_host_uvc
        espressif__ip101
)

# Web UI: a single-page app bundled from www/src into one gzipped file
# (tools/build_web.py) and embedded as _binary_index_html_gz_start/_end.
idf_build_get_property(python PYTHON)
idf_build_get_property(project_dir PROJECT_DIR)
file(GLOB_RECURSE WWW_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/www/src/*")
set(WWW_BUNDLE "${CMAKE_CURRENT_BINARY_DIR}/index.html.gz")
add_custom_command(
    OUTPUT "${WWW_BUNDLE}"
    COMMAND "${python}" "${project_dir}/tools/build_web.py"
            "${CMAKE_CURRENT_SOURCE_DIR}/www/src/shell.html" "${WWW_BUNDLE}"
            "${CMAKE_CURRENT_BINARY_DIR}/index.html"
    DEPENDS ${WWW_SOURCES} "${project_dir}/tools/build_web.py"
    COMMENT "Bundling the web UI"
    VERBATIM)
add_custom_target(www_bundle DEPENDS "${WWW_BUNDLE}")
target_add_binary_data(${COMPONENT_LIB} "${WWW_BUNDLE}" BINARY DEPENDS www_bundle)
