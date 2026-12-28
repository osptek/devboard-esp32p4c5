/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/**
 * @file app_main.c
 * @brief Main application entry point for the ESP32-P4 camera system.
 *
 * Initialisation order:
 *   1. NVS flash
 *   2. Default event loop + netif
 *   3. Ethernet (IP101 PHY, DHCP)
 *   4. Audio (ES8311 codec)
 *   5. Camera (SC2336 on MIPI CSI; main V4L2 stream)
 *   6. RTSP server (main stream)
 *   7. HTTP web server (V4L2 controls UI)
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_event.h"
#include "esp_netif.h"

#include "ethernet_init.h"
#include "board.h"
#include "network.h"
#include "camera_init.h"
#include "rtsp_server.h"
#include "web_server.h"
#include "audio_init.h"
#include "usb_camera.h"
#include "log_buffer.h"
#include "ota_update.h"
#include "isp_tuning.h"
#include "presets.h"
#include "esp_system.h"
#include "esp_chip_info.h"

static const char *TAG = "app_main";

/* Why the chip last reset: brownouts show up here when the USB-A port's
 * load (e.g. a USB camera plugging in) pulls the supply down. */
static const char *reset_reason_name(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:   return "power-on";
    case ESP_RST_EXT:       return "external pin";
    case ESP_RST_SW:        return "software";
    case ESP_RST_PANIC:     return "panic";
    case ESP_RST_INT_WDT:   return "interrupt watchdog";
    case ESP_RST_TASK_WDT:  return "task watchdog";
    case ESP_RST_WDT:       return "watchdog";
    case ESP_RST_DEEPSLEEP: return "deep sleep";
    case ESP_RST_BROWNOUT:  return "BROWNOUT (supply voltage dipped)";
    case ESP_RST_USB:       return "USB";
    case ESP_RST_JTAG:      return "JTAG";
    default:                return "unknown";
    }
}

/* Start-up failed after the network came up: serve the recovery web server
 * (log, OTA, Wi-Fi) instead of parking. The health check still runs, so the
 * image is confirmed and can take an update: esp_ota_begin() refuses while
 * the running image is pending verification. An image that cannot find its
 * camera is therefore kept, not rolled back, but stays updatable. */
static void start_recovery(const char *reason)
{
    esp_err_t ret = web_server_start_recovery(reason);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Recovery web server failed (%s)", esp_err_to_name(ret));
    }
    ota_update_start_health_check();
}

void app_main(void)
{
    ESP_LOGI(TAG, "==============================================");
    ESP_LOGI(TAG, "  ESP32-P4 Camera  (%s)", BOARD_NAME);
    ESP_LOGI(TAG, "==============================================");

    /* ---- Non-volatile storage ---- */
    log_buffer_init();   /* also serve the log at /api/log */
    ota_update_install_restart_guard();   /* esp_restart() -> chip reset (see ota_update.c) */
    ESP_LOGI(TAG, "Reset reason: %s", reset_reason_name(esp_reset_reason()));
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    ESP_LOGI(TAG, "Board: %s; chip: ESP32-P4 rev v%d.%d (image built for v%d.%d and later)",
             BOARD_NAME, chip.revision / 100, chip.revision % 100,
             CONFIG_ESP_REV_MIN_FULL / 100, CONFIG_ESP_REV_MIN_FULL % 100);

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS partition wiped and re-initialised");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* ---- System event loop + LwIP netif ---- */
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_netif_init());

    /* ---- Ethernet (IP101 PHY, RMII, DHCP), Wi-Fi as fallback ---- */
#if CONFIG_ETH_ENABLE
    ESP_LOGI(TAG, "Starting Ethernet...");
    ret = ethernet_init();
    if (ret != ESP_OK) {
        /* Keep going: Wi-Fi can still take over */
        ESP_LOGE(TAG, "Ethernet init failed (%s)", esp_err_to_name(ret));
    }
#else
    ESP_LOGI(TAG, "No Ethernet in this build: Wi-Fi only");
#endif
    ret = network_start();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Network task not started (%s)", esp_err_to_name(ret));
    }

    ESP_LOGI(TAG, "Waiting for an IP address...");
    ret = network_wait_for_ip(30000); /* 30 s timeout */
    if (ret == ESP_ERR_TIMEOUT) {
        ESP_LOGW(TAG, "No IP within 30 s – continuing anyway");
    }

    char ip[16] = "0.0.0.0";
    network_get_ip(ip, sizeof(ip));
    net_status_t ns;
    network_get_status(&ns);
    ESP_LOGI(TAG, "IP address: %s (%s)", ip, ns.active);

    /* ---- Audio (ES8311 via I2S / I2C) ---- */
    ESP_LOGI(TAG, "Initialising ES8311 audio codec...");
    ret = audio_init();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Audio init failed (%s) – continuing without audio",
                 esp_err_to_name(ret));
    }

    /* ---- Camera (MIPI CSI module + ISP, main V4L2 stream) ---- */
    ESP_LOGI(TAG, "Initialising MIPI CSI camera...");
    ret = camera_init();
    if (ret != ESP_OK) {
        /* Keep the board reachable: without the web server a missing or
         * unseated camera left only the serial port to find out why, and
         * no way to update it over the network. */
        ESP_LOGE(TAG, "Camera init failed (%s) - streaming off, web server in recovery mode",
                 esp_err_to_name(ret));
        start_recovery("The camera was not detected at start-up (check its ribbon cable), "
                       "so streaming is off.");
        return;
    }

    /* ---- ISP image processing (CCM, tone curve, denoise, sharpen, colour) ---- */
    ret = isp_tuning_init();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "ISP tuning not fully applied (%s)", esp_err_to_name(ret));
    }

    /* ---- Switch picture presets with the light (lamp / daylight) ---- */
    presets_start_auto();

    /* ---- RTSP server ---- */
    ESP_LOGI(TAG, "Starting RTSP server...");
    ret = rtsp_server_start();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "RTSP server init failed (%s) - web server in recovery mode",
                 esp_err_to_name(ret));
        start_recovery("The RTSP server failed to start, so streaming is off.");
        return;
    }

    /* ---- USB (UVC) camera: second RTSP stream when one is plugged in ---- */
#if CONFIG_USB_CAMERA_ENABLE
    ESP_LOGI(TAG, "Starting USB camera support...");
    ret = usb_camera_start();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "USB camera support failed to start (%s) - continuing without it",
                 esp_err_to_name(ret));
    }
#endif

    /* ---- HTTP web server ---- */
    ESP_LOGI(TAG, "Starting web server...");
    ret = web_server_start();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG,
                 "Web server init failed (%s) - RTSP may still run",
                 esp_err_to_name(ret));
    }

    /* After an update, keep the new image only if it keeps running */
    ota_update_start_health_check();

    /* ---- Print access URLs ---- */
    ESP_LOGI(TAG, "==============================================");
    ESP_LOGI(TAG, "  System ready!");
    ESP_LOGI(TAG, "  Main stream  : rtsp://%s:%d/%s",
             ip, CONFIG_RTSP_PORT, CONFIG_RTSP_MAIN_STREAM_PATH);
#if CONFIG_USB_CAMERA_ENABLE
    ESP_LOGI(TAG, "  USB camera   : rtsp://%s:%d/%s (when a UVC camera is plugged in)",
             ip, CONFIG_RTSP_PORT, CONFIG_RTSP_USB_STREAM_PATH);
#endif
    ESP_LOGI(TAG, "  Web UI       : http://%s:%d/",
             ip, CONFIG_WEB_SERVER_PORT);
    ESP_LOGI(TAG, "==============================================");
}
