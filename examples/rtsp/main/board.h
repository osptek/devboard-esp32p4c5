/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/**
 * @file board.h
 * @brief OSPTEK ESP32-P4C5 board facts and build-time consistency checks.
 *
 * The chip revision and the ESP-Hosted co-processor are IDF/component options
 * set in sdkconfig.defaults. The checks below stop a build whose settings do
 * not match the board, which would otherwise fail only on the hardware.
 */
#pragma once

#include "sdkconfig.h"
#include "esp_app_format.h"

#define BOARD_NAME  "OSPTEK ESP32-P4C5"

#if CONFIG_ESP32P4_SELECTS_REV_LESS_V3 || !defined(CONFIG_ESP32P4_REV_MIN_FULL) || CONFIG_ESP32P4_REV_MIN_FULL < 300
#  error "The board's ESP32-P4 is rev 3.x: use this example's sdkconfig.defaults (delete sdkconfig and rebuild)"
#endif

#if CONFIG_WIFI_FALLBACK_ENABLE && !CONFIG_SLAVE_IDF_TARGET_ESP32C5
#  error "The Wi-Fi co-processor is an ESP32-C5 (CONFIG_SLAVE_IDF_TARGET_ESP32C5)"
#endif

#if !CONFIG_ETH_ENABLE && !CONFIG_WIFI_FALLBACK_ENABLE
#  error "Neither Ethernet nor Wi-Fi is enabled: the camera would have no network"
#endif

#if CONFIG_ETH_ENABLE && CONFIG_AUDIO_PA_GPIO >= 0 && CONFIG_AUDIO_PA_GPIO == CONFIG_ETH_MDC_GPIO
#  error "AUDIO_PA_GPIO is the PoE adapter's Ethernet MDC pin: set AUDIO_PA_GPIO to -1"
#endif

/* CONFIG_ETH_ENABLE as 0/1 for C expressions (a bool that is off is undefined) */
#if CONFIG_ETH_ENABLE
#  define BOARD_HAS_ETH 1
#else
#  define BOARD_HAS_ETH 0
#endif

/* Wi-Fi co-processor: its name, ESP image chip ID (image header byte 12) and
 * largest app image (ESP-Hosted's ESP32-C5 layout has 1920 KB app slots) */
#define BOARD_COPROC_NAME       "ESP32-C5"
#define BOARD_COPROC_CHIP_ID    ESP_CHIP_ID_ESP32C5
#define BOARD_COPROC_MAX_IMAGE  (1920 * 1024)
