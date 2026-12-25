/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

/**
 * @file network.h
 * @brief Ethernet first, Wi-Fi (ESP32-C5 over SDIO, ESP-Hosted) as fallback.
 *
 * Ethernet is the normal route. When it has had no link (no cable, switch
 * off) for CONFIG_WIFI_FALLBACK_NO_LINK_S, or a link but no IP address for
 * CONFIG_WIFI_FALLBACK_DELAY_S (at start-up or later), and Wi-Fi credentials
 * are saved, the Wi-Fi station is started through the
 * board's co-processor. Without Ethernet in the build (CONFIG_ETH_ENABLE)
 * Wi-Fi is the only network: it starts at boot and cannot be turned off.
 * Once Ethernet has held an address again for
 * CONFIG_WIFI_FALLBACK_ETH_STABLE_S, Wi-Fi is stopped, so the camera has one
 * address at a time. Credentials and the mode are kept in NVS ("wifi").
 *
 * Nothing here blocks start-up: the co-processor is brought up in the
 * network task, and a co-processor that does not answer only disables Wi-Fi.
 */

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    NET_WIFI_MODE_OFF = 0,      /**< Never start Wi-Fi */
    NET_WIFI_MODE_FALLBACK = 1, /**< Start Wi-Fi only while Ethernet has no address */
    NET_WIFI_MODE_ALWAYS = 2,   /**< Keep Wi-Fi up alongside Ethernet (for testing) */
} net_wifi_mode_t;

typedef struct {
    net_wifi_mode_t mode;
    bool  configured;           /**< An SSID is saved */
    char  ssid[33];
    const char *state;          /**< Human-readable Wi-Fi state */
    bool  wifi_connected;       /**< Associated and has an IP address */
    char  wifi_ip[16];
    int   rssi;                 /**< dBm, 0 when not connected */
    int   channel;
    bool  eth_link;             /**< The PHY reports a link */
    bool  eth_connected;        /**< Ethernet link up and has an IP address */
    char  eth_ip[16];
    const char *active;         /**< "ethernet", "wifi" or "none" */
    char  coprocessor_fw[24];   /**< ESP-Hosted slave firmware version, "" until known */
    uint32_t wifi_connects;     /**< Successful Wi-Fi connections since boot */
    int   fallback_in_s;        /**< Seconds until Wi-Fi starts, -1 if not counting down */
    int   c5_update_pct;        /**< Co-processor firmware update progress, -1 when none running */
    const char *c5_update;      /**< "" (none), "updating", "done: restarting" or why it failed */
    const char *coprocessor;    /**< "ESP32-C5" */
} net_status_t;

/** Start the network task (after ethernet_init()). Never fails start-up. */
esp_err_t network_start(void);

/** Wait until either interface has an IP address. */
esp_err_t network_wait_for_ip(uint32_t timeout_ms);

/** True while traffic goes over Wi-Fi (no Ethernet address, Wi-Fi connected). */
bool network_wifi_active(void);

/** IP address of the interface in use: Ethernet if it has one, else Wi-Fi. */
esp_err_t network_get_ip(char *buf, size_t len);

void network_get_status(net_status_t *out);

/**
 * Save Wi-Fi settings and apply them. ssid/password may be NULL to keep the
 * saved value; an empty ssid clears the credentials.
 */
esp_err_t network_set_wifi(const char *ssid, const char *password, int mode);

const char *network_mode_name(net_wifi_mode_t mode);

/**
 * Update the co-processor's ESP-Hosted slave firmware with an app image in
 * memory (heap_caps_malloc'd). On ESP_OK the buffer is taken over and freed
 * when done; on any error it stays the caller's. Checks that it is an
 * ESP32-C5 image that fits its
 * OTA slot, then writes it over SDIO in a background task; on success the
 * camera restarts. A failed write leaves it on its current firmware. *why explains a refusal.
 */
esp_err_t network_c5_update(uint8_t *image, size_t len, const char **why);

#ifdef __cplusplus
}
#endif
