/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize Ethernet with IP101 PHY and start DHCP client.
 *
 * Configures the ESP32-P4 built-in EMAC with the IP101 PHY in RMII mode.
 * Registers event handlers and starts the DHCP client to obtain an IP address.
 *
 * @return ESP_OK on success, or an error code on failure.
 */
esp_err_t ethernet_init(void);

/**
 * @brief Block until a valid IP address is obtained via DHCP.
 *
 * @param timeout_ms Timeout in milliseconds. 0 = wait forever.
 * @return ESP_OK if IP address obtained, ESP_ERR_TIMEOUT on timeout.
 */
esp_err_t ethernet_wait_for_ip(uint32_t timeout_ms);

/**
 * @brief Get the current IP address string.
 *
 * @param ip_buf  Buffer to receive the IP address string.
 * @param buf_len Length of the buffer (at least 16 bytes for IPv4).
 * @return ESP_OK on success, ESP_ERR_INVALID_STATE if no IP assigned yet.
 */
esp_err_t ethernet_get_ip(char *ip_buf, size_t buf_len);

/** @return true while the PHY reports a link (cable in, peer up). */
bool ethernet_link_up(void);

/** @return true while the Ethernet link is up and it holds an IP address. */
bool ethernet_has_ip(void);

#ifdef __cplusplus
}
#endif
