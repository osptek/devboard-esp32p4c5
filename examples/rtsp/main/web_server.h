/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Start the HTTP web server.
 *
 * Serves:
 *   GET  /              - Web UI (HTML page with V4L2 controls)
 *   GET  /api/info      - JSON with stream URLs and device info
 *   GET  /api/controls  - JSON array of available V4L2 controls
 *   GET  /api/controls/{id}   - JSON with current value of one control
 *   POST /api/controls/{id}   - Set a V4L2 control value (JSON body)
 *
 * @return ESP_OK on success.
 */
esp_err_t web_server_start(void);

/**
 * @brief Start the web server with only what works without the camera.
 *
 * For when the camera or RTSP failed to start: serves a page at / saying
 * why, /api/log, /api/ota (GET and the update upload), /api/wifi and the
 * co-processor firmware upload, so the board can still be diagnosed and
 * updated over the network.
 *
 * @param reason Shown on the page; must stay valid (a string literal).
 */
esp_err_t web_server_start_recovery(const char *reason);

/**
 * @brief Stop the HTTP web server.
 */
void web_server_stop(void);

#ifdef __cplusplus
}
#endif
