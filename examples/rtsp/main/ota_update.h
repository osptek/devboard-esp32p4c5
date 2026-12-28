/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "esp_err.h"
#include "esp_http_server.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Start the rollback watchdog: if the running image is on probation
 *        after an update, mark it valid once start-up has completed and
 *        CONFIG_OTA_HEALTHY_AFTER_S seconds have passed. Call at the end of
 *        start-up. If the image crashes or resets before then, the bootloader
 *        returns to the previous image.
 */
void ota_update_start_health_check(void);

/** Turn esp_restart() (from any component) into a full chip reset; call early. */
void ota_update_install_restart_guard(void);

/** @brief POST /api/ota handler: body is the raw application .bin. */
esp_err_t ota_update_upload_handler(httpd_req_t *req);

/** @brief GET /api/ota handler: running version, slot and state (JSON). */
esp_err_t ota_update_info_handler(httpd_req_t *req);

#ifdef __cplusplus
}
#endif
