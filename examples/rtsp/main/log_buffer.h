/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "esp_err.h"
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Mirror ESP_LOGx output into an in-memory ring buffer.
 *
 * Plugging a USB device into the board's USB-A port drops the USB serial
 * console off the host, so the log is also served over HTTP (/api/log).
 * Output still goes to the console as before. ESP_EARLY_LOGx and ISR logs
 * bypass the hook and are not captured.
 */
esp_err_t log_buffer_init(void);

/**
 * @brief Copy the buffered log, oldest first, into dst (NUL-terminated).
 * @return Number of bytes copied, excluding the terminator.
 */
size_t log_buffer_read(char *dst, size_t dst_len);

#ifdef __cplusplus
}
#endif
