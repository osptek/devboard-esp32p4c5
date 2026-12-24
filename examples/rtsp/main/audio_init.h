/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "esp_err.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize the ES8311 audio codec.
 *
 * Sets up:
 *   - I2C master bus for ES8311 control (port 0, configured via Kconfig)
 *   - I2S channel for audio data transfer
 *   - ES8311 codec in full-duplex mode (playback + recording)
 *
 * @return ESP_OK on success.
 */
esp_err_t audio_init(void);

/**
 * @brief Return the I2C master bus handle created by audio_init().
 *
 * The camera sensor's SCCB interface shares the ES8311's I2C bus (same port
 * and GPIO pins).
 * This getter lets camera_init() reuse the bus instead of creating a
 * duplicate master bus on the same port.
 *
 * @return The bus handle, or NULL if audio_init() has not been called yet
 *         or failed.
 */
i2c_master_bus_handle_t audio_i2c_bus_get(void);

/**
 * @brief Read PCM samples from microphone input.
 *
 * @param[out] data Output buffer.
 * @param[in]  len  Bytes to read.
 * @return Number of bytes read, or negative value on error.
 */
int audio_mic_read(void *data, int len);

/**
 * @brief Deinitialize the audio codec and release resources.
 */
void audio_deinit(void);

#ifdef __cplusplus
}
#endif
