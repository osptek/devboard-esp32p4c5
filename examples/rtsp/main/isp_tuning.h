/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "esp_err.h"
#include "cJSON.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ISP_TUNING_GAMMA_POINTS 16

/**
 * @brief ISP image-processing settings, applied live (no rebuild).
 *
 * The firmware owns these stages; no IPA JSON configures them. Defaults and
 * saved settings are per camera module (camera_sensor()).
 */
typedef struct {
    float    ccm[3][3];             /**< Colour correction matrix (rows sum to 1 keeps greys neutral) */
    uint8_t  gamma[ISP_TUNING_GAMMA_POINTS]; /**< Tone curve y at x = 16, 32, ..., 240, 255 */
    uint8_t  denoise_level;         /**< Bilateral filter level 2..20, 0 = off */
    uint8_t  denoise_matrix[3][3];  /**< Bilateral filter kernel, 0..15 */
    bool     sharpen_enable;
    uint8_t  sharpen_h_thresh;      /**< High-frequency threshold */
    uint8_t  sharpen_l_thresh;      /**< Low-frequency threshold */
    float    sharpen_h_coeff;       /**< Gain above h_thresh, 0..7.97 */
    float    sharpen_m_coeff;       /**< Gain between the thresholds, 0..7.97 */
    uint8_t  sharpen_matrix[3][3];  /**< Low-pass kernel, 0..31 */
    int16_t  brightness;            /**< -128..127 */
    uint8_t  contrast;              /**< 0..255, 128 = neutral */
    uint8_t  saturation;            /**< 0..255, 128 = neutral */
    uint16_t hue;                   /**< 0..360 */
    uint8_t  black_level;           /**< Sensor black-level target, 10-bit units, 0..64; only applied
                                         where cam_sensor_info_t.black_level is set (SC2336: 0x3907/8,
                                         sensor default 65) */
} isp_tuning_t;

/** @brief Load saved settings (or defaults) and apply them. Call after camera_init(). */
esp_err_t isp_tuning_init(void);

/** @brief Current settings. */
void isp_tuning_get(isp_tuning_t *out);

/** @brief Validate and apply; optionally save to NVS. */
esp_err_t isp_tuning_set(const isp_tuning_t *t, bool persist);

/** @brief Restore the defaults and clear the saved settings. */
esp_err_t isp_tuning_reset(void);

/** @brief The detected module's built-in defaults. */
void isp_tuning_get_defaults(isp_tuning_t *out);

/** @brief Settings as JSON (for GET /api/isp), with the module's name and defaults. Returns bytes written. */
int isp_tuning_to_json(const isp_tuning_t *t, char *buf, size_t len);

/** @brief Merge the keys present in a JSON object into *t. */
void isp_tuning_from_json(const cJSON *root, isp_tuning_t *t);

#ifdef __cplusplus
}
#endif
