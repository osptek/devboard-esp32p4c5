/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "esp_err.h"
#include "cJSON.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PRESET_MAX       16   /**< slots, shared by all camera modules */
#define PRESET_NAME_LEN  32   /**< including the terminating NUL */

/**
 * @brief Named picture presets ("Indoor Artificial Light", ...).
 *
 * A preset is a snapshot of the white-balance settings
 * (cam_wb_settings_t) and the ISP image-processing settings (isp_tuning_t),
 * kept in NVS. Applying one sets both live and makes them the startup
 * settings, as "Save" on the web page would.
 *
 * Presets belong to the camera module they were saved on (camera_sensor()):
 * only the detected module's presets are listed or applied, and the same
 * name can exist once per module.
 *
 * Some presets are built into the firmware for their module. They are listed
 * like any other; saving under the same name overrides one, and deleting that
 * copy returns to the built-in settings.
 */

/**
 * @brief Automatic switching between an artificial-light and a daylight preset.
 *
 * The signal is the ratio of the white-balance gains (red / blue) that auto
 * white balance settles on: on the SC2336, about 0.3 under lamps and 0.8 in
 * daylight. The ratios depend on the sensor and its CCM, so these settings are
 * kept per module, and switching starts off on an unrecognised module.
 * Two thresholds leave a band in between (mixed light) where nothing changes,
 * and the light must stay on one side for hold_s before a switch, so dusk or a
 * passing cloud does not make it flip. Only settled ("balanced") readings count.
 */
typedef struct {
    bool     enabled;
    char     artificial[PRESET_NAME_LEN];  /**< Preset for lamp light */
    char     natural[PRESET_NAME_LEN];     /**< Preset for daylight */
    uint16_t hold_s;                       /**< How long the light must persist (10-3600 s) */
    float    natural_above;                /**< Switch to daylight when red/blue gain > this */
    float    artificial_below;             /**< Switch to lamp light when red/blue gain < this */
    char     low[PRESET_NAME_LEN];         /**< Preset for lamp light too warm for `artificial` ("" = none) */
    float    low_exit_blue;                /**< Leave `low` when its blue gain needs less than this */
} presets_auto_t;

/** @brief Load the detected module's automatic-switching settings and start its task. Call after isp_tuning_init(). */
esp_err_t presets_start_auto(void);

void presets_get_auto(presets_auto_t *out);

/** @brief Validate, apply and save the automatic-switching settings. */
esp_err_t presets_set_auto(const presets_auto_t *cfg);

/**
 * @brief The detected module's presets as JSON. Caller frees.
 *
 * {"sensor":"SC2336","active":"name"|null,"max":16,"free":n,"other_modules":n,
 *  "presets":["name",...],"builtin":["name",...],"auto":{...}}; other_modules
 * counts presets stored for other camera modules (not listed, but using
 * slots); builtin lists the presets that come from the firmware, with no saved
 * copy (also in presets).
 */
cJSON *presets_to_json(void);

/** @brief Store the current settings under this name (replaces a preset of the same name). */
esp_err_t presets_save(const char *name);

/** @brief Apply a preset and save it as the startup settings. ESP_ERR_NOT_FOUND if unknown. */
esp_err_t presets_apply(const char *name);

/** @brief Delete a saved preset. ESP_ERR_NOT_FOUND if unknown, ESP_ERR_NOT_SUPPORTED if it is built in and has no saved copy. */
esp_err_t presets_delete(const char *name);

#ifdef __cplusplus
}
#endif
