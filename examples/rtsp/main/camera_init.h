/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "esp_err.h"
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Pixel format for captured frames. */
typedef enum {
    CAM_PIXEL_FORMAT_YUV420 = 0,  /**< YUV 4:2:0 planar (I420) */
    CAM_PIXEL_FORMAT_NV12,         /**< YUV 4:2:0 semi-planar (NV12) */
} cam_pixel_format_t;

/** Camera modules (MIPI CSI sensors) this firmware knows. */
typedef enum {
    CAM_SENSOR_UNKNOWN = 0,
    CAM_SENSOR_SC2336,
} cam_sensor_model_t;

/**
 * @brief The camera module found at start-up, and what the firmware can do with it.
 *
 * Detected from the sensor's chip-ID registers, so modules can be swapped
 * without a rebuild (each driver must be enabled in sdkconfig). Everything
 * tuned for a module - saved exposure and ISP settings, presets, the
 * preset-switching thresholds - is stored under its `key`, so one module's
 * tuning is never applied to another.
 */
typedef struct {
    cam_sensor_model_t model;
    const char *name;           /**< "SC2336": the esp_cam_sensor name, also the IPA JSON key */
    const char *key;            /**< "sc2336": tags saved settings and presets (NVS keys, API) */
    bool black_level;           /**< isp_tuning_t.black_level is written to a sensor register */
} cam_sensor_info_t;

/** @brief The detected camera module. Never NULL: model CAM_SENSOR_UNKNOWN before camera_init(). */
const cam_sensor_info_t *camera_sensor(void);

/** Stream identifier. */
typedef enum {
    CAM_STREAM_MAIN = 0,  /**< Full-resolution main stream */
    CAM_STREAM_USB,       /**< USB (UVC) camera: fed by usb_camera.c, not a V4L2 device */
    CAM_STREAM_MAX
} cam_stream_id_t;

/** Camera frame descriptor returned from dequeue. */
typedef struct {
    uint8_t  *data;        /**< Pointer to frame data in PSRAM */
    size_t    data_len;    /**< Total size of frame data in bytes */
    uint32_t  width;       /**< Frame width in pixels */
    uint32_t  height;      /**< Frame height in pixels */
    uint32_t  buf_index;   /**< V4L2 buffer index (for re-queuing) */
    cam_stream_id_t stream; /**< Which stream this frame belongs to */
} cam_frame_t;

/**
 * @brief V4L2 control descriptor exposed by the camera.
 */
typedef struct {
    uint32_t id;           /**< V4L2 control ID (V4L2_CID_*) */
    char     name[32];     /**< Human-readable name */
    int32_t  min;          /**< Minimum value */
    int32_t  max;          /**< Maximum value */
    int32_t  step;         /**< Step size */
    int32_t  default_val;  /**< Default value */
    int32_t  current_val;  /**< Current value */
    uint32_t type;         /**< V4L2 control type (V4L2_CTRL_TYPE_*) */
} cam_control_t;

/**
 * @brief White-balance settings, adjustable at runtime and saved per camera
 *        module (cam_sensor_info_t.key). Exposure and gain are not here: the
 *        IPA sets them, configured in main/cfg/sc2336_custom.json.
 */
typedef struct {
    bool     auto_enabled;       /**< Automatic white balance; off uses the two gains below */
    uint16_t auto_interval_ms;   /**< Auto: how often to sample a frame when settled (500-60000) */
    uint16_t wb_red_x100;        /**< Red gain x100 (25-390): used when auto is off, and where auto starts */
    uint16_t wb_blue_x100;       /**< Blue gain x100 (25-390): as wb_red_x100 */
    int8_t   awb_warmth;         /**< Auto white balance bias: 0 = neutral, + warmer (to 20), - cooler (to -10) */
} cam_wb_settings_t;

/** @brief Live camera readings. Values a module cannot report are 0. */
typedef struct {
    float    exposure_ms;        /**< Current exposure time */
    float    gain;               /**< Current total gain (x) */
    float    fps;                /**< Sensor frame rate from its timing registers */
    float    clipped_pct;        /**< Share of blown-out pixels in the last sampled frame */
    float    dark_pct;           /**< Share of near-black pixels in the last sampled frame */
    float    mean_luma;          /**< Mean Y of the last sampled frame */
    float    focus;              /**< Centre-region sharpness (higher = sharper), for focusing */
    float    focus_best;         /**< Highest focus score since the overlay was last switched on */
    float    wb_red;             /**< White balance red gain in use */
    float    wb_blue;            /**< White balance blue gain in use */
    const char *awb_state;       /**< What automatic white balance is doing, for display */
    float    tint_u;             /**< Chroma of the brightest neutral areas: U - 128 (< 0 = yellow) */
    float    tint_v;             /**< V - 128 (> 0 = red) */
} cam_status_t;

/**
 * @brief Initialize the MIPI CSI camera and open the main V4L2 capture device.
 *
 * Opens /dev/video0 for the main stream. esp_cam_sensor probes every enabled
 * sensor driver; the module found is identified (camera_sensor()) and the
 * firmware's tuning for it is applied.
 *
 * @return ESP_OK on success.
 */
esp_err_t camera_init(void);

/**
 * @brief Dequeue a captured frame from the specified stream.
 *
 * Blocks until a frame is available or the timeout expires.
 *
 * @param stream     Stream to dequeue from (CAM_STREAM_MAIN).
 * @param frame      Filled with frame information on success.
 * @param timeout_ms Timeout in milliseconds. Pass `(uint32_t)portMAX_DELAY` for infinite wait.
 * @return ESP_OK on success, ESP_ERR_TIMEOUT if no frame available.
 */
esp_err_t camera_dequeue_frame(cam_stream_id_t stream, cam_frame_t *frame, uint32_t timeout_ms);

/**
 * @brief Return a frame buffer to the V4L2 driver for reuse.
 *
 * Must be called after processing a frame obtained via camera_dequeue_frame().
 *
 * @param frame Frame to return.
 * @return ESP_OK on success.
 */
esp_err_t camera_queue_frame(const cam_frame_t *frame);

/**
 * @brief Query all available V4L2 controls for the camera.
 *
 * @param controls   Pointer to array of cam_control_t structures.
 *                   Caller provides the buffer; set to NULL to query count only.
 * @param count      In: size of controls array. Out: number of controls found.
 * @return ESP_OK on success.
 */
esp_err_t camera_query_controls(cam_control_t *controls, uint32_t *count);

/**
 * @brief Get the value of a V4L2 control.
 *
 * @param ctrl_id  V4L2 control ID (V4L2_CID_BRIGHTNESS, etc.)
 * @param value    Receives the current control value.
 * @return ESP_OK on success, ESP_ERR_NOT_FOUND if control not supported.
 */
esp_err_t camera_get_control(uint32_t ctrl_id, int32_t *value);

/**
 * @brief Set the value of a V4L2 control.
 *
 * @param ctrl_id  V4L2 control ID.
 * @param value    New value to set.
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if value out of range.
 */
esp_err_t camera_set_control(uint32_t ctrl_id, int32_t value);

/**
 * @brief Deinitialize the camera and release all resources.
 */
void camera_deinit(void);

/**
 * @brief Check whether a camera stream device is available and streaming.
 *
 * @param stream Stream ID to query.
 * @return true if the stream is available.
 */
bool camera_stream_is_available(cam_stream_id_t stream);

/**
 * @brief Query the actual negotiated output resolution of a camera stream.
 *
 * Returns the width and height that the V4L2 driver accepted after
 * set_format_with_fallback(). These may differ from the Kconfig values
 * when the sensor mode does not support the requested resolution.
 *
 * @param stream  Stream ID.
 * @param width   Receives actual frame width in pixels.
 * @param height  Receives actual frame height in pixels.
 * @return ESP_OK, or ESP_ERR_INVALID_STATE if the stream is not available.
 */
esp_err_t camera_stream_get_resolution(cam_stream_id_t stream,
                                        uint32_t *width, uint32_t *height);

/** @brief Get the current white-balance settings. */
esp_err_t camera_get_wb_settings(cam_wb_settings_t *out);

/**
 * @brief Apply white-balance settings.
 *
 * @param settings New settings.
 * @param persist  Also save them to NVS so they survive a reboot.
 * @return ESP_OK, ESP_ERR_INVALID_ARG if a value is out of range.
 */
esp_err_t camera_set_wb_settings(const cam_wb_settings_t *settings, bool persist);

/** @brief Restore the default white-balance settings and clear the saved ones. */
esp_err_t camera_reset_wb_settings(void);

/**
 * @brief Burn "FOCUS x.x  BEST y.y" into the main stream's top-left corner,
 *        to focus the lens while watching any RTSP viewer. Not saved; turning
 *        it on resets the best value.
 */
void camera_set_focus_overlay(bool enable);
bool camera_get_focus_overlay(void);

/** @brief File descriptor of the ISP video device (/dev/video20), or -1. */
int camera_get_isp_fd(void);

/** @brief Restart the peak focus score (shown on the page and the overlay). */
void camera_reset_focus_best(void);

/**
 * @brief Read or write one register of the detected sensor (tuning and
 *        diagnostics; writes are not saved and the driver or IPA may
 *        overwrite them). Register maps differ between modules.
 */
esp_err_t camera_sensor_reg(bool write, uint16_t addr, uint8_t *value);

/**
 * @brief Read the live camera status.
 */
esp_err_t camera_get_status(cam_status_t *out);

#ifdef __cplusplus
}
#endif
