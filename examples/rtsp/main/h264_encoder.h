/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "esp_err.h"
#include "camera_init.h"
#include "sdkconfig.h"
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

/** Main stream GOP in frames: keyframe every CONFIG_VIDEO_MAIN_IDR_INTERVAL_S seconds */
#define VIDEO_MAIN_GOP_FRAMES  (CONFIG_VIDEO_MAIN_FPS * CONFIG_VIDEO_MAIN_IDR_INTERVAL_S)

#ifdef __cplusplus
extern "C" {
#endif

/** Opaque H264 encoder handle. */
typedef struct h264_encoder_s *h264_encoder_handle_t;

/** H264 encoder configuration. */
typedef struct {
    uint32_t width;           /**< Frame width in pixels */
    uint32_t height;          /**< Frame height in pixels */
    uint32_t fps;             /**< Target frame rate */
    uint32_t gop;             /**< GOP size (keyframe interval) */
    uint32_t bitrate_kbps;    /**< Target bitrate in kbps */
    cam_stream_id_t stream_id; /**< Associated camera stream */
} h264_encoder_config_t;

/** Encoded H264 frame descriptor. */
typedef struct {
    uint8_t  *data;        /**< Pointer to encoded bitstream */
    size_t    data_len;    /**< Length of encoded data */
    bool      is_keyframe; /**< true if this is an IDR/keyframe */
    uint32_t  pts;         /**< Presentation timestamp (90kHz units) */
} h264_frame_t;

/**
 * @brief Create a new H264 hardware encoder instance.
 *
 * Uses the ESP32-P4 hardware H264 encoder block.
 *
 * @param config    Encoder configuration.
 * @param handle    Receives the encoder handle on success.
 * @return ESP_OK on success.
 */
esp_err_t h264_encoder_create(const h264_encoder_config_t *config,
                               h264_encoder_handle_t *handle);

/**
 * @brief Encode a YUV420 frame to H264.
 *
 * @param handle     Encoder handle.
 * @param yuv_frame  Input YUV420 frame from the camera.
 * @param out_frame  Receives encoded H264 data. The data pointer is valid
 *                   until the next call to h264_encoder_encode() or
 *                   h264_encoder_destroy().
 * @return ESP_OK on success.
 */
esp_err_t h264_encoder_encode(h264_encoder_handle_t handle,
                               const cam_frame_t *yuv_frame,
                               h264_frame_t *out_frame);

/**
 * @brief Get the SPS and PPS NAL units for the encoder.
 *
 * Returns the parameter sets that must be sent to clients before streaming.
 *
 * @param handle      Encoder handle.
 * @param sps_buf     Buffer for SPS NAL unit (without start code).
 * @param sps_len     In: buffer size. Out: SPS length.
 * @param pps_buf     Buffer for PPS NAL unit (without start code).
 * @param pps_len     In: buffer size. Out: PPS length.
 * @return ESP_OK on success.
 */
esp_err_t h264_encoder_get_spspps(h264_encoder_handle_t handle,
                                   uint8_t *sps_buf, size_t *sps_len,
                                   uint8_t *pps_buf, size_t *pps_len);

/**
 * @brief Destroy an H264 encoder and free resources.
 *
 * @param handle Encoder handle to destroy.
 */
/** Change the rate-control target while running (takes effect within a GOP). */
esp_err_t h264_encoder_set_bitrate(h264_encoder_handle_t handle, uint32_t kbps);

void h264_encoder_destroy(h264_encoder_handle_t handle);

#ifdef __cplusplus
}
#endif
