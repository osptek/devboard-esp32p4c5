/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "esp_err.h"
#include "h264_encoder.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Start the RTSP server.
 *
 * Creates one RTSP stream endpoint:
 *   - rtsp://<ip>:<port>/stream     : main stream (1080p)
 *
 * @return ESP_OK on success.
 */
esp_err_t rtsp_server_start(void);

/**
 * @brief Configure RTSP to use external H264 feed for the main stream.
 *
 * Must be called before rtsp_server_start(). When enabled, RTSP will not
 * create its own main-stream encoder task and expects frames to be submitted
 * via rtsp_server_submit_h264_frame().
 */
esp_err_t rtsp_server_set_external_main_feed(bool enable);

/**
 * @brief Update SPS/PPS for a stream used in SDP generation.
 */
esp_err_t rtsp_server_set_stream_spspps(cam_stream_id_t stream,
										const uint8_t *sps, size_t sps_len,
										const uint8_t *pps, size_t pps_len);

/**
 * @brief Submit an encoded H264 frame to RTSP for dispatch.
 */
esp_err_t rtsp_server_submit_h264_frame(cam_stream_id_t stream,
										const h264_frame_t *frame);

/**
 * @brief Stop the RTSP server and disconnect all clients.
 */
/**
 * @brief Report whether an external stream's source (the USB camera) is
 *        present. Going offline disconnects its viewers and makes DESCRIBE
 *        answer 503 until the source returns and sends new SPS/PPS.
 *
 * @param width, height, fps  Format of the source when going online.
 */
esp_err_t rtsp_server_set_stream_online(cam_stream_id_t stream, bool online,
                                       uint32_t width, uint32_t height, uint32_t fps);

void rtsp_server_stop(void);

/** Main stream's current bitrate target (lower while on Wi-Fi). */
uint32_t rtsp_server_main_bitrate_kbps(void);

/** Main stream's encoded bitrate over the last 5 s. */
uint32_t rtsp_server_main_measured_kbps(void);

#ifdef __cplusplus
}
#endif
