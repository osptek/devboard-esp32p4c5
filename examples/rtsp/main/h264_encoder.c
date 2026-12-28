/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/**
 * @file h264_encoder.c
 * @brief Hardware H264 encoder wrapper for ESP32-P4.
 *
 * Wraps the esp_h264 component's hardware encoder API. Each encoder instance
 * is tied to one video stream (main or sub).
 */
#include "h264_encoder.h"
#include "sdkconfig.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_h264_enc_single_hw.h"
#include "esp_h264_alloc.h"

#include <string.h>
#include <stdlib.h>

static const char *TAG = "h264_enc";

/* Minimum H264 output buffer size in bytes (64 KB). */
#define MIN_H264_OUTPUT_BUFFER_SIZE  65536
#define H264_PPS_MAX_LEN  32

/* -------------------------------------------------------------------------- */
/*  Internal state                                                             */
/* -------------------------------------------------------------------------- */

struct h264_encoder_s {
    esp_h264_enc_handle_t hw_enc;       /**< Hardware encoder handle */
    esp_h264_enc_cfg_hw_t cfg;          /**< Encoder configuration */
    uint8_t  *out_buf;                  /**< Output bitstream buffer (PSRAM) */
    size_t    out_buf_size;             /**< Output buffer size */
    uint32_t  width;                    /**< Input frame width */
    uint32_t  height;                   /**< Input frame height */
    uint32_t  pts;                      /**< Presentation timestamp of the current frame */
    int64_t   start_us;                 /**< Capture time of the first frame (0 = none yet) */
    uint32_t  frame_ticks;              /**< Nominal frame period in 90kHz ticks */
    uint64_t  grid_ticks;               /**< Grid-aligned pts of the last frame */
    cam_stream_id_t stream_id;
    uint8_t   sps[64];                  /**< Cached SPS (without Annex-B start code) */
    size_t    sps_len;
    uint8_t   pps[H264_PPS_MAX_LEN];    /**< Cached PPS (without Annex-B start code) */
    size_t    pps_len;
};

/* -------------------------------------------------------------------------- */
/*  Internal: annex-B start code stripping (for SPS/PPS extraction)           */
/* -------------------------------------------------------------------------- */

/**
 * @brief Find the next NAL unit in an Annex-B bitstream.
 *
 * @param buf       Buffer containing Annex-B data.
 * @param buf_len   Buffer length.
 * @param offset    Starting offset; updated to point after the found NAL unit.
 * @param nal_start Receives pointer to the NAL unit data (after start code).
 * @param nal_len   Receives NAL unit length.
 * @return true if a NAL unit was found.
 */
static bool find_next_nal(const uint8_t *buf, size_t buf_len,
                           size_t *offset, const uint8_t **nal_start,
                           size_t *nal_len)
{
    /* Search for 0x000001 or 0x00000001 start code */
    size_t i = *offset;
    while (i + 3 < buf_len) {
        if (buf[i] == 0 && buf[i + 1] == 0) {
            if (buf[i + 2] == 1) {
                /* 3-byte start code */
                size_t nal_begin = i + 3;
                /* Find the end (next start code or EOS) */
                size_t j = nal_begin + 1;
                while (j + 2 < buf_len) {
                    if (buf[j] == 0 && buf[j + 1] == 0 && buf[j + 2] == 1) {
                        size_t end = (j >= 2 && buf[j - 1] == 0) ? j - 1 : j;
                        *nal_start = buf + nal_begin;
                        *nal_len   = end - nal_begin;
                        *offset    = end;
                        return true;
                    }
                    j++;
                }
                *nal_start = buf + nal_begin;
                *nal_len   = buf_len - nal_begin;
                *offset    = buf_len;
                return true;
            } else if (i + 3 < buf_len && buf[i + 2] == 0 && buf[i + 3] == 1) {
                /* 4-byte start code */
                size_t nal_begin = i + 4;
                size_t j = nal_begin + 1;
                while (j + 3 < buf_len) {
                    if (buf[j] == 0 && buf[j + 1] == 0 && buf[j + 2] == 0 &&
                        buf[j + 3] == 1) {
                        size_t end = j;
                        while (end > nal_begin && buf[end - 1] == 0) end--;
                        *nal_start = buf + nal_begin;
                        *nal_len   = end - nal_begin;
                        *offset    = j;
                        return true;
                    }
                    j++;
                }
                *nal_start = buf + nal_begin;
                *nal_len   = buf_len - nal_begin;
                *offset    = buf_len;
                return true;
            }
        }
        i++;
    }
    return false;
}

/* -------------------------------------------------------------------------- */
/*  Public API                                                                 */
/* -------------------------------------------------------------------------- */

esp_err_t h264_encoder_create(const h264_encoder_config_t *config,
                               h264_encoder_handle_t *handle)
{
    if (!config || !handle) {
        return ESP_ERR_INVALID_ARG;
    }

    struct h264_encoder_s *enc = calloc(1, sizeof(*enc));
    if (!enc) {
        return ESP_ERR_NO_MEM;
    }

    enc->stream_id      = config->stream_id;
    enc->width          = config->width;
    enc->height         = config->height;
    enc->pts            = 0;
    enc->start_us       = 0;
    enc->frame_ticks    = 90000 / (config->fps ? config->fps : 15);
    enc->grid_ticks     = 0;

    /* Keep output buffer equal to raw frame size, matching Espressif examples. */
    enc->out_buf_size = (config->width * config->height * 3) / 2;
    if (enc->out_buf_size < MIN_H264_OUTPUT_BUFFER_SIZE) {
        enc->out_buf_size = MIN_H264_OUTPUT_BUFFER_SIZE;
    }
    uint32_t actual_out_size = 0;
    enc->out_buf = esp_h264_aligned_calloc(16, 1, enc->out_buf_size,
                                           &actual_out_size,
                                           MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!enc->out_buf) {
        free(enc);
        return ESP_ERR_NO_MEM;
    }
    if (actual_out_size > 0) {
        enc->out_buf_size = actual_out_size;
    }

    /* Hardware encoder configuration */
    enc->cfg = (esp_h264_enc_cfg_hw_t) {
        .gop = config->gop,
        .fps = config->fps,
        .res = {
            .width  = config->width,
            .height = config->height,
        },
        .rc = {
            .bitrate = config->bitrate_kbps * 1000,
            /* The hardware rate control under-spends on static scenes: with
             * qp_max 40 it ran at ~1.2 of 4 Mbit/s with ~20 KB keyframes and
             * the picture went soft, sharpening briefly after any motion
             * ("breathing"). The QP ceiling bounds how coarse it may get. */
            .qp_min  = CONFIG_VIDEO_MAIN_QP_MIN,
            .qp_max  = CONFIG_VIDEO_MAIN_QP_MAX,
        },
        /* esp_h264 HW encoder on ESP32-P4 requires this raw format. */
        .pic_type = ESP_H264_RAW_FMT_O_UYY_E_VYY,
    };

    esp_err_t ret = esp_h264_enc_hw_new(&enc->cfg, &enc->hw_enc);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_h264_enc_hw_new failed: %s", esp_err_to_name(ret));
        esp_h264_free(enc->out_buf);
        free(enc);
        return ret;
    }

    ret = esp_h264_enc_open(enc->hw_enc);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_h264_enc_open failed: %s (%d)",
                 esp_err_to_name(ret), (int)ret);
        esp_h264_enc_del(enc->hw_enc);
        esp_h264_free(enc->out_buf);
        free(enc);
        return ret;
    }

    ESP_LOGI(TAG, "H264 encoder [stream=%d] %"PRIu32"x%"PRIu32" @%"PRIu32"fps "
             "%"PRIu32"kbps GOP=%"PRIu32,
             config->stream_id, config->width, config->height,
             config->fps, config->bitrate_kbps, config->gop);

    *handle = enc;
    return ESP_OK;
}

esp_err_t h264_encoder_encode(h264_encoder_handle_t handle,
                               const cam_frame_t *yuv_frame,
                               h264_frame_t *out_frame)
{
    if (!handle || !yuv_frame || !out_frame) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Stamp frames on the nominal frame grid, kept in step with real time:
     * capture/send jitter would otherwise give uneven (even duplicate, once
     * rounded by the client) timestamps, and a plain per-frame increment
     * drifts when the sensor runs slightly fast or slow. Each frame advances
     * by the whole number of frame periods (>= 1) nearest to elapsed time. */
    int64_t now_us = esp_timer_get_time();
    bool first_frame = (handle->start_us == 0);
    if (first_frame) {
        handle->start_us = now_us;
        handle->grid_ticks = 0;
    } else {
        uint64_t real_ticks = (uint64_t)(now_us - handle->start_us) * 9 / 100;
        uint64_t steps = 1;
        if (real_ticks > handle->grid_ticks) {
            steps = (real_ticks - handle->grid_ticks + handle->frame_ticks / 2) / handle->frame_ticks;
            if (steps == 0) {
                steps = 1;
            }
        }
        /* Never step back: recorders such as Frigate reject non-monotonic
         * timestamps. Frames arriving faster than fps (not expected with the
         * sensor running at the output rate) just advance one period each. */
        handle->grid_ticks += steps * handle->frame_ticks;
    }
    handle->pts = (uint32_t)handle->grid_ticks;

    esp_h264_enc_in_frame_t  in  = {
        .raw_data = {
            .buffer = yuv_frame->data,
            .len    = (int)yuv_frame->data_len,
        },
        .pts = handle->pts,
    };

    if (first_frame) {
        ESP_LOGI(TAG, "[stream=%d] first frame: raw=%u out_buf=%u",
                 handle->stream_id,
                 (unsigned)yuv_frame->data_len,
                 (unsigned)handle->out_buf_size);
    }

    esp_h264_enc_out_frame_t out_hw = {
        .raw_data = {
            .buffer = handle->out_buf,
            .len    = (int)handle->out_buf_size,
        },
    };

    esp_err_t ret = esp_h264_enc_process(handle->hw_enc, &in, &out_hw);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_h264_enc_process failed: %s (%d)",
                 esp_err_to_name(ret), (int)ret);
        return ret;
    }

    out_frame->data       = handle->out_buf;
    out_frame->data_len   = (size_t)out_hw.length;
    out_frame->is_keyframe = (out_hw.frame_type == ESP_H264_FRAME_TYPE_IDR);
    out_frame->pts        = handle->pts;

    /* Cache SPS/PPS from Annex-B output once available (typically on IDR). */
    if (out_frame->data_len > 0 && (handle->sps_len == 0 || handle->pps_len == 0)) {
        size_t off = 0;
        const uint8_t *nal = NULL;
        size_t nal_len = 0;
        while (find_next_nal(out_frame->data, out_frame->data_len, &off, &nal, &nal_len)) {
            if (nal_len == 0) {
                continue;
            }
            uint8_t nal_type = nal[0] & 0x1F;
            if (nal_type == 7 && handle->sps_len == 0) {
                if (nal_len > sizeof(handle->sps)) {
                    nal_len = sizeof(handle->sps);
                }
                memcpy(handle->sps, nal, nal_len);
                handle->sps_len = nal_len;
            } else if (nal_type == 8 && handle->pps_len == 0) {
                if (nal_len > sizeof(handle->pps)) {
                    nal_len = sizeof(handle->pps);
                }
                memcpy(handle->pps, nal, nal_len);
                handle->pps_len = nal_len;
            }
            if (handle->sps_len && handle->pps_len) {
                break;
            }
        }
    }

    return ESP_OK;
}

esp_err_t h264_encoder_get_spspps(h264_encoder_handle_t handle,
                                   uint8_t *sps_buf, size_t *sps_len,
                                   uint8_t *pps_buf, size_t *pps_len)
{
    if (!handle || !sps_buf || !sps_len || !pps_buf || !pps_len) {
        return ESP_ERR_INVALID_ARG;
    }

    if (*sps_len < handle->sps_len || *pps_len < handle->pps_len) {
        return ESP_ERR_INVALID_SIZE;
    }

    if (handle->sps_len > 0) {
        memcpy(sps_buf, handle->sps, handle->sps_len);
    }
    if (handle->pps_len > 0) {
        memcpy(pps_buf, handle->pps, handle->pps_len);
    }
    *sps_len = handle->sps_len;
    *pps_len = handle->pps_len;

    if (handle->sps_len == 0 || handle->pps_len == 0) {
        ESP_LOGW(TAG, "SPS/PPS not available yet; they will be cached from first IDR frame");
    }
    return ESP_OK;
}

esp_err_t h264_encoder_set_bitrate(h264_encoder_handle_t handle, uint32_t kbps)
{
    if (!handle) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_h264_enc_param_hw_handle_t param = NULL;
    if (esp_h264_enc_hw_get_param_hd(handle->hw_enc, &param) != ESP_H264_ERR_OK || !param) {
        return ESP_FAIL;
    }
    return esp_h264_enc_set_bitrate(&param->base, kbps * 1000) == ESP_H264_ERR_OK ? ESP_OK : ESP_FAIL;
}

void h264_encoder_destroy(h264_encoder_handle_t handle)
{
    if (!handle) {
        return;
    }
    esp_h264_enc_close(handle->hw_enc);
    esp_h264_enc_del(handle->hw_enc);
    esp_h264_free(handle->out_buf);
    free(handle);
}
