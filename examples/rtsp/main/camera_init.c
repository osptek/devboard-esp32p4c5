/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/**
 * @file camera_init.c
 * @brief MIPI CSI camera initialization using esp_cam_sensor and esp_video (V4L2).
 *
 * Opens one V4L2 video device for the main stream.
 * Provides frame dequeue/queue and V4L2 control interfaces.
 *
 * Camera module: esp_cam_sensor probes every enabled driver and esp_video
 * picks the IPA JSON named after the sensor found. The firmware then
 * identifies the module from its chip-ID registers (camera_sensor()) and only
 * uses settings made for that module.
 *
 * SC2336: the sensor has no auto-exposure of its own; Espressif's IPA sets
 * exposure and gain from main/cfg/sc2336_custom.json, which is embedded at
 * build time (CONFIG_CAMERA_SC2336_CUSTOMIZED_IPA_JSON_CONFIGURATION_FILE_PATH
 * in sdkconfig.defaults). White balance is the firmware's own closed loop: it
 * works on the output picture, like the frame statistics and the focus score,
 * so all three apply to any module.
 */
#include "camera_init.h"
#include "audio_init.h"
#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_ipa.h"
#include "esp_video_init.h"
#include "esp_timer.h"
#include "esp_video_ioctl.h"
#include "esp_video_isp_ioctl.h"
#include "esp_video_device.h"
#include "nvs.h"
#include "esp_cache.h"
#include "freertos/task.h"

#include <linux/videodev2.h>
#include <linux/v4l2-controls.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include <sys/mman.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/param.h>
#include <math.h>

static const char *TAG = "camera";

/* Number of V4L2 frame buffers per stream */
#define CAM_NUM_BUFS  3   /* 3 so the driver still has a free buffer while a 1080p encode (~35 ms) outlasts a frame period */

/* -------------------------------------------------------------------------- */
/*  Internal stream state                                                      */
/* -------------------------------------------------------------------------- */

typedef struct {
    int      fd;                          /**< V4L2 device file descriptor */
    uint8_t *buf_ptrs[CAM_NUM_BUFS];     /**< mmap'd buffer pointers */
    size_t   buf_lens[CAM_NUM_BUFS];     /**< Buffer lengths */
    uint32_t width;
    uint32_t height;
    bool     streaming;
    uint32_t dq_timeout_ms;              /**< DQBUF timeout last set on the driver (0 = unset) */
    uint32_t native_fps;                 /**< Sensor mode's own frame rate (0 = unknown) */
} cam_stream_state_t;

static cam_stream_state_t s_streams[CAM_STREAM_MAX];
static bool s_limited_range;            /* YUV is 16-235 rather than 0-255 */
static bool s_stream_available[CAM_STREAM_MAX];

/* -------------------------------------------------------------------------- */
/*  Camera modules                                                             */
/* -------------------------------------------------------------------------- */

static const cam_sensor_info_t s_sensor_table[] = {
    [CAM_SENSOR_UNKNOWN] = {
        .model = CAM_SENSOR_UNKNOWN, .name = "unknown", .key = "unknown",
    },
    [CAM_SENSOR_SC2336] = {
        .model = CAM_SENSOR_SC2336, .name = "SC2336", .key = "sc2336",
        .black_level = true,
    },
};
static const cam_sensor_info_t *s_sensor = &s_sensor_table[CAM_SENSOR_UNKNOWN];

const cam_sensor_info_t *camera_sensor(void)
{
    return s_sensor;
}

static uint8_t reg_rd(int fd, uint32_t addr);

/* Chip-ID registers of the SC2336: 0x3107/8 = 0xcb3a. To support another
 * module, read its ID here and give it a row in s_sensor_table. */
static void identify_sensor(int fd)
{
    uint8_t hi = reg_rd(fd, 0x3107), lo = reg_rd(fd, 0x3108);
    if (((hi << 8) | lo) == 0xcb3a) {
        s_sensor = &s_sensor_table[CAM_SENSOR_SC2336];
        ESP_LOGI(TAG, "Camera module: %s", s_sensor->name);
    } else {
        ESP_LOGW(TAG, "Camera module not recognised (ID registers 0x3107/8: %02x%02x): "
                 "no module-specific tuning will be applied", hi, lo);
    }
}

static void log_compiled_ipa_ccm_config(const char *sensor_name)
{
    const esp_ipa_config_t *cfg = esp_ipa_pipeline_get_config(sensor_name);
    if (!cfg) {
        ESP_LOGW(TAG, "No IPA JSON configuration compiled in for %s", sensor_name);
        return;
    }
    ESP_LOGI(TAG, "IPA for %s: agc %s, awb %s, acc %s", sensor_name,
             cfg->agc ? "yes" : "no", cfg->awb ? "yes" : "no", cfg->acc ? "yes" : "no");
    if (!cfg->acc || !cfg->acc->ccm) {
        return;     /* CCM is firmware-owned (isp_tuning.c) */
    }

    const esp_ipa_acc_ccm_config_t *ccm_cfg = cfg->acc->ccm;
    ESP_LOGI(TAG, "IPA CCM config: model=%d low_luma_threshold=%.2f table_size=%" PRIu32,
             (int)ccm_cfg->model, ccm_cfg->luma_low_threshold, ccm_cfg->ccm_table_size);

    ESP_LOGI(TAG, "IPA CCM low-luma matrix: [%.4f %.4f %.4f] [%.4f %.4f %.4f] [%.4f %.4f %.4f]",
             ccm_cfg->luma_low_ccm.matrix[0][0], ccm_cfg->luma_low_ccm.matrix[0][1], ccm_cfg->luma_low_ccm.matrix[0][2],
             ccm_cfg->luma_low_ccm.matrix[1][0], ccm_cfg->luma_low_ccm.matrix[1][1], ccm_cfg->luma_low_ccm.matrix[1][2],
             ccm_cfg->luma_low_ccm.matrix[2][0], ccm_cfg->luma_low_ccm.matrix[2][1], ccm_cfg->luma_low_ccm.matrix[2][2]);

    if (ccm_cfg->ccm_table_size > 0 && ccm_cfg->ccm_table) {
        const esp_ipa_acc_ccm_unit_t *u = &ccm_cfg->ccm_table[0];
        ESP_LOGI(TAG, "IPA CCM table[0]: color_temp=%" PRIu32 " matrix=[%.4f %.4f %.4f] [%.4f %.4f %.4f] [%.4f %.4f %.4f]",
                 u->color_temp,
                 u->ccm.matrix[0][0], u->ccm.matrix[0][1], u->ccm.matrix[0][2],
                 u->ccm.matrix[1][0], u->ccm.matrix[1][1], u->ccm.matrix[1][2],
                 u->ccm.matrix[2][0], u->ccm.matrix[2][1], u->ccm.matrix[2][2]);
    }
}

typedef struct {
    uint32_t width;
    uint32_t height;
} cam_resolution_t;

/* Try common sensor resolutions if the requested format is rejected. */
static esp_err_t set_format_with_fallback(int fd, const char *dev_path,
                                          uint32_t req_width,
                                          uint32_t req_height,
                                          uint32_t *actual_width,
                                          uint32_t *actual_height)
{
    const cam_resolution_t candidates[] = {
        { req_width, req_height },
        { 800,  800 },
        { 800,  640 },
        { 1280, 720 },
        { 960,  540 },
        { 640,  480 },
    };

    for (size_t i = 0; i < sizeof(candidates) / sizeof(candidates[0]); i++) {
        const uint32_t w = candidates[i].width;
        const uint32_t h = candidates[i].height;

        /* Skip duplicate fallback entries when requested size matches one. */
        bool seen = false;
        for (size_t j = 0; j < i; j++) {
            if (candidates[j].width == w && candidates[j].height == h) {
                seen = true;
                break;
            }
        }
        if (seen) {
            continue;
        }

        struct v4l2_format fmt = {
            .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
        };
        fmt.fmt.pix.width       = w;
        fmt.fmt.pix.height      = h;
        fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUV420;
        fmt.fmt.pix.field       = V4L2_FIELD_NONE;
        /* The ISP defaults to full-range YUV, but the H.264 stream carries no
         * range flag, so players assume limited range (16-235) and crush
         * shadows / clip highlights. Ask for limited range. */
        fmt.fmt.pix.quantization = V4L2_QUANTIZATION_LIM_RANGE;

        if (ioctl(fd, VIDIOC_S_FMT, &fmt) == 0) {
            *actual_width  = fmt.fmt.pix.width;
            *actual_height = fmt.fmt.pix.height;

            /* Log the ACTUAL pixelformat returned by the driver — it may
             * differ from what was requested if the ISP renegotiates. */
            uint32_t pfmt = fmt.fmt.pix.pixelformat;
            s_limited_range = (fmt.fmt.pix.quantization == V4L2_QUANTIZATION_LIM_RANGE);
            ESP_LOGI(TAG, "%s: %ux%u pixfmt=%.4s (0x%08"PRIx32") %s range bytesperline=%"PRIu32" sizeimage=%"PRIu32,
                     dev_path,
                     (unsigned)fmt.fmt.pix.width,
                     (unsigned)fmt.fmt.pix.height,
                     (const char *)&pfmt,
                     pfmt,
                     s_limited_range ? "limited" : "full",
                     (uint32_t)fmt.fmt.pix.bytesperline,
                     (uint32_t)fmt.fmt.pix.sizeimage);

            if (fmt.fmt.pix.width != req_width || fmt.fmt.pix.height != req_height) {
                ESP_LOGW(TAG,
                         "%s: requested %ux%u, driver returned %ux%u",
                         dev_path,
                         (unsigned)req_width,
                         (unsigned)req_height,
                         (unsigned)fmt.fmt.pix.width,
                         (unsigned)fmt.fmt.pix.height);
            }
            return ESP_OK;
        }
    }

    ESP_LOGE(TAG,
             "VIDIOC_S_FMT failed for %s (requested %ux%u)",
             dev_path,
             (unsigned)req_width,
             (unsigned)req_height);
    return ESP_FAIL;
}

/* -------------------------------------------------------------------------- */
/*  Well-known V4L2 controls to enumerate                                      */
/* -------------------------------------------------------------------------- */

static const uint32_t s_known_controls[] = {
    V4L2_CID_BRIGHTNESS,
    V4L2_CID_CONTRAST,
    V4L2_CID_SATURATION,
    V4L2_CID_HUE,
    V4L2_CID_AUTO_WHITE_BALANCE,
    V4L2_CID_DO_WHITE_BALANCE,
    V4L2_CID_RED_BALANCE,
    V4L2_CID_BLUE_BALANCE,
    V4L2_CID_GAMMA,
    V4L2_CID_GAIN,
    V4L2_CID_AUTOGAIN,
    V4L2_CID_EXPOSURE,
    V4L2_CID_EXPOSURE_AUTO,
    V4L2_CID_EXPOSURE_ABSOLUTE,
    V4L2_CID_HFLIP,
    V4L2_CID_VFLIP,
    V4L2_CID_SHARPNESS,
    V4L2_CID_BACKLIGHT_COMPENSATION,
    V4L2_CID_WHITE_BALANCE_TEMPERATURE,
    V4L2_CID_TEST_PATTERN,
};

#define NUM_KNOWN_CONTROLS (sizeof(s_known_controls) / sizeof(s_known_controls[0]))

/* -------------------------------------------------------------------------- */
/*  Helper: open and configure one V4L2 stream                                 */
/* -------------------------------------------------------------------------- */

static esp_err_t open_stream(const char *dev_path, uint32_t width,
                              uint32_t height, uint32_t fps, cam_stream_state_t *st)
{
    int fd = open(dev_path, O_RDWR);
    if (fd < 0) {
        ESP_LOGE(TAG, "Cannot open %s", dev_path);
        return ESP_ERR_NOT_FOUND;
    }
    identify_sensor(fd);

    if (set_format_with_fallback(fd, dev_path, width, height,
                                 &st->width, &st->height) != ESP_OK) {
        close(fd);
        return ESP_FAIL;
    }

    /* Request MMAP buffers */
    struct v4l2_requestbuffers req = {
        .count  = CAM_NUM_BUFS,
        .type   = V4L2_BUF_TYPE_VIDEO_CAPTURE,
        .memory = V4L2_MEMORY_MMAP,
    };
    if (ioctl(fd, VIDIOC_REQBUFS, &req) < 0) {
        ESP_LOGE(TAG, "VIDIOC_REQBUFS failed for %s", dev_path);
        close(fd);
        return ESP_FAIL;
    }

    /* Map and queue each buffer */
    for (uint32_t i = 0; i < req.count; i++) {
        struct v4l2_buffer buf = {
            .type   = V4L2_BUF_TYPE_VIDEO_CAPTURE,
            .memory = V4L2_MEMORY_MMAP,
            .index  = i,
        };
        if (ioctl(fd, VIDIOC_QUERYBUF, &buf) < 0) {
            ESP_LOGE(TAG, "VIDIOC_QUERYBUF[%"PRIu32"] failed", i);
            close(fd);
            return ESP_FAIL;
        }
        st->buf_lens[i] = buf.length;
        st->buf_ptrs[i] = mmap(NULL, buf.length, PROT_READ | PROT_WRITE,
                                MAP_SHARED, fd, buf.m.offset);
        if (st->buf_ptrs[i] == MAP_FAILED) {
            ESP_LOGE(TAG, "mmap failed for buffer %"PRIu32, i);
            close(fd);
            return ESP_FAIL;
        }
        /* Queue the buffer back to the driver */
        if (ioctl(fd, VIDIOC_QBUF, &buf) < 0) {
            ESP_LOGE(TAG, "VIDIOC_QBUF[%"PRIu32"] failed", i);
            close(fd);
            return ESP_FAIL;
        }
    }

    /* Have the driver deliver a constant fps by keeping every Nth sensor
     * frame (it requires sensor_fps % fps == 0, e.g. 30 -> 15). An even frame
     * cadence matters for recorders such as Scrypted/HomeKit Secure Video.
     * The default SC2336 mode already runs at 15 fps, so nothing is dropped. */
    struct v4l2_streamparm native = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE };
    if (ioctl(fd, VIDIOC_G_PARM, &native) == 0 && native.parm.capture.timeperframe.numerator == 1) {
        st->native_fps = native.parm.capture.timeperframe.denominator;
    }
    struct v4l2_streamparm parm = {
        .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
        .parm.capture = {
            .capability   = V4L2_CAP_TIMEPERFRAME,
            .timeperframe = { .numerator = 1, .denominator = fps },
        },
    };
    if (fps == 0 || ioctl(fd, VIDIOC_S_PARM, &parm) < 0) {
        ESP_LOGW(TAG, "%s: cannot set %"PRIu32" fps; using the sensor's native rate",
                 dev_path, fps);
    } else {
        ESP_LOGI(TAG, "%s: driver frame rate set to %"PRIu32" fps", dev_path, fps);
    }

    /* Start streaming */
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (ioctl(fd, VIDIOC_STREAMON, &type) < 0) {
        ESP_LOGE(TAG, "VIDIOC_STREAMON failed for %s", dev_path);
        close(fd);
        return ESP_FAIL;
    }

    st->fd        = fd;
    st->dq_timeout_ms = 0;
    st->streaming = true;
    return ESP_OK;
}

/* -------------------------------------------------------------------------- */
/*  Sensor register access                                                     */
/* -------------------------------------------------------------------------- */

static esp_err_t sensor_reg_access(int fd, bool write, uint32_t addr, uint8_t *value)
{
    esp_cam_sensor_reg_val_t reg = { .regaddr = addr, .value = *value };
    struct v4l2_ext_control ctrl = {
        .id   = write ? ESP_CAM_SENSOR_IOC_S_REG : ESP_CAM_SENSOR_IOC_G_REG,
        .p_u8 = (uint8_t *)&reg,
        .size = sizeof(reg),
    };
    struct v4l2_ext_controls controls = {
        .ctrl_class = V4L2_CTRL_CLASS_ESP_CAM_IOCTL,
        .count      = 1,
        .controls   = &ctrl,
    };
    if (ioctl(fd, write ? VIDIOC_S_EXT_CTRLS : VIDIOC_G_EXT_CTRLS, &controls) < 0) {
        return ESP_FAIL;
    }
    *value = (uint8_t)reg.value;
    return ESP_OK;
}

static uint8_t reg_rd(int fd, uint32_t addr)
{
    uint8_t v = 0;
    sensor_reg_access(fd, false, addr, &v);
    return v;
}

static uint32_t reg_rd16(int fd, uint32_t addr)
{
    return ((uint32_t)reg_rd(fd, addr) << 8) | reg_rd(fd, addr + 1);
}

/* -------------------------------------------------------------------------- */
/*  White balance settings                                                     */
/* -------------------------------------------------------------------------- */

/* White balance gain limits. The ESP32-P4 rev 3 ISP has a separate
 * white-balance block (4.8 fixed point), so the gains do not eat into the
 * colour matrix's range. Lamp light needs blue ~3 on the SC2336. */
#define WB_GAIN_MIN             0.25f
#define WB_GAIN_MAX             3.9f
#define AWB_WARMTH_MIN          (-10)
#define AWB_WARMTH_MAX          20
/* Saved settings: one blob per camera module, keyed by cam_sensor_info_t.key.
 * Raise the version whenever cam_wb_settings_t changes. */
#define WB_NVS_NAMESPACE        "cam_wb"
#define WB_NVS_VERSION          1

typedef struct {
    uint8_t            version;
    cam_wb_settings_t settings;
} wb_nvs_blob_t;

static cam_wb_settings_t s_wb_set;
static SemaphoreHandle_t  s_lock;

/* Frame statistics, sampled in camera_dequeue_frame() when asked for */
typedef struct {
    uint32_t seq;
    float    clipped_pct;
    float    mean;
    float    dark_pct;          /* share of near-black pixels */
    float    neutral_u;         /* mean chroma of the brightest near-neutral pixels */
    float    neutral_v;
    float    focus;             /* centre-region sharpness, for focusing the lens */
    uint32_t neutral_n;
} frame_stats_t;
static frame_stats_t s_stats;
static volatile bool s_focus_overlay;   /* draw_focus_overlay() on every frame */
static float         s_focus_best;      /* peak focus score since the overlay was switched on */
static volatile bool s_stats_request;   /* sample the next frame */
static TaskHandle_t  s_auto_task;

/* White balance: ISP red/blue gains, set on the ISP device. */
static int         s_isp_fd = -1;
static float       s_wb_red = 1.0f, s_wb_blue = 1.0f;
static const char *s_awb_state = "waiting";
static portMUX_TYPE  s_stats_mux = portMUX_INITIALIZER_UNLOCKED;

#if CONFIG_CAMERA_AUTO_TUNING
#define IS_AUTO_DEFAULT true
#else
#define IS_AUTO_DEFAULT false
#endif

static void wb_defaults(cam_wb_settings_t *s)
{
    *s = (cam_wb_settings_t) {
        .auto_enabled       = IS_AUTO_DEFAULT,
        .auto_interval_ms   = 1000,
        .wb_red_x100        = 100,
        .wb_blue_x100       = 100,
        .awb_warmth         = 0,
    };
}

static esp_err_t wb_validate(const cam_wb_settings_t *s)
{
    if (s->auto_interval_ms < 500 || s->auto_interval_ms > 60000 ||
        s->wb_red_x100 < WB_GAIN_MIN * 100 || s->wb_red_x100 > WB_GAIN_MAX * 100 ||
        s->wb_blue_x100 < WB_GAIN_MIN * 100 || s->wb_blue_x100 > WB_GAIN_MAX * 100 ||
        s->awb_warmth < AWB_WARMTH_MIN || s->awb_warmth > AWB_WARMTH_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    return ESP_OK;
}

static bool wb_read_key(nvs_handle_t h, const char *key, cam_wb_settings_t *s)
{
    wb_nvs_blob_t blob;
    size_t len = sizeof(blob);
    if (nvs_get_blob(h, key, &blob, &len) == ESP_OK && len == sizeof(blob) &&
        blob.version == WB_NVS_VERSION && wb_validate(&blob.settings) == ESP_OK) {
        *s = blob.settings;
        return true;
    }
    return false;
}

static void wb_load(cam_wb_settings_t *s)
{
    wb_defaults(s);
    nvs_handle_t h;
    if (s_sensor->model == CAM_SENSOR_UNKNOWN || nvs_open(WB_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    if (wb_read_key(h, s_sensor->key, s)) {
        ESP_LOGI(TAG, "White balance settings for %s loaded from NVS", s_sensor->name);
    }
    nvs_close(h);
}

static esp_err_t wb_save(const cam_wb_settings_t *s)
{
    if (s_sensor->model == CAM_SENSOR_UNKNOWN) {
        return ESP_ERR_INVALID_STATE;   /* nothing to tag the settings with */
    }
    nvs_handle_t h;
    esp_err_t ret = nvs_open(WB_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (ret != ESP_OK) {
        return ret;
    }
    if (s) {
        wb_nvs_blob_t blob = { .version = WB_NVS_VERSION, .settings = *s };
        ret = nvs_set_blob(h, s_sensor->key, &blob, sizeof(blob));
    } else {
        ret = nvs_erase_key(h, s_sensor->key);
        if (ret == ESP_ERR_NVS_NOT_FOUND) {
            ret = ESP_OK;
        }
    }
    if (ret == ESP_OK) {
        ret = nvs_commit(h);
    }
    nvs_close(h);
    return ret;
}

/* -------------------------------------------------------------------------- */
/*  Frame statistics and automatic white balance                               */
/* -------------------------------------------------------------------------- */

#define STATS_CLIP_LEVEL        250     /* channel at or above counts as blown out */
#define STATS_DARK_LEVEL        24      /* Y below counts as near-black */
#define AUTO_SETTLE_MS          1500    /* let the picture settle after a change */
#define AUTO_OFF_POLL_MS        1000
#define AUTO_SAMPLE_WAIT_MS     500
#define AWB_BUCKETS             32
#define AWB_MIN_LUMA            40      /* ignore dark pixels: chroma is noise there */
#define AWB_MAX_LUMA            235     /* near clipping, chroma is squashed towards neutral */
#define AWB_MAX_CHROMA          80      /* |U-128| + |V-128|: skip strongly coloured things */
#define AWB_MIN_PIXELS          50
#define AWB_DEADBAND            2.0f    /* chroma units from neutral */
/* Centre weighting: under mixed light (daylit walls, lamp-lit subjects) the
 * edges of the frame often see a different light than the subject. Weight of
 * a near-neutral sample by its elliptical distance d from the centre (0 at the
 * centre, 1 at the middle of an edge): d < 0.5 counts 4x, d < 0.8 2x, else 1x. */
static inline uint32_t awb_weight(uint32_t t, uint32_t triplets, uint32_t row, uint32_t height)
{
    int32_t dx = (int32_t)(2 * t) * 100 / (int32_t)triplets - 100;   /* -100..100 */
    int32_t dy = (int32_t)(2 * row) * 100 / (int32_t)height - 100;
    int32_t d2 = dx * dx + dy * dy;                                   /* (100 d)^2 */
    return d2 < 50 * 50 ? 4 : d2 < 80 * 80 ? 2 : 1;
}

/* Clipped/dark share, mean, white-balance chroma and focus score of a frame,
 * from a sparse grid. Despite V4L2_PIX_FMT_YUV420, the ESP32-P4 ISP delivers
 * Espressif's packed YUV420 (what the H.264 encoder takes as
 * ESP_H264_RAW_FMT_O_UYY_E_VYY): each row is width * 3/2 bytes of U Y Y (even
 * rows) or V Y Y (odd rows) triplets, so luma is bytes 1 and 2 of each
 * triplet.
 *
 * This runs in the capture thread, so it must stay well inside a frame
 * period. The CSI DMA writes the buffer behind the cache, so each row read
 * is first invalidated and then fetched from PSRAM at roughly 1 us per
 * 64-byte cache line; cost is set by how many lines are touched, not by
 * how many bytes. Rows must be cache-line aligned:
 * ESP_CACHE_MSYNC_FLAG_UNALIGNED made sampling one frame take 1.1 s. */
#define STATS_ROW_FIRST         2       /* even: a U row, the next one is its V row */
#define STATS_ROW_STEP          16
#define STATS_SAMPLES           32      /* per row */

static inline int luma_full_scale(int v)
{
    return s_limited_range ? MIN(MAX((v - 16) * 298 >> 8, 0), 255) : v;
}

static void sample_frame_stats(const uint8_t *frame, uint32_t width, uint32_t height)
{
    const uint32_t line = CONFIG_CACHE_L2_CACHE_LINE_SIZE;
    const uint32_t stride = width * 3 / 2;
    const uint32_t triplets = width / 2;
    s_stats_request = false;
    if (((uintptr_t)frame % line) != 0 || (stride % line) != 0 || (width % 2) != 0) {
        return;
    }
    /* White balance: chroma sums of near-neutral, unclipped pixels per luma
     * bucket, so the brightest of them can be picked afterwards. Sampled
     * rows are even (U rows); the next row (V) gives V for the same pixel. */
    static uint32_t bucket_u[AWB_BUCKETS], bucket_v[AWB_BUCKETS], bucket_n[AWB_BUCKETS];
    memset(bucket_n, 0, sizeof(bucket_n));
    memset(bucket_u, 0, sizeof(bucket_u));
    memset(bucket_v, 0, sizeof(bucket_v));
    uint32_t clipped = 0, dark = 0, samples = 0, sum = 0;
    for (uint32_t row = STATS_ROW_FIRST; row + 1 < height; row += STATS_ROW_STEP) {
        const uint8_t *px = frame + (size_t)row * stride;
        const uint8_t *vrow = px + stride;
        if (esp_cache_msync((void *)px, stride * 2, ESP_CACHE_MSYNC_FLAG_DIR_M2C) != ESP_OK) {
            return;
        }
        for (uint32_t k = 0; k < STATS_SAMPLES; k++) {
            uint32_t t = (2 * k + 1) * triplets / (2 * STATS_SAMPLES);
            int v = luma_full_scale(px[t * 3 + 1]);
            int cu = px[t * 3] - 128, cv = vrow[t * 3] - 128;
            if (s_limited_range) {
                cu = cu * 291 >> 8;
                cv = cv * 291 >> 8;
            }
            sum += v;
            samples++;
            /* Blown out if any colour channel is (BT.601 RGB from YUV):
             * with white balance cutting red, a clipped orange wall keeps a
             * moderate Y but turns cyan. */
            int r = v + (1436 * cv >> 10);
            int g = v - ((352 * cu + 731 * cv) >> 10);
            int b = v + (1815 * cu >> 10);
            bool clip = MAX(MAX(r, g), b) >= STATS_CLIP_LEVEL;
            clipped += clip;
            dark += (v < STATS_DARK_LEVEL);
            if (!clip && v >= AWB_MIN_LUMA && v <= AWB_MAX_LUMA &&
                abs(cu) + abs(cv) < AWB_MAX_CHROMA) {
                int bk = v * AWB_BUCKETS / 256;
                uint32_t w = awb_weight(t, triplets, row, height);
                bucket_u[bk] += w * (cu + 128);
                bucket_v[bk] += w * (cv + 128);
                bucket_n[bk] += w;
            }
        }
    }

    /* Focus score: RMS difference between horizontally adjacent luma pixels
     * over the central half of the frame, relative to its mean brightness,
     * so exposure changes do not read as focus changes. Every 8th row; only
     * the cache lines of the central columns are invalidated and read. */
    float focus = 0;
    const uint32_t t0 = triplets / 4, t1 = triplets * 3 / 4;
    uintptr_t c0 = ((uintptr_t)t0 * 3) & ~(uintptr_t)(line - 1);
    uintptr_t c1 = ((uintptr_t)t1 * 3 + 4 + line - 1) & ~(uintptr_t)(line - 1);
    uint64_t sq = 0, lsum = 0, pairs = 0;
    for (uint32_t row = height / 4; row < height * 3 / 4; row += 8) {
        const uint8_t *px = frame + (size_t)row * stride;
        if (esp_cache_msync((void *)(px + c0), c1 - c0, ESP_CACHE_MSYNC_FLAG_DIR_M2C) != ESP_OK) {
            break;
        }
        for (uint32_t t = t0; t < t1; t++) {
            int a = px[t * 3 + 1], b = px[t * 3 + 2], c = px[t * 3 + 4];  /* Y Y | (U/V) Y */
            sq += (uint32_t)((b - a) * (b - a) + (c - b) * (c - b));
            lsum += a + b;
            pairs += 2;
        }
    }
    if (pairs && lsum) {
        focus = 100.0f * sqrtf((float)sq / pairs) / ((float)lsum / pairs);
    }

    /* Brightest ~25 % of the near-neutral pixels (by centre-weighted count):
     * the likeliest whites, while enough of them to keep the estimate steady */
    uint32_t total = 0, n = 0, su = 0, sv = 0;
    for (int b = 0; b < AWB_BUCKETS; b++) {
        total += bucket_n[b];
    }
    for (int b = AWB_BUCKETS - 1; b >= 0 && n < total / 4 + 1; b--) {
        n  += bucket_n[b];
        su += bucket_u[b];
        sv += bucket_v[b];
    }
    portENTER_CRITICAL(&s_stats_mux);
    s_stats.clipped_pct = samples ? 100.0f * clipped / samples : 0;
    s_stats.dark_pct    = samples ? 100.0f * dark / samples : 0;
    s_stats.mean        = samples ? (float)sum / samples : 0;
    s_stats.neutral_n   = n;
    s_stats.neutral_u   = n ? (float)su / n : 128;
    s_stats.neutral_v   = n ? (float)sv / n : 128;
    s_stats.focus       = focus;
    if (focus > s_focus_best) {
        s_focus_best = focus;
    }
    s_stats.seq++;
    portEXIT_CRITICAL(&s_stats_mux);
}

/* -------------------------------------------------------------------------- */
/*  Focus overlay: "FOCUS x.x  BEST y.y" burnt into the video                  */
/* -------------------------------------------------------------------------- */

/* 5x7 glyphs, one byte per row, bit 4 = leftmost pixel */
static const struct { char c; uint8_t rows[7]; } s_font[] = {
    {'0', {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E}}, {'1', {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E}},
    {'2', {0x0E,0x11,0x01,0x02,0x04,0x08,0x1F}}, {'3', {0x1F,0x02,0x04,0x02,0x01,0x11,0x0E}},
    {'4', {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02}}, {'5', {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E}},
    {'6', {0x06,0x08,0x10,0x1E,0x11,0x11,0x0E}}, {'7', {0x1F,0x01,0x02,0x04,0x08,0x08,0x08}},
    {'8', {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}}, {'9', {0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C}},
    {'.', {0x00,0x00,0x00,0x00,0x00,0x0C,0x0C}}, {'F', {0x1F,0x10,0x10,0x1E,0x10,0x10,0x10}},
    {'O', {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E}}, {'C', {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E}},
    {'U', {0x11,0x11,0x11,0x11,0x11,0x11,0x0E}}, {'S', {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E}},
    {'B', {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E}}, {'E', {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F}},
    {'T', {0x1F,0x04,0x04,0x04,0x04,0x04,0x04}},
};

#define OVL_SCALE   4
#define OVL_X       32          /* top-left of the box, even so it starts on a triplet */
#define OVL_Y       32
#define OVL_PAD     8

static const uint8_t *glyph(char c)
{
    for (size_t i = 0; i < sizeof(s_font) / sizeof(s_font[0]); i++) {
        if (s_font[i].c == c) {
            return s_font[i].rows;
        }
    }
    return NULL;    /* space and anything else: blank */
}

/* Draw the text into a packed O_UYY_E_VYY frame (see sample_frame_stats):
 * white on black in luma, neutral chroma inside the box. The CPU edits the
 * buffer behind the cache, so each row's lines are invalidated first (so
 * bytes outside the box are not overwritten with stale cached data) and
 * written back afterwards for the H.264 encoder's DMA. */
static void draw_focus_overlay(uint8_t *frame, uint32_t width, uint32_t height)
{
    const uint32_t line = CONFIG_CACHE_L2_CACHE_LINE_SIZE;
    const uint32_t stride = width * 3 / 2;
    char text[32];
    float focus = s_stats.focus;
    snprintf(text, sizeof(text), "FOCUS %.1f  BEST %.1f", focus, s_focus_best);

    const int len = strlen(text);
    const uint32_t box_w = len * 6 * OVL_SCALE + 2 * OVL_PAD;
    const uint32_t box_h = 7 * OVL_SCALE + 2 * OVL_PAD;
    const uint32_t x0 = OVL_X, x1 = MIN(OVL_X + box_w, width) & ~1u;
    const uint32_t y1 = MIN(OVL_Y + box_h, height);
    const uint8_t black = s_limited_range ? 16 : 0, white = s_limited_range ? 235 : 255;
    uintptr_t c0 = ((uintptr_t)(x0 / 2) * 3) & ~(uintptr_t)(line - 1);
    uintptr_t c1 = ((uintptr_t)(x1 / 2) * 3 + line - 1) & ~(uintptr_t)(line - 1);
    c1 = MIN(c1, stride);

    for (uint32_t y = OVL_Y; y < y1; y++) {
        uint8_t *row = frame + (size_t)y * stride;
        if (esp_cache_msync(row + c0, c1 - c0, ESP_CACHE_MSYNC_FLAG_DIR_M2C) != ESP_OK) {
            return;
        }
        int gy = ((int)y - OVL_Y - OVL_PAD) / OVL_SCALE;           /* glyph row */
        bool text_row = (int)y >= OVL_Y + OVL_PAD && gy < 7;
        for (uint32_t x = x0; x < x1; x += 2) {
            uint8_t *t = row + (x / 2) * 3;                          /* [U|V] Y Y */
            t[0] = 128;
            for (int k = 0; k < 2; k++) {
                uint8_t v = black;
                int px = (int)(x + k) - OVL_X - OVL_PAD;
                if (text_row && px >= 0) {
                    int ch = px / (6 * OVL_SCALE), gx = (px / OVL_SCALE) % 6;
                    if (ch < len && gx < 5) {
                        const uint8_t *g = glyph(text[ch]);
                        if (g && (g[gy] & (0x10 >> gx))) {
                            v = white;
                        }
                    }
                }
                t[1 + k] = v;
            }
        }
        esp_cache_msync(row + c0, c1 - c0, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
    }
}

int camera_get_isp_fd(void)
{
    return s_isp_fd;
}

void camera_reset_focus_best(void)
{
    s_focus_best = 0;
}

void camera_set_focus_overlay(bool enable)
{
    s_focus_best = 0;       /* a fresh peak for each focusing session */
    s_focus_overlay = enable;
}

bool camera_get_focus_overlay(void)
{
    return s_focus_overlay;
}

static esp_err_t wb_apply(float red, float blue)
{
    if (s_isp_fd < 0) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_video_isp_wb_t wb = {
        .enable    = true,
        .red_gain  = MIN(MAX(red, WB_GAIN_MIN), WB_GAIN_MAX),
        .blue_gain = MIN(MAX(blue, WB_GAIN_MIN), WB_GAIN_MAX),
    };
    struct v4l2_ext_control ctrl = {
        .id   = V4L2_CID_USER_ESP_ISP_WB,
        .p_u8 = (uint8_t *)&wb,
        .size = sizeof(wb),
    };
    struct v4l2_ext_controls controls = {
        .ctrl_class = V4L2_CTRL_CLASS_USER,
        .count      = 1,
        .controls   = &ctrl,
    };
    if (ioctl(s_isp_fd, VIDIOC_S_EXT_CTRLS, &controls) != 0) {
        return ESP_FAIL;
    }
    s_wb_red  = wb.red_gain;
    s_wb_blue = wb.blue_gain;
    return ESP_OK;
}

/* White balance part of the auto loop: steer the red and blue gains until
 * the brightest near-neutral pixels come out neutral (U = V = 128). This
 * works on the final picture, so the CCM and gamma need no calibration.
 * Returns true if it changed the gains. Caller holds s_lock. */
static bool auto_wb_step(const frame_stats_t *st)
{
    if (st->neutral_n < AWB_MIN_PIXELS) {
        s_awb_state = "not enough neutral areas to judge";
        return false;
    }
    /* Aim for whites shifted by the warmth setting along the warm-light
     * direction (measured here under ~2700 K LEDs: U falls about as fast as
     * V rises): positive keeps some warmth, negative cools. */
    float warmth = s_wb_set.awb_warmth;
    float eu = st->neutral_u - (128.0f - warmth);           /* < 0: too yellow, add blue */
    float ev = st->neutral_v - (128.0f + 0.8f * warmth);    /* > 0: too red, cut red */
    if (fabsf(eu) < AWB_DEADBAND && fabsf(ev) < AWB_DEADBAND) {
        s_awb_state = "balanced";
        return false;
    }
    /* Proportional steps in log space, at most 8 % per check */
    float kb = MIN(MAX(expf(-0.3f * eu / 64.0f), 0.92f), 1.08f);
    float kr = MIN(MAX(expf(-0.3f * ev / 64.0f), 0.92f), 1.08f);
    float red = s_wb_red * kr, blue = s_wb_blue * kb;
    bool at_limit = red <= WB_GAIN_MIN || red >= WB_GAIN_MAX ||
                    blue <= WB_GAIN_MIN || blue >= WB_GAIN_MAX;
    float old_r = s_wb_red, old_b = s_wb_blue;
    if (wb_apply(red, blue) != ESP_OK) {
        s_awb_state = "cannot set ISP gains";
        return false;
    }
    s_awb_state = at_limit ? "at gain limit" : "adjusting";
    return s_wb_red != old_r || s_wb_blue != old_b;
}

static int main_fd(void)
{
    const cam_stream_state_t *st = &s_streams[CAM_STREAM_MAIN];
    return (s_stream_available[CAM_STREAM_MAIN] && st->fd >= 0) ? st->fd : -1;
}

/* Every auto_interval_ms: sample one frame and correct the white balance.
 * After a change it re-checks once the picture has settled (AUTO_SETTLE_MS)
 * rather than waiting a full interval, so a long interval only delays
 * noticing a change of light, not correcting it. */
static void camera_auto_task(void *arg)
{
    uint32_t wait_ms = AUTO_SETTLE_MS;
    for (;;) {
        /* Woken early by camera_set_wb_settings() */
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait_ms));
        if (main_fd() < 0) {
            wait_ms = AUTO_SETTLE_MS;
            continue;
        }

        /* Measurements (focus score, clipping, tint) keep running with
         * automation off, so the status and the focus overlay stay live;
         * only the adjustment below is skipped. */
        xSemaphoreTake(s_lock, portMAX_DELAY);
        wait_ms = s_wb_set.auto_enabled ? s_wb_set.auto_interval_ms : AUTO_OFF_POLL_MS;
        xSemaphoreGive(s_lock);

        /* Ask camera_dequeue_frame() to sample the next frame */
        uint32_t seq0 = s_stats.seq;
        s_stats_request = true;
        frame_stats_t st = { 0 };
        for (int i = 0; i < AUTO_SAMPLE_WAIT_MS / 20; i++) {
            vTaskDelay(pdMS_TO_TICKS(20));
            portENTER_CRITICAL(&s_stats_mux);
            st = s_stats;
            portEXIT_CRITICAL(&s_stats_mux);
            if (st.seq != seq0) {
                break;
            }
        }
        if (st.seq == seq0) {
            s_stats_request = false;
            continue;
        }

        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (s_wb_set.auto_enabled && auto_wb_step(&st)) {
            wait_ms = AUTO_SETTLE_MS;
        }
        xSemaphoreGive(s_lock);
    }
}

static void camera_wb_init(void)
{
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
    }
    wb_load(&s_wb_set);
    int fd = main_fd();
    if (fd < 0) {
        return;
    }
    if (s_isp_fd < 0) {
        s_isp_fd = open(ESP_VIDEO_ISP1_DEVICE_NAME, O_RDWR);
        if (s_isp_fd < 0) {
            ESP_LOGW(TAG, "Cannot open %s: white balance unavailable", ESP_VIDEO_ISP1_DEVICE_NAME);
        }
    }
    wb_apply(s_wb_set.wb_red_x100 / 100.0f, s_wb_set.wb_blue_x100 / 100.0f);
    if (!s_auto_task) {
        xTaskCreate(camera_auto_task, "cam_auto", 3072, NULL, 2, &s_auto_task);
    }
    ESP_LOGI(TAG, "White balance: automatic %s (start at red %.2f, blue %.2f)",
             s_wb_set.auto_enabled ? "on" : "off", s_wb_red, s_wb_blue);
}

esp_err_t camera_get_wb_settings(cam_wb_settings_t *out)
{
    if (!out || !s_lock) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_wb_set;
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

esp_err_t camera_sensor_reg(bool write, uint16_t addr, uint8_t *value)
{
    int fd = main_fd();
    if (!value || !s_lock || fd < 0) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    esp_err_t ret = sensor_reg_access(fd, write, addr, value);
    xSemaphoreGive(s_lock);
    if (write) {
        ESP_LOGW(TAG, "sensor register 0x%04x set to 0x%02x (not saved)", addr, *value);
    }
    return ret;
}

esp_err_t camera_set_wb_settings(const cam_wb_settings_t *settings, bool persist)
{
    if (!settings || !s_lock || main_fd() < 0) {
        return ESP_ERR_INVALID_STATE;
    }
    if (wb_validate(settings) != ESP_OK) {
        return ESP_ERR_INVALID_ARG;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!settings->auto_enabled) {
        wb_apply(settings->wb_red_x100 / 100.0f, settings->wb_blue_x100 / 100.0f);
        s_awb_state = "off";
    }
    s_wb_set = *settings;
    xSemaphoreGive(s_lock);
    if (s_auto_task) {
        xTaskNotifyGive(s_auto_task);   /* re-evaluate with the new settings now */
    }
    return persist ? wb_save(settings) : ESP_OK;
}

esp_err_t camera_reset_wb_settings(void)
{
    cam_wb_settings_t defaults;
    wb_defaults(&defaults);
    esp_err_t ret = camera_set_wb_settings(&defaults, false);
    if (ret == ESP_OK) {
        ret = wb_save(NULL);
    }
    return ret;
}

/* Line time of the SC2336 mode in use, from its native frame rate and VTS
 * as programmed at stream-on (set by camera_init(); 0 = unknown). */
static float s_sc2336_line_us;

/* Exposure and frame rate from the SC2336's registers ({0x3e00[3:0], 0x3e01,
 * 0x3e02[7:4]} = exposure in lines, 0x320e/f = VTS); gain from the driver's
 * gain table (V4L2 integer menu, values x1000), as the IPA reads it. Caller
 * holds s_lock. */
static void status_sc2336(int fd, cam_status_t *out)
{
    uint32_t lines = ((uint32_t)(reg_rd(fd, 0x3e00) & 0x0f) << 12) |
                     ((uint32_t)reg_rd(fd, 0x3e01) << 4) | (reg_rd(fd, 0x3e02) >> 4);
    uint32_t vts   = reg_rd16(fd, 0x320e);
    out->exposure_ms = lines * s_sc2336_line_us / 1000.0f;
    out->fps         = (s_sc2336_line_us > 0 && vts) ? 1e6f / (s_sc2336_line_us * vts) : 0.0f;

    struct v4l2_ext_control c = { .id = V4L2_CID_GAIN };
    struct v4l2_ext_controls cs = { .ctrl_class = V4L2_CTRL_CLASS_USER, .count = 1, .controls = &c };
    struct v4l2_querymenu cur = { .id = V4L2_CID_GAIN }, base = { .id = V4L2_CID_GAIN, .index = 0 };
    if (ioctl(fd, VIDIOC_G_EXT_CTRLS, &cs) == 0) {
        cur.index = c.value;
        if (ioctl(fd, VIDIOC_QUERYMENU, &cur) == 0 && ioctl(fd, VIDIOC_QUERYMENU, &base) == 0 &&
            base.value > 0) {
            out->gain = (float)cur.value / (float)base.value;
        }
    }
}

esp_err_t camera_get_status(cam_status_t *out)
{
    int fd = main_fd();
    if (!out || !s_lock || fd < 0) {
        return ESP_ERR_INVALID_STATE;
    }
    cam_status_t sensor = { 0 };
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_sensor->model == CAM_SENSOR_SC2336) {
        status_sc2336(fd, &sensor);
    }
    xSemaphoreGive(s_lock);

    frame_stats_t st;
    portENTER_CRITICAL(&s_stats_mux);
    st = s_stats;
    portEXIT_CRITICAL(&s_stats_mux);

    *out = (cam_status_t) {
        .exposure_ms     = sensor.exposure_ms,
        .gain            = sensor.gain,
        .fps             = sensor.fps,
        .clipped_pct     = st.clipped_pct,
        .dark_pct        = st.dark_pct,
        .mean_luma       = st.mean,
        .focus           = st.focus,
        .focus_best      = s_focus_best,
        .wb_red          = s_wb_red,
        .wb_blue         = s_wb_blue,
        .awb_state       = s_wb_set.auto_enabled ? s_awb_state : "off",
        .tint_u          = st.neutral_u - 128.0f,
        .tint_v          = st.neutral_v - 128.0f,
    };
    return ESP_OK;
}

/* -------------------------------------------------------------------------- */
/*  Public API                                                                 */
/* -------------------------------------------------------------------------- */

esp_err_t camera_init(void)
{
    for (int i = 0; i < CAM_STREAM_MAX; i++) {
        s_streams[i].fd = -1;
        s_stream_available[i] = false;
    }

    /* Initialise the esp_video subsystem (MIPI CSI sensor + ISP). Each
     * module's IPA JSON (main/cfg/<sensor>_custom.json) is embedded at build
     * time via CONFIG_CAMERA_<SENSOR>_CUSTOMIZED_IPA_JSON_CONFIGURATION_FILE
     * and picked by sensor name – no runtime file I/O required.
     *
     * The sensor's SCCB (I2C) shares the same physical bus as the ES8311
     * audio codec (I2C port 0, AUDIO_I2C_SCL_GPIO / AUDIO_I2C_SDA_GPIO).
     * If audio_init() has already created the I2C
     * master bus, reuse that handle (init_sccb=false) to avoid creating a
     * duplicate master bus on the same port. */
    esp_video_init_csi_config_t csi_cfg = {
        .sccb_config = {
            .freq = CONFIG_CAMERA_SCCB_FREQ,
        },
        .reset_pin = CONFIG_CAMERA_RESET_GPIO,
        .pwdn_pin  = CONFIG_CAMERA_PWDN_GPIO,
    };

    i2c_master_bus_handle_t i2c_bus = audio_i2c_bus_get();
    if (i2c_bus != NULL) {
        /* Reuse the I2C bus already created by audio_init(). */
        csi_cfg.sccb_config.init_sccb  = false;
        csi_cfg.sccb_config.i2c_handle = i2c_bus;
        ESP_LOGI(TAG, "Camera SCCB: reusing audio I2C bus handle");
    } else {
        /* Audio not initialised yet – create our own I2C master bus. */
        /* audio_init() uses I2C_NUM_0 — must match here. */
        csi_cfg.sccb_config.init_sccb              = true;
        csi_cfg.sccb_config.i2c_config.port    = I2C_NUM_0;
        csi_cfg.sccb_config.i2c_config.scl_pin = CONFIG_AUDIO_I2C_SCL_GPIO;
        csi_cfg.sccb_config.i2c_config.sda_pin = CONFIG_AUDIO_I2C_SDA_GPIO;
        ESP_LOGI(TAG, "Camera SCCB: creating I2C bus (SCL=%d SDA=%d)",
                 CONFIG_AUDIO_I2C_SCL_GPIO, CONFIG_AUDIO_I2C_SDA_GPIO);
    }

    const esp_video_init_config_t video_cfg = {
        .csi = &csi_cfg,
    };
    esp_err_t ret = esp_video_init(&video_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_video_init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /* esp_video's ISP pipeline forces its "ISP" tag to DEBUG when
     * CONFIG_LOG_MAXIMUM_LEVEL allows it, then dumps AE/AWB/histogram stats
     * every frame. That floods the UART and starves IDLE0 (task WDT). */
    esp_log_level_set("ISP", ESP_LOG_INFO);

    /* Open main stream – 1080p */
    ret = open_stream("/dev/video0",
                      CONFIG_VIDEO_MAIN_WIDTH, CONFIG_VIDEO_MAIN_HEIGHT,
                      CONFIG_VIDEO_MAIN_FPS,
                      &s_streams[CAM_STREAM_MAIN]);
    if (ret != ESP_OK) {
        return ret;
    }
    s_stream_available[CAM_STREAM_MAIN] = true;
    log_compiled_ipa_ccm_config(s_sensor->name);
    if (s_sensor->model == CAM_SENSOR_SC2336) {
        /* The mode runs at the output rate (15 fps, VTS 2400)
         * and its VTS is not changed afterwards, so line time =
         * 1 / (native fps x VTS) */
        const cam_stream_state_t *st = &s_streams[CAM_STREAM_MAIN];
        uint32_t vts = reg_rd16(st->fd, 0x320e);
        if (st->native_fps && vts) {
            s_sc2336_line_us = 1e6f / ((float)st->native_fps * vts);
            ESP_LOGI(TAG, "SC2336: %"PRIu32" fps mode, VTS %"PRIu32", line %.2f us",
                     st->native_fps, vts, s_sc2336_line_us);
        }
    }

    camera_wb_init();
    return ESP_OK;
}

esp_err_t camera_dequeue_frame(cam_stream_id_t stream, cam_frame_t *frame,
                                uint32_t timeout_ms)
{
    if (stream >= CAM_STREAM_MAX || !frame) {
        return ESP_ERR_INVALID_ARG;
    }
    cam_stream_state_t *st = &s_streams[stream];
    if (st->fd < 0 || !st->streaming) {
        return ESP_ERR_INVALID_STATE;
    }

    struct v4l2_buffer buf = {
        .type   = V4L2_BUF_TYPE_VIDEO_CAPTURE,
        .memory = V4L2_MEMORY_MMAP,
    };

    /* esp_video's select() does not wake when a frame becomes ready; it only
     * returns once the timeout expires, which capped capture at ~1/timeout fps.
     * Let DQBUF block on the driver's ready semaphore with its own timeout. */
    if (timeout_ms != st->dq_timeout_ms) {
        struct timeval tv = {
            .tv_sec  = timeout_ms / 1000,
            .tv_usec = (timeout_ms % 1000) * 1000,
        };
        if (timeout_ms == (uint32_t)portMAX_DELAY) {
            tv.tv_sec  = INT32_MAX;
            tv.tv_usec = 0;
        }
        if (ioctl(st->fd, VIDIOC_S_DQBUF_TIMEOUT, &tv) < 0) {
            return ESP_FAIL;
        }
        st->dq_timeout_ms = timeout_ms;
    }

    int64_t dq_start = esp_timer_get_time();
    if (ioctl(st->fd, VIDIOC_DQBUF, &buf) < 0) {
        /* The driver reports a timed-out wait as a plain failure; allow for
         * the wait being rounded down to whole RTOS ticks. */
        if (timeout_ms != (uint32_t)portMAX_DELAY &&
            esp_timer_get_time() - dq_start >= (int64_t)timeout_ms * 900) {
            return ESP_ERR_TIMEOUT;
        }
        return ESP_FAIL;
    }

    frame->data      = st->buf_ptrs[buf.index];
    frame->data_len  = buf.bytesused;
    frame->width     = st->width;
    frame->height    = st->height;
    frame->buf_index = buf.index;
    frame->stream    = stream;

    if (s_stats_request && stream == CAM_STREAM_MAIN) {
        sample_frame_stats(frame->data, frame->width, frame->height);
    }
    /* After sampling, so the overlay never feeds back into the statistics */
    if (s_focus_overlay && stream == CAM_STREAM_MAIN) {
        draw_focus_overlay(frame->data, frame->width, frame->height);
    }

    return ESP_OK;
}

esp_err_t camera_queue_frame(const cam_frame_t *frame)
{
    if (!frame || frame->stream >= CAM_STREAM_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    cam_stream_state_t *st = &s_streams[frame->stream];
    if (st->fd < 0) {
        return ESP_ERR_INVALID_STATE;
    }

    struct v4l2_buffer buf = {
        .type   = V4L2_BUF_TYPE_VIDEO_CAPTURE,
        .memory = V4L2_MEMORY_MMAP,
        .index  = frame->buf_index,
    };
    if (ioctl(st->fd, VIDIOC_QBUF, &buf) < 0) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t camera_query_controls(cam_control_t *controls, uint32_t *count)
{
    if (!count) {
        return ESP_ERR_INVALID_ARG;
    }

    /* Use main stream fd for querying controls */
    int fd = s_streams[CAM_STREAM_MAIN].fd;
    if (fd < 0) {
        *count = 0;
        return ESP_ERR_INVALID_STATE;
    }

    uint32_t found = 0;
    for (size_t i = 0; i < NUM_KNOWN_CONTROLS; i++) {
        struct v4l2_queryctrl qc = {
            .id = s_known_controls[i],
        };
        if (ioctl(fd, VIDIOC_QUERYCTRL, &qc) < 0) {
            continue; /* Control not supported */
        }
        if (qc.flags & V4L2_CTRL_FLAG_DISABLED) {
            continue;
        }
        if (controls && found < *count) {
            struct v4l2_control vc = {.id = s_known_controls[i]};
            ioctl(fd, VIDIOC_G_CTRL, &vc);
            controls[found].id          = qc.id;
            controls[found].min         = qc.minimum;
            controls[found].max         = qc.maximum;
            controls[found].step        = qc.step;
            controls[found].default_val = qc.default_value;
            controls[found].current_val = vc.value;
            controls[found].type        = qc.type;
            strlcpy(controls[found].name, (char *)qc.name,
                    sizeof(controls[found].name));
        }
        found++;
    }

    /* Also enumerate extended / private controls */
    struct v4l2_queryctrl qc = {.id = V4L2_CTRL_FLAG_NEXT_CTRL};
    while (ioctl(fd, VIDIOC_QUERYCTRL, &qc) == 0) {
        if (!(qc.flags & V4L2_CTRL_FLAG_DISABLED)) {
            /* Avoid duplicating already-enumerated controls */
            bool is_known = false;
            for (size_t k = 0; k < NUM_KNOWN_CONTROLS; k++) {
                if (s_known_controls[k] == qc.id) {
                    is_known = true;
                    break;
                }
            }
            if (!is_known) {
                if (controls && found < *count) {
                    struct v4l2_control vc = {.id = qc.id};
                    ioctl(fd, VIDIOC_G_CTRL, &vc);
                    controls[found].id          = qc.id;
                    controls[found].min         = qc.minimum;
                    controls[found].max         = qc.maximum;
                    controls[found].step        = qc.step;
                    controls[found].default_val = qc.default_value;
                    controls[found].current_val = vc.value;
                    controls[found].type        = qc.type;
                    strlcpy(controls[found].name, (char *)qc.name,
                            sizeof(controls[found].name));
                }
                found++;
            }
        }
        qc.id |= V4L2_CTRL_FLAG_NEXT_CTRL;
    }

    *count = found;
    return ESP_OK;
}

esp_err_t camera_get_control(uint32_t ctrl_id, int32_t *value)
{
    if (!value) {
        return ESP_ERR_INVALID_ARG;
    }
    int fd = s_streams[CAM_STREAM_MAIN].fd;
    if (fd < 0) {
        return ESP_ERR_INVALID_STATE;
    }
    struct v4l2_control vc = {.id = ctrl_id};
    if (ioctl(fd, VIDIOC_G_CTRL, &vc) < 0) {
        return ESP_ERR_NOT_FOUND;
    }
    *value = vc.value;
    return ESP_OK;
}

esp_err_t camera_set_control(uint32_t ctrl_id, int32_t value)
{
    int fd = s_streams[CAM_STREAM_MAIN].fd;
    if (fd < 0) {
        return ESP_ERR_INVALID_STATE;
    }
    struct v4l2_control vc = {
        .id    = ctrl_id,
        .value = value,
    };
    if (ioctl(fd, VIDIOC_S_CTRL, &vc) < 0) {
        return ESP_ERR_INVALID_ARG;
    }
    return ESP_OK;
}

void camera_deinit(void)
{
    for (int s = 0; s < CAM_STREAM_MAX; s++) {
        cam_stream_state_t *st = &s_streams[s];
        if (st->fd >= 0) {
            enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            ioctl(st->fd, VIDIOC_STREAMOFF, &type);
            for (int i = 0; i < CAM_NUM_BUFS; i++) {
                if (st->buf_ptrs[i] && st->buf_ptrs[i] != MAP_FAILED) {
                    munmap(st->buf_ptrs[i], st->buf_lens[i]);
                }
            }
            close(st->fd);
            st->fd        = -1;
            st->streaming = false;
        }
        s_stream_available[s] = false;
    }

    esp_video_deinit();
}

bool camera_stream_is_available(cam_stream_id_t stream)
{
    if (stream >= CAM_STREAM_MAX) {
        return false;
    }
    return s_stream_available[stream];
}

esp_err_t camera_stream_get_resolution(cam_stream_id_t stream,
                                        uint32_t *width, uint32_t *height)
{
    if (stream >= CAM_STREAM_MAX || !width || !height) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_stream_available[stream]) {
        return ESP_ERR_INVALID_STATE;
    }
    *width  = s_streams[stream].width;
    *height = s_streams[stream].height;
    return ESP_OK;
}
