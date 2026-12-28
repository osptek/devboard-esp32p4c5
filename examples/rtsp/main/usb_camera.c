/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/**
 * @file usb_camera.c
 * @brief USB (UVC) camera relayed as a second RTSP stream.
 *
 * Uses Espressif's usb_host_uvc driver directly. (esp_video's UVC video
 * device does not build against IDF v5.5 - it sets usb_host_config_t's
 * peripheral_map - and leaves the UVC stream open after an unplug.)
 *
 * Life cycle, run by usb_cam_task:
 *   WAITING      no camera; nothing else is affected. The UVC driver reports
 *                UVC_HOST_DRIVER_EVENT_DEVICE_CONNECTED when one enumerates.
 *   CONNECTING   read the device's identity and frame list, pick an H.264
 *                mode (requested size, else the largest not wider), open and
 *                start the stream.
 *   STREAMING    frames arrive in frame_cb and are relayed unmodified: the
 *                camera already encodes H.264, so the P4's encoder is unused.
 *   UNSUPPORTED  connected but no H.264 mode; waits for an unplug.
 *   ERROR        the stream failed to open, or stopped delivering frames for
 *                USB_CAM_STALL_MS; the stream is closed and retried.
 * An unplug (UVC_HOST_DEVICE_DISCONNECTED) closes the stream, takes the RTSP
 * path offline (viewers are disconnected, DESCRIBE answers 503) and returns
 * to WAITING.
 */
#include "usb_camera.h"
#include "rtsp_server.h"
#include "sdkconfig.h"

#if CONFIG_USB_CAMERA_ENABLE

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "usb/usb_host.h"
#include "usb/uvc_host.h"
#include "esp_system.h"

#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <inttypes.h>
#include <sys/param.h>

static const char *TAG = "usb_cam";

#define USB_HOST_TASK_PRIO      15      /* USB events must be serviced promptly */
#define UVC_DRIVER_TASK_PRIO    14
#define USB_CAM_TASK_PRIO       5
#define USB_CAM_FRAME_BUFFERS   3
#define USB_CAM_FRAME_SIZE      (1024 * 1024)  /* largest H.264 frame accepted (IDR at 1080p ~150-400 KB) */
/* One microframe's payload per isochronous transfer (3072 bytes for the
 * GUV3100; the driver rounds up to the camera's MPS x transactions), so
 * buffering comes from the number of transfers: 12 x 125 us = 1.5 ms of slack
 * (36 KB internal DMA RAM). With 4 the driver logged "missed EoF".
 * Larger transfers buy slack for memory. */
#define USB_CAM_URBS            12
#define USB_CAM_URB_SIZE        3072
#define USB_CAM_STALL_MS        5000    /* no frames for this long while streaming: reopen */
#define USB_CAM_RETRY_MS        3000    /* wait before retrying a failed open */
#define USB_CAM_SETTLE_MS       4000    /* wait after plug-in before streaming */
#define USB_CAM_STATS_MS        5000
/* Opens failing this many times in a row mean the camera has stopped
 * answering (it NAKs even control requests); only a port reset (re-
 * enumeration) gets it back. At most once per USB_CAM_PORT_RESET_GAP_MS. */
#define USB_CAM_PORT_RESET_FAILS 3
#define USB_CAM_PORT_RESET_GAP_MS 60000

typedef enum {
    EV_CONNECTED,
    EV_DISCONNECTED,
    EV_SET_CTRL,        /* send a control value to the camera */
    EV_RESET_CTRLS,     /* put the camera's defaults back */
} usb_cam_event_type_t;

typedef struct {
    usb_cam_event_type_t type;
    uint8_t  dev_addr;
    uint8_t  stream_index;
    size_t   frame_info_num;
    uvc_host_stream_hdl_t stream;
    usb_camera_ctrl_id_t ctrl;          /* EV_SET_CTRL */
    int32_t  value;
} usb_cam_event_t;

static QueueHandle_t          s_events;
static QueueHandle_t          s_frame_q;       /* frames waiting for usb_relay_task */
static SemaphoreHandle_t      s_relay_lock;    /* relaying vs closing the stream */
static uvc_host_stream_hdl_t  s_stream;
static usb_host_client_handle_t s_client;      /* only to read device strings */
static portMUX_TYPE           s_status_mux = portMUX_INITIALIZER_UNLOCKED;
static usb_camera_status_t    s_status = { .state = USB_CAMERA_DISABLED };

/* Frame relay state, touched only from frame_cb (UVC driver task) and
 * reset by the manager task while no stream is open. */
static uint32_t s_frame_ticks = 90000 / 15;   /* 90 kHz ticks per frame */
static uint64_t s_grid_ticks;
static int64_t  s_clock_start_us;
static volatile uint32_t s_last_frame_ms;    /* 32-bit: read by the manager task without tearing */
static volatile uint32_t s_last_idr_ms;      /* last keyframe relayed (0 = none on this stream) */
static int64_t  s_last_idr_us;
static uint32_t s_win_frames, s_win_bytes;

/* Lost-data counters: running totals written only from the UVC driver task
 * (stream event and frame callbacks), read by the manager task for the stats
 * line, which prints the change since the last line. The transfer errors need
 * usb_host_uvc_errors.patch: the stock driver never reports them. */
typedef struct {
    uint32_t usb_err;     /* packet failed on the bus */
    uint32_t skipped;     /* isochronous packet skipped or timed out */
    uint32_t bad_hdr;     /* non-empty packet without a valid UVC payload header */
    uint32_t empty_mid;   /* empty packet inside a frame: the driver discards that frame */
    uint32_t cam_err;     /* camera flagged an error in the payload header */
    uint32_t missed_eof;  /* a new frame began before the last one ended */
    uint32_t corrupt;     /* frame dropped by the driver after any error above */
    uint32_t no_buf;      /* frame dropped: no free frame buffer */
    uint32_t too_big;     /* frame dropped: larger than the frame buffer */
    uint32_t relay_full;  /* frame dropped: relay queue full */
} usb_loss_t;
static volatile usb_loss_t s_loss;
static uint8_t  s_sps[64], s_pps[32];
static size_t   s_sps_len, s_pps_len;

/* Image controls. The descriptor fields are written on connect, the rest by
 * the manager task; s_ctrls is read by the web server under s_status_mux. */
static uint8_t  s_vc_if;                     /* VideoControl interface number */
static uint8_t  s_pu_id;                     /* processing unit ID (0: none) */
static uint32_t s_pu_bm;                     /* its bmControls */
#define USB_CAM_MAX_XU 4
static struct {
    uint8_t id;
    uint8_t guid[16];                        /* as in the descriptor (little-endian fields) */
    uint8_t bm[8];                           /* bmControls, first 8 bytes */
    uint8_t bm_size;
} s_xu[USB_CAM_MAX_XU];
static int  s_xu_count;
static bool s_xu_probed;                     /* extension units probed for this plug-in */
static uint8_t s_idr_unit;                   /* unit with a UVCX picture type control, 0 = none (xu_probe) */
/* Where the camera task is, for the hang watchdog (usb_relay_task). The
 * deepest step that blocks wins: each sets it on entry. */
typedef enum {
    STAGE_LOOP, STAGE_EVENTS, STAGE_PRESENT, STAGE_RELAY_LOCK, STAGE_STREAM_STOP,
    STAGE_STREAM_CLOSE, STAGE_OFFLINE, STAGE_CTRL, STAGE_CTRL_RELEASE, STAGE_FORMATS,
    STAGE_OPEN, STAGE_PROBE, STAGE_IDR, STAGE_EVLOG, STAGE_PORT_RESET, STAGE_COUNT,
} cam_stage_t;
static const char *const s_stage_names[STAGE_COUNT] = {
    "loop", "client_events", "device_present", "relay_lock", "stream_stop",
    "stream_close", "rtsp_offline", "ctrl_request", "ctrl_release", "read_formats",
    "stream_open", "ctrl_probe", "keyframe_request", "evlog", "port_reset",
};
static volatile uint8_t  s_stage;
static volatile uint32_t s_beat_ms;          /* camera task loop heartbeat, 0 = not started */
#define STAGE(s) (s_stage = (s))
static bool s_port_down;                     /* port powered off by close_uvc(); camera task only */

static usb_camera_ctrl_t s_ctrls[USB_CAMERA_CTRL_COUNT];
static uint8_t  s_ctrl_info[USB_CAMERA_CTRL_COUNT];   /* GET_INFO bits */
static uint8_t  s_saved_mask;                /* controls with a saved value */
static int32_t  s_saved_val[USB_CAMERA_CTRL_COUNT];

static void set_state(usb_camera_state_t state)
{
    portENTER_CRITICAL(&s_status_mux);
    s_status.state = state;
    portEXIT_CRITICAL(&s_status_mux);
}

const char *usb_camera_state_name(usb_camera_state_t state)
{
    switch (state) {
    case USB_CAMERA_DISABLED:    return "disabled";
    case USB_CAMERA_WAITING:     return "no camera connected";
    case USB_CAMERA_CONNECTING:  return "connecting";
    case USB_CAMERA_STREAMING:   return "streaming";
    case USB_CAMERA_UNSUPPORTED: return "connected, but offers no H.264";
    case USB_CAMERA_ERROR:       return "error, retrying";
    }
    return "?";
}

const char *usb_camera_stage_name(int32_t stage)
{
    return stage >= 0 && stage < STAGE_COUNT ? s_stage_names[stage] : "?";
}

void usb_camera_get_task_state(int32_t *stage, uint32_t *idle_ms)
{
    uint32_t beat = s_beat_ms;
    *stage = s_stage;
    int32_t idle = beat ? (int32_t)((uint32_t)(esp_timer_get_time() / 1000) - beat) : 0;
    *idle_ms = idle > 0 ? (uint32_t)idle : 0;
}

void usb_camera_get_status(usb_camera_status_t *out)
{
    portENTER_CRITICAL(&s_status_mux);
    *out = s_status;
    portEXIT_CRITICAL(&s_status_mux);
}

/* -------------------------------------------------------------------------- */
/*  Callbacks                                                                  */
/* -------------------------------------------------------------------------- */

static void uvc_driver_event_cb(const uvc_host_driver_event_data_t *event, void *ctx)
{
    if (event->type == UVC_HOST_DRIVER_EVENT_DEVICE_CONNECTED) {
        usb_cam_event_t ev = {
            .type           = EV_CONNECTED,
            .dev_addr       = event->device_connected.dev_addr,
            .stream_index   = event->device_connected.uvc_stream_index,
            .frame_info_num = event->device_connected.frame_info_num,
        };
        xQueueSend(s_events, &ev, 0);
    }
}

static void uvc_stream_event_cb(const uvc_host_stream_event_data_t *event, void *ctx)
{
    switch (event->type) {
    case UVC_HOST_DEVICE_DISCONNECTED: {
        usb_cam_event_t ev = {
            .type   = EV_DISCONNECTED,
            .stream = event->device_disconnected.stream_hdl,
        };
        xQueueSend(s_events, &ev, 0);
        break;
    }
    case UVC_HOST_TRANSFER_ERROR:
        switch (event->transfer_error.error) {
        case ESP_ERR_TIMEOUT:          s_loss.skipped++;    break;
        case ESP_ERR_INVALID_RESPONSE: s_loss.bad_hdr++;    break;
        case ESP_ERR_INVALID_CRC:      s_loss.cam_err++;    break;
        case ESP_ERR_INVALID_STATE:    s_loss.missed_eof++; break;
        case ESP_ERR_NOT_FINISHED:     s_loss.empty_mid++;  break;
        case ESP_ERR_INVALID_ARG:      s_loss.corrupt++;    break;
        default:                       s_loss.usb_err++;    break;
        }
        break;
    case UVC_HOST_FRAME_BUFFER_OVERFLOW:
        s_loss.too_big++;
        ESP_LOGW(TAG, "frame larger than %d KB dropped", USB_CAM_FRAME_SIZE / 1024);
        break;
    case UVC_HOST_FRAME_BUFFER_UNDERFLOW:
        s_loss.no_buf++;
        ESP_LOGD(TAG, "no free frame buffer; frame dropped");
        break;
    default:
        break;
    }
}

/* Scan an Annex-B H.264 access unit: keyframe?, and refresh SPS/PPS. */
static bool scan_access_unit(const uint8_t *buf, size_t len, bool *spspps_changed)
{
    bool idr = false;
    size_t i = 0;
    while (i + 3 < len) {
        if (buf[i] != 0 || buf[i + 1] != 0 || (buf[i + 2] != 1 && !(buf[i + 2] == 0 && buf[i + 3] == 1))) {
            i++;
            continue;
        }
        i += (buf[i + 2] == 1) ? 3 : 4;
        size_t start = i;
        while (i + 2 < len && !(buf[i] == 0 && buf[i + 1] == 0 && (buf[i + 2] == 1 || buf[i + 2] == 0))) {
            i++;
        }
        size_t end = (i + 2 < len) ? i : len;
        if (end <= start) {
            continue;
        }
        uint8_t type = buf[start] & 0x1f;
        size_t nal_len = end - start;
        if (type == 5) {
            idr = true;
        } else if (type == 7 && nal_len <= sizeof(s_sps) &&
                   (nal_len != s_sps_len || memcmp(s_sps, buf + start, nal_len) != 0)) {
            memcpy(s_sps, buf + start, nal_len);
            s_sps_len = nal_len;
            *spspps_changed = true;
        } else if (type == 8 && nal_len <= sizeof(s_pps) &&
                   (nal_len != s_pps_len || memcmp(s_pps, buf + start, nal_len) != 0)) {
            memcpy(s_pps, buf + start, nal_len);
            s_pps_len = nal_len;
            *spspps_changed = true;
        }
        i = end;
    }
    return idr;
}

/* Frame grid timestamp: nearest whole number of frame periods to elapsed
 * real time, at least one more than the last, never back (Frigate). */
static uint32_t next_pts(int64_t now_us)
{
    if (s_clock_start_us == 0) {
        s_clock_start_us = now_us;
        s_grid_ticks = 0;
    } else {
        uint64_t real = (uint64_t)(now_us - s_clock_start_us) * 9 / 100;
        uint64_t steps = 1;
        if (real > s_grid_ticks) {
            steps = (real - s_grid_ticks + s_frame_ticks / 2) / s_frame_ticks;
            steps = steps ? steps : 1;
        }
        s_grid_ticks += steps * s_frame_ticks;
    }
    return (uint32_t)s_grid_ticks;
}

/* Runs in the UVC driver task, which also recycles the isochronous
 * transfers: only queue the frame here. Relaying it in this task (SPS scan,
 * PSRAM copy, waiting on the RTSP mutex) stalled transfer recycling and the
 * driver lost packets ("missed EoF"). */
static bool uvc_frame_cb(const uvc_host_frame_t *frame, void *ctx)
{
    if (frame->data_len == 0) {
        return true;    /* nothing to relay */
    }
    if (xQueueSend(s_frame_q, &frame, 0) != pdTRUE) {
        s_loss.relay_full++;
        return true;    /* relay backlogged: drop it */
    }
    return false;       /* usb_relay_task returns it with uvc_host_frame_return() */
}

/* Relay one frame to RTSP. Called from usb_relay_task with s_relay_lock held. */
static void relay_frame(const uvc_host_frame_t *frame)
{
    int64_t now = esp_timer_get_time();
    bool changed = false;
    bool idr = scan_access_unit(frame->data, frame->data_len, &changed);
    if (changed && s_sps_len && s_pps_len) {
        rtsp_server_set_stream_spspps(CAM_STREAM_USB, s_sps, s_sps_len, s_pps, s_pps_len);
    }

    h264_frame_t f = {
        .data        = frame->data,
        .data_len    = frame->data_len,
        .is_keyframe = idr,
        .pts         = next_pts(now),
    };
    rtsp_server_submit_h264_frame(CAM_STREAM_USB, &f);

    if (idr) {
        if (s_last_idr_us) {
            float interval = (now - s_last_idr_us) / 1e6f;
            portENTER_CRITICAL(&s_status_mux);
            s_status.keyframe_interval_s = interval;
            portEXIT_CRITICAL(&s_status_mux);
        }
        s_last_idr_us = now;
        s_last_idr_ms = (uint32_t)(now / 1000);
    }
    s_last_frame_ms = (uint32_t)(now / 1000);
    s_win_frames++;
    s_win_bytes += frame->data_len;
    portENTER_CRITICAL(&s_status_mux);
    s_status.frames++;
    portEXIT_CRITICAL(&s_status_mux);
}

static void evlog_add(usb_camera_event_kind_t kind, int32_t code);

/* Hang watchdog, run from usb_relay_task. After the camera stopped answering,
 * the camera task was found blocked for hours inside the stall clean-up, with
 * the camera never reopened. Nothing short of a restart frees a task stuck on
 * a lock, so record where it is (the event history survives the restart) and
 * restart. Uses esp_restart(): the OTA restart guard makes it a chip reset. */
static void hang_check(void)
{
#if CONFIG_USB_CAMERA_HANG_RESTART_S > 0
    uint32_t beat = s_beat_ms;
    if (!beat) {
        return;
    }
    /* Signed: the beat may be 1 ms ahead of now (it is stored with bit 0 set) */
    int32_t idle = (int32_t)((uint32_t)(esp_timer_get_time() / 1000) - beat);
    if (idle < CONFIG_USB_CAMERA_HANG_RESTART_S * 1000) {
        return;
    }
    uint8_t stage = s_stage;
    ESP_LOGE(TAG, "camera task stuck for %"PRId32" s in %s; restarting the board",
             idle / 1000, usb_camera_stage_name(stage));
    if (stage != STAGE_EVLOG) {          /* the stuck task may hold the event log */
        evlog_add(USB_CAMERA_EV_HUNG, stage);
    }
    vTaskDelay(pdMS_TO_TICKS(200));      /* let the log line reach /api/log readers */
    esp_restart();
#endif
}

static void usb_relay_task(void *arg)
{
    for (;;) {
        uvc_host_frame_t *frame;
        if (xQueueReceive(s_frame_q, &frame, pdMS_TO_TICKS(1000)) != pdTRUE) {
            hang_check();
            continue;
        }
        hang_check();
        xSemaphoreTake(s_relay_lock, portMAX_DELAY);
        if (s_stream) {
            relay_frame(frame);
            uvc_host_frame_return(s_stream, frame);
        }
        xSemaphoreGive(s_relay_lock);
    }
}

/* Lost-data counts since the last call, as text for the log. Manager task only. */
static void loss_format(char *buf, size_t size)
{
    static usb_loss_t last;
    usb_loss_t now;
    memcpy(&now, (const void *)&s_loss, sizeof(now));
    snprintf(buf, size,
             "xfer: usb_err=%"PRIu32" skipped=%"PRIu32" bad_hdr=%"PRIu32" empty_mid=%"PRIu32
             " cam_err=%"PRIu32" missed_eof=%"PRIu32
             " dropped: corrupt=%"PRIu32" no_buf=%"PRIu32" too_big=%"PRIu32" relay=%"PRIu32,
             now.usb_err - last.usb_err, now.skipped - last.skipped, now.bad_hdr - last.bad_hdr,
             now.empty_mid - last.empty_mid, now.cam_err - last.cam_err, now.missed_eof - last.missed_eof,
             now.corrupt - last.corrupt, now.no_buf - last.no_buf, now.too_big - last.too_big, now.relay_full - last.relay_full);
    last = now;
}

/* Close the UVC stream: frames still queued for relay go back to the driver
 * first. stop = false when the driver already stopped it (unplug). */
static void close_uvc(bool stop)
{
    STAGE(STAGE_RELAY_LOCK);
    xSemaphoreTake(s_relay_lock, portMAX_DELAY);
    if (s_stream) {
        uvc_host_frame_t *frame;
        while (xQueueReceive(s_frame_q, &frame, 0) == pdTRUE) {
            uvc_host_frame_return(s_stream, frame);
        }
        if (stop) {
            STAGE(STAGE_STREAM_STOP);
            uvc_host_stream_stop(s_stream);
        }
        STAGE(STAGE_STREAM_CLOSE);
        esp_err_t err = uvc_host_stream_close(s_stream);
        if (err != ESP_OK) {
            /* Transfers still in flight on a wedged camera: the driver keeps
             * the stream (its close no longer halts the endpoint, which
             * waited forever on such a camera). Taking the port down retires
             * them; close again, and the main loop powers the port back on
             * once the camera is freed, so it enumerates afresh. A stream left
             * open would hold the camera "present" for good. */
            ESP_LOGW(TAG, "UVC stream close failed (%s); taking the USB port down to free it",
                     esp_err_to_name(err));
            evlog_add(USB_CAMERA_EV_PORT_RESET, 0);
            STAGE(STAGE_PORT_RESET);
            if (usb_host_lib_set_root_port_power(false) == ESP_OK) {
                s_port_down = true;
            }
            for (int i = 0; err != ESP_OK && i < 30; i++) {
                vTaskDelay(pdMS_TO_TICKS(100));
                while (xQueueReceive(s_frame_q, &frame, 0) == pdTRUE) {
                    uvc_host_frame_return(s_stream, frame);
                }
                STAGE(STAGE_STREAM_CLOSE);
                err = uvc_host_stream_close(s_stream);
            }
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "UVC stream close failed again (%s): the camera stays held open",
                         esp_err_to_name(err));
            }
        }
        s_stream = NULL;
    }
    xSemaphoreGive(s_relay_lock);
}

/* -------------------------------------------------------------------------- */
/*  Manager                                                                    */
/* -------------------------------------------------------------------------- */

static bool device_present(uint8_t dev_addr)
{
    STAGE(STAGE_PRESENT);
    uint8_t list[8];
    int num = 0;
    if (usb_host_device_addr_list_fill(sizeof(list), list, &num) != ESP_OK) {
        return true;    /* cannot tell; assume still there */
    }
    for (int i = 0; i < num; i++) {
        if (list[i] != dev_addr) {
            continue;
        }
        /* The host library keeps a disconnected device in this list until
         * every handle to it is closed; opening it then fails with
         * ESP_ERR_INVALID_STATE. Count that as gone, so that the cleanup
         * closes our handles and the camera can enumerate afresh. */
        usb_device_handle_t dev;
        esp_err_t err = s_client ? usb_host_device_open(s_client, dev_addr, &dev) : ESP_OK;
        if (err == ESP_OK) {
            if (s_client) {
                usb_host_device_close(s_client, dev);
            }
            return true;
        }
        return err != ESP_ERR_INVALID_STATE;
    }
    return false;
}

/* UVC 1.5 control bitmaps, bit n = name[n] (tables 3-6 and 3-8) */
static const char *const CT_CONTROLS[] = {
    "scanning mode", "AE mode", "AE priority", "exposure time (abs)",
    "exposure time (rel)", "focus (abs)", "focus (rel)", "iris (abs)",
    "iris (rel)", "zoom (abs)", "zoom (rel)", "pan/tilt (abs)",
    "pan/tilt (rel)", "roll (abs)", "roll (rel)", NULL, NULL, "focus auto",
    "privacy", "focus simple", "window", "region of interest",
};
static const char *const PU_CONTROLS[] = {
    "brightness", "contrast", "hue", "saturation", "sharpness", "gamma",
    "WB temperature", "WB component", "backlight compensation", "gain",
    "power line frequency", "hue auto", "WB temperature auto",
    "WB component auto", "digital multiplier", "digital multiplier limit",
    "analog video standard", "analog video lock", "contrast auto",
};

/* Log one unit's control bitmap with the names of the bits set */
static void log_controls(const char *unit, uint8_t id, const uint8_t *bm, int size,
                         const char *const *names, int n_names)
{
    char list[384];
    int len = 0;
    list[0] = '\0';
    for (int bit = 0; bit < size * 8; bit++) {
        if (!(bm[bit / 8] & (1 << (bit % 8)))) {
            continue;
        }
        const char *name = bit < n_names ? names[bit] : NULL;
        if (len < (int)sizeof(list)) {
            len += name ? snprintf(list + len, sizeof(list) - len, "%s%s", len ? ", " : "", name)
                        : snprintf(list + len, sizeof(list) - len, "%sbit %d", len ? ", " : "", bit);
        }
    }
    char hex[16] = "";
    for (int i = 0; i < size && i < 7; i++) {
        snprintf(hex + i * 2, sizeof(hex) - i * 2, "%02x", bm[size - 1 - i]);
    }
    ESP_LOGI(TAG, "%s %u controls 0x%s: %s", unit, id, hex, len ? list : "none");
}

/* Walk the VideoControl interface's class-specific descriptors and log the
 * controls each camera terminal, processing unit and extension unit offers. */
static void log_video_controls(usb_device_handle_t dev)
{
    const usb_config_desc_t *cfg;
    if (usb_host_get_active_config_descriptor(dev, &cfg) != ESP_OK) {
        return;
    }
    const uint8_t *p = (const uint8_t *)cfg, *end = p + cfg->wTotalLength;
    bool in_vc = false;
    s_pu_id = 0;
    s_pu_bm = 0;
    s_xu_count = 0;
    s_xu_probed = false;
    s_idr_unit = 0;
    for (; p + 2 <= end && p[0] >= 2 && p + p[0] <= end; p += p[0]) {
        uint8_t len = p[0], type = p[1];
        if (type == USB_B_DESCRIPTOR_TYPE_INTERFACE && len >= 9) {
            in_vc = p[5] == 0x0e && p[6] == 0x01;    /* video class, VideoControl */
            if (in_vc) {
                s_vc_if = p[2];
            }
            continue;
        }
        if (!in_vc || type != 0x24 || len < 3) {     /* CS_INTERFACE */
            continue;
        }
        uint8_t subtype = p[2];
        if (subtype == 0x02 && len >= 15 && (p[4] | p[5] << 8) == 0x0201) {
            /* Camera terminal: bControlSize at 14, bmControls at 15 */
            int size = MIN(p[14], len - 15);
            log_controls("camera terminal", p[3], p + 15, size,
                         CT_CONTROLS, sizeof(CT_CONTROLS) / sizeof(CT_CONTROLS[0]));
        } else if (subtype == 0x05 && len >= 8) {
            /* Processing unit: bControlSize at 7, bmControls at 8 */
            int size = MIN(p[7], len - 8);
            s_pu_id = p[3];
            s_pu_bm = 0;
            for (int i = 0; i < size && i < 4; i++) {
                s_pu_bm |= (uint32_t)p[8 + i] << (8 * i);
            }
            log_controls("processing unit", p[3], p + 8, size,
                         PU_CONTROLS, sizeof(PU_CONTROLS) / sizeof(PU_CONTROLS[0]));
        } else if (subtype == 0x06 && len >= 24) {
            /* Extension unit: GUID at 4, bNrInPins at 21, bControlSize after the pins */
            const uint8_t *g = p + 4;
            int ctl = 22 + p[21];
            int size = ctl < len ? MIN(p[ctl], len - ctl - 1) : 0;
            int count = 0;
            for (int i = 0; i < size; i++) {
                count += __builtin_popcount(p[ctl + 1 + i]);
            }
            if (s_xu_count < USB_CAM_MAX_XU) {
                s_xu[s_xu_count].id = p[3];
                memcpy(s_xu[s_xu_count].guid, g, 16);
                s_xu[s_xu_count].bm_size = MIN(size, (int)sizeof(s_xu[0].bm));
                memcpy(s_xu[s_xu_count].bm, p + ctl + 1, s_xu[s_xu_count].bm_size);
                s_xu_count++;
            }
            ESP_LOGI(TAG, "extension unit %u: %d vendor controls, GUID "
                     "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
                     p[3], count, g[3], g[2], g[1], g[0], g[5], g[4], g[7], g[6],
                     g[8], g[9], g[10], g[11], g[12], g[13], g[14], g[15]);
        }
    }
}

static bool s_desc_dumped;  /* full descriptor dump printed for this plug-in */

/* -------------------------------------------------------------------------- */
/*  Image controls (UVC processing unit requests)                             */
/* -------------------------------------------------------------------------- */

#include "nvs.h"

#define CTRL_NVS_NAMESPACE  "usb_cam"
#define CTRL_NVS_KEY        "ctrls"
#define CTRL_NVS_VERSION    1

/* UVC request codes (UVC 1.5 table A-8) */
#define UVC_SET_CUR   0x01
#define UVC_GET_CUR   0x81
#define UVC_GET_MIN   0x82
#define UVC_GET_MAX   0x83
#define UVC_GET_RES   0x84
#define UVC_GET_LEN   0x85
#define UVC_GET_INFO  0x86
#define UVC_GET_DEF   0x87

/* GET_INFO bits */
#define UVC_INFO_GET        0x01
#define UVC_INFO_SET        0x02
#define UVC_INFO_AUTO       0x04    /* disabled: an automatic mode is in charge */
#define UVC_INFO_AUTOUPDATE 0x08    /* the camera changes it by itself */

static const struct {
    const char *name;
    uint8_t     selector;     /* PU control selector */
    uint8_t     len;          /* bytes */
    uint8_t     pu_bit;       /* bit in the PU's bmControls */
    bool        is_signed;
    bool        has_range;    /* GET_MIN/MAX/RES supported (power line: only CUR/DEF/INFO) */
} CTRL_DEFS[USB_CAMERA_CTRL_COUNT] = {
    [USB_CAMERA_CTRL_BRIGHTNESS] = { "brightness", 0x02, 2, 0,  true,  true  },
    [USB_CAMERA_CTRL_BACKLIGHT]  = { "backlight",  0x01, 2, 8,  false, true  },
    [USB_CAMERA_CTRL_GAIN]       = { "gain",       0x04, 2, 9,  false, true  },
    [USB_CAMERA_CTRL_POWER_LINE] = { "power_line", 0x05, 1, 10, false, false },
};

const char *usb_camera_ctrl_name(usb_camera_ctrl_id_t id)
{
    return id < USB_CAMERA_CTRL_COUNT ? CTRL_DEFS[id].name : "?";
}

usb_camera_ctrl_id_t usb_camera_ctrl_from_name(const char *name)
{
    for (int i = 0; i < USB_CAMERA_CTRL_COUNT; i++) {
        if (name && strcmp(name, CTRL_DEFS[i].name) == 0) {
            return (usb_camera_ctrl_id_t)i;
        }
    }
    return USB_CAMERA_CTRL_COUNT;
}

void usb_camera_get_controls(usb_camera_ctrl_t out[USB_CAMERA_CTRL_COUNT])
{
    portENTER_CRITICAL(&s_status_mux);
    memcpy(out, s_ctrls, sizeof(s_ctrls));
    portEXIT_CRITICAL(&s_status_mux);
}

typedef struct {
    uint8_t version;
    uint8_t mask;
    uint8_t reserved[2];
    int32_t val[USB_CAMERA_CTRL_COUNT];
} ctrl_blob_t;

static void ctrl_load(void)
{
    nvs_handle_t h;
    if (nvs_open(CTRL_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    ctrl_blob_t blob;
    size_t len = sizeof(blob);
    if (nvs_get_blob(h, CTRL_NVS_KEY, &blob, &len) == ESP_OK && len == sizeof(blob) &&
        blob.version == CTRL_NVS_VERSION) {
        s_saved_mask = blob.mask;
        memcpy(s_saved_val, blob.val, sizeof(s_saved_val));
    }
    nvs_close(h);
}

static void ctrl_save(void)
{
    ctrl_blob_t blob = { .version = CTRL_NVS_VERSION, .mask = s_saved_mask };
    memcpy(blob.val, s_saved_val, sizeof(blob.val));
    nvs_handle_t h;
    esp_err_t ret = nvs_open(CTRL_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (ret == ESP_OK) {
        ret = s_saved_mask ? nvs_set_blob(h, CTRL_NVS_KEY, &blob, sizeof(blob))
                           : nvs_erase_key(h, CTRL_NVS_KEY);
        if (ret == ESP_ERR_NVS_NOT_FOUND) {
            ret = ESP_OK;
        }
        if (ret == ESP_OK) {
            ret = nvs_commit(h);
        }
        nvs_close(h);
    }
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "saving camera controls failed: %s", esp_err_to_name(ret));
    }
}

/* One control transfer at a time, run only from usb_cam_task, which also
 * services s_client's events (where the completion callback runs). */
#define CTRL_XFER_DATA  256             /* largest request payload */
static usb_transfer_t   *s_ctrl_xfer;
static volatile bool     s_ctrl_busy;
static usb_device_handle_t s_ctrl_dev;

static void ctrl_xfer_cb(usb_transfer_t *t)
{
    s_ctrl_busy = false;
}

/* Wait for the transfer in flight, servicing client events. False on timeout. */
static bool ctrl_wait(int timeout_ms)
{
    int64_t until = esp_timer_get_time() + timeout_ms * 1000LL;
    while (s_ctrl_busy) {
        if (esp_timer_get_time() > until) {
            return false;
        }
        usb_host_client_handle_events(s_client, pdMS_TO_TICKS(5));
    }
    return true;
}

/* Open the camera for control requests. Pair with ctrl_end(). */
static bool ctrl_begin(uint8_t dev_addr)
{
    STAGE(STAGE_CTRL);
    if (!s_client || !s_pu_id || !dev_addr) {
        return false;
    }
    if (!s_ctrl_xfer &&
        usb_host_transfer_alloc(sizeof(usb_setup_packet_t) + CTRL_XFER_DATA, 0, &s_ctrl_xfer) != ESP_OK) {
        s_ctrl_xfer = NULL;
        return false;
    }
    /* A request that timed out earlier may still be pending */
    if (s_ctrl_busy && !ctrl_wait(100)) {
        return false;
    }
    if (s_ctrl_dev) {                   /* left open by a timed-out request */
        usb_host_device_close(s_client, s_ctrl_dev);
        s_ctrl_dev = NULL;
    }
    return usb_host_device_open(s_client, dev_addr, &s_ctrl_dev) == ESP_OK;
}

static void ctrl_end(void)
{
    if (s_ctrl_dev && (!s_ctrl_busy || ctrl_wait(1000))) {
        usb_host_device_close(s_client, s_ctrl_dev);
        s_ctrl_dev = NULL;
    }
}

/* Close the control handle even if a request is still pending. ctrl_end()
 * leaves it open when the camera does not answer (IDF has no control
 * transfer timeout), and only the next ctrl_begin() closed it. After a
 * stall none comes, and the open handle kept the vanished camera in the
 * host library's device list, so it was never enumerated again (seen
 * overnight: "could not read the camera's formats" every 3 s for 8 h). */
static void ctrl_release(void)
{
    STAGE(STAGE_CTRL_RELEASE);
    if (s_ctrl_dev) {
        if (s_ctrl_busy) {
            ctrl_wait(200);
        }
        esp_err_t err = usb_host_device_close(s_client, s_ctrl_dev);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "closing the control handle failed: %s", esp_err_to_name(err));
        }
        s_ctrl_dev = NULL;
    }
}

/* One class request to a unit on the VideoControl interface. For IN
 * requests *actual gets the bytes returned (may be fewer than len). */
static esp_err_t uvc_request(uint8_t unit, uint8_t selector, uint8_t req,
                             uint8_t *buf, uint16_t len, uint16_t *actual)
{
    if (!s_ctrl_dev || s_ctrl_busy) {
        return ESP_ERR_INVALID_STATE;
    }
    if (len > CTRL_XFER_DATA) {
        return ESP_ERR_INVALID_SIZE;
    }
    bool in = req & 0x80;
    usb_transfer_t *t = s_ctrl_xfer;
    usb_setup_packet_t *setup = (usb_setup_packet_t *)t->data_buffer;
    setup->bmRequestType = in ? 0xa1 : 0x21;   /* class, interface; IN or OUT */
    setup->bRequest      = req;
    setup->wValue        = selector << 8;
    setup->wIndex        = (unit << 8) | s_vc_if;
    setup->wLength       = len;
    uint8_t *data = t->data_buffer + sizeof(usb_setup_packet_t);
    if (!in) {
        memcpy(data, buf, len);
    }
    t->num_bytes        = sizeof(usb_setup_packet_t) + len;
    t->device_handle    = s_ctrl_dev;
    t->bEndpointAddress = 0;
    t->callback         = ctrl_xfer_cb;
    t->context          = NULL;
    t->timeout_ms       = 500;
    s_ctrl_busy = true;
    esp_err_t ret = usb_host_transfer_submit_control(s_client, t);
    if (ret != ESP_OK) {
        s_ctrl_busy = false;
        return ret;
    }
    if (!ctrl_wait(1000)) {
        return ESP_ERR_TIMEOUT;
    }
    if (t->status != USB_TRANSFER_STATUS_COMPLETED) {
        return t->status == USB_TRANSFER_STATUS_STALL ? ESP_ERR_NOT_SUPPORTED : ESP_FAIL;
    }
    if (in) {
        uint16_t got = t->actual_num_bytes > (int)sizeof(usb_setup_packet_t)
                     ? MIN(t->actual_num_bytes - sizeof(usb_setup_packet_t), len) : 0;
        memcpy(buf, data, got);
        if (actual) {
            *actual = got;
        }
    }
    return ESP_OK;
}

/* One request to a processing unit control; value is sign-extended per def. */
static esp_err_t ctrl_request(usb_camera_ctrl_id_t id, uint8_t req, int32_t *value)
{
    bool in = req & 0x80;
    uint16_t len = req == UVC_GET_INFO ? 1 : CTRL_DEFS[id].len;
    uint8_t data[4] = { 0 };
    if (!in) {
        for (int i = 0; i < len; i++) {
            data[i] = (uint8_t)(*value >> (8 * i));
        }
    }
    uint16_t got = 0;
    esp_err_t ret = uvc_request(s_pu_id, CTRL_DEFS[id].selector, req, data, len, &got);
    if (ret != ESP_OK) {
        return ret;
    }
    if (in) {
        if (got < len) {
            return ESP_ERR_INVALID_SIZE;
        }
        uint32_t v = 0;
        for (int i = 0; i < len; i++) {
            v |= (uint32_t)data[i] << (8 * i);
        }
        if (req != UVC_GET_INFO && CTRL_DEFS[id].is_signed && len < 4 && (v & (1u << (8 * len - 1)))) {
            v |= ~0u << (8 * len);
        }
        *value = (int32_t)v;
    }
    return ESP_OK;
}

static void ctrl_publish(usb_camera_ctrl_id_t id, const usb_camera_ctrl_t *c)
{
    portENTER_CRITICAL(&s_status_mux);
    s_ctrls[id] = *c;
    portEXIT_CRITICAL(&s_status_mux);
}

static void ctrls_clear(void)
{
    portENTER_CRITICAL(&s_status_mux);
    memset(s_ctrls, 0, sizeof(s_ctrls));
    portEXIT_CRITICAL(&s_status_mux);
    memset(s_ctrl_info, 0, sizeof(s_ctrl_info));
}

/* Send a value and read back what the camera took. Caller holds ctrl_begin. */
static esp_err_t ctrl_apply(usb_camera_ctrl_id_t id, int32_t value)
{
    usb_camera_ctrl_t c;
    portENTER_CRITICAL(&s_status_mux);
    c = s_ctrls[id];
    portEXIT_CRITICAL(&s_status_mux);
    if (!c.available || !c.settable) {
        return ESP_ERR_INVALID_STATE;
    }
    value = MIN(MAX(value, c.min), c.max);
    esp_err_t ret = ctrl_request(id, UVC_SET_CUR, &value);
    int32_t cur;
    if (ctrl_request(id, UVC_GET_CUR, &cur) == ESP_OK) {
        c.cur = cur;
    }
    c.saved = s_saved_mask & (1 << id);
    ctrl_publish(id, &c);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "setting %s to %" PRId32 " failed: %s", CTRL_DEFS[id].name, value,
                 esp_err_to_name(ret));
    } else {
        ESP_LOGI(TAG, "%s set to %" PRId32 " (camera reports %" PRId32 ")", CTRL_DEFS[id].name,
                 value, c.cur);
    }
    return ret;
}

/* Read every control's range and value, then apply the saved values. Run
 * once the stream is up: the GUV3100 dropped off the bus when used early. */
static void ctrls_probe_and_apply(uint8_t dev_addr)
{
    ctrls_clear();
    if (!ctrl_begin(dev_addr)) {
        ESP_LOGW(TAG, "camera controls unavailable (no processing unit or USB client)");
        return;
    }
    for (int i = 0; i < USB_CAMERA_CTRL_COUNT; i++) {
        usb_camera_ctrl_id_t id = (usb_camera_ctrl_id_t)i;
        if (!(s_pu_bm & (1u << CTRL_DEFS[id].pu_bit))) {
            continue;
        }
        usb_camera_ctrl_t c = { .min = 0, .max = 2, .step = 1 };    /* power line: off/50/60 */
        int32_t info = 0;
        esp_err_t ret = ctrl_request(id, UVC_GET_INFO, &info);
        if (ret == ESP_OK && CTRL_DEFS[id].has_range) {
            ret = ctrl_request(id, UVC_GET_MIN, &c.min);
            if (ret == ESP_OK) ret = ctrl_request(id, UVC_GET_MAX, &c.max);
            if (ret == ESP_OK) ret = ctrl_request(id, UVC_GET_RES, &c.step);
        }
        if (ret == ESP_OK) ret = ctrl_request(id, UVC_GET_DEF, &c.def);
        if (ret == ESP_OK) ret = ctrl_request(id, UVC_GET_CUR, &c.cur);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "control %s: query failed (%s)", CTRL_DEFS[id].name, esp_err_to_name(ret));
            if (ret == ESP_ERR_TIMEOUT) {
                break;
            }
            continue;
        }
        c.step      = MAX(c.step, 1);
        c.available = c.max >= c.min;
        c.settable  = (info & UVC_INFO_SET) && !(info & UVC_INFO_AUTO);
        c.saved     = s_saved_mask & (1 << id);
        s_ctrl_info[id] = (uint8_t)info;
        ctrl_publish(id, &c);
        ESP_LOGI(TAG, "control %s: %" PRId32 "..%" PRId32 " step %" PRId32 ", default %" PRId32
                 ", current %" PRId32 ", info 0x%02x (%s%s%s)", CTRL_DEFS[id].name,
                 c.min, c.max, c.step, c.def, c.cur, (unsigned)info,
                 c.settable ? "settable" : "read-only",
                 (info & UVC_INFO_AUTO) ? ", auto mode in charge" : "",
                 (info & UVC_INFO_AUTOUPDATE) ? ", changes by itself" : "");
    }
    for (int i = 0; i < USB_CAMERA_CTRL_COUNT; i++) {
        if (s_saved_mask & (1 << i)) {
            ctrl_apply((usb_camera_ctrl_id_t)i, s_saved_val[i]);
        }
    }
    ctrl_end();
}

/* -------------------------------------------------------------------------- */
/*  Extension unit summary (read-only)                                        */
/* -------------------------------------------------------------------------- */

/* UVC 1.1 H.264 payload extension unit, {A29E7641-DE04-47E3-8B2B-F4341AFF003B},
 * as its bytes appear in the descriptor */
#define UVCX_PICTURE_TYPE_CONTROL 0x09

static const uint8_t GUID_UVCX_H264[16] = {
    0x41, 0x76, 0x9e, 0xa2, 0x04, 0xde, 0xe3, 0x47,
    0x8b, 0x2b, 0xf4, 0x34, 0x1a, 0xff, 0x00, 0x3b,
};

/* Log which extension unit selectors can be read (GET_INFO only, so nothing
 * changes). On the GUV3100 both units declare 48 selectors, nearly all
 * write-only vendor commands: unit 3 uses the H.264 GUID but not the H.264
 * payload spec's controls, so the keyframe interval cannot be set that way.
 * Once per plug-in. */
static void xu_probe(uint8_t dev_addr)
{
    if (s_xu_probed || !s_xu_count || !ctrl_begin(dev_addr)) {
        return;
    }
    s_xu_probed = true;
    for (int u = 0; u < s_xu_count; u++) {
        int n_sel = MIN(s_xu[u].bm_size * 8, 48), answered = 0;
        char readable[96];
        int rlen = 0;
        readable[0] = '\0';
        for (int sel = 1; sel <= n_sel; sel++) {
            uint8_t info = 0;
            uint16_t got = 0;
            esp_err_t ret = uvc_request(s_xu[u].id, sel, UVC_GET_INFO, &info, 1, &got);
            if (ret == ESP_ERR_TIMEOUT) {
                break;
            }
            if (ret != ESP_OK || got < 1) {
                continue;
            }
            answered++;
            if ((info & UVC_INFO_GET) && rlen < (int)sizeof(readable) - 6) {
                rlen += snprintf(readable + rlen, sizeof(readable) - rlen, "%s%d", rlen ? "," : "", sel);
            }
        }
        ESP_LOGI(TAG, "extension unit %u%s: %d of %d selectors answer, readable: %s",
                 s_xu[u].id, memcmp(s_xu[u].guid, GUID_UVCX_H264, 16) == 0 ? " (H.264 GUID)" : "",
                 answered, n_sel, rlen ? readable : "none");
        /* Keyframe requests go only to a real UVCX picture type control
         * (4 bytes). On the GUV3100 selector 9 is a 60-byte vendor command
         * under the same GUID: it accepted the writes and ignored them. */
        if (memcmp(s_xu[u].guid, GUID_UVCX_H264, 16) == 0) {
            uint8_t lb[2] = { 0 };
            uint16_t got = 0;
            esp_err_t e = uvc_request(s_xu[u].id, UVCX_PICTURE_TYPE_CONTROL, UVC_GET_LEN, lb, 2, &got);
            uint16_t len = (e == ESP_OK && got == 2) ? (uint16_t)(lb[0] | lb[1] << 8) : 0;
            s_idr_unit = len == 4 ? s_xu[u].id : 0;
            ESP_LOGI(TAG, "keyframe requests: %s (unit %u selector %d: %s, length %u)",
                     s_idr_unit ? "supported" : "not offered", s_xu[u].id, UVCX_PICTURE_TYPE_CONTROL,
                     esp_err_to_name(e), len);
        }
    }
    ctrl_end();
}

/* Keyframe requests: UVCX_PICTURE_TYPE_CONTROL (selector 9 of the UVC
 * H.264 extension unit: wLayerID, wPicType; 2 = IDR with SPS/PPS). The
 * relayed H.264 is the camera's own, so its keyframe interval decides how
 * long a damaged frame stays on screen (the GUV3100 sends damaged slices
 * in low light; its own interval is 5-11 s). Sent once the last keyframe
 * is older than the interval; a keyframe within IDR_ANSWER_MS counts as
 * honoured; requests stop if the first IDR_GIVE_UP all go unanswered. */
#define UVCX_PICTYPE_IDR_SPS_PPS  2
#define IDR_ANSWER_MS             700
#define IDR_GIVE_UP               9     /* three rounds of picture types 2, 1, 0 */

static struct {
    uint8_t  unit;          /* extension unit with the H.264 GUID, 0 = none */
    bool     off;           /* camera ignored the requests */
    bool     pending;
    uint32_t sent_ms;
    uint32_t sent, honoured, failed;
    uint8_t  type;          /* wPicType of the last request */
    bool     vs_off;        /* camera lacks the VideoStreaming Generate Key Frame control */
    bool     vs_used;       /* last request went through that control */
} s_idr;

static void idr_reset(void)
{
    memset(&s_idr, 0, sizeof(s_idr));
    s_idr.unit = s_idr_unit;
}

static void idr_poll(uint8_t dev_addr)
{
    if (CONFIG_USB_CAMERA_KEYFRAME_REQUEST_MS <= 0 || !s_stream || s_idr.off ||
        (s_idr.vs_off && !s_idr.unit)) {
        return;
    }
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000), last = s_last_idr_ms;
    if (s_idr.pending) {
        if (last && (int32_t)(last - s_idr.sent_ms) >= 0) {
            s_idr.pending = false;
            if (s_idr.honoured++ == 0) {
                ESP_LOGI(TAG, "camera takes keyframe requests (%s; keyframe %"PRIu32" ms after asking)",
                         s_idr.vs_used ? "Generate Key Frame" : "picture type control",
                         last - s_idr.sent_ms);
            }
        } else if ((int32_t)(now - s_idr.sent_ms) > IDR_ANSWER_MS) {
            s_idr.pending = false;
            if (!s_idr.honoured && s_idr.sent >= IDR_GIVE_UP) {
                s_idr.off = true;
                ESP_LOGW(TAG, "camera ignores keyframe requests (%"PRIu32" sent, %"PRIu32" failed); "
                         "not asking again", s_idr.sent, s_idr.failed);
            }
        }
        return;
    }
    if (!last || (int32_t)(now - last) < CONFIG_USB_CAMERA_KEYFRAME_REQUEST_MS ||
        (s_idr.sent && (int32_t)(now - s_idr.sent_ms) < CONFIG_USB_CAMERA_KEYFRAME_REQUEST_MS)) {
        return;
    }
    /* The standard VideoStreaming Generate Key Frame control first (the
     * driver checks the camera's descriptor claims it), then the UVCX one */
    if (!s_idr.vs_off) {
        esp_err_t err = uvc_host_stream_request_key_frame(s_stream);
        if (err == ESP_ERR_NOT_SUPPORTED) {
            s_idr.vs_off = true;
            ESP_LOGI(TAG, "camera has no Generate Key Frame control%s",
                     s_idr.unit ? "; using the picture type control" : "");
            if (!s_idr.unit) {
                return;
            }
        } else {
            s_idr.vs_used = true;
            s_idr.sent++;
            s_idr.sent_ms = now;
            s_idr.pending = true;
            if (err != ESP_OK && s_idr.failed++ == 0) {
                ESP_LOGW(TAG, "keyframe request failed: %s", esp_err_to_name(err));
            }
            return;
        }
    }
    s_idr.vs_used = false;
    if (!ctrl_begin(dev_addr)) {
        return;
    }
    /* Until one is honoured, cycle through IDR with SPS/PPS, IDR, I-frame */
    static const uint8_t types[3] = { UVCX_PICTYPE_IDR_SPS_PPS, 1, 0 };
    uint8_t type = s_idr.honoured ? s_idr.type : types[s_idr.sent % 3];
    s_idr.type = type;
    uint8_t data[4] = { 0, 0, type, 0 };
    uint16_t got = 0;
    esp_err_t err = uvc_request(s_idr.unit, UVCX_PICTURE_TYPE_CONTROL, UVC_SET_CUR, data, sizeof(data), &got);
    ctrl_end();
    s_idr.sent++;
    s_idr.sent_ms = now;
    s_idr.pending = true;
    if (err != ESP_OK) {
        s_idr.failed++;
        if (s_idr.failed == 1) {
            ESP_LOGW(TAG, "keyframe request failed: %s", esp_err_to_name(err));
        }
    }
}

/* Re-read controls the camera changes by itself (e.g. gain under auto exposure) */
static void ctrls_refresh(uint8_t dev_addr)
{
    bool any = false;
    for (int i = 0; i < USB_CAMERA_CTRL_COUNT; i++) {
        any |= s_ctrls[i].available && (s_ctrl_info[i] & UVC_INFO_AUTOUPDATE);
    }
    if (!any || !ctrl_begin(dev_addr)) {
        return;
    }
    for (int i = 0; i < USB_CAMERA_CTRL_COUNT; i++) {
        usb_camera_ctrl_t c;
        portENTER_CRITICAL(&s_status_mux);
        c = s_ctrls[i];
        portEXIT_CRITICAL(&s_status_mux);
        if (c.available && (s_ctrl_info[i] & UVC_INFO_AUTOUPDATE) &&
            ctrl_request((usb_camera_ctrl_id_t)i, UVC_GET_CUR, &c.cur) == ESP_OK) {
            ctrl_publish((usb_camera_ctrl_id_t)i, &c);
        }
    }
    ctrl_end();
}

esp_err_t usb_camera_set_control(usb_camera_ctrl_id_t id, int32_t value)
{
    if (id >= USB_CAMERA_CTRL_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    usb_camera_ctrl_t c;
    portENTER_CRITICAL(&s_status_mux);
    c = s_ctrls[id];
    portEXIT_CRITICAL(&s_status_mux);
    if (!c.available) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!c.settable) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (value < c.min || value > c.max) {
        return ESP_ERR_INVALID_ARG;
    }
    usb_cam_event_t ev = { .type = EV_SET_CTRL, .ctrl = id, .value = value };
    if (xQueueSend(s_events, &ev, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    portENTER_CRITICAL(&s_status_mux);
    s_ctrls[id].cur   = value;       /* shown until the camera's read-back arrives */
    s_ctrls[id].saved = true;
    portEXIT_CRITICAL(&s_status_mux);
    return ESP_OK;
}

esp_err_t usb_camera_reset_controls(void)
{
    usb_cam_event_t ev = { .type = EV_RESET_CTRLS };
    return xQueueSend(s_events, &ev, pdMS_TO_TICKS(100)) == pdTRUE ? ESP_OK : ESP_ERR_TIMEOUT;
}

static void read_device_identity(uint8_t dev_addr)
{
    usb_device_handle_t dev;
    if (!s_client || usb_host_device_open(s_client, dev_addr, &dev) != ESP_OK) {
        return;
    }
    usb_device_info_t info;
    const usb_device_desc_t *desc;
    char product[sizeof(s_status.product)] = "";
    if (usb_host_device_info(dev, &info) == ESP_OK && info.str_desc_product) {
        const usb_str_desc_t *sd = info.str_desc_product;
        int n = 0;
        for (int i = 0; i < (sd->bLength - 2) / 2 && n < (int)sizeof(product) - 1; i++) {
            uint16_t c = sd->wData[i];
            product[n++] = (c >= 0x20 && c < 0x7f) ? (char)c : '?';
        }
        product[n] = '\0';
    }
    uint16_t vid = 0, pid = 0;
    if (usb_host_get_device_descriptor(dev, &desc) == ESP_OK) {
        vid = desc->idVendor;
        pid = desc->idProduct;
    }
    log_video_controls(dev);
    s_desc_dumped = false;
    usb_host_device_close(s_client, dev);

    portENTER_CRITICAL(&s_status_mux);
    strlcpy(s_status.product, product, sizeof(s_status.product));
    s_status.vid = vid;
    s_status.pid = pid;
    portEXIT_CRITICAL(&s_status_mux);
    ESP_LOGI(TAG, "camera connected: %s (%04x:%04x)", product[0] ? product : "?", vid, pid);
}

/* Pick the H.264 mode: the requested size, else the widest not wider than
 * it, else the narrowest. Records the formats on offer for the status. */
/* ESP_OK: *out is an H.264 mode. ESP_ERR_NOT_FOUND: the camera offers no
 * H.264. Anything else: the frame list could not be read (camera busy or
 * wedged, e.g. right after a stall), which must be retried, not taken as
 * "unsupported": that state is never retried, and only a replug cleared it. */
static esp_err_t choose_h264_mode(uint8_t dev_addr, uint8_t stream_index, size_t n,
                                  uvc_host_stream_format_t *out)
{
    uvc_host_frame_info_t *list = calloc(n ? n : 1, sizeof(*list));
    if (!list) {
        return ESP_ERR_NO_MEM;
    }
    size_t got = n;
    esp_err_t list_err = uvc_host_get_frame_list(dev_addr, stream_index,
                                                 (uvc_host_frame_info_t (*)[])list, &got);
    if (list_err != ESP_OK) {
        free(list);
        return list_err;
    }
    bool ok = true;
    static const char *names[] = { "?", "MJPEG", "YUY2", "H264", "H265" };
    bool seen[5] = { false };
    const uvc_host_frame_info_t *best = NULL, *exact = NULL, *smallest = NULL;
    for (size_t i = 0; ok && i < got; i++) {
        const uvc_host_frame_info_t *fi = &list[i];
        if (fi->format < 5) {
            seen[fi->format] = true;
        }
        if (fi->format != UVC_VS_FORMAT_H264) {
            continue;
        }
        if (fi->h_res == CONFIG_USB_CAMERA_WIDTH && fi->v_res == CONFIG_USB_CAMERA_HEIGHT) {
            exact = fi;
        }
        if (fi->h_res <= CONFIG_USB_CAMERA_WIDTH && (!best || fi->h_res > best->h_res)) {
            best = fi;
        }
        if (!smallest || fi->h_res < smallest->h_res) {
            smallest = fi;
        }
    }
    char formats[sizeof(s_status.formats)] = "";
    for (int f = 1; f < 5; f++) {
        if (seen[f]) {
            strlcat(formats, formats[0] ? " " : "", sizeof(formats));
            strlcat(formats, names[f], sizeof(formats));
        }
    }
    portENTER_CRITICAL(&s_status_mux);
    strlcpy(s_status.formats, formats, sizeof(s_status.formats));
    portEXIT_CRITICAL(&s_status_mux);

    const uvc_host_frame_info_t *pick = exact ? exact : best ? best : smallest;
    if (pick) {
        *out = (uvc_host_stream_format_t) {
            .h_res  = pick->h_res,
            .v_res  = pick->v_res,
            .fps    = CONFIG_USB_CAMERA_FPS,
            .format = UVC_VS_FORMAT_H264,
        };
    }
    ESP_LOGI(TAG, "formats offered: %s; H.264 mode %s%ux%u", formats[0] ? formats : "none",
             pick ? "" : "none ", pick ? pick->h_res : 0, pick ? pick->v_res : 0);
    free(list);
    return pick ? ESP_OK : ESP_ERR_NOT_FOUND;
}

static esp_err_t open_stream(uint8_t dev_addr, uint8_t stream_index, uvc_host_stream_format_t fmt)
{
    uvc_host_stream_config_t cfg = {
        .event_cb = uvc_stream_event_cb,
        .frame_cb = uvc_frame_cb,
        .user_ctx = NULL,
        .usb = {
            .dev_addr         = dev_addr,
            .vid              = UVC_HOST_ANY_VID,
            .pid              = UVC_HOST_ANY_PID,
            .uvc_stream_index = stream_index,
        },
        .vs_format = fmt,
        .advanced = {
            .number_of_frame_buffers = USB_CAM_FRAME_BUFFERS,
            .frame_size              = USB_CAM_FRAME_SIZE,
            .frame_heap_caps         = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT,
            .number_of_urbs          = USB_CAM_URBS,
            .urb_size                = USB_CAM_URB_SIZE,
        },
    };
    esp_err_t ret = uvc_host_stream_open(&cfg, pdMS_TO_TICKS(2000), &s_stream);
    if (ret != ESP_OK && fmt.fps != 0) {
        /* Camera may not offer the requested rate: take its default */
        ESP_LOGW(TAG, "%.0f fps rejected (%s); using the camera's default rate",
                 fmt.fps, esp_err_to_name(ret));
        cfg.vs_format.fps = 0;
        ret = uvc_host_stream_open(&cfg, pdMS_TO_TICKS(2000), &s_stream);
    }
    if (ret != ESP_OK) {
        s_stream = NULL;
        return ret;
    }
    if (!s_desc_dumped) {
        /* Full descriptor dump; printf, so serial console only */
        uvc_host_desc_print(s_stream);
        s_desc_dumped = true;
    }

    uvc_host_stream_format_t actual = cfg.vs_format;
    uvc_host_stream_format_get(s_stream, &actual);
    float fps = actual.fps > 0 ? actual.fps : (fmt.fps > 0 ? fmt.fps : 30);

    /* Relay state; the RTP clock keeps running across reconnects so
     * timestamps stay monotonic for viewers that stay attached. */
    s_frame_ticks   = (uint32_t)(90000.0f / fps + 0.5f);
    s_last_frame_ms = (uint32_t)(esp_timer_get_time() / 1000);
    s_last_idr_us   = 0;
    s_sps_len = s_pps_len = 0;
    s_win_frames = s_win_bytes = 0;

    ret = uvc_host_stream_start(s_stream);
    if (ret != ESP_OK) {
        uvc_host_stream_close(s_stream);
        s_stream = NULL;
        return ret;
    }

    portENTER_CRITICAL(&s_status_mux);
    s_status.width  = actual.h_res;
    s_status.height = actual.v_res;
    s_status.fps    = fps;
    s_status.frames = 0;
    s_status.keyframe_interval_s = 0;
    portEXIT_CRITICAL(&s_status_mux);
    s_last_idr_ms = 0;
    rtsp_server_set_stream_online(CAM_STREAM_USB, true, actual.h_res, actual.v_res,
                                  (uint32_t)(fps + 0.5f));
    ESP_LOGI(TAG, "streaming H.264 %ux%u @ %.1f fps", actual.h_res, actual.v_res, fps);
    return ESP_OK;
}

static void close_stream(void)
{
    close_uvc(true);
    STAGE(STAGE_OFFLINE);
    rtsp_server_set_stream_online(CAM_STREAM_USB, false, 0, 0, 0);
}

/* -------------------------------------------------------------------------- */
/*  Event history (NVS)                                                        */
/* -------------------------------------------------------------------------- */

/* A ring of the last USB_CAMERA_EVENT_MAX camera events, saved to NVS so it
 * survives a restart (usb_camera.h). Written only by the camera task (and
 * usb_camera_start() before it runs); read by the web server under
 * s_status_mux. A repeat of the last event (same kind and code, e.g. an open
 * failing every 3 s) only updates that entry and is saved at most once per
 * EVLOG_REPEAT_SAVE_S, to spare the flash. */
#define EVLOG_NVS_KEY        "evlog"
#define EVLOG_NVS_VERSION    1
#define EVLOG_REPEAT_SAVE_S  60

typedef struct {
    uint8_t  version;
    uint8_t  n;
    uint16_t boot;
    usb_camera_event_t ev[USB_CAMERA_EVENT_MAX];
} evlog_blob_t;

static evlog_blob_t s_evlog;
static bool    s_evlog_dirty;
static int64_t s_evlog_saved_us;
static uint32_t s_evlog_too_big;     /* s_loss.too_big already recorded */

const char *usb_camera_event_name(uint8_t kind)
{
    switch (kind) {
    case USB_CAMERA_EV_BOOT:         return "boot";
    case USB_CAMERA_EV_CONNECTED:    return "connected";
    case USB_CAMERA_EV_STREAMING:    return "streaming";
    case USB_CAMERA_EV_OPEN_FAILED:  return "open_failed";
    case USB_CAMERA_EV_STALL:        return "stall";
    case USB_CAMERA_EV_GONE:         return "gone";
    case USB_CAMERA_EV_DISCONNECTED: return "disconnected";
    case USB_CAMERA_EV_UNSUPPORTED:  return "unsupported";
    case USB_CAMERA_EV_OVERSIZE:     return "oversize";
    case USB_CAMERA_EV_PORT_RESET:   return "port_reset";
    case USB_CAMERA_EV_HUNG:         return "hung";
    }
    return "?";
}

int usb_camera_get_events(usb_camera_event_t *out, int max, uint16_t *boot)
{
    portENTER_CRITICAL(&s_status_mux);
    int n = MIN((int)s_evlog.n, max);
    memcpy(out, s_evlog.ev + (s_evlog.n - n), n * sizeof(*out));
    if (boot) {
        *boot = s_evlog.boot;
    }
    portEXIT_CRITICAL(&s_status_mux);
    return n;
}

static void evlog_save(void)
{
    portENTER_CRITICAL(&s_status_mux);
    evlog_blob_t copy = s_evlog;
    portEXIT_CRITICAL(&s_status_mux);
    nvs_handle_t h;
    esp_err_t ret = nvs_open(CTRL_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (ret == ESP_OK) {
        ret = nvs_set_blob(h, EVLOG_NVS_KEY, &copy, sizeof(copy));
        if (ret == ESP_OK) {
            ret = nvs_commit(h);
        }
        nvs_close(h);
    }
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "event history not saved: %s", esp_err_to_name(ret));
    }
    s_evlog_dirty = false;
    s_evlog_saved_us = esp_timer_get_time();
}

static uint32_t loss_total(void)
{
    usb_loss_t l;
    memcpy(&l, (const void *)&s_loss, sizeof(l));
    return l.usb_err + l.skipped + l.bad_hdr + l.empty_mid + l.cam_err + l.missed_eof +
           l.corrupt + l.no_buf + l.too_big + l.relay_full;
}

static void evlog_add(usb_camera_event_kind_t kind, int32_t code)
{
    uint32_t up = (uint32_t)(esp_timer_get_time() / 1000000);
    uint32_t lost = loss_total();
    bool repeat = false;
    portENTER_CRITICAL(&s_status_mux);
    uint32_t frames = s_status.frames;
    usb_camera_event_t *last = s_evlog.n ? &s_evlog.ev[s_evlog.n - 1] : NULL;
    if (last && last->boot == s_evlog.boot && last->kind == kind &&
        (last->code == code || kind == USB_CAMERA_EV_OVERSIZE)) {
        if (kind == USB_CAMERA_EV_OVERSIZE) {
            last->code += code;
        }
        last->count++;
        last->last_up_s = up;
        last->frames = frames;
        last->lost = lost;
        repeat = true;
    } else {
        if (s_evlog.n == USB_CAMERA_EVENT_MAX) {
            memmove(&s_evlog.ev[0], &s_evlog.ev[1], (USB_CAMERA_EVENT_MAX - 1) * sizeof(s_evlog.ev[0]));
            s_evlog.n--;
        }
        s_evlog.ev[s_evlog.n++] = (usb_camera_event_t) {
            .boot = s_evlog.boot, .kind = kind, .up_s = up, .last_up_s = up,
            .count = 1, .code = code, .frames = frames, .lost = lost,
        };
    }
    portEXIT_CRITICAL(&s_status_mux);

    if (!repeat) {
        ESP_LOGI(TAG, "event: %s (code %"PRId32", frames %"PRIu32", lost %"PRIu32")",
                 usb_camera_event_name(kind), code, frames, lost);
    }
    if (!repeat || esp_timer_get_time() - s_evlog_saved_us >= EVLOG_REPEAT_SAVE_S * 1000000LL) {
        evlog_save();
    } else {
        s_evlog_dirty = true;
    }
}

/* Called from the camera task's loop: save pending repeats, record
 * oversized frames counted by the UVC driver task. */
static void evlog_poll(void)
{
    uint32_t too_big = s_loss.too_big;
    if (too_big != s_evlog_too_big) {
        evlog_add(USB_CAMERA_EV_OVERSIZE, (int32_t)(too_big - s_evlog_too_big));
        s_evlog_too_big = too_big;
    }
    if (s_evlog_dirty &&
        esp_timer_get_time() - s_evlog_saved_us >= EVLOG_REPEAT_SAVE_S * 1000000LL) {
        evlog_save();
    }
}

static void evlog_start(void)
{
    nvs_handle_t h;
    size_t len = sizeof(s_evlog);
    if (nvs_open(CTRL_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_blob(h, EVLOG_NVS_KEY, &s_evlog, &len) != ESP_OK || len != sizeof(s_evlog) ||
            s_evlog.version != EVLOG_NVS_VERSION || s_evlog.n > USB_CAMERA_EVENT_MAX) {
            memset(&s_evlog, 0, sizeof(s_evlog));
        }
        nvs_close(h);
    }
    s_evlog.version = EVLOG_NVS_VERSION;
    s_evlog.boot++;
    evlog_add(USB_CAMERA_EV_BOOT, (int32_t)esp_reset_reason());
}

static void usb_cam_task(void *arg)
{
    uint8_t dev_addr = 0, stream_index = 0;
    size_t  frame_info_num = 0;
    int64_t retry_at = 0, stats_at = esp_timer_get_time() + USB_CAM_STATS_MS * 1000LL;
    int     open_fails = 0;
    int64_t port_reset_at = INT64_MIN / 2;

    set_state(USB_CAMERA_WAITING);
    ESP_LOGI(TAG, "waiting for a UVC camera on the USB port");

    for (;;) {
        usb_cam_event_t ev;
        s_beat_ms = (uint32_t)(esp_timer_get_time() / 1000) | 1;   /* never 0 once running */
        STAGE(STAGE_EVENTS);
        if (s_client) {
            usb_host_client_handle_events(s_client, 0);
        }
        /* Port taken down by close_uvc(): power it back on. That is refused
         * until the host library has freed the camera, so retry each round. */
        if (s_port_down) {
            STAGE(STAGE_PORT_RESET);
            ctrl_release();
            if (usb_host_lib_set_root_port_power(true) == ESP_OK) {
                ESP_LOGI(TAG, "USB port powered on again");
                s_port_down = false;
            }
        }
        STAGE(STAGE_LOOP);
        bool got = xQueueReceive(s_events, &ev, pdMS_TO_TICKS(250)) == pdTRUE;
        int64_t now = esp_timer_get_time();
        usb_camera_status_t st;
        usb_camera_get_status(&st);

        /* With no stream open the UVC driver cannot report an unplug, so
         * check that the camera is still on the bus. */
        if (dev_addr && !s_stream && !device_present(dev_addr)) {
            ESP_LOGI(TAG, "camera (addr %u) is no longer on the bus", dev_addr);
            evlog_add(USB_CAMERA_EV_GONE, dev_addr);
            if (got && ev.type == EV_CONNECTED) {
                xQueueSendToFront(s_events, &ev, 0);   /* keep it for after the cleanup */
            }
            ev = (usb_cam_event_t) { .type = EV_DISCONNECTED, .stream = NULL };
            got = true;
        }
        if (got && ev.type == EV_CONNECTED) {
            ESP_LOGI(TAG, "UVC device connected: addr %u, stream %u, %u frame formats%s",
                     ev.dev_addr, ev.stream_index, (unsigned)ev.frame_info_num,
                     s_stream ? " (ignored: already streaming)" : "");
        }

        if (got && ev.type == EV_CONNECTED && !s_stream) {
            dev_addr       = ev.dev_addr;
            stream_index   = ev.stream_index;
            frame_info_num = ev.frame_info_num;
            portENTER_CRITICAL(&s_status_mux);
            uint32_t connects = ++s_status.connects;
            portEXIT_CRITICAL(&s_status_mux);
            evlog_add(USB_CAMERA_EV_CONNECTED, (int32_t)connects);
            set_state(USB_CAMERA_CONNECTING);
            read_device_identity(dev_addr);
            /* A freshly plugged camera enumerates before its own firmware
             * has its sensor/encoder ready: starting the stream within ~1 s
             * of plug-in made the GUV3100 drop off the bus (and stay off),
             * whereas a camera already powered at boot streamed fine. */
            ESP_LOGI(TAG, "letting the camera settle for %d s", USB_CAM_SETTLE_MS / 1000);
            retry_at = now + USB_CAM_SETTLE_MS * 1000LL;
        } else if (got && ev.type == EV_DISCONNECTED && dev_addr) {
            ESP_LOGI(TAG, "camera disconnected");
            evlog_add(USB_CAMERA_EV_DISCONNECTED, 0);
            if (ev.stream && ev.stream == s_stream) {
                close_uvc(false);                /* already stopped by the driver */
            }
            close_stream();
            ctrl_release();
            ctrls_clear();
            dev_addr = 0;
            open_fails = 0;
            retry_at = 0;
            portENTER_CRITICAL(&s_status_mux);
            s_status.product[0] = '\0';
            s_status.formats[0] = '\0';
            s_status.vid = s_status.pid = 0;
            s_status.width = s_status.height = 0;
            s_status.fps = s_status.measured_fps = 0;
            s_status.kbps = 0;
            portEXIT_CRITICAL(&s_status_mux);
            set_state(USB_CAMERA_WAITING);
        }

        if (got && ev.type == EV_SET_CTRL && ev.ctrl < USB_CAMERA_CTRL_COUNT) {
            s_saved_mask |= 1 << ev.ctrl;
            s_saved_val[ev.ctrl] = ev.value;
            ctrl_save();
            if (s_stream && ctrl_begin(dev_addr)) {
                ctrl_apply(ev.ctrl, ev.value);
                ctrl_end();
            }
        } else if (got && ev.type == EV_RESET_CTRLS) {
            s_saved_mask = 0;
            ctrl_save();
            ESP_LOGI(TAG, "camera controls back to the camera's defaults");
            if (s_stream && ctrl_begin(dev_addr)) {
                for (int i = 0; i < USB_CAMERA_CTRL_COUNT; i++) {
                    if (s_ctrls[i].available && s_ctrls[i].settable) {
                        ctrl_apply((usb_camera_ctrl_id_t)i, s_ctrls[i].def);
                    }
                }
                ctrl_end();
            }
        }

        /* (Re)open when a camera is present and no stream is running */
        if (dev_addr && !s_stream && retry_at && now >= retry_at &&
            st.state != USB_CAMERA_UNSUPPORTED) {
            uvc_host_stream_format_t fmt;
            esp_err_t open_err;
            STAGE(STAGE_FORMATS);
            esp_err_t mode_err = choose_h264_mode(dev_addr, stream_index, frame_info_num, &fmt);
            if (mode_err == ESP_ERR_NOT_FOUND) {
                ESP_LOGW(TAG, "camera offers no H.264; not streaming it");
                evlog_add(USB_CAMERA_EV_UNSUPPORTED, 0);
                set_state(USB_CAMERA_UNSUPPORTED);
                retry_at = 0;
            } else if (mode_err != ESP_OK) {
                ESP_LOGW(TAG, "could not read the camera's formats (%s); retrying in %d s",
                         esp_err_to_name(mode_err), USB_CAM_RETRY_MS / 1000);
                evlog_add(USB_CAMERA_EV_OPEN_FAILED, (int32_t)mode_err);
                set_state(USB_CAMERA_ERROR);
                retry_at = now + USB_CAM_RETRY_MS * 1000LL;
                open_fails++;
            } else if (STAGE(STAGE_OPEN), (open_err = open_stream(dev_addr, stream_index, fmt)) == ESP_OK) {
                evlog_add(USB_CAMERA_EV_STREAMING, 0);
                set_state(USB_CAMERA_STREAMING);
                retry_at = 0;
                open_fails = 0;
                STAGE(STAGE_PROBE);
                ctrls_probe_and_apply(dev_addr);
                xu_probe(dev_addr);
                idr_reset();
            } else {
                ESP_LOGW(TAG, "failed to open the camera stream (%s); retrying in %d s",
                         esp_err_to_name(open_err), USB_CAM_RETRY_MS / 1000);
                evlog_add(USB_CAMERA_EV_OPEN_FAILED, (int32_t)open_err);
                set_state(USB_CAMERA_ERROR);
                retry_at = now + USB_CAM_RETRY_MS * 1000LL;
                open_fails++;
            }
            /* A camera that stopped answering (control requests time out
             * after a stall) stays that way: re-enumerate it. Removing the
             * device frees it, provided no handle is left open. */
            if (open_fails >= USB_CAM_PORT_RESET_FAILS &&
                now - port_reset_at >= USB_CAM_PORT_RESET_GAP_MS * 1000LL) {
                ESP_LOGW(TAG, "camera not answering after %d attempts; resetting the USB port", open_fails);
                evlog_add(USB_CAMERA_EV_PORT_RESET, open_fails);
                port_reset_at = now;
                open_fails = 0;
                ctrl_release();
                STAGE(STAGE_PORT_RESET);
                usb_camera_power_cycle();
            }
        }

        /* Stall watchdog (fresh time: the stream may have just been opened) */
        if (s_stream &&
            (int32_t)((uint32_t)(esp_timer_get_time() / 1000) - s_last_frame_ms) > USB_CAM_STALL_MS) {
            evlog_add(USB_CAMERA_EV_STALL,
                      (int32_t)((uint32_t)(esp_timer_get_time() / 1000) - s_last_frame_ms));
            char loss[160];
            loss_format(loss, sizeof(loss));
            ESP_LOGW(TAG, "no frames for %d s; reopening the stream (%s)", USB_CAM_STALL_MS / 1000, loss);
            close_stream();
            ctrl_release();                      /* a request may be stuck on the silent camera */
            set_state(USB_CAMERA_ERROR);
            retry_at = now + USB_CAM_RETRY_MS * 1000LL;
        }

        STAGE(STAGE_IDR);
        idr_poll(dev_addr);
        STAGE(STAGE_EVLOG);
        evlog_poll();
        STAGE(STAGE_LOOP);

        if (now >= stats_at) {
            float secs = (now - stats_at + USB_CAM_STATS_MS * 1000LL) / 1e6f;
            uint32_t frames = s_win_frames, bytes = s_win_bytes;
            s_win_frames = s_win_bytes = 0;
            portENTER_CRITICAL(&s_status_mux);
            s_status.measured_fps = s_stream ? frames / secs : 0;
            s_status.kbps = s_stream ? (uint32_t)(bytes * 8 / 1000 / secs) : 0;
            portEXIT_CRITICAL(&s_status_mux);
            if (s_stream) {
                usb_camera_get_status(&st);
                char loss[160];
                loss_format(loss, sizeof(loss));
                ESP_LOGI(TAG, "stats: fps=%.1f kbps=%"PRIu32" keyframe every %.1f s frames=%"PRIu32" %s"
                         " idr_req=%"PRIu32"/%"PRIu32,
                         st.measured_fps, st.kbps, st.keyframe_interval_s, st.frames, loss,
                         s_idr.honoured, s_idr.sent);
                ctrls_refresh(dev_addr);
            }
            stats_at = now + USB_CAM_STATS_MS * 1000LL;
        }
    }
}

esp_err_t usb_camera_power_cycle(void)
{
    ESP_LOGW(TAG, "power-cycling the USB port");
    esp_err_t ret = usb_host_lib_set_root_port_power(false);
    if (ret == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        ret = usb_host_lib_set_root_port_power(true);
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "USB port power-cycle failed: %s", esp_err_to_name(ret));
    }
    return ret;
}

static void usb_lib_task(void *arg)
{
    for (;;) {
        uint32_t flags;
        usb_host_lib_handle_events(portMAX_DELAY, &flags);
    }
}

static void client_event_cb(const usb_host_client_event_msg_t *msg, void *arg)
{
    /* Arrivals come through the UVC driver. Removals do too while a stream
     * is open; this client hears of one only while it holds the device
     * open (a control request), and then must close it for the camera to
     * be freed. Runs in usb_cam_task (usb_host_client_handle_events). */
    if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
        ESP_LOGI(TAG, "USB device gone");
        const usb_cam_event_t ev = { .type = EV_DISCONNECTED, .stream = NULL };
        xQueueSend(s_events, &ev, 0);
    }
}

esp_err_t usb_camera_start(void)
{
    s_events     = xQueueCreate(8, sizeof(usb_cam_event_t));
    s_frame_q    = xQueueCreate(USB_CAM_FRAME_BUFFERS, sizeof(uvc_host_frame_t *));
    s_relay_lock = xSemaphoreCreateMutex();
    ctrl_load();
    evlog_start();
    if (!s_events || !s_frame_q || !s_relay_lock) {
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(usb_relay_task, "usb_relay", 4096, NULL, USB_CAM_TASK_PRIO + 1, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    const usb_host_config_t host_cfg = {
        .skip_phy_setup = false,
        .intr_flags     = ESP_INTR_FLAG_LEVEL1,
    };
    esp_err_t ret = usb_host_install(&host_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "USB host install failed: %s", esp_err_to_name(ret));
        return ret;
    }
    if (xTaskCreate(usb_lib_task, "usb_lib", 4096, NULL, USB_HOST_TASK_PRIO, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    const usb_host_client_config_t client_cfg = {
        .is_synchronous    = false,
        .max_num_event_msg = 5,
        .async = { .client_event_callback = client_event_cb, .callback_arg = NULL },
    };
    if (usb_host_client_register(&client_cfg, &s_client) != ESP_OK) {
        s_client = NULL;     /* only costs the product name */
    }

    const uvc_host_driver_config_t uvc_cfg = {
        .driver_task_stack_size = 6 * 1024,
        .driver_task_priority   = UVC_DRIVER_TASK_PRIO,
        .xCoreID                = tskNO_AFFINITY,
        .create_background_task = true,
        .event_cb               = uvc_driver_event_cb,
        .user_ctx               = NULL,
    };
    ret = uvc_host_install(&uvc_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "UVC driver install failed: %s", esp_err_to_name(ret));
        return ret;
    }

    if (xTaskCreate(usb_cam_task, "usb_cam", 6144, NULL, USB_CAM_TASK_PRIO, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

#else  /* !CONFIG_USB_CAMERA_ENABLE */

#include <string.h>

esp_err_t usb_camera_power_cycle(void)
{
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t usb_camera_start(void)
{
    return ESP_ERR_NOT_SUPPORTED;
}

const char *usb_camera_event_name(uint8_t kind)
{
    return "?";
}

const char *usb_camera_stage_name(int32_t stage)
{
    return "?";
}

void usb_camera_get_task_state(int32_t *stage, uint32_t *idle_ms)
{
    *stage = 0;
    *idle_ms = 0;
}

int usb_camera_get_events(usb_camera_event_t *out, int max, uint16_t *boot)
{
    if (boot) {
        *boot = 0;
    }
    return 0;
}

void usb_camera_get_status(usb_camera_status_t *out)
{
    *out = (usb_camera_status_t) { .state = USB_CAMERA_DISABLED };
}

const char *usb_camera_state_name(usb_camera_state_t state)
{
    return "disabled";
}

const char *usb_camera_ctrl_name(usb_camera_ctrl_id_t id)
{
    static const char *const names[USB_CAMERA_CTRL_COUNT] = {
        "brightness", "backlight", "gain", "power_line",
    };
    return id < USB_CAMERA_CTRL_COUNT ? names[id] : "?";
}

usb_camera_ctrl_id_t usb_camera_ctrl_from_name(const char *name)
{
    return USB_CAMERA_CTRL_COUNT;
}

void usb_camera_get_controls(usb_camera_ctrl_t out[USB_CAMERA_CTRL_COUNT])
{
    memset(out, 0, sizeof(usb_camera_ctrl_t) * USB_CAMERA_CTRL_COUNT);
}

esp_err_t usb_camera_set_control(usb_camera_ctrl_id_t id, int32_t value)
{
    return ESP_ERR_INVALID_STATE;
}

esp_err_t usb_camera_reset_controls(void)
{
    return ESP_ERR_NOT_SUPPORTED;
}

#endif /* CONFIG_USB_CAMERA_ENABLE */
