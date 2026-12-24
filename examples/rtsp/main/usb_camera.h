/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Where the USB camera is in its life cycle. */
typedef enum {
    USB_CAMERA_DISABLED = 0,   /**< Not built in, or USB host failed to start */
    USB_CAMERA_WAITING,        /**< No camera connected (detection stage) */
    USB_CAMERA_CONNECTING,     /**< Camera found; reading formats / opening the stream */
    USB_CAMERA_STREAMING,      /**< Relaying H.264 */
    USB_CAMERA_UNSUPPORTED,    /**< Camera connected but offers no H.264 */
    USB_CAMERA_ERROR,          /**< Stream failed to open or stalled; retrying */
} usb_camera_state_t;

/** Snapshot for the web UI / logs. */
typedef struct {
    usb_camera_state_t state;
    char     product[48];      /**< USB product string (or "") */
    uint16_t vid, pid;
    uint32_t width, height;    /**< Streaming format */
    float    fps;              /**< Negotiated frame rate */
    float    measured_fps;     /**< Frames actually received, last 5 s */
    uint32_t kbps;             /**< Received bitrate, last 5 s */
    float    keyframe_interval_s; /**< Time between the last two IDR frames (0 = none yet) */
    uint32_t frames;           /**< Frames received since the stream opened */
    uint32_t connects;         /**< Camera connections since boot */
    char     formats[64];      /**< Formats the camera offers, e.g. "MJPEG H264" */
} usb_camera_status_t;

/** Camera image controls (UVC processing unit) offered to the web UI. */
typedef enum {
    USB_CAMERA_CTRL_BRIGHTNESS,
    USB_CAMERA_CTRL_BACKLIGHT,     /**< Backlight compensation */
    USB_CAMERA_CTRL_GAIN,
    USB_CAMERA_CTRL_POWER_LINE,    /**< 0 off, 1 50 Hz, 2 60 Hz */
    USB_CAMERA_CTRL_COUNT,
} usb_camera_ctrl_id_t;

/** One control as last read from the camera. */
typedef struct {
    bool    available;   /**< Camera offers it and answered the range queries */
    bool    settable;    /**< Camera accepts SET_CUR (and auto mode is not overriding it) */
    bool    saved;       /**< A value is stored and applied on every connect */
    int32_t min, max, step, def, cur;
} usb_camera_ctrl_t;

/** @brief Short name of a control ("brightness", "backlight", "gain", "power_line"). */
const char *usb_camera_ctrl_name(usb_camera_ctrl_id_t id);

/** @brief Control by name, or USB_CAMERA_CTRL_COUNT if unknown. */
usb_camera_ctrl_id_t usb_camera_ctrl_from_name(const char *name);

/** @brief Current state of all controls (unavailable while no camera streams). */
void usb_camera_get_controls(usb_camera_ctrl_t out[USB_CAMERA_CTRL_COUNT]);

/**
 * @brief Set a control and save it, so it is applied again on every connect.
 *
 * Validated against the range the camera reported; the USB request itself is
 * sent from the camera task shortly after this returns.
 * @return ESP_ERR_INVALID_STATE if no camera offers the control,
 *         ESP_ERR_NOT_SUPPORTED if it is read-only, ESP_ERR_INVALID_ARG if out of range.
 */
esp_err_t usb_camera_set_control(usb_camera_ctrl_id_t id, int32_t value);

/** @brief Forget saved values and put the camera's defaults back. */
esp_err_t usb_camera_reset_controls(void);

/**
 * @brief Start the USB host, the UVC driver and the camera manager task.
 *
 * Returns once the USB stack is running; it does not wait for a camera.
 * Cameras can be plugged in and removed at any time. Call after
 * rtsp_server_start().
 */
esp_err_t usb_camera_start(void);

/**
 * @brief Power-cycle the USB host port (root port power off, then on), so a
 *        camera wedged mid-enumeration starts afresh.
 */
esp_err_t usb_camera_power_cycle(void);

/** @brief Current USB camera status. */
void usb_camera_get_status(usb_camera_status_t *out);

/** @brief Human-readable state name. */
const char *usb_camera_state_name(usb_camera_state_t state);

/*
 * Event history. Kept in NVS so that what led up to a failure can still be
 * read after the board restarts (plugging a camera in can brown it out, and
 * the in-memory log turns over in minutes). Recorded by the camera task only.
 */
typedef enum {
    USB_CAMERA_EV_BOOT,          /**< Firmware started; code = esp_reset_reason() */
    USB_CAMERA_EV_CONNECTED,     /**< Camera enumerated; code = connections since boot */
    USB_CAMERA_EV_STREAMING,     /**< Stream opened and started */
    USB_CAMERA_EV_OPEN_FAILED,   /**< Stream open/start failed; code = esp_err_t */
    USB_CAMERA_EV_STALL,         /**< No frames while streaming; code = ms since the last frame */
    USB_CAMERA_EV_GONE,          /**< Camera no longer on the bus while no stream was open */
    USB_CAMERA_EV_DISCONNECTED,  /**< Unplug reported (or found) and cleaned up */
    USB_CAMERA_EV_UNSUPPORTED,   /**< Camera offers no H.264 */
    USB_CAMERA_EV_OVERSIZE,      /**< Frames larger than the frame buffer dropped; code = how many */
    USB_CAMERA_EV_PORT_RESET,    /**< Port power-cycled: the camera stopped answering; code = failed opens */
    USB_CAMERA_EV_HUNG,          /**< Camera task stuck; board restarted; code = step (usb_camera_stage_name()) */
} usb_camera_event_kind_t;

/** @brief Name of a camera task step, as recorded by a "hung" event ("stream_close", ...). */
const char *usb_camera_stage_name(int32_t stage);

/** @brief Step the camera task is in now, and ms since its loop last went round. */
void usb_camera_get_task_state(int32_t *stage, uint32_t *idle_ms);

/** One history entry. Repeats of the previous event only bump count/last_up_s. */
typedef struct {
    uint16_t boot;               /**< Boot number (counts up across restarts) */
    uint8_t  kind;               /**< usb_camera_event_kind_t */
    uint8_t  reserved;
    uint32_t up_s;               /**< Uptime when it first happened, s */
    uint32_t last_up_s;          /**< Uptime of the latest repeat, s */
    uint32_t count;              /**< Times in a row */
    int32_t  code;               /**< See usb_camera_event_kind_t */
    uint32_t frames;             /**< Frames received on the open stream at the time */
    uint32_t lost;               /**< Lost-data counters (transfer errors + dropped frames) since boot */
} usb_camera_event_t;

#define USB_CAMERA_EVENT_MAX 16

/** @brief Short event name ("boot", "stall", ...). */
const char *usb_camera_event_name(uint8_t kind);

/**
 * @brief Copy the event history, oldest first.
 * @param boot  Receives the current boot number (may be NULL)
 * @return Number of entries copied (at most max)
 */
int usb_camera_get_events(usb_camera_event_t *out, int max, uint16_t *boot);

#ifdef __cplusplus
}
#endif
