/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/**
 * @file rtsp_server.c
 * @brief RTSP/RTP server implementing one H264 stream.
 *
 * Implements a minimal RTSP/1.0 server (RFC 2326) with H264 video over RTP
 * (RFC 6184). Stream endpoints:
 *   - /stream     : main stream (MIPI CSI camera module, 1080p, configurable), with audio
 *   - /usb        : USB (UVC) camera, relayed H.264 (CONFIG_USB_CAMERA_ENABLE);
 *                   answers 503 while no camera is connected
 *
 * Each stream runs a capture+encode FreeRTOS task and a server accept task.
 * Encoded frames and audio packets are copied once into reference-counted
 * buffers and queued to a sender task per client, which packetises and
 * sends them over that client's UDP or interleaved-TCP transport. A slow
 * client therefore only delays itself; when its queue overflows it skips
 * to the next keyframe instead of stalling capture for everyone.
 */
#include "rtsp_server.h"
#include "network.h"
#include "camera_init.h"
#include "h264_encoder.h"
#include "audio_init.h"
#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "lwip/ip_addr.h"

#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <errno.h>
#include <inttypes.h>
#include <stdarg.h>

static const char *TAG = "rtsp";

/* Diagnostic counters, reported every 5 s by the encode task */
static uint32_t s_tx_fail;
static int      s_tx_last_errno;
static uint32_t s_tx_dropped;       /* video frames dropped for slow clients */
static uint32_t s_pace_wait_ms;     /* time sender tasks spent waiting on the Wi-Fi pacer */

/* -------------------------------------------------------------------------- */
/*  Constants                                                                  */
/* -------------------------------------------------------------------------- */

#define RTSP_VERSION_STR    "RTSP/1.0"
#define RTSP_RX_BUF_SIZE    2048
#define RTP_MAX_PKT_SIZE    1400   /* UDP payload limit (under 1500 MTU) */
#define RTP_HEADER_LEN      12
#define RTP_TCP_PREFIX_LEN  4      /* RFC 2326 10.12 interleaved header: '$' chan len16 */
#define RTP_TCP_SEND_TIMEOUT_MS 1000
#define RTP_VERSION         2
#define RTP_PT_H264         96     /* Dynamic payload type for H264 */
#define RTP_PT_L16          97     /* Dynamic payload type for L16 PCM */
#define RTP_CLOCK_RATE      90000  /* H264 RTP clock rate (Hz) */
#define AUDIO_RTP_CLOCK_RATE CONFIG_AUDIO_SAMPLE_RATE
#define AUDIO_CHANNELS      1
#define AUDIO_SAMPLE_BYTES  2
#define AUDIO_PKT_MS        20
#define AUDIO_PKT_SAMPLES   (AUDIO_RTP_CLOCK_RATE / (1000 / AUDIO_PKT_MS))
#define AUDIO_PKT_BYTES     (AUDIO_PKT_SAMPLES * AUDIO_CHANNELS * AUDIO_SAMPLE_BYTES)
#define MAX_STREAM_CLIENTS  CONFIG_RTSP_MAX_CLIENTS_PER_STREAM
#if CONFIG_USB_CAMERA_ENABLE
#define RTSP_NUM_STREAMS    2
#else
#define RTSP_NUM_STREAMS    1
#endif
#define TX_QUEUE_DEPTH      32     /* per client: ~0.5 s of video (15/s) + audio (50/s) */
#define TX_TASK_STACK       6144

/* -------------------------------------------------------------------------- */
/*  Data structures                                                            */
/* -------------------------------------------------------------------------- */

/** Per-client RTSP session state. */
typedef struct {
    int    ctrl_fd;           /**< RTSP control TCP socket */
    int    v_rtp_fd;          /**< UDP socket for outgoing video RTP */
    int    a_rtp_fd;          /**< UDP socket for outgoing audio RTP */
    struct sockaddr_in v_rtp_dest; /**< Client video RTP destination (IP:port) */
    struct sockaddr_in a_rtp_dest; /**< Client audio RTP destination (IP:port) */
    struct sockaddr_in v_rtcp_dest;/**< Client video RTCP destination */
    struct sockaddr_in a_rtcp_dest;/**< Client audio RTCP destination */
    char   session_id[32];    /**< RTSP session identifier */
    uint16_t v_seq;           /**< Video RTP sequence number */
    uint16_t a_seq;           /**< Audio RTP sequence number */
    uint32_t v_ssrc;          /**< Video RTP SSRC */
    uint32_t a_ssrc;          /**< Audio RTP SSRC */
    /* RTP timestamps start at 0 for each session (as RTP-Info in the PLAY
     * reply says) and then follow the stream clocks, so they only ever
     * increase and video/audio share a start point. */
    uint32_t v_ts_base;       /**< Stream video clock at this session's first frame */
    uint32_t a_ts_base;       /**< Stream audio clock at this session's first packet */
    uint32_t v_ts_next;       /**< Expected next video RTP timestamp (for RTP-Info) */
    uint32_t a_ts_next;       /**< Expected next audio RTP timestamp */
    bool   v_ts_started;
    bool   a_ts_started;
    bool   playing;           /**< true after PLAY received */
    bool   active;            /**< Session slot is in use */
    bool   video_setup;       /**< track1 SETUP done */
    bool   audio_setup;       /**< track2 SETUP done */
    int    stream_idx;        /**< Parent stream index */
    bool   tcp;               /**< RTP interleaved on ctrl_fd instead of UDP */
    bool   tcp_failed;        /**< An interleaved write failed; session is being torn down */
    uint8_t v_chan;           /**< Interleaved channel for video RTP */
    uint8_t a_chan;           /**< Interleaved channel for audio RTP */
    SemaphoreHandle_t tx_lock;/**< Serialises writes to ctrl_fd (RTSP replies + interleaved RTP) */
    QueueHandle_t tx_queue;   /**< tx_buf_t pointers waiting for this client's sender */
    SemaphoreHandle_t tx_done;/**< Given by the sender task when it has exited */
    TaskHandle_t tx_task;     /**< This client's sender task */
    volatile bool tx_stop;    /**< Asks the sender task to drain and exit */
    bool   need_keyframe;     /**< Queue overflowed: skip video until the next IDR */
    bool   wait_first_idr;    /**< Just started (stream without audio): skip video until an IDR */
} rtsp_session_t;

/** A frame or audio packet shared by the per-client sender queues. Freed by
 *  whichever holder drops the last reference. */
typedef struct {
    uint32_t refs;
    uint32_t pts;             /**< Video: 90 kHz timestamp */
    size_t   len;
    bool     audio;
    bool     keyframe;
    uint8_t  data[];
} tx_buf_t;

/** State for one named RTSP stream. */
typedef struct {
    const char      *path;        /**< e.g. "stream" */
    cam_stream_id_t  cam_stream;
    uint32_t         width;
    uint32_t         height;
    uint32_t         fps;
    uint32_t         bitrate_kbps;
    uint32_t         gop;
    bool             enabled;
    bool             has_audio;       /**< SDP offers the L16 microphone track */
    bool             external;        /**< Frames come from rtsp_server_submit_h264_frame() */
    volatile bool    online;          /**< External source present; DESCRIBE answers 503 while not */

    h264_encoder_handle_t encoder;
    rtsp_session_t   sessions[MAX_STREAM_CLIENTS];
    SemaphoreHandle_t sessions_mutex;
    SemaphoreHandle_t tx_locks[MAX_STREAM_CLIENTS]; /**< One per session slot, kept across reuse */
    QueueHandle_t    tx_queues[MAX_STREAM_CLIENTS]; /**< Likewise, per-slot sender queues */
    SemaphoreHandle_t tx_dones[MAX_STREAM_CLIENTS];

    int              listen_fd;       /**< RTSP TCP listening socket (shared port) */
    uint8_t         *sps;
    size_t           sps_len;
    uint8_t         *pps;
    size_t           pps_len;
} rtsp_stream_t;

static rtsp_stream_t s_streams[RTSP_NUM_STREAMS];
static bool          s_running = false;
static bool          s_external_main_feed = false;

static rtsp_stream_t *stream_by_cam_id(cam_stream_id_t stream)
{
    for (int i = 0; i < RTSP_NUM_STREAMS; i++) {
        if (s_streams[i].cam_stream == stream) {
            return &s_streams[i];
        }
    }
    return NULL;
}

static bool url_has_track(const char *url, const char *track)
{
    return (url && strstr(url, track) != NULL);
}

/* -------------------------------------------------------------------------- */
/*  Utility: generate random session ID                                        */
/* -------------------------------------------------------------------------- */

static void generate_session_id(char *buf, size_t len)
{
    uint32_t r1 = (uint32_t)(esp_timer_get_time() ^ 0xDEAD1234UL);
    uint32_t r2 = (uint32_t)(esp_timer_get_time() ^ 0xBEEF5678UL);
    snprintf(buf, len, "%08"PRIX32"%08"PRIX32, r1, r2);
}

/* -------------------------------------------------------------------------- */
/*  RTP packetization                                                          */
/* -------------------------------------------------------------------------- */

/**
 * @brief Write a 12-byte RTP header into buf.
 */
static void rtp_fill_header(uint8_t *buf, uint8_t payload_type,
                             uint16_t seq, uint32_t ts,
                             uint32_t ssrc, bool marker)
{
    buf[0]  = (RTP_VERSION << 6);
    buf[1]  = (marker ? 0x80 : 0x00) | payload_type;
    buf[2]  = (seq >> 8) & 0xFF;
    buf[3]  = seq & 0xFF;
    buf[4]  = (ts >> 24) & 0xFF;
    buf[5]  = (ts >> 16) & 0xFF;
    buf[6]  = (ts >>  8) & 0xFF;
    buf[7]  = ts & 0xFF;
    buf[8]  = (ssrc >> 24) & 0xFF;
    buf[9]  = (ssrc >> 16) & 0xFF;
    buf[10] = (ssrc >>  8) & 0xFF;
    buf[11] = ssrc & 0xFF;
}

static bool sess_video_ready(const rtsp_session_t *sess)
{
    return sess->active && sess->playing && sess->video_setup && !sess->tcp_failed &&
           (sess->tcp || sess->v_rtp_fd >= 0);
}

static bool sess_audio_ready(const rtsp_session_t *sess)
{
    return sess->active && sess->playing && sess->audio_setup && !sess->tcp_failed &&
           (sess->tcp || sess->a_rtp_fd >= 0);
}

/* -------------------------------------------------------------------------- */
/*  Wi-Fi pacing                                                               */
/* -------------------------------------------------------------------------- */

/*
 * While on Wi-Fi, RTP from all clients leaves at no more than
 * CONFIG_VIDEO_WIFI_PACE_KBPS: one token bucket shared by the sender tasks,
 * because the bottleneck (the SDIO link and the co-processor's queue) is
 * shared too. A sender takes its bytes from the bucket, possibly into debt,
 * and sleeps until the debt would be repaid; nothing is held while it
 * sleeps. Up to PACE_BURST_BYTES go out back to back, so audio and P-frames
 * are not delayed; keyframes are spread out. See the Kconfig help.
 */
#if CONFIG_WIFI_FALLBACK_ENABLE && CONFIG_VIDEO_WIFI_PACE_KBPS > 0
#define PACE_BURST_BYTES    8192
static portMUX_TYPE s_pace_mux = portMUX_INITIALIZER_UNLOCKED;
static int64_t s_pace_last_us;
static int64_t s_pace_tokens = PACE_BURST_BYTES;   /* bytes; negative = debt */

static void pace_wait(size_t len)
{
    if (!network_wifi_active()) {
        return;
    }
    const int64_t rate = (int64_t)CONFIG_VIDEO_WIFI_PACE_KBPS * 1000 / 8;  /* bytes/s */
    int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&s_pace_mux);
    s_pace_tokens += (now - s_pace_last_us) * rate / 1000000;
    if (s_pace_tokens > PACE_BURST_BYTES) {
        s_pace_tokens = PACE_BURST_BYTES;
    }
    s_pace_last_us = now;
    s_pace_tokens -= (int64_t)len;
    int64_t debt = -s_pace_tokens;
    taskEXIT_CRITICAL(&s_pace_mux);
    if (debt > 0) {
        uint32_t ms = (uint32_t)((debt * 1000 + rate - 1) / rate);
        TickType_t ticks = pdMS_TO_TICKS(ms);
        vTaskDelay(ticks ? ticks : 1);
        s_pace_wait_ms += ms;
    }
}
#else
static inline void pace_wait(size_t len) { (void)len; }
#endif

/** Write all of buf to a blocking socket (SO_SNDTIMEO bounds each call). */
static bool send_all(int fd, const uint8_t *buf, size_t len)
{
    while (len > 0) {
        int n = send(fd, buf, len, 0);
        if (n <= 0) {
            return false;
        }
        buf += n;
        len -= (size_t)n;
    }
    return true;
}

/**
 * @brief Send one RTP packet over the session's transport.
 *
 * @param pkt  RTP packet; the RTP_TCP_PREFIX_LEN bytes before it must be
 *             writable so the interleaved header can be built in place.
 */
static void rtp_output(rtsp_session_t *sess, bool audio, uint8_t *pkt, size_t len)
{
    pace_wait(len + RTP_TCP_PREFIX_LEN);
    if (!sess->tcp) {
        int fd = audio ? sess->a_rtp_fd : sess->v_rtp_fd;
        const struct sockaddr_in *dest = audio ? &sess->a_rtp_dest : &sess->v_rtp_dest;
        /* UDP has no flow control: a keyframe burst fills the Ethernet
         * driver's transmit queue (10 DMA buffers, about 3 full packets)
         * and sendto() fails with ENOMEM. Dropping those packets lost about
         * a fifth of the stream, keyframes included, and players showed
         * nothing (osptek over Ethernet). Wait for the queue to drain;
         * this only holds up this session's sender task. */
        for (int tries = 0;; tries++) {
            if (sendto(fd, pkt, len, 0, (const struct sockaddr *)dest, sizeof(*dest)) >= 0) {
                break;
            }
            int err = errno;
            if ((err == ENOMEM || err == ENOBUFS) && tries < 20) {
                vTaskDelay(1);           /* 1 ms: CONFIG_FREERTOS_HZ 1000 */
                continue;
            }
            s_tx_fail++;
            s_tx_last_errno = err;
            break;
        }
        return;
    }

    if (sess->tcp_failed) {
        return;
    }
    uint8_t *frame = pkt - RTP_TCP_PREFIX_LEN;
    frame[0] = '$';
    frame[1] = audio ? sess->a_chan : sess->v_chan;
    frame[2] = (uint8_t)(len >> 8);
    frame[3] = (uint8_t)len;

    xSemaphoreTake(sess->tx_lock, portMAX_DELAY);
    bool ok = send_all(sess->ctrl_fd, frame, len + RTP_TCP_PREFIX_LEN);
    xSemaphoreGive(sess->tx_lock);
    if (!ok) {
        /* A partial write leaves the stream unframeable: drop the client.
         * shutdown() wakes its task out of recv() so it cleans up. */
        s_tx_fail++;
        s_tx_last_errno = errno;
        sess->tcp_failed = true;
        shutdown(sess->ctrl_fd, SHUT_RDWR);
    }
}

/**
 * @brief Send a single NAL unit as one or more RTP packets (FU-A if needed).
 *
 * Follows RFC 6184 Section 5 packetization rules.
 */
static void rtp_send_nal(rtsp_session_t *sess, const uint8_t *nal,
                          size_t nal_len, uint32_t ts, bool last_nal)
{
    if (nal_len == 0) return;

    uint8_t buf[RTP_TCP_PREFIX_LEN + RTP_HEADER_LEN + RTP_MAX_PKT_SIZE];
    uint8_t *pkt = buf + RTP_TCP_PREFIX_LEN;
    const size_t max_payload = RTP_MAX_PKT_SIZE;

    if (nal_len <= max_payload) {
        /* Single NAL unit packet */
         rtp_fill_header(pkt, RTP_PT_H264, sess->v_seq++, ts, sess->v_ssrc, last_nal);
        memcpy(pkt + RTP_HEADER_LEN, nal, nal_len);
        rtp_output(sess, false, pkt, RTP_HEADER_LEN + nal_len);
    } else {
        /* FU-A fragmentation */
        uint8_t nal_hdr = nal[0];
        const uint8_t *payload = nal + 1;
        size_t rem = nal_len - 1;
        bool first = true;

        while (rem > 0) {
            size_t chunk = (rem > (max_payload - 2)) ? (max_payload - 2) : rem;
            bool last = (rem == chunk);

            rtp_fill_header(pkt, RTP_PT_H264, sess->v_seq++, ts, sess->v_ssrc,
                            last && last_nal);

            /* FU indicator */
            pkt[RTP_HEADER_LEN]     = (nal_hdr & 0xE0) | 28; /* NRI | FU-A */
            /* FU header */
            pkt[RTP_HEADER_LEN + 1] = (first ? 0x80 : 0x00)  /* S bit */
                                    | (last  ? 0x40 : 0x00)  /* E bit */
                                    | (nal_hdr & 0x1F);       /* NAL type */
            memcpy(pkt + RTP_HEADER_LEN + 2, payload, chunk);

            rtp_output(sess, false, pkt, RTP_HEADER_LEN + 2 + chunk);
            payload += chunk;
            rem     -= chunk;
            first    = false;
        }
    }
}

/**
 * @brief Send an entire H264 Annex-B frame to one RTSP session.
 *
 * Parses each NAL unit from the Annex-B bitstream and sends via RTP.
 */
static void rtp_send_frame(rtsp_session_t *sess, const h264_frame_t *frame)
{
    const uint8_t *buf = frame->data;
    size_t         len = frame->data_len;
    uint32_t       ts  = frame->pts;
    size_t         i   = 0;

    /* Collect all NAL unit offsets first to detect the last one */
    typedef struct { const uint8_t *ptr; size_t sz; } nal_ref_t;
    nal_ref_t nals[64];
    int nnal = 0;

    while (i < len) {
        /* Skip start code(s) */
        if (i + 3 < len && buf[i] == 0 && buf[i+1] == 0) {
            if (buf[i+2] == 1) {
                i += 3;
            } else if (buf[i+2] == 0 && i + 4 < len && buf[i+3] == 1) {
                i += 4;
            } else {
                i++;
                continue;
            }
            /* Find end of this NAL unit: the next start code, or the end of
             * the buffer. (Stopping the scan short of the end without
             * extending j used to drop the last 3 bytes of every frame.) */
            size_t j = i;
            bool found_next = false;
            while (j + 2 < len) {
                if (buf[j] == 0 && buf[j+1] == 0 &&
                    (buf[j+2] == 1 || (j + 3 < len && buf[j+2] == 0 && buf[j+3] == 1))) {
                    found_next = true;
                    break;
                }
                j++;
            }
            if (!found_next) j = len;
            if (j > i && nnal < 64) {
                nals[nnal].ptr = buf + i;
                nals[nnal].sz  = j - i;
                nnal++;
            } else if (nnal >= 64) {
                ESP_LOGW(TAG, "NAL unit limit (64) reached; truncating frame");
            }
            i = j;
        } else {
            i++;
        }
    }

    for (int k = 0; k < nnal; k++) {
        rtp_send_nal(sess, nals[k].ptr, nals[k].sz, ts, (k == nnal - 1));
    }
}

static void rtp_send_audio(rtsp_session_t *sess, const uint8_t *pcm_le, size_t len,
                           uint32_t ts)
{
    if (len == 0 || !sess) {
        return;
    }

    if (len > RTP_MAX_PKT_SIZE) {
        len = RTP_MAX_PKT_SIZE;
    }
    if (len & 1U) {
        len -= 1U;
    }
    if (len == 0) {
        return;
    }

    uint8_t buf[RTP_TCP_PREFIX_LEN + RTP_HEADER_LEN + RTP_MAX_PKT_SIZE];
    uint8_t *pkt = buf + RTP_TCP_PREFIX_LEN;
    rtp_fill_header(pkt, RTP_PT_L16, sess->a_seq++, ts, sess->a_ssrc, false);

    /* RTP L16 payload is big-endian; ES I2S PCM is little-endian. */
    for (size_t i = 0; i < len; i += 2) {
        pkt[RTP_HEADER_LEN + i]     = pcm_le[i + 1];
        pkt[RTP_HEADER_LEN + i + 1] = pcm_le[i];
    }

    rtp_output(sess, true, pkt, RTP_HEADER_LEN + len);
    sess->a_ts_next = ts + (uint32_t)(len / AUDIO_SAMPLE_BYTES);
}

/* -------------------------------------------------------------------------- */
/*  Per-client sender queues                                                   */
/* -------------------------------------------------------------------------- */

static uint32_t sess_fps(const rtsp_session_t *sess)
{
    uint32_t fps = s_streams[sess->stream_idx].fps;
    return fps ? fps : 15;
}

static void tx_buf_release(tx_buf_t *b)
{
    if (__atomic_sub_fetch(&b->refs, 1, __ATOMIC_ACQ_REL) == 0) {
        heap_caps_free(b);
    }
}

/** Sender task, one per client: packetise and send whatever is queued. */
static void session_tx_task(void *arg)
{
    rtsp_session_t *sess = (rtsp_session_t *)arg;
    tx_buf_t *b;

    while (!sess->tx_stop) {
        if (xQueueReceive(sess->tx_queue, &b, pdMS_TO_TICKS(100)) != pdTRUE) {
            continue;
        }
        if (!sess->tx_stop) {
            if (b->audio) {
                if (sess_audio_ready(sess)) {
                    if (!sess->a_ts_started) {
                        sess->a_ts_base = b->pts;
                        sess->a_ts_started = true;
                    }
                    rtp_send_audio(sess, b->data, b->len, b->pts - sess->a_ts_base);
                }
            } else if (sess_video_ready(sess)) {
                if (!sess->v_ts_started) {
                    sess->v_ts_base = b->pts;
                    sess->v_ts_started = true;
                }
                h264_frame_t frame = {
                    .data = b->data, .data_len = b->len,
                    .is_keyframe = b->keyframe, .pts = b->pts - sess->v_ts_base,
                };
                rtp_send_frame(sess, &frame);
                sess->v_ts_next = frame.pts + RTP_CLOCK_RATE / sess_fps(sess);
            }
        }
        tx_buf_release(b);
    }
    while (xQueueReceive(sess->tx_queue, &b, 0) == pdTRUE) {
        tx_buf_release(b);
    }
    xSemaphoreGive(sess->tx_done);
    vTaskDelete(NULL);
}

/**
 * @brief Queue one video frame or audio packet to every ready client.
 *
 * The data is copied once (into PSRAM) and shared by reference. A client
 * whose queue is full loses the item; for video it then waits for the next
 * keyframe, since P-frames after a gap cannot be decoded cleanly anyway.
 */
static void stream_fan_out(rtsp_stream_t *st, bool audio, const uint8_t *data,
                           size_t len, uint32_t pts, bool keyframe)
{
    if (xSemaphoreTake(st->sessions_mutex, pdMS_TO_TICKS(10)) != pdTRUE) {
        return;
    }
    rtsp_session_t *targets[MAX_STREAM_CLIENTS];
    int n = 0;
    for (int i = 0; i < MAX_STREAM_CLIENTS; i++) {
        rtsp_session_t *sess = &st->sessions[i];
        if (!sess->tx_task || sess->tx_stop) {
            continue;
        }
        if (audio ? !sess_audio_ready(sess) : !sess_video_ready(sess)) {
            continue;
        }
        if (!audio && sess->need_keyframe && !keyframe) {
            s_tx_dropped++;
            continue;
        }
        if (!audio && sess->wait_first_idr && !keyframe) {
            continue;                    /* not counted: nothing was lost */
        }
        targets[n++] = sess;
    }
    tx_buf_t *b = NULL;
    if (n > 0) {
        b = heap_caps_malloc(sizeof(tx_buf_t) + len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (b) {
        b->refs     = n;
        b->pts      = pts;
        b->len      = len;
        b->audio    = audio;
        b->keyframe = keyframe;
        memcpy(b->data, data, len);
        for (int k = 0; k < n; k++) {
            rtsp_session_t *sess = targets[k];
            if (xQueueSend(sess->tx_queue, &b, 0) != pdTRUE) {
                tx_buf_release(b);
                if (!audio) {
                    sess->need_keyframe = true;
                    s_tx_dropped++;
                }
            } else if (!audio && keyframe) {
                sess->need_keyframe = false;
                sess->wait_first_idr = false;
            }
        }
    }
    xSemaphoreGive(st->sessions_mutex);
}

/* -------------------------------------------------------------------------- */
/*  SDP generation                                                             */
/* -------------------------------------------------------------------------- */

static int build_sdp(const rtsp_stream_t *st, char *buf, size_t buf_size,
                     const char *server_ip)
{
    /* Base64-encode SPS and PPS for sprop-parameter-sets */
    static const char b64_table[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

    char spspps_b64[256] = {0};
    size_t out_idx = 0;
    /* Encode SPS */
    for (size_t i = 0; i < st->sps_len && out_idx + 4 < sizeof(spspps_b64); i += 3) {
        uint32_t v = (st->sps[i] << 16)
                   | (i+1 < st->sps_len ? st->sps[i+1] << 8 : 0)
                   | (i+2 < st->sps_len ? st->sps[i+2]      : 0);
        spspps_b64[out_idx++] = b64_table[(v>>18)&0x3F];
        spspps_b64[out_idx++] = b64_table[(v>>12)&0x3F];
        spspps_b64[out_idx++] = (i+1 < st->sps_len) ? b64_table[(v>>6)&0x3F] : '=';
        spspps_b64[out_idx++] = (i+2 < st->sps_len) ? b64_table[v&0x3F]     : '=';
    }
    if (out_idx < sizeof(spspps_b64) - 1) spspps_b64[out_idx++] = ',';
    /* Encode PPS */
    for (size_t i = 0; i < st->pps_len && out_idx + 4 < sizeof(spspps_b64); i += 3) {
        uint32_t v = (st->pps[i] << 16)
                   | (i+1 < st->pps_len ? st->pps[i+1] << 8 : 0)
                   | (i+2 < st->pps_len ? st->pps[i+2]      : 0);
        spspps_b64[out_idx++] = b64_table[(v>>18)&0x3F];
        spspps_b64[out_idx++] = b64_table[(v>>12)&0x3F];
        spspps_b64[out_idx++] = (i+1 < st->pps_len) ? b64_table[(v>>6)&0x3F] : '=';
        spspps_b64[out_idx++] = (i+2 < st->pps_len) ? b64_table[v&0x3F]     : '=';
    }
    spspps_b64[out_idx] = '\0';

    /* profile-level-id must describe the real bitstream: take it from SPS
     * bytes 1-3 (profile_idc, constraint flags, level_idc). */
    char fmtp_extra[320] = "";
    if (st->sps_len >= 4 && st->pps_len > 0) {
        snprintf(fmtp_extra, sizeof(fmtp_extra),
                 ";profile-level-id=%02X%02X%02X;sprop-parameter-sets=%s",
                 st->sps[1], st->sps[2], st->sps[3], spspps_b64);
    }

    int n = snprintf(buf, buf_size,
        "v=0\r\n"
        "o=- 0 0 IN IP4 %s\r\n"
        "s=ESP32-P4 %s\r\n"
        "c=IN IP4 0.0.0.0\r\n"
        "t=0 0\r\n"
        "a=tool:esp32-p4-camera\r\n"
        "a=type:broadcast\r\n"
        "a=control:*\r\n"
        "m=video 0 RTP/AVP %d\r\n"
        "a=rtpmap:%d H264/%d\r\n"
        "a=fmtp:%d packetization-mode=1%s\r\n"
        "a=control:track1\r\n",
        server_ip, st->path,
        RTP_PT_H264, RTP_PT_H264, RTP_CLOCK_RATE,
        RTP_PT_H264, fmtp_extra);
    if (st->has_audio && n > 0 && (size_t)n < buf_size) {
        n += snprintf(buf + n, buf_size - n,
            "m=audio 0 RTP/AVP %d\r\n"
            "a=rtpmap:%d L16/%d/%d\r\n"
            "a=control:track2\r\n",
            RTP_PT_L16, RTP_PT_L16, AUDIO_RTP_CLOCK_RATE, AUDIO_CHANNELS);
    }
    return n;
}

/* -------------------------------------------------------------------------- */
/*  RTSP request parsing                                                       */
/* -------------------------------------------------------------------------- */

typedef struct {
    char method[16];
    char url[256];
    char version[16];
    int  cseq;
    char transport[256];
    char session_id[64];
} rtsp_request_t;

static bool parse_rtsp_request(const char *raw, rtsp_request_t *req)
{
    memset(req, 0, sizeof(*req));
    /* First line: METHOD URL VERSION */
    int n = sscanf(raw, "%15s %255s %15s", req->method, req->url, req->version);
    if (n < 3) return false;
    /* Headers */
    const char *p;
    p = strstr(raw, "\r\nCSeq:");
    if (!p) p = strstr(raw, "\r\nCseq:");
    if (p) sscanf(p + 7, " %d", &req->cseq);

    p = strstr(raw, "\r\nTransport:");
    if (p) {
        const char *end = strstr(p + 12, "\r\n");
        if (end) {
            size_t l = (size_t)(end - p - 12);
            if (l >= sizeof(req->transport)) l = sizeof(req->transport) - 1;
            memcpy(req->transport, p + 12, l);
            /* Skip leading space */
            char *t = req->transport;
            while (*t == ' ') t++;
            memmove(req->transport, t, strlen(t) + 1);
        }
    }
    p = strstr(raw, "\r\nSession:");
    if (p) {
        sscanf(p + 10, " %63[^;\r\n]", req->session_id);
    }
    return true;
}

/**
 * @brief Extract client RTP port from a Transport header.
 *
 * Example: "RTP/AVP;unicast;client_port=5004-5005"
 */
static bool parse_client_ports(const char *transport,
                                uint16_t *rtp_port, uint16_t *rtcp_port)
{
    const char *p = strstr(transport, "client_port=");
    if (!p) return false;
    int r, c;
    if (sscanf(p + 12, "%d-%d", &r, &c) == 2) {
        *rtp_port  = (uint16_t)r;
        *rtcp_port = (uint16_t)c;
        return true;
    }
    if (sscanf(p + 12, "%d", &r) == 1) {
        *rtp_port  = (uint16_t)r;
        *rtcp_port = (uint16_t)(r + 1);
        return true;
    }
    return false;
}

/* -------------------------------------------------------------------------- */
/*  RTSP response helpers                                                      */
/* -------------------------------------------------------------------------- */

/** tx lock of the session whose control socket is fd (NULL before a session exists). */
static SemaphoreHandle_t tx_lock_for_fd(int fd)
{
    for (int s = 0; s < (int)(sizeof(s_streams) / sizeof(s_streams[0])); s++) {
        for (int i = 0; i < MAX_STREAM_CLIENTS; i++) {
            rtsp_session_t *sess = &s_streams[s].sessions[i];
            if (sess->active && sess->ctrl_fd == fd) {
                return sess->tx_lock;
            }
        }
    }
    return NULL;
}

static void send_responsef(int fd, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    va_list ap_copy;
    va_copy(ap_copy, ap);

    int needed = vsnprintf(NULL, 0, fmt, ap_copy);
    va_end(ap_copy);
    if (needed <= 0) {
        va_end(ap);
        return;
    }

    char *resp = malloc((size_t)needed + 1);
    if (!resp) {
        va_end(ap);
        return;
    }

    vsnprintf(resp, (size_t)needed + 1, fmt, ap);
    va_end(ap);
    SemaphoreHandle_t lock = tx_lock_for_fd(fd);
    if (lock) {
        xSemaphoreTake(lock, portMAX_DELAY);
    }
    send_all(fd, (const uint8_t *)resp, (size_t)needed);
    if (lock) {
        xSemaphoreGive(lock);
    }
    free(resp);
}

#define SEND_RESPONSE(fd, ...) send_responsef(fd, __VA_ARGS__)

static void send_error(int fd, int cseq, int code, const char *msg)
{
    SEND_RESPONSE(fd,
        "RTSP/1.0 %d %s\r\n"
        "CSeq: %d\r\n"
        "\r\n",
        code, msg, cseq);
}

/* -------------------------------------------------------------------------- */
/*  Client handler task                                                        */
/* -------------------------------------------------------------------------- */

typedef struct {
    int           ctrl_fd;
    int           stream_idx;
    struct sockaddr_in peer;
} client_args_t;

static void rtsp_client_task(void *arg)
{
    client_args_t *ca = (client_args_t *)arg;
    int ctrl_fd       = ca->ctrl_fd;
    int stream_idx    = ca->stream_idx;
    struct sockaddr_in peer = ca->peer;
    free(ca);

    rtsp_stream_t *st = &s_streams[stream_idx];
    char peer_ip[INET_ADDRSTRLEN];
    inet_ntop(AF_INET, &peer.sin_addr, peer_ip, sizeof(peer_ip));
    ESP_LOGI(TAG, "Client connected: %s (stream=%s)", peer_ip, st->path);

    /* Allocate a session slot */
    rtsp_session_t *sess = NULL;
    xSemaphoreTake(st->sessions_mutex, portMAX_DELAY);
    for (int i = 0; i < MAX_STREAM_CLIENTS; i++) {
        if (!st->sessions[i].active) {
            sess = &st->sessions[i];
            memset(sess, 0, sizeof(*sess));
            sess->active     = true;
            sess->ctrl_fd    = ctrl_fd;
            sess->stream_idx = stream_idx;
            sess->v_ssrc     = (uint32_t)esp_timer_get_time();
            sess->a_ssrc     = (uint32_t)(esp_timer_get_time() ^ 0xA5A55A5AUL);
            sess->v_rtp_fd   = -1;
            sess->a_rtp_fd   = -1;
            sess->tx_lock    = st->tx_locks[i];
            sess->tx_queue   = st->tx_queues[i];
            sess->tx_done    = st->tx_dones[i];
            generate_session_id(sess->session_id, sizeof(sess->session_id));
            if (xTaskCreate(session_tx_task, "rtsp_tx", TX_TASK_STACK, sess,
                            configMAX_PRIORITIES - 3, &sess->tx_task) != pdPASS) {
                ESP_LOGE(TAG, "Failed to create sender task");
                sess->active = false;
                sess = NULL;
            }
            break;
        }
    }
    xSemaphoreGive(st->sessions_mutex);

    if (!sess) {
        ESP_LOGW(TAG, "No free session slots for stream %s", st->path);
        send_error(ctrl_fd, 0, 503, "Service Unavailable");
        close(ctrl_fd);
        vTaskDelete(NULL);
        return;
    }

    char *rx_buf = calloc(1, RTSP_RX_BUF_SIZE);
    if (!rx_buf) {
        ESP_LOGE(TAG, "Failed to allocate RTSP RX buffer");
        sess->tx_stop = true;
        xSemaphoreTake(sess->tx_done, portMAX_DELAY);
        xSemaphoreTake(st->sessions_mutex, portMAX_DELAY);
        sess->tx_task = NULL;
        sess->active = false;
        xSemaphoreGive(st->sessions_mutex);
        close(ctrl_fd);
        vTaskDelete(NULL);
        return;
    }
    size_t rx_len = 0;
    char   server_ip[INET_ADDRSTRLEN] = "0.0.0.0";

    /* Determine local IP from socket */
    struct sockaddr_in local;
    socklen_t local_len = sizeof(local);
    if (getsockname(ctrl_fd, (struct sockaddr *)&local, &local_len) == 0) {
        inet_ntop(AF_INET, &local.sin_addr, server_ip, sizeof(server_ip));
    }

    size_t skip = 0;   /* bytes of an interleaved ('$') frame still to discard */
    bool   have_req = false;

    while (s_running && sess->active) {
        if (!have_req) {
            int n = recv(ctrl_fd, rx_buf + rx_len, RTSP_RX_BUF_SIZE - rx_len - 1, 0);
            if (n <= 0) {
                ESP_LOGI(TAG, "Client %s disconnected", peer_ip);
                break;
            }
            rx_len += n;
        }

        /* With TCP transport the client interleaves RTCP ('$' chan len16 data)
         * with its RTSP requests on this socket; drop those frames. */
        size_t off = 0;
        while (off < rx_len) {
            if (skip > 0) {
                size_t k = (rx_len - off < skip) ? rx_len - off : skip;
                off  += k;
                skip -= k;
            } else if (rx_buf[off] == '$') {
                if (rx_len - off < RTP_TCP_PREFIX_LEN) {
                    break;
                }
                skip = RTP_TCP_PREFIX_LEN +
                       (((uint8_t)rx_buf[off + 2] << 8) | (uint8_t)rx_buf[off + 3]);
            } else {
                break;
            }
        }
        if (off > 0) {
            memmove(rx_buf, rx_buf + off, rx_len - off);
            rx_len -= off;
        }
        rx_buf[rx_len] = '\0';

        /* Check for complete request (ends with \r\n\r\n) */
        char *req_end = strstr(rx_buf, "\r\n\r\n");
        if (!req_end) {
            have_req = false;
            if (rx_len >= RTSP_RX_BUF_SIZE - 1) {
                rx_len = 0;  /* oversized/garbage request */
            }
            continue;
        }
        req_end += 4;

        rtsp_request_t req;
        bool parsed = parse_rtsp_request(rx_buf, &req);

        /* Keep whatever followed this request (pipelined data or RTCP) */
        size_t used = (size_t)(req_end - rx_buf);
        memmove(rx_buf, req_end, rx_len - used);
        rx_len -= used;
        rx_buf[rx_len] = '\0';
        have_req = (rx_len > 0);

        if (!parsed) {
            send_error(ctrl_fd, 0, 400, "Bad Request");
            continue;
        }

        ESP_LOGD(TAG, "%s %s CSeq=%d", req.method, req.url, req.cseq);

        if (strcmp(req.method, "OPTIONS") == 0) {
            SEND_RESPONSE(ctrl_fd,
                "RTSP/1.0 200 OK\r\n"
                "CSeq: %d\r\n"
                "Public: OPTIONS, DESCRIBE, SETUP, PLAY, PAUSE, TEARDOWN\r\n"
                "\r\n",
                req.cseq);

        } else if (strcmp(req.method, "DESCRIBE") == 0) {
            if (st->external && (!st->online || st->sps_len == 0 || st->pps_len == 0)) {
                /* Source absent (USB camera unplugged) or no parameter sets
                 * seen yet: tell the client to come back later. */
                SEND_RESPONSE(ctrl_fd,
                    "RTSP/1.0 503 Service Unavailable\r\n"
                    "CSeq: %d\r\n"
                    "Retry-After: 5\r\n"
                    "\r\n",
                    req.cseq);
                continue;
            }
            char *sdp = calloc(1, 1024);
            if (!sdp) {
                send_error(ctrl_fd, req.cseq, 500, "Internal Server Error");
                continue;
            }
            /* SPS/PPS only exist after the encoder's first IDR, which is
             * usually after server start; pick them up on first DESCRIBE. */
            if (st->encoder && (st->sps_len == 0 || st->pps_len == 0)) {
                size_t sl = 64, pl = 32;
                if (h264_encoder_get_spspps(st->encoder, st->sps, &sl, st->pps, &pl) == ESP_OK &&
                    sl > 0 && pl > 0) {
                    st->sps_len = sl;
                    st->pps_len = pl;
                }
            }
            int sdp_len = build_sdp(st, sdp, 1024, server_ip);

            SEND_RESPONSE(ctrl_fd,
                "RTSP/1.0 200 OK\r\n"
                "CSeq: %d\r\n"
                "Content-Type: application/sdp\r\n"
                "Content-Length: %d\r\n"
                "\r\n"
                "%s",
                req.cseq, sdp_len, sdp);
            free(sdp);

        } else if (strcmp(req.method, "SETUP") == 0) {
            bool is_audio = url_has_track(req.url, "track2");
            if (is_audio && !st->has_audio) {
                send_error(ctrl_fd, req.cseq, 404, "Not Found");
                continue;
            }

            if (strstr(req.transport, "RTP/AVP/TCP") || strstr(req.transport, "interleaved=")) {
                /* RTP interleaved on this RTSP connection (RFC 2326 10.12) */
                int c0 = is_audio ? 2 : 0, c1 = c0 + 1;
                const char *il = strstr(req.transport, "interleaved=");
                if (il && sscanf(il + 12, "%d-%d", &c0, &c1) < 1) {
                    c0 = is_audio ? 2 : 0;
                }
                if (c0 < 0 || c0 > 254) {
                    send_error(ctrl_fd, req.cseq, 461, "Unsupported Transport");
                    continue;
                }
                c1 = c0 + 1;
                if (sess->video_setup || sess->audio_setup) {
                    if (!sess->tcp) {
                        /* Mixing UDP and TCP tracks in one session is not supported */
                        send_error(ctrl_fd, req.cseq, 461, "Unsupported Transport");
                        continue;
                    }
                }
                if (!sess->tcp) {
                    struct timeval tv = {
                        .tv_sec  = RTP_TCP_SEND_TIMEOUT_MS / 1000,
                        .tv_usec = (RTP_TCP_SEND_TIMEOUT_MS % 1000) * 1000,
                    };
                    setsockopt(ctrl_fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
                    int one = 1;
                    setsockopt(ctrl_fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
                }
                sess->tcp = true;
                if (is_audio) {
                    sess->a_chan = (uint8_t)c0;
                    sess->audio_setup = true;
                } else {
                    sess->v_chan = (uint8_t)c0;
                    sess->video_setup = true;
                }
                SEND_RESPONSE(ctrl_fd,
                    "RTSP/1.0 200 OK\r\n"
                    "CSeq: %d\r\n"
                    "Session: %s;timeout=60\r\n"
                    "Transport: RTP/AVP/TCP;unicast;interleaved=%d-%d\r\n"
                    "\r\n",
                    req.cseq, sess->session_id, c0, c1);
                continue;
            }

            if (sess->tcp) {
                send_error(ctrl_fd, req.cseq, 461, "Unsupported Transport");
                continue;
            }

            uint16_t rtp_port = 0, rtcp_port = 0;
            if (!parse_client_ports(req.transport, &rtp_port, &rtcp_port)) {
                send_error(ctrl_fd, req.cseq, 461, "Unsupported Transport");
                continue;
            }

            /* Create UDP socket for RTP */
            int *rtp_fd = is_audio ? &sess->a_rtp_fd : &sess->v_rtp_fd;
            if (*rtp_fd >= 0) {
                close(*rtp_fd);
            }
            *rtp_fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
            if (*rtp_fd < 0) {
                send_error(ctrl_fd, req.cseq, 500, "Internal Server Error");
                continue;
            }

            /* Bind to an ephemeral port */
            struct sockaddr_in bind_addr = {
                .sin_family      = AF_INET,
                .sin_addr.s_addr = INADDR_ANY,
                .sin_port        = 0,
            };
            bind(*rtp_fd, (struct sockaddr *)&bind_addr, sizeof(bind_addr));

            /* Get bound port */
            socklen_t blen = sizeof(bind_addr);
            getsockname(*rtp_fd, (struct sockaddr *)&bind_addr, &blen);
            uint16_t server_rtp_port  = ntohs(bind_addr.sin_port);
            uint16_t server_rtcp_port = server_rtp_port + 1;

            /* Set RTP destination */
            if (is_audio) {
                sess->a_rtp_dest.sin_family      = AF_INET;
                sess->a_rtp_dest.sin_addr        = peer.sin_addr;
                sess->a_rtp_dest.sin_port        = htons(rtp_port);
                sess->a_rtcp_dest.sin_family     = AF_INET;
                sess->a_rtcp_dest.sin_addr       = peer.sin_addr;
                sess->a_rtcp_dest.sin_port       = htons(rtcp_port);
                sess->audio_setup = true;
            } else {
                sess->v_rtp_dest.sin_family      = AF_INET;
                sess->v_rtp_dest.sin_addr        = peer.sin_addr;
                sess->v_rtp_dest.sin_port        = htons(rtp_port);
                sess->v_rtcp_dest.sin_family     = AF_INET;
                sess->v_rtcp_dest.sin_addr       = peer.sin_addr;
                sess->v_rtcp_dest.sin_port       = htons(rtcp_port);
                sess->video_setup = true;
            }

            SEND_RESPONSE(ctrl_fd,
                "RTSP/1.0 200 OK\r\n"
                "CSeq: %d\r\n"
                "Session: %s;timeout=60\r\n"
                "Transport: RTP/AVP;unicast;client_port=%"PRIu16"-%"PRIu16
                ";server_port=%"PRIu16"-%"PRIu16"\r\n"
                "\r\n",
                req.cseq, sess->session_id,
                rtp_port, rtcp_port,
                server_rtp_port, server_rtcp_port);

        } else if (strcmp(req.method, "PLAY") == 0) {
            if (st->has_audio) {
                SEND_RESPONSE(ctrl_fd,
                    "RTSP/1.0 200 OK\r\n"
                    "CSeq: %d\r\n"
                    "Session: %s\r\n"
                    "RTP-Info: url=%s/track1;seq=%"PRIu16";rtptime=%"PRIu32",url=%s/track2;seq=%"PRIu16";rtptime=%"PRIu32"\r\n"
                    "\r\n",
                    req.cseq, sess->session_id,
                    req.url, sess->v_seq, sess->v_ts_next,
                    req.url, sess->a_seq, sess->a_ts_next);
            } else {
                SEND_RESPONSE(ctrl_fd,
                    "RTSP/1.0 200 OK\r\n"
                    "CSeq: %d\r\n"
                    "Session: %s\r\n"
                    "RTP-Info: url=%s/track1;seq=%"PRIu16";rtptime=%"PRIu32"\r\n"
                    "\r\n",
                    req.cseq, sess->session_id,
                    req.url, sess->v_seq, sess->v_ts_next);
            }
            /* Start video at a keyframe: P-frames before the first one cannot
             * be decoded, and viewers show them as a green picture (up to
             * 5 s on the USB camera, whose keyframe interval is its own).
             * Not with audio: both RTP clocks start at PLAY (RTP-Info), and
             * delaying the first video frame would put video behind audio. */
            sess->wait_first_idr = !st->has_audio;
            sess->playing = true;
            if (sess->tcp) {
                ESP_LOGI(TAG, "PLAY: %s (RTP over RTSP/TCP, video ch %u)",
                         peer_ip, sess->v_chan);
            } else {
                ESP_LOGI(TAG, "PLAY: %s -> %s:%"PRIu16" (UDP)",
                         peer_ip, peer_ip, ntohs(sess->v_rtp_dest.sin_port));
            }

        } else if (strcmp(req.method, "PAUSE") == 0) {
            sess->playing = false;
            SEND_RESPONSE(ctrl_fd,
                "RTSP/1.0 200 OK\r\n"
                "CSeq: %d\r\n"
                "Session: %s\r\n"
                "\r\n",
                req.cseq, sess->session_id);

        } else if (strcmp(req.method, "TEARDOWN") == 0) {
            SEND_RESPONSE(ctrl_fd,
                "RTSP/1.0 200 OK\r\n"
                "CSeq: %d\r\n"
                "Session: %s\r\n"
                "\r\n",
                req.cseq, sess->session_id);
            break;

        } else if (strcmp(req.method, "GET_PARAMETER") == 0) {
            /* Keep-alive */
            SEND_RESPONSE(ctrl_fd,
                "RTSP/1.0 200 OK\r\n"
                "CSeq: %d\r\n"
                "Session: %s\r\n"
                "\r\n",
                req.cseq, sess->session_id);
        } else {
            send_error(ctrl_fd, req.cseq, 501, "Not Implemented");
        }
    }

    /* Stop the sender: no more frames are queued once playing is cleared
     * (under the mutex, which fan-out holds), shutdown() unblocks a send()
     * stuck on a stalled client, and the task drains its queue on exit. */
    xSemaphoreTake(st->sessions_mutex, portMAX_DELAY);
    sess->playing = false;
    sess->tx_stop = true;
    xSemaphoreGive(st->sessions_mutex);
    shutdown(ctrl_fd, SHUT_RDWR);
    xSemaphoreTake(sess->tx_done, portMAX_DELAY);

    /* Clean up session */
    xSemaphoreTake(st->sessions_mutex, portMAX_DELAY);
    sess->tx_task = NULL;
    if (sess->v_rtp_fd >= 0) {
        close(sess->v_rtp_fd);
        sess->v_rtp_fd = -1;
    }
    if (sess->a_rtp_fd >= 0) {
        close(sess->a_rtp_fd);
        sess->a_rtp_fd = -1;
    }
    sess->active  = false;
    sess->playing = false;
    xSemaphoreGive(st->sessions_mutex);

    close(ctrl_fd);
    free(rx_buf);
    ESP_LOGI(TAG, "Client %s session ended (stream=%s)", peer_ip, st->path);
    vTaskDelete(NULL);
}

/* -------------------------------------------------------------------------- */
/*  Encode + RTP dispatch task (one per stream)                               */
/* -------------------------------------------------------------------------- */

static volatile uint32_t s_main_kbps = CONFIG_VIDEO_MAIN_BITRATE_KBPS;
static volatile uint32_t s_main_measured_kbps;

uint32_t rtsp_server_main_bitrate_kbps(void)
{
    return s_main_kbps;
}

uint32_t rtsp_server_main_measured_kbps(void)
{
    return s_main_measured_kbps;
}

static void stream_encode_task(void *arg)
{
    rtsp_stream_t *st = (rtsp_stream_t *)arg;
    cam_frame_t    raw_frame;
    h264_frame_t   enc_frame;

    ESP_LOGI(TAG, "Encode task started for stream '%s'", st->path);

    uint32_t n_frames = 0, n_timeouts = 0, n_enc_fail = 0;
    int64_t  enc_us = 0, send_us = 0, max_send_us = 0;
    size_t   enc_bytes = 0;
    int64_t  stats_start = esp_timer_get_time();

#if CONFIG_WIFI_FALLBACK_ENABLE
    uint32_t cur_kbps = st->bitrate_kbps;
    int64_t  last_net_check = 0;
#endif
    while (s_running) {
        int64_t now = esp_timer_get_time();
#if CONFIG_WIFI_FALLBACK_ENABLE
        /* Lower bitrate while on the Wi-Fi fallback (the link carries one
         * 4 Mbit/s stream, not two). Changed between frames, in this task. */
        if (now - last_net_check >= 1000000) {
            last_net_check = now;
            uint32_t want = network_wifi_active() ? CONFIG_VIDEO_WIFI_BITRATE_KBPS : st->bitrate_kbps;
            if (want != cur_kbps) {
                esp_err_t r = h264_encoder_set_bitrate(st->encoder, want);
                ESP_LOGW(TAG, "'%s': bitrate %"PRIu32" -> %"PRIu32" kbps (%s): %s", st->path,
                         cur_kbps, want, network_wifi_active() ? "Wi-Fi" : "Ethernet", esp_err_to_name(r));
                if (r == ESP_OK) {
                    cur_kbps = want;
                    s_main_kbps = want;
                }
            }
        }
#endif
        if (now - stats_start >= 5000000) {
            float secs = (now - stats_start) / 1e6f;
            uint32_t n = n_frames ? n_frames : 1;
            ESP_LOGI(TAG, "stats: fps=%.1f kbps=%.0f enc=%lldms queue=%lldms(max %lld) "
                     "cam_timeouts=%"PRIu32" enc_fail=%"PRIu32" tx_fail=%"PRIu32"(errno %d) "
                     "dropped=%"PRIu32" pace=%"PRIu32"ms "
                     "free_int=%u free_psram=%u",
                     n_frames / secs, enc_bytes * 8 / 1000.0f / secs,
                     enc_us / n / 1000, send_us / n / 1000, max_send_us / 1000,
                     n_timeouts, n_enc_fail, s_tx_fail, s_tx_last_errno, s_tx_dropped,
                     s_pace_wait_ms,
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
            s_main_measured_kbps = (uint32_t)(enc_bytes * 8 / 1000.0f / secs);
            n_frames = n_timeouts = n_enc_fail = s_tx_fail = s_tx_dropped = s_pace_wait_ms = 0;
            s_tx_last_errno = 0;
            enc_us = send_us = max_send_us = 0;
            enc_bytes = 0;
            stats_start = now;
        }

        /* Dequeue raw camera frame */
        esp_err_t ret = camera_dequeue_frame(st->cam_stream, &raw_frame, 200);
        if (ret == ESP_ERR_TIMEOUT) {
            n_timeouts++;
            continue;
        }
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "camera_dequeue_frame error: %s", esp_err_to_name(ret));
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        /* Encode to H264 */
        int64_t t0 = esp_timer_get_time();
        ret = h264_encoder_encode(st->encoder, &raw_frame, &enc_frame);
        int64_t t1 = esp_timer_get_time();
        if (ret != ESP_OK) {
            n_enc_fail++;
            camera_queue_frame(&raw_frame);
            continue;
        }
        n_frames++;
        enc_us += t1 - t0;
        enc_bytes += enc_frame.data_len;

        /* Return camera buffer immediately */
        camera_queue_frame(&raw_frame);

        /* Hand to the per-client senders */
        stream_fan_out(st, false, enc_frame.data, enc_frame.data_len,
                       enc_frame.pts, enc_frame.is_keyframe);
        int64_t dt = esp_timer_get_time() - t1;
        send_us += dt;
        if (dt > max_send_us) max_send_us = dt;

        /* Small yield to prevent starving other tasks */
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    ESP_LOGI(TAG, "Encode task ended for stream '%s'", st->path);
    vTaskDelete(NULL);
}

static void stream_audio_task(void *arg)
{
    (void)arg;
    uint8_t pcm[AUDIO_PKT_BYTES];
    uint32_t audio_clock = 0;   /* in samples (the L16 RTP clock) */

    ESP_LOGI(TAG, "Audio RTP task started (%d Hz, %d-byte packets)",
             AUDIO_RTP_CLOCK_RATE, AUDIO_PKT_BYTES);

    while (s_running) {
        int n = audio_mic_read(pcm, sizeof(pcm));
        if (n <= 0) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        for (int s = 0; s < RTSP_NUM_STREAMS; s++) {
            rtsp_stream_t *st = &s_streams[s];
            if (!st->enabled || !st->has_audio || !st->sessions_mutex) {
                continue;
            }

            /* The audio clock advances with every captured packet, sent or
             * not, so a packet dropped for a slow client leaves a gap rather
             * than pulling later audio earlier. */
            stream_fan_out(st, true, pcm, (size_t)n, audio_clock, false);
            audio_clock += (uint32_t)n / AUDIO_SAMPLE_BYTES;
        }
    }

    ESP_LOGI(TAG, "Audio RTP task ended");
    vTaskDelete(NULL);
}

/* -------------------------------------------------------------------------- */
/*  Accept task (one listener task handles the main stream by URL path)       */
/* -------------------------------------------------------------------------- */

/**
 * @brief Stream index for the URL in the first line of an RTSP request
 *        ("METHOD rtsp://host[:port]/path[/track..] RTSP/1.0"), or -1.
 */
static int stream_for_request(const char *req)
{
    const char *url = strchr(req, ' ');
    if (!url) {
        return -1;
    }
    url++;
    const char *line_end = strpbrk(url, " \r\n");
    const char *p = strstr(url, "://");
    p = (p && (!line_end || p < line_end)) ? p + 3 : url;
    p = strchr(p, '/');                 /* start of the path */
    if (!p || (line_end && p >= line_end)) {
        return -1;
    }
    p++;
    size_t seg = strcspn(p, "/? \r\n");
    for (int s = 0; s < RTSP_NUM_STREAMS; s++) {
        if (s_streams[s].enabled && strlen(s_streams[s].path) == seg &&
            strncmp(p, s_streams[s].path, seg) == 0) {
            return s;
        }
    }
    return -1;
}

static void rtsp_accept_task(void *arg)
{
    int listen_fd = *((int *)arg);

    ESP_LOGI(TAG, "RTSP accept task started on port %d", CONFIG_RTSP_PORT);

    while (s_running) {
        struct sockaddr_in client_addr;
        socklen_t          client_len = sizeof(client_addr);
        int client_fd = accept(listen_fd,
                               (struct sockaddr *)&client_addr, &client_len);
        if (client_fd < 0) {
            if (s_running) {
                ESP_LOGW(TAG, "accept() failed: %d", errno);
                vTaskDelay(pdMS_TO_TICKS(100));
            }
            continue;
        }

        /* Peek at first line to determine which stream */
        char peek[256] = {0};
        int  n = recv(client_fd, peek, sizeof(peek) - 1, MSG_PEEK);
        if (n <= 0) {
            close(client_fd);
            continue;
        }

        /* Match the request URL's first path segment to a stream; anything
         * else gets the main stream, as before. */
        int stream_idx = 0;
        int match = stream_for_request(peek);
        if (match >= 0) {
            stream_idx = match;
        }

        if (!s_streams[stream_idx].enabled) {
            const char *resp =
                "RTSP/1.0 404 Not Found\r\n"
                "CSeq: 0\r\n"
                "\r\n";
            send(client_fd, resp, strlen(resp), 0);
            close(client_fd);
            continue;
        }

        client_args_t *ca = malloc(sizeof(*ca));
        if (!ca) {
            close(client_fd);
            continue;
        }
        ca->ctrl_fd    = client_fd;
        ca->stream_idx = stream_idx;
        ca->peer       = client_addr;

        char task_name[32];
        snprintf(task_name, sizeof(task_name), "rtsp_cli_%d", client_fd);
        if (xTaskCreate(rtsp_client_task, task_name, 12288, ca,
                        configMAX_PRIORITIES - 3, NULL) != pdPASS) {
            ESP_LOGE(TAG, "Failed to create client task");
            free(ca);
            close(client_fd);
        }
    }

    close(listen_fd);
    ESP_LOGI(TAG, "RTSP accept task ended");
    vTaskDelete(NULL);
}

/* -------------------------------------------------------------------------- */
/*  Public API                                                                 */
/* -------------------------------------------------------------------------- */

esp_err_t rtsp_server_start(void)
{
    if (s_running) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Configure streams */
    s_streams[0] = (rtsp_stream_t){
        .path         = CONFIG_RTSP_MAIN_STREAM_PATH,
        .cam_stream   = CAM_STREAM_MAIN,
        .width        = CONFIG_VIDEO_MAIN_WIDTH,
        .height       = CONFIG_VIDEO_MAIN_HEIGHT,
        .fps          = CONFIG_VIDEO_MAIN_FPS,
        .bitrate_kbps = CONFIG_VIDEO_MAIN_BITRATE_KBPS,
        .gop          = VIDEO_MAIN_GOP_FRAMES,
        .has_audio    = true,
        .online       = true,
    };
    s_streams[0].enabled = camera_stream_is_available(CAM_STREAM_MAIN);
#if CONFIG_USB_CAMERA_ENABLE
    s_streams[1] = (rtsp_stream_t){
        .path         = CONFIG_RTSP_USB_STREAM_PATH,
        .cam_stream   = CAM_STREAM_USB,
        .width        = CONFIG_USB_CAMERA_WIDTH,
        .height       = CONFIG_USB_CAMERA_HEIGHT,
        .fps          = CONFIG_USB_CAMERA_FPS,
        .enabled      = true,
        .external     = true,
        .online       = false,     /* until usb_camera.c reports a camera */
    };
#endif

    if (!s_streams[0].enabled) {
        ESP_LOGE(TAG, "Main camera stream is unavailable");
        return ESP_FAIL;
    }

    s_running = true;

    for (int s = 0; s < RTSP_NUM_STREAMS; s++) {
        rtsp_stream_t *st = &s_streams[s];

        if (!st->enabled) {
            ESP_LOGW(TAG, "RTSP path '/%s' disabled (camera stream unavailable)",
                     st->path);
            continue;
        }

        /* Replace Kconfig dimensions with what the camera driver actually
         * negotiated. This matters when the sensor mode does not support
         * the requested resolution and a fallback was applied. */
        uint32_t actual_w = 0, actual_h = 0;
        if (!st->external &&
            camera_stream_get_resolution(st->cam_stream, &actual_w, &actual_h) == ESP_OK) {
            if (actual_w != st->width || actual_h != st->height) {
                ESP_LOGW(TAG,
                         "Stream '%s': Kconfig %"PRIu32"x%"PRIu32
                         " overridden by camera %"PRIu32"x%"PRIu32,
                         st->path,
                         st->width, st->height,
                         actual_w, actual_h);
                st->width  = actual_w;
                st->height = actual_h;
            }
        }

        st->sessions_mutex = xSemaphoreCreateMutex();
        if (!st->sessions_mutex) {
            return ESP_ERR_NO_MEM;
        }
        for (int i = 0; i < MAX_STREAM_CLIENTS; i++) {
            st->tx_locks[i]  = xSemaphoreCreateMutex();
            st->tx_queues[i] = xQueueCreate(TX_QUEUE_DEPTH, sizeof(tx_buf_t *));
            st->tx_dones[i]  = xSemaphoreCreateBinary();
            if (!st->tx_locks[i] || !st->tx_queues[i] || !st->tx_dones[i]) {
                return ESP_ERR_NO_MEM;
            }
        }

        /* Allocate SPS/PPS storage */
        st->sps = calloc(64, 1);
        st->pps = calloc(32, 1);
        if (!st->sps || !st->pps) {
            return ESP_ERR_NO_MEM;
        }
        st->sps_len = 64;
        st->pps_len = 32;

        bool use_external_feed = st->external ||
                                 (s_external_main_feed && st->cam_stream == CAM_STREAM_MAIN);

        if (!use_external_feed) {
            /* Create H264 encoder */
            h264_encoder_config_t enc_cfg = {
                .width        = st->width,
                .height       = st->height,
                .fps          = st->fps,
                .gop          = st->gop,
                .bitrate_kbps = st->bitrate_kbps,
                .stream_id    = st->cam_stream,
            };
            esp_err_t ret = h264_encoder_create(&enc_cfg, &st->encoder);
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "Failed to create encoder for stream %s: %s",
                         st->path, esp_err_to_name(ret));
                return ret;
            }

            /* Try to get SPS/PPS */
            h264_encoder_get_spspps(st->encoder,
                                    st->sps, &st->sps_len,
                                    st->pps, &st->pps_len);

            /* Start encode task */
            char tname[32];
            snprintf(tname, sizeof(tname), "enc_%s", st->path);
            if (xTaskCreatePinnedToCore(stream_encode_task, tname, 12288, st,
                                        configMAX_PRIORITIES - 2, NULL, 1)
                    != pdPASS) {
                ESP_LOGE(TAG, "Failed to create encode task for %s", st->path);
                return ESP_FAIL;
            }
        } else {
            ESP_LOGI(TAG, "Stream '/%s' uses external H264 feed", st->path);
            st->external = true;
            st->encoder = NULL;
            st->sps_len = 0;
            st->pps_len = 0;
        }
    }

    /* Create TCP listening socket shared by all streams */
    static int listen_fd;
    listen_fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (listen_fd < 0) {
        ESP_LOGE(TAG, "socket() failed");
        return ESP_FAIL;
    }

    int opt = 1;
    setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in srv = {
        .sin_family      = AF_INET,
        .sin_addr.s_addr = INADDR_ANY,
        .sin_port        = htons(CONFIG_RTSP_PORT),
    };
    if (bind(listen_fd, (struct sockaddr *)&srv, sizeof(srv)) < 0) {
        ESP_LOGE(TAG, "bind() on port %d failed", CONFIG_RTSP_PORT);
        close(listen_fd);
        return ESP_FAIL;
    }
    if (listen(listen_fd, 8) < 0) {
        ESP_LOGE(TAG, "listen() failed");
        close(listen_fd);
        return ESP_FAIL;
    }

    if (xTaskCreate(rtsp_accept_task, "rtsp_accept", 4096, &listen_fd,
                    configMAX_PRIORITIES - 3, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create accept task");
        close(listen_fd);
        return ESP_FAIL;
    }

    if (xTaskCreate(stream_audio_task, "rtsp_audio", 8192, NULL,
                    configMAX_PRIORITIES - 3, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create audio RTP task");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "RTSP server started on port %d", CONFIG_RTSP_PORT);
    ESP_LOGI(TAG, "  /%s  -> %"PRIu32"x%"PRIu32" @%"PRIu32"fps",
             s_streams[0].path, s_streams[0].width, s_streams[0].height,
             s_streams[0].fps);
#if CONFIG_USB_CAMERA_ENABLE
    ESP_LOGI(TAG, "  /%s  -> USB camera (relayed H.264, when connected)", s_streams[1].path);
#endif
    return ESP_OK;
}

void rtsp_server_stop(void)
{
    s_running = false;
    /* Encoders and sessions will be cleaned up by their tasks */
}

esp_err_t rtsp_server_set_external_main_feed(bool enable)
{
    if (s_running) {
        return ESP_ERR_INVALID_STATE;
    }
    s_external_main_feed = enable;
    return ESP_OK;
}

esp_err_t rtsp_server_set_stream_spspps(cam_stream_id_t stream,
                                        const uint8_t *sps, size_t sps_len,
                                        const uint8_t *pps, size_t pps_len)
{
    if (!s_running || !sps || !pps || sps_len == 0 || pps_len == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    rtsp_stream_t *st = stream_by_cam_id(stream);
    if (!st || !st->enabled || !st->sessions_mutex || !st->sps || !st->pps) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(st->sessions_mutex, portMAX_DELAY);
    size_t cpy_sps = sps_len < 64 ? sps_len : 64;
    size_t cpy_pps = pps_len < 32 ? pps_len : 32;
    memcpy(st->sps, sps, cpy_sps);
    memcpy(st->pps, pps, cpy_pps);
    st->sps_len = cpy_sps;
    st->pps_len = cpy_pps;
    xSemaphoreGive(st->sessions_mutex);

    return ESP_OK;
}

esp_err_t rtsp_server_set_stream_online(cam_stream_id_t stream, bool online,
                                       uint32_t width, uint32_t height, uint32_t fps)
{
    rtsp_stream_t *st = stream_by_cam_id(stream);
    if (!s_running || !st || !st->enabled || !st->external || !st->sessions_mutex) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(st->sessions_mutex, portMAX_DELAY);
    st->online = online;
    if (online) {
        st->width  = width;
        st->height = height;
        st->fps    = fps ? fps : st->fps;
    } else {
        /* A different camera may come back with other parameter sets, and
         * current viewers would only see a frozen picture: forget the SPS/PPS
         * (DESCRIBE answers 503 until new ones arrive) and disconnect them so
         * they reconnect when the source returns. */
        st->sps_len = 0;
        st->pps_len = 0;
        for (int i = 0; i < MAX_STREAM_CLIENTS; i++) {
            if (st->sessions[i].active) {
                shutdown(st->sessions[i].ctrl_fd, SHUT_RDWR);
            }
        }
    }
    xSemaphoreGive(st->sessions_mutex);
    ESP_LOGI(TAG, "Stream '/%s' %s", st->path, online ? "online" : "offline");
    return ESP_OK;
}

esp_err_t rtsp_server_submit_h264_frame(cam_stream_id_t stream,
                                        const h264_frame_t *frame)
{
    if (!s_running || !frame || !frame->data || frame->data_len == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    rtsp_stream_t *st = stream_by_cam_id(stream);
    if (!st || !st->enabled || !st->sessions_mutex) {
        return ESP_ERR_INVALID_STATE;
    }

    stream_fan_out(st, false, frame->data, frame->data_len, frame->pts, frame->is_keyframe);
    return ESP_OK;
}
