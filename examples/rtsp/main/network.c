/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/**
 * @file network.c
 * @brief Ethernet first, Wi-Fi through the ESP32-C5 co-processor
 *        (ESP-Hosted, SDIO) as fallback.
 *        Without Ethernet in the build (CONFIG_ETH_ENABLE off), Wi-Fi starts
 *        at boot. See network.h.
 *
 * All Wi-Fi control runs in one task (net_task): it watches Ethernet, starts
 * and stops the station, reconnects with back-off, and refreshes the status
 * the web API reads. Event handlers only record what happened.
 *
 * The co-processor: esp_hosted (2.12) sets up its SDIO host in a constructor,
 * and connects to the co-processor on the first esp_wifi_init(), inside
 * ESP_ERROR_CHECK(). If it never answers, that aborts (after ~1000 one-
 * second retries). So the transport is brought up here first with
 * transport_drv_reconfigure(), which returns an error instead, and Wi-Fi is
 * only initialised once it is up.
 */
#include "network.h"
#include "ethernet_init.h"
#include "board.h"
#include "sdkconfig.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_heap_caps.h"
#include "nvs.h"

#if CONFIG_WIFI_FALLBACK_ENABLE
#include "esp_hosted.h"
#include "esp_hosted_ota.h"
/* Declared in esp_hosted's private transport_drv.h (not on our include
 * path). Unlike esp_hosted_connect_to_slave() it reports failure: it
 * returns ESP_FAIL when the co-processor does not come up rather than
 * aborting. (esp_hosted's own "restart the host if the slave is silent"
 * is turned off in sdkconfig.defaults for the same reason.) */
extern esp_err_t transport_drv_reconfigure(void);
#endif

static const char *TAG = "net";

#define NVS_NS          "wifi"
#define POLL_MS         1000
#define RSSI_EVERY_S    5
#define BACKOFF_MIN_S   2
#define BACKOFF_MAX_S   60
#define C5_CHUNK        1400            /* as esp_hosted's own slave OTA */

typedef enum {
    W_IDLE,             /* not started */
    W_HOSTED_STARTING,  /* bringing up the SDIO link to the co-processor */
    W_HOSTED_FAILED,    /* co-processor did not answer; Wi-Fi unavailable until restart */
    W_CONNECTING,
    W_CONNECTED,
    W_RETRY_WAIT,       /* disconnected, waiting before the next attempt */
} wifi_state_t;

static SemaphoreHandle_t s_lock;
static SemaphoreHandle_t s_init_lock;      /* wifi_init_once(): network task vs co-processor update */
static TaskHandle_t      s_task;
static esp_netif_t      *s_sta_netif;

/* Settings (NVS) */
static net_wifi_mode_t s_mode = NET_WIFI_MODE_FALLBACK;
static char s_ssid[33];
static char s_pass[65];
static volatile bool s_apply;          /* settings changed: restart the station */

/* Wi-Fi state, written by the task and event handlers */
static volatile wifi_state_t s_wstate = W_IDLE;
static volatile bool s_running;        /* station started by us */
static volatile bool s_got_ip;
static volatile bool s_disconnected;   /* event: retry needed */
static volatile uint8_t s_disc_reason;
static bool     s_wifi_inited;         /* Wi-Fi driver initialised */
static bool     s_link_up;             /* SDIO link, netif and handlers set up (once) */
static volatile bool s_sta_started;    /* between WIFI_EVENT_STA_START and _STOP */
static int64_t  s_stop_requested_at;   /* when wifi_down() stopped the station */
static char     s_wifi_ip[16];
static int      s_rssi, s_channel;
static uint32_t s_connects;
static char     s_fw[24];
static int      s_fallback_in = -1;

/* Co-processor firmware update */
static volatile int s_c5_pct = -1;          /* -1 idle, 0..100 while pushing */
static const char *volatile s_c5_result = "";
static uint8_t     *s_c5_img;
static size_t       s_c5_len;

static void lock(void)   { xSemaphoreTake(s_lock, portMAX_DELAY); }
static void unlock(void) { xSemaphoreGive(s_lock); }

const char *network_mode_name(net_wifi_mode_t mode)
{
    switch (mode) {
    case NET_WIFI_MODE_OFF:    return "off";
    case NET_WIFI_MODE_ALWAYS: return "always";
    default:                   return "fallback";
    }
}

/* -------------------------------------------------------------------------- */
/*  Settings                                                                   */
/* -------------------------------------------------------------------------- */

/* First-boot network: main/wifi_default.h (gitignored, see
 * main/wifi_default.h.example) defines WIFI_DEFAULT_SSID and
 * WIFI_DEFAULT_PASSWORD. Used until a network is saved through /api/wifi,
 * so a board without Ethernet can join a network at all. */
#if __has_include("wifi_default.h")
#include "wifi_default.h"
#endif
static bool s_default_net;             /* s_ssid/s_pass came from the build */

static void load_default_network(void)
{
#if defined(WIFI_DEFAULT_SSID) && CONFIG_WIFI_FALLBACK_ENABLE
    strlcpy(s_ssid, WIFI_DEFAULT_SSID, sizeof(s_ssid));
#ifdef WIFI_DEFAULT_PASSWORD
    strlcpy(s_pass, WIFI_DEFAULT_PASSWORD, sizeof(s_pass));
#endif
    s_default_net = s_ssid[0] != '\0';
#endif
}

static void load_settings(void)
{
    load_default_network();
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    char ssid[sizeof(s_ssid)];
    size_t len = sizeof(ssid);
    if (nvs_get_str(h, "ssid", ssid, &len) != ESP_OK) {
        /* Nothing saved yet: keep the build's default network (if any) */
        uint8_t m;
        if (nvs_get_u8(h, "mode", &m) == ESP_OK && m <= NET_WIFI_MODE_ALWAYS) {
            s_mode = (net_wifi_mode_t)m;
        }
        nvs_close(h);
        return;
    }
    s_default_net = false;
    strlcpy(s_ssid, ssid, sizeof(s_ssid));
    len = sizeof(s_pass);
    if (nvs_get_str(h, "pass", s_pass, &len) != ESP_OK) {
        s_pass[0] = '\0';
    }
    uint8_t m;
    if (nvs_get_u8(h, "mode", &m) == ESP_OK && m <= NET_WIFI_MODE_ALWAYS) {
        s_mode = (net_wifi_mode_t)m;
    }
    nvs_close(h);
}

esp_err_t network_set_wifi(const char *ssid, const char *password, int mode)
{
    if ((ssid && strlen(ssid) > 32) || (password && strlen(password) > 64) ||
        (password && password[0] && strlen(password) < 8) ||
        mode > NET_WIFI_MODE_ALWAYS) {
        return ESP_ERR_INVALID_ARG;
    }
#if !CONFIG_ETH_ENABLE
    /* Wi-Fi is this build's only network: turning it off (or forgetting the
     * network) would leave the camera unreachable until reflashed by USB */
    if (mode == NET_WIFI_MODE_OFF || (ssid && !ssid[0])) {
        return ESP_ERR_NOT_SUPPORTED;
    }
#endif
    if (!s_lock) {
        return ESP_ERR_INVALID_STATE;
    }
    lock();
    if (ssid) {
        strlcpy(s_ssid, ssid, sizeof(s_ssid));
        if (!ssid[0]) {
            s_pass[0] = '\0';   /* clearing the network clears its password */
        }
    }
    if (password) {
        strlcpy(s_pass, password, sizeof(s_pass));
    }
    if (mode >= 0) {
        s_mode = (net_wifi_mode_t)mode;
    }
    s_default_net = false;
    nvs_handle_t h;
    esp_err_t ret = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (ret == ESP_OK) {
        ret = nvs_set_str(h, "ssid", s_ssid);
        if (ret == ESP_OK) ret = nvs_set_str(h, "pass", s_pass);
        if (ret == ESP_OK) ret = nvs_set_u8(h, "mode", (uint8_t)s_mode);
        if (ret == ESP_OK) ret = nvs_commit(h);
        nvs_close(h);
    }
    s_apply = true;
    unlock();
    ESP_LOGI(TAG, "Wi-Fi settings saved: mode %s, network \"%s\"%s: %s",
             network_mode_name(s_mode), s_ssid, s_pass[0] ? " (with password)" : "",
             esp_err_to_name(ret));
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
    return ret;
}

/* -------------------------------------------------------------------------- */
/*  Wi-Fi                                                                      */
/* -------------------------------------------------------------------------- */

#if CONFIG_WIFI_FALLBACK_ENABLE

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        s_sta_started = true;
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_STOP) {
        s_sta_started = false;
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *d = data;
        s_disc_reason = d ? d->reason : 0;
        s_got_ip = false;
        s_disconnected = true;
        if (s_task) {
            xTaskNotifyGive(s_task);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = data;
        lock();
        snprintf(s_wifi_ip, sizeof(s_wifi_ip), IPSTR, IP2STR(&e->ip_info.ip));
        unlock();
        s_got_ip = true;
        ESP_LOGI(TAG, "Wi-Fi connected, IP address %s", s_wifi_ip);
        if (s_task) {
            xTaskNotifyGive(s_task);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_LOST_IP) {
        s_got_ip = false;
        lock();
        s_wifi_ip[0] = '\0';
        unlock();
    }
}

/* Bring up the link to the C5 and initialise Wi-Fi once. */
static bool wifi_init_once_locked(void);

static bool wifi_init_once(void)
{
    xSemaphoreTake(s_init_lock, portMAX_DELAY);
    bool ok = wifi_init_once_locked();
    xSemaphoreGive(s_init_lock);
    return ok;
}

static bool wifi_init_once_locked(void)
{
    if (s_wifi_inited) {
        return true;
    }
    if (s_wstate == W_HOSTED_FAILED) {
        return false;
    }
    if (!s_link_up) {
        /* Once per boot: the SDIO link, the station netif, event handlers */
        s_wstate = W_HOSTED_STARTING;
        ESP_LOGI(TAG, "Starting the " BOARD_COPROC_NAME " co-processor (SDIO)...");
        int64_t t0 = esp_timer_get_time();
        if (transport_drv_reconfigure() != ESP_OK) {
            s_wstate = W_HOSTED_FAILED;
            ESP_LOGE(TAG, BOARD_COPROC_NAME " co-processor did not answer: Wi-Fi unavailable until restart");
            return false;
        }
        ESP_LOGI(TAG, "Co-processor link up in %lld ms", (esp_timer_get_time() - t0) / 1000);

        esp_hosted_coprocessor_fwver_t v = { 0 };
        if (esp_hosted_get_coprocessor_fwversion(&v) == ESP_OK) {
            lock();
            snprintf(s_fw, sizeof(s_fw), "%lu.%lu.%lu",
                     (unsigned long)v.major1, (unsigned long)v.minor1, (unsigned long)v.patch1);
            unlock();
            ESP_LOGI(TAG, "Co-processor ESP-Hosted firmware %s", s_fw);
        } else {
            ESP_LOGW(TAG, "Co-processor firmware version not reported (older ESP-Hosted slave?)");
        }

        /* Station netif, route priority below Ethernet's (50), so that with
         * both up (mode "always") Ethernet stays the default route. */
        esp_netif_inherent_config_t base = ESP_NETIF_INHERENT_DEFAULT_WIFI_STA();
        base.route_prio = 20;
        esp_netif_config_t cfg = { .base = &base, .stack = ESP_NETIF_NETSTACK_DEFAULT_WIFI_STA };
        s_sta_netif = esp_netif_new(&cfg);
        if (!s_sta_netif) {
            s_wstate = W_HOSTED_FAILED;
            return false;
        }
        esp_netif_attach_wifi_station(s_sta_netif);
        esp_wifi_set_default_wifi_sta_handlers();
        esp_netif_set_hostname(s_sta_netif, "esp32-p4-camera");
        esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_START, wifi_event_handler, NULL);
        esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_STOP, wifi_event_handler, NULL);
        esp_event_handler_register(WIFI_EVENT, WIFI_EVENT_STA_DISCONNECTED, wifi_event_handler, NULL);
        esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL);
        esp_event_handler_register(IP_EVENT, IP_EVENT_STA_LOST_IP, wifi_event_handler, NULL);
        s_link_up = true;
    }

    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t ret = esp_wifi_init(&wcfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_init: %s", esp_err_to_name(ret));
        s_wstate = W_HOSTED_FAILED;
        return false;
    }
    esp_wifi_set_storage(WIFI_STORAGE_RAM);     /* credentials live in our NVS */
    esp_wifi_set_mode(WIFI_MODE_STA);
    s_wifi_inited = true;
    s_wstate = W_IDLE;
    return true;
}

static void wifi_connect(void)
{
    s_disconnected = false;
    s_wstate = W_CONNECTING;
    esp_err_t ret = esp_wifi_connect();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "esp_wifi_connect: %s", esp_err_to_name(ret));
        s_disconnected = true;
    }
}

static void wifi_up(void)
{
    if (!wifi_init_once()) {
        return;
    }
    /* The C5 reports "station stopped" asynchronously, and IDF's default
     * handler removes the netif from lwIP only then. Starting again before
     * that adds the netif twice: assert "netif already added". */
    if (s_sta_started) {
        if (esp_timer_get_time() - s_stop_requested_at < 5000000LL) {
            return;     /* try again on the next pass */
        }
        ESP_LOGW(TAG, "No \"station stopped\" event from the co-processor after 5 s; stopping the netif");
        esp_netif_action_stop(s_sta_netif, WIFI_EVENT, WIFI_EVENT_STA_STOP, NULL);
        s_sta_started = false;
    }
    wifi_config_t wc = { 0 };
    lock();
    strlcpy((char *)wc.sta.ssid, s_ssid, sizeof(wc.sta.ssid));
    strlcpy((char *)wc.sta.password, s_pass, sizeof(wc.sta.password));
    unlock();
    wc.sta.threshold.authmode = wc.sta.password[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    wc.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
    wc.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    wc.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    esp_err_t ret = esp_wifi_set_config(WIFI_IF_STA, &wc);
    if (ret == ESP_OK) {
        ret = esp_wifi_start();
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi start failed: %s", esp_err_to_name(ret));
        return;
    }
    esp_wifi_set_ps(WIFI_PS_NONE);      /* steady throughput for video */
    s_running = true;
    ESP_LOGI(TAG, "Wi-Fi station started, connecting to \"%s\"", (char *)wc.sta.ssid);
    wifi_connect();
}

static void wifi_down(void)
{
    if (!s_running) {
        return;
    }
    s_running = false;
    esp_wifi_disconnect();
    esp_wifi_stop();
    s_stop_requested_at = esp_timer_get_time();
    s_got_ip = false;
    s_wstate = W_IDLE;
    lock();
    s_wifi_ip[0] = '\0';
    s_rssi = s_channel = 0;
    unlock();
    ESP_LOGI(TAG, "Wi-Fi station stopped");
}

static void net_task(void *arg)
{
    int64_t eth_down_since = esp_timer_get_time();  /* count from boot */
    int64_t nolink_since = esp_timer_get_time();
    int64_t eth_up_since = 0;
    int64_t retry_at = 0, last_rssi = 0;
    int backoff = BACKOFF_MIN_S;
    bool was_connected = false;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(POLL_MS));
        int64_t now = esp_timer_get_time();

        bool eth = ethernet_has_ip();
#if CONFIG_ETH_ENABLE
        bool link = ethernet_link_up();
        if (link) {
            nolink_since = 0;
        } else if (!nolink_since) {
            nolink_since = now;
            ESP_LOGW(TAG, "Ethernet link down");
        }
        if (eth) {
            eth_down_since = 0;
            if (!eth_up_since) {
                eth_up_since = now;
            }
        } else {
            eth_up_since = 0;
            if (!eth_down_since) {
                eth_down_since = now;
                ESP_LOGW(TAG, "Ethernet has no address");
            }
        }
#else
        (void)eth_up_since;
#endif

        lock();
        net_wifi_mode_t mode = s_mode;
        bool configured = s_ssid[0] != '\0';
        bool apply = s_apply;
        s_apply = false;
        unlock();

        bool want;
        int fallback_in = -1;
        const char *fallback_reason = "";
        if (!configured) {
            want = false;
        } else if (!BOARD_HAS_ETH) {
            want = true;        /* Wi-Fi only: whatever the saved mode says */
        } else if (mode == NET_WIFI_MODE_OFF) {
            want = false;
        } else if (mode == NET_WIFI_MODE_ALWAYS) {
            want = true;
        } else if (eth) {
            /* Ethernet back: keep Wi-Fi until Ethernet has been stable */
            want = s_running && (now - eth_up_since) < CONFIG_WIFI_FALLBACK_ETH_STABLE_S * 1000000LL;
        } else {
            /* No link (no cable, switch off) is known within seconds: fall
             * back after a short grace for auto-negotiation. With a link but
             * no address, give DHCP the longer delay. */
            int64_t down_s = (now - eth_down_since) / 1000000;
            int64_t nolink_s = nolink_since ? (now - nolink_since) / 1000000 : -1;
            int left = CONFIG_WIFI_FALLBACK_DELAY_S - (int)down_s;
            if (nolink_s >= 0) {
                left = MIN(left, CONFIG_WIFI_FALLBACK_NO_LINK_S - (int)nolink_s);
            }
            want = s_running || left <= 0;
            if (!want) {
                fallback_in = left;
            }
            fallback_reason = nolink_s >= 0 ? "no Ethernet link" : "no Ethernet address";
        }
        s_fallback_in = fallback_in;

        if (apply && s_running) {
            wifi_down();        /* restart with the new settings */
        }
        if (want && !s_running && s_wstate != W_HOSTED_FAILED) {
            if (!BOARD_HAS_ETH) {
                ESP_LOGI(TAG, "No Ethernet in this build: starting Wi-Fi");
            } else if (mode == NET_WIFI_MODE_FALLBACK) {
                ESP_LOGW(TAG, "%s: starting Wi-Fi fallback", fallback_reason);
            }
            backoff = BACKOFF_MIN_S;
            wifi_up();
        } else if (!want && s_running) {
            if (eth) {
                ESP_LOGI(TAG, "Ethernet connected for %d s: stopping Wi-Fi",
                         CONFIG_WIFI_FALLBACK_ETH_STABLE_S);
            }
            wifi_down();
        }

        if (s_running) {
            if (s_got_ip) {
                if (!was_connected) {
                    was_connected = true;
                    s_connects++;
                    backoff = BACKOFF_MIN_S;
                }
                s_wstate = W_CONNECTED;
                if (now - last_rssi > RSSI_EVERY_S * 1000000LL) {
                    last_rssi = now;
                    wifi_ap_record_t ap;
                    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
                        lock();
                        s_rssi = ap.rssi;
                        s_channel = ap.primary;
                        unlock();
                    }
                }
            } else if (s_disconnected) {
                if (s_wstate != W_RETRY_WAIT) {
                    if (was_connected) {
                        ESP_LOGW(TAG, "Wi-Fi disconnected (reason %u)", s_disc_reason);
                    } else {
                        ESP_LOGW(TAG, "Wi-Fi connection failed (reason %u), retry in %d s",
                                 s_disc_reason, backoff);
                    }
                    was_connected = false;
                    s_wstate = W_RETRY_WAIT;
                    retry_at = now + backoff * 1000000LL;
                    backoff = MIN(backoff * 2, BACKOFF_MAX_S);
                    lock();
                    s_rssi = s_channel = 0;
                    unlock();
                } else if (now >= retry_at) {
                    wifi_connect();
                }
            }
        } else {
            was_connected = false;
        }
    }
}

/* -------------------------------------------------------------------------- */
/*  ESP32-C5 co-processor firmware update                                      */
/* -------------------------------------------------------------------------- */

static void c5_update_task(void *arg)
{
    ESP_LOGW(TAG, BOARD_COPROC_NAME " firmware update: %u bytes", (unsigned)s_c5_len);
    const char *result = NULL;
    if (!wifi_init_once()) {     /* the SDIO link (and driver) must be up */
        result = "co-processor not responding";
    } else if (esp_hosted_slave_ota_begin() != ESP_OK) {
        result = "co-processor refused to start the update (no OTA partition?)";
    } else {
        size_t off = 0;
        while (off < s_c5_len) {
            size_t n = MIN((size_t)C5_CHUNK, s_c5_len - off);
            if (esp_hosted_slave_ota_write(s_c5_img + off, n) != ESP_OK) {
                result = "write failed";
                break;
            }
            off += n;
            s_c5_pct = (int)(off * 100 / s_c5_len);
        }
        /* End even after a failed write: the co-processor then discards the image and
         * keeps running its current firmware. */
        if (esp_hosted_slave_ota_end() != ESP_OK && !result) {
            result = "image rejected by the co-processor (validation failed)";
        }
        /* 2.x slaves switch to the new image on "activate" (and restart);
         * the co-processor is reset with the camera below in any case. */
        if (!result && esp_hosted_slave_ota_activate() != ESP_OK) {
            ESP_LOGW(TAG, "co-processor did not acknowledge OTA activate; continuing with the reset");
        }
    }
    heap_caps_free(s_c5_img);
    s_c5_img = NULL;
    if (result) {
        ESP_LOGE(TAG, BOARD_COPROC_NAME " firmware update failed: %s; it keeps its current firmware", result);
        s_c5_result = result;
        s_c5_pct = -1;
        vTaskDelete(NULL);
        return;
    }
    s_c5_result = "done: restarting";
    ESP_LOGW(TAG, BOARD_COPROC_NAME " firmware written; it restarts into it. Restarting the camera "
             "so that the SDIO link starts cleanly");
    vTaskDelay(pdMS_TO_TICKS(3000));
    esp_restart();      /* a chip reset (ota_update_install_restart_guard) */
}

#endif /* CONFIG_WIFI_FALLBACK_ENABLE */
esp_err_t network_c5_update(uint8_t *image, size_t len, const char **why)
{
    *why = "";
#if CONFIG_WIFI_FALLBACK_ENABLE
    /* esp_image_header_t: magic 0xE9 at 0, chip_id (uint16) at 12 */
    if (len < 24 || image[0] != 0xE9 || (image[12] | (image[13] << 8)) != BOARD_COPROC_CHIP_ID) {
        *why = "not an " BOARD_COPROC_NAME " application image";
        return ESP_ERR_INVALID_ARG;
    }
    if (len > BOARD_COPROC_MAX_IMAGE) {
        *why = "image larger than the " BOARD_COPROC_NAME "'s 1920 KB app slot";
        return ESP_ERR_INVALID_SIZE;
    }
    if (s_c5_pct >= 0 || s_c5_img) {
        *why = "an update is already running";
        return ESP_ERR_INVALID_STATE;
    }
    s_c5_img = image;
    s_c5_len = len;
    s_c5_pct = 0;
    s_c5_result = "updating";
    if (xTaskCreate(c5_update_task, "c5_ota", 6144, NULL, 3, NULL) != pdPASS) {
        s_c5_img = NULL;
        s_c5_pct = -1;
        s_c5_result = "";
        *why = "out of memory";
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
#else
    *why = "Wi-Fi is not built into this firmware";
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

/* -------------------------------------------------------------------------- */
/*  Public API                                                                 */
/* -------------------------------------------------------------------------- */

esp_err_t network_start(void)
{
    s_lock = xSemaphoreCreateMutex();
    s_init_lock = xSemaphoreCreateMutex();
    if (!s_lock || !s_init_lock) {
        return ESP_ERR_NO_MEM;
    }
    load_settings();
#if CONFIG_WIFI_FALLBACK_ENABLE
    ESP_LOGI(TAG, "Wi-Fi %s%s%s%s%s", BOARD_HAS_ETH ? network_mode_name(s_mode) : "only (no Ethernet)",
             s_ssid[0] ? " (network \"" : " (no network saved)",
             s_ssid[0] ? s_ssid : "", s_ssid[0] ? "\")" : "",
             s_default_net ? ", the build's default" : "");
    if (xTaskCreate(net_task, "net", 4096, NULL, 4, &s_task) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
#else
    ESP_LOGI(TAG, "Wi-Fi fallback disabled in the build");
#endif
    return ESP_OK;
}

esp_err_t network_wait_for_ip(uint32_t timeout_ms)
{
    int64_t end = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    while (!ethernet_has_ip() && !s_got_ip) {
        if (timeout_ms && esp_timer_get_time() >= end) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    return ESP_OK;
}

bool network_wifi_active(void)
{
    return !ethernet_has_ip() && s_got_ip;
}

esp_err_t network_get_ip(char *buf, size_t len)
{
    if (ethernet_has_ip()) {
        return ethernet_get_ip(buf, len);
    }
    if (s_got_ip && s_lock) {
        lock();
        strlcpy(buf, s_wifi_ip, len);
        unlock();
        return ESP_OK;
    }
    return ESP_ERR_INVALID_STATE;
}

void network_get_status(net_status_t *out)
{
    static const char *const names[] = {
        [W_IDLE]            = "idle",
        [W_HOSTED_STARTING] = "starting co-processor",
        [W_HOSTED_FAILED]   = "co-processor not responding",
        [W_CONNECTING]      = "connecting",
        [W_CONNECTED]       = "connected",
        [W_RETRY_WAIT]      = "disconnected, retrying",
    };
    memset(out, 0, sizeof(*out));
    out->eth_link = ethernet_link_up();
    out->eth_connected = ethernet_has_ip();
    if (out->eth_connected) {
        ethernet_get_ip(out->eth_ip, sizeof(out->eth_ip));
    }
    if (!s_lock) {
        out->state = "not started";
        out->active = out->eth_connected ? "ethernet" : "none";
        return;
    }
    lock();
    out->mode = s_mode;
    out->configured = s_ssid[0] != '\0';
    strlcpy(out->ssid, s_ssid, sizeof(out->ssid));
    out->wifi_connected = s_running && s_got_ip;
    if (out->wifi_connected) {
        strlcpy(out->wifi_ip, s_wifi_ip, sizeof(out->wifi_ip));
    }
    out->rssi = s_rssi;
    out->channel = s_channel;
    strlcpy(out->coprocessor_fw, s_fw, sizeof(out->coprocessor_fw));
    out->wifi_connects = s_connects;
    out->fallback_in_s = s_fallback_in;
    unlock();
    out->c5_update_pct = s_c5_pct;
    out->c5_update = s_c5_result;
    out->coprocessor = BOARD_COPROC_NAME;

#if CONFIG_WIFI_FALLBACK_ENABLE
    if (s_wstate == W_HOSTED_STARTING || s_wstate == W_HOSTED_FAILED || s_running) {
        out->state = names[s_wstate];
    } else if (out->mode == NET_WIFI_MODE_OFF && BOARD_HAS_ETH) {
        out->state = "off";
    } else if (!out->configured) {
        out->state = "no network saved";
    } else if (out->eth_connected) {
        out->state = "standby (Ethernet connected)";
    } else if (!BOARD_HAS_ETH) {
        out->state = "starting";
    } else {
        out->state = out->eth_link ? "waiting for Ethernet address" : "waiting (no Ethernet link)";
    }
#else
    (void)names;
    out->state = "not built in";
#endif
    out->active = out->eth_connected ? "ethernet" : out->wifi_connected ? "wifi" : "none";
}
