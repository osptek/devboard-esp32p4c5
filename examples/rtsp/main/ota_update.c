/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/**
 * @file ota_update.c
 * @brief Firmware updates over HTTP, with automatic rollback.
 *
 * POST /api/ota streams the uploaded application image into the inactive
 * app slot (ota_0 / ota_1). esp_ota_end() checks the image (format, chip,
 * SHA-256) before the boot slot is switched; the board then reboots into it.
 *
 * With CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE the new image boots in the
 * PENDING_VERIFY state. ota_update_start_health_check() marks it valid once
 * start-up has finished and CONFIG_OTA_HEALTHY_AFTER_S seconds have passed.
 * If it crashes or resets before that, the bootloader boots the previous
 * image instead, so a bad update cannot take the camera off the network.
 */
#include "ota_update.h"
#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_app_desc.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "hal/wdt_hal.h"
#include "soc/rtc.h"

#include <string.h>
#include <stdio.h>
#include <inttypes.h>

static const char *TAG = "ota";

#define OTA_CHUNK_SIZE  (8 * 1024)

static volatile bool s_in_progress;
static const char *s_rolled_back;   /* slot whose update was abandoned, or NULL */

static const char *state_name(esp_ota_img_states_t st)
{
    switch (st) {
    case ESP_OTA_IMG_NEW:            return "new";
    case ESP_OTA_IMG_PENDING_VERIFY: return "pending-verify";
    case ESP_OTA_IMG_VALID:          return "valid";
    case ESP_OTA_IMG_INVALID:        return "invalid";
    case ESP_OTA_IMG_ABORTED:        return "aborted";
    default:                         return "undefined";
    }
}

static void health_check_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(CONFIG_OTA_HEALTHY_AFTER_S * 1000));
    if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK) {
        ESP_LOGI(TAG, "update confirmed: running image marked valid");
    }
    vTaskDelete(NULL);
}

void ota_update_start_health_check(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t st;
    const esp_app_desc_t *app = esp_app_get_description();
    ESP_LOGI(TAG, "running %s from %s", app->version, running ? running->label : "?");

    /* An update that reset before being confirmed leaves its slot "aborted";
     * the bootloader then started this (older) image. Say so: otherwise a
     * failed update looks just like a normal reboot. */
    const esp_partition_t *bad = esp_ota_get_last_invalid_partition();
    if (bad && esp_ota_get_state_partition(bad, &st) == ESP_OK &&
        (st == ESP_OTA_IMG_ABORTED || st == ESP_OTA_IMG_INVALID)) {
        esp_app_desc_t bad_app;
        s_rolled_back = bad->label;
        ESP_LOGE(TAG, "update in %s (%s) was rolled back: it reset during its %d s probation",
                 bad->label,
                 esp_ota_get_partition_description(bad, &bad_app) == ESP_OK ? bad_app.version : "?",
                 CONFIG_OTA_HEALTHY_AFTER_S);
    }

    if (running && esp_ota_get_state_partition(running, &st) == ESP_OK &&
        st == ESP_OTA_IMG_PENDING_VERIFY) {
        ESP_LOGW(TAG, "new image on probation: keeping it if healthy for %d s",
                 CONFIG_OTA_HEALTHY_AFTER_S);
        xTaskCreate(health_check_task, "ota_health", 3072, NULL, 1, NULL);
    }
}

/* Restart with a full chip reset (RTC watchdog, "reset RTC" action) rather
 * than esp_restart(). On this chip revision a software CPU reset sometimes
 * leaves the clocks in a state where start-up hangs: in the bootloader's clock
 * set-up (harmless: the LP watchdog resets before otadata is touched) or in the
 * new app's cpu_start, after the bootloader has marked it PENDING_VERIFY, so
 * the watchdog reset that follows rolls the update back. A chip reset has
 * always started cleanly. Reset reason after it: "watchdog". */
static void chip_reset(void)
{
    wdt_hal_context_t rtc_wdt = RWDT_HAL_CONTEXT_DEFAULT();
    uint32_t ticks = rtc_clk_slow_freq_get_hz() / 20;          /* ~50 ms */
    wdt_hal_write_protect_disable(&rtc_wdt);
    wdt_hal_config_stage(&rtc_wdt, WDT_STAGE0, ticks, WDT_STAGE_ACTION_RESET_RTC);
    wdt_hal_enable(&rtc_wdt);
    wdt_hal_feed(&rtc_wdt);
    wdt_hal_write_protect_enable(&rtc_wdt);
    /* Keep the scheduler (and so the interrupt watchdog) running: spinning
     * with interrupts off made the interrupt watchdog panic first, and a
     * panic restarts with the very software reset this avoids. */
    for (;;) {
        vTaskDelay(1);
    }
}

/* Make every esp_restart() a chip reset. Components restart through it too:
 * esp_hosted resets the host with esp_restart() when the SDIO link to the
 * C5 fails. esp_restart() calls the shutdown handlers in the caller's task
 * before resetting, so this handler can take over. Panics do not run
 * shutdown handlers and still restart with a software reset. */
static void restart_via_chip_reset(void)
{
    ESP_LOGW(TAG, "esp_restart() requested: restarting with a full chip reset instead");
    vTaskDelay(pdMS_TO_TICKS(50));     /* let the log line out */
    chip_reset();
}

void ota_update_install_restart_guard(void)
{
    esp_err_t ret = esp_register_shutdown_handler(restart_via_chip_reset);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "restart guard not installed: %s", esp_err_to_name(ret));
    }
}

static void reboot_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(1000));   /* let the HTTP reply go out */
    ESP_LOGW(TAG, "restarting with a full chip reset");
    vTaskDelay(pdMS_TO_TICKS(50));     /* let the log line out */
    chip_reset();
}

static esp_err_t send_json(httpd_req_t *req, const char *status, const char *json)
{
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_sendstr(req, json);
}

esp_err_t ota_update_upload_handler(httpd_req_t *req)
{
    char msg[160];

    if (strlen(CONFIG_OTA_TOKEN) > 0) {
        char token[64] = "";
        if (httpd_req_get_hdr_value_str(req, "X-OTA-Token", token, sizeof(token)) != ESP_OK ||
            strcmp(token, CONFIG_OTA_TOKEN) != 0) {
            return send_json(req, "401 Unauthorized", "{\"ok\":false,\"error\":\"bad or missing X-OTA-Token\"}");
        }
    }
    if (s_in_progress) {
        return send_json(req, "409 Conflict", "{\"ok\":false,\"error\":\"update already in progress\"}");
    }

    const esp_partition_t *target = esp_ota_get_next_update_partition(NULL);
    size_t total = req->content_len;
    if (!target) {
        return send_json(req, "500 Internal Server Error", "{\"ok\":false,\"error\":\"no OTA partition\"}");
    }
    if (total == 0 || total > target->size) {
        snprintf(msg, sizeof(msg), "{\"ok\":false,\"error\":\"image size %u not in 1..%" PRIu32 "\"}",
                 (unsigned)total, target->size);
        return send_json(req, "400 Bad Request", msg);
    }

    uint8_t *buf = heap_caps_malloc(OTA_CHUNK_SIZE, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!buf) {
        return send_json(req, "500 Internal Server Error", "{\"ok\":false,\"error\":\"out of memory\"}");
    }

    s_in_progress = true;
    ESP_LOGW(TAG, "receiving %u-byte image into %s", (unsigned)total, target->label);
    int64_t t0 = esp_timer_get_time();
    esp_ota_handle_t handle = 0;
    esp_err_t err = esp_ota_begin(target, total, &handle);
    size_t received = 0;
    while (err == ESP_OK && received < total) {
        size_t want = total - received < OTA_CHUNK_SIZE ? total - received : OTA_CHUNK_SIZE;
        int n = httpd_req_recv(req, (char *)buf, want);
        if (n == HTTPD_SOCK_ERR_TIMEOUT) {
            continue;
        }
        if (n <= 0) {
            err = ESP_ERR_INVALID_SIZE;     /* connection dropped mid-upload */
            break;
        }
        if (received == 0 && buf[0] != 0xE9) {
            err = ESP_ERR_OTA_VALIDATE_FAILED;  /* not an ESP application image */
            break;
        }
        err = esp_ota_write(handle, buf, n);
        received += n;
    }
    free(buf);

    if (err == ESP_OK) {
        err = esp_ota_end(handle);          /* verifies format, chip and SHA-256 */
        handle = 0;
    }
    if (err == ESP_OK) {
        err = esp_ota_set_boot_partition(target);
    }
    if (handle) {
        esp_ota_abort(handle);
    }
    s_in_progress = false;

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "update failed after %u bytes: %s", (unsigned)received, esp_err_to_name(err));
        snprintf(msg, sizeof(msg), "{\"ok\":false,\"error\":\"%s\",\"received\":%u}",
                 esp_err_to_name(err), (unsigned)received);
        return send_json(req, "400 Bad Request", msg);
    }

    esp_app_desc_t new_app;
    char version[sizeof(new_app.version)] = "?";
    if (esp_ota_get_partition_description(target, &new_app) == ESP_OK) {
        strlcpy(version, new_app.version, sizeof(version));
    }
    ESP_LOGW(TAG, "update written to %s (%s) in %.1f s; rebooting", target->label, version,
             (esp_timer_get_time() - t0) / 1e6);
    snprintf(msg, sizeof(msg),
             "{\"ok\":true,\"partition\":\"%s\",\"version\":\"%s\",\"bytes\":%u,\"rebooting\":true}",
             target->label, version, (unsigned)received);
    send_json(req, "200 OK", msg);
    xTaskCreate(reboot_task, "ota_reboot", 2048, NULL, 5, NULL);
    return ESP_OK;
}

esp_err_t ota_update_info_handler(httpd_req_t *req)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);
    const esp_app_desc_t *app = esp_app_get_description();
    esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
    if (running) {
        esp_ota_get_state_partition(running, &st);
    }

    char body[384];
    snprintf(body, sizeof(body),
             "{\"version\":\"%s\",\"built\":\"%s %s\",\"idf\":\"%s\","
             "\"running\":\"%s\",\"state\":\"%s\",\"next\":\"%s\","
             "\"rolled_back\":%s%s%s,"
             "\"slot_size\":%" PRIu32 ",\"token_required\":%s,\"uptime_s\":%lld}",
             app->version, app->date, app->time, app->idf_ver,
             running ? running->label : "?", state_name(st), next ? next->label : "?",
             s_rolled_back ? "\"" : "", s_rolled_back ? s_rolled_back : "null", s_rolled_back ? "\"" : "",
             next ? next->size : 0, strlen(CONFIG_OTA_TOKEN) ? "true" : "false",
             esp_timer_get_time() / 1000000);
    return send_json(req, "200 OK", body);
}
