/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/**
 * @file log_buffer.c
 * @brief In-memory copy of the ESP log, served at /api/log.
 */
#include "log_buffer.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_heap_caps.h"

#include <stdio.h>
#include <string.h>

#define LOG_BUFFER_SIZE  (16 * 1024)
#define LOG_LINE_MAX     256

static char             *s_ring;
static size_t            s_head;       /* next write position */
static bool              s_wrapped;
static SemaphoreHandle_t s_lock;
static vprintf_like_t    s_orig_vprintf;
static char              s_line[LOG_LINE_MAX];   /* static: logging tasks may have small stacks */

static int log_hook(const char *fmt, va_list args)
{
    va_list copy;
    va_copy(copy, args);
    int ret = s_orig_vprintf(fmt, args);

    /* Never block a logging task: skip the copy if another task holds it */
    if (xSemaphoreTake(s_lock, 0) == pdTRUE) {
        int n = vsnprintf(s_line, sizeof(s_line), fmt, copy);
        if (n > 0) {
            n = n < (int)sizeof(s_line) ? n : (int)sizeof(s_line) - 1;
            for (int i = 0; i < n; i++) {
                s_ring[s_head++] = s_line[i];
                if (s_head == LOG_BUFFER_SIZE) {
                    s_head = 0;
                    s_wrapped = true;
                }
            }
        }
        xSemaphoreGive(s_lock);
    }
    va_end(copy);
    return ret;
}

esp_err_t log_buffer_init(void)
{
    if (s_ring) {
        return ESP_OK;
    }
    s_ring = heap_caps_malloc(LOG_BUFFER_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_lock = xSemaphoreCreateMutex();
    if (!s_ring || !s_lock) {
        return ESP_ERR_NO_MEM;
    }
    s_orig_vprintf = esp_log_set_vprintf(log_hook);
    return ESP_OK;
}

size_t log_buffer_read(char *dst, size_t dst_len)
{
    if (!s_ring || !dst || dst_len == 0) {
        return 0;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    size_t used = s_wrapped ? LOG_BUFFER_SIZE : s_head;
    size_t start = s_wrapped ? s_head : 0;
    size_t n = used < dst_len - 1 ? used : dst_len - 1;
    size_t skip = used - n;                  /* keep the newest if dst is small */
    for (size_t i = 0; i < n; i++) {
        dst[i] = s_ring[(start + skip + i) % LOG_BUFFER_SIZE];
    }
    xSemaphoreGive(s_lock);
    dst[n] = '\0';
    return n;
}
