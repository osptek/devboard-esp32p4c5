/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/**
 * @file presets.c
 * @brief Named snapshots of the white-balance and image-processing settings, per
 *        camera module.
 *
 * NVS namespace "presets":
 *   "p0".."p15"     one preset per slot; each records the module it was
 *                   saved on (cam_sensor_info_t.key) and the sizes of the two
 *                   settings structs, so a blob from another module or from
 *                   firmware with different structs is never applied.
 *   "act_<module>"  name of the preset applied last on that module
 *   "auto_<module>" automatic-switching settings for that module
 *
 * Only the detected module's presets are listed, applied or replaced; the
 * others stay stored for when that module is fitted again. The same name may
 * exist once per module (e.g. "Indoor Natural Light" for each).
 *
 * Built-in presets are compiled in (s_builtin) and need no slot, so they
 * survive erased settings and settings-struct changes. A saved preset of the
 * same name takes precedence; deleting that copy returns to the built-in one.
 */
#include "presets.h"
#include "camera_init.h"
#include "isp_tuning.h"

#include "esp_log.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <stdlib.h>
#include <string.h>
#include <stdio.h>

static const char *TAG = "presets";
#define NVS_NS "presets"

#define SENSOR_KEY_LEN   8      /* "sc2336" + NUL, padded */

typedef struct {
    uint16_t           wb_size;
    uint16_t           isp_size;
    char               name[PRESET_NAME_LEN];
    cam_wb_settings_t  wb;
    isp_tuning_t       isp;
    char               sensor[SENSOR_KEY_LEN];   /* module key */
} preset_blob_t;

static SemaphoreHandle_t s_lock;

typedef struct {
    const char        *sensor;   /* module key */
    const char        *name;
    cam_wb_settings_t  wb;
    isp_tuning_t       isp;
} builtin_preset_t;

static const builtin_preset_t s_builtin[] = {
    {
        /* Very warm (dimmed) lamp light. The lamp preset's CCM with its red
         * and green columns x 0.8, so white needs 0.8x the blue gain and the
         * white balance stays clear of its limit. The tone curve reads its
         * input x 1.25 to give the brightness back. Otherwise as "Indoor
         * Artificial Light". */
        .sensor = "sc2336",
        .name   = "Indoor Low Artificial Light",
        .wb = {
            .auto_enabled = true, .auto_interval_ms = 1000,
            .wb_red_x100 = 85, .wb_blue_x100 = 284, .awb_warmth = 0,
        },
        .isp = {
            .ccm = {
                {  1.0061f, -0.0856f, -0.1505f },
                { -0.1245f,  0.8110f,  0.1419f },
                { -0.0614f, -0.1319f,  1.2416f },
            },
            .gamma = { 58, 83, 104, 122, 137, 151, 164, 176, 187, 199, 213, 235, 255, 255, 255, 255 },
            .denoise_level  = 6,
            .denoise_matrix = { { 2, 4, 2 }, { 4, 5, 4 }, { 2, 4, 2 } },
            .sharpen_enable = true,
            .sharpen_h_thresh = 30,
            .sharpen_l_thresh = 8,
            .sharpen_h_coeff  = 1.925f,
            .sharpen_m_coeff  = 1.825f,
            .sharpen_matrix   = { { 1, 2, 1 }, { 2, 2, 2 }, { 1, 2, 1 } },
            .brightness = 0,
            .contrast   = 132,
            .saturation = 136,
            .hue        = 0,
            .black_level = 2,
        },
    },
    {
        /* Lamp light at night: a CCM fitted for it, more denoise. Its rows are
         * not scaled up like the daylight CCM's (see isp_tuning.c). */
        .sensor = "sc2336",
        .name   = "Indoor Artificial Light",
        .wb = {
            .auto_enabled = true, .auto_interval_ms = 1000,
            .wb_red_x100 = 95, .wb_blue_x100 = 305, .awb_warmth = 0,
        },
        .isp = {
            .ccm = {
                {  1.2576f, -0.1070f, -0.1505f },
                { -0.1556f,  1.0137f,  0.1419f },
                { -0.0767f, -0.1649f,  1.2416f },
            },
            .gamma = { 52, 74, 92, 108, 122, 134, 146, 156, 166, 176, 185, 194, 204, 216, 235, 255 },
            .denoise_level  = 6,
            .denoise_matrix = { { 2, 4, 2 }, { 4, 5, 4 }, { 2, 4, 2 } },
            .sharpen_enable = true,
            .sharpen_h_thresh = 30,
            .sharpen_l_thresh = 8,
            .sharpen_h_coeff  = 1.925f,
            .sharpen_m_coeff  = 1.825f,
            .sharpen_matrix   = { { 1, 2, 1 }, { 2, 2, 2 }, { 1, 2, 1 } },
            .brightness = 0,
            .contrast   = 132,
            .saturation = 136,
            .hue        = 0,
            .black_level = 2,
        },
    },
    {
        /* Daylight: the SC2336 defaults, automatic white balance from
         * start-up gains 1.57 / 1.98. Keep in step with s_defaults_sc2336
         * (isp_tuning.c), which explains the CCM. */
        .sensor = "sc2336",
        .name   = "Indoor Natural Light",
        .wb = {
            .auto_enabled = true, .auto_interval_ms = 1000,
            .wb_red_x100 = 157, .wb_blue_x100 = 198, .awb_warmth = 0,
        },
        .isp = {
            .ccm = {
                {  1.5652f, -0.0611f, -0.2041f },
                { -0.0845f,  1.4820f, -0.0975f },
                { -0.0468f, -0.1124f,  1.4592f },
            },
            .gamma = { 61, 87, 107, 125, 140, 154, 167, 178, 190, 200, 210, 220, 229, 238, 247, 255 },
            .denoise_level  = 3,
            .denoise_matrix = { { 2, 4, 2 }, { 4, 5, 4 }, { 2, 4, 2 } },
            .sharpen_enable = true,
            .sharpen_h_thresh = 25,
            .sharpen_l_thresh = 5,
            .sharpen_h_coeff  = 1.925f,
            .sharpen_m_coeff  = 1.825f,
            .sharpen_matrix   = { { 1, 2, 1 }, { 2, 2, 2 }, { 1, 2, 1 } },
            .brightness = 0,
            .contrast   = 132,
            .saturation = 136,
            .hue        = 0,
            .black_level = 4,
        },
    },
    {
        /* Outdoor daylight. As "Indoor Natural Light", except:
         * - fixed white balance (automatic adjustments off): a view of green
         *   hills and sky has nothing grey, and the automatic loop took the
         *   hillside for grey and pushed blue far too high. While this preset
         *   is active, automatic switching does not run: it reads the
         *   automatic white balance.
         * - sharpening low threshold 20 (was 5): the sharpener amplified the
         *   2x2 Bayer-cell differences in flat sky into a dot grid. */
        .sensor = "sc2336",
        .name   = "Outdoor Natural Light",
        .wb = {
            .auto_enabled = false, .auto_interval_ms = 1000,
            .wb_red_x100 = 170, .wb_blue_x100 = 175, .awb_warmth = 0,
        },
        .isp = {
            .ccm = {
                {  1.5652f, -0.0611f, -0.2041f },
                { -0.0845f,  1.4820f, -0.0975f },
                { -0.0468f, -0.1124f,  1.4592f },
            },
            .gamma = { 61, 87, 107, 125, 140, 154, 167, 178, 190, 200, 210, 220, 229, 238, 247, 255 },
            .denoise_level  = 3,
            .denoise_matrix = { { 2, 4, 2 }, { 4, 5, 4 }, { 2, 4, 2 } },
            .sharpen_enable = true,
            .sharpen_h_thresh = 25,
            .sharpen_l_thresh = 20,
            .sharpen_h_coeff  = 1.925f,
            .sharpen_m_coeff  = 1.825f,
            .sharpen_matrix   = { { 1, 2, 1 }, { 2, 2, 2 }, { 1, 2, 1 } },
            .brightness = 0,
            .contrast   = 132,
            .saturation = 136,
            .hue        = 0,
            .black_level = 4,
        },
    },
};

#define AUTO_POLL_S     5
#define AUTO_NVS_VER    2       /* raise when presets_auto_t changes; older blobs are dropped */

/* Defaults for the automatic switching: the red/blue gain ratio at which the
 * light changes depends on the sensor and its CCM. On the SC2336 lamp light
 * measured ~0.29-0.35 and daylight ~0.79-0.81. An unrecognised module starts
 * with switching off. */
static const presets_auto_t s_auto_default_sc2336 = {
    .enabled          = true,
    .artificial       = "Indoor Artificial Light",
    .natural          = "Indoor Natural Light",
    .hold_s           = 120,
    .natural_above    = 0.65f,
    .artificial_below = 0.50f,
    .low              = "Indoor Low Artificial Light",
    .low_exit_blue    = 2.2f,
};

static presets_auto_t s_auto;
/* Live state of the switcher, for the status JSON */
static float       s_ratio;              /* last red/blue gain ratio, 0 = none yet */
static const char *s_light = "unknown";
static uint16_t    s_held_s;             /* how long the light has pointed at another preset */
static char        s_last_switch[64];

static void lock(void)
{
    if (!s_lock) {
        static StaticSemaphore_t buf;
        s_lock = xSemaphoreCreateMutexStatic(&buf);   /* first use is from the httpd task */
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
}

static void unlock(void)
{
    xSemaphoreGive(s_lock);
}

/* The detected module, or NULL if none was recognised (nothing to tag with) */
static const cam_sensor_info_t *sensor(void)
{
    const cam_sensor_info_t *s = camera_sensor();
    return s->model == CAM_SENSOR_UNKNOWN ? NULL : s;
}

static void slot_key(int i, char key[4])
{
    snprintf(key, 4, "p%d", i);
}

static void module_key(const char *prefix, const cam_sensor_info_t *s, char key[NVS_KEY_NAME_MAX_SIZE])
{
    snprintf(key, NVS_KEY_NAME_MAX_SIZE, "%s_%s", prefix, s->key);
}

/* Read slot i, whichever module it belongs to; false if empty or from
 * incompatible firmware */
static bool read_slot(nvs_handle_t h, int i, preset_blob_t *b)
{
    char key[4];
    size_t len = sizeof(*b);
    slot_key(i, key);
    memset(b, 0, sizeof(*b));
    if (nvs_get_blob(h, key, b, &len) != ESP_OK ||
        b->wb_size != sizeof(b->wb) || b->isp_size != sizeof(b->isp)) {
        return false;
    }
    if (len != sizeof(*b)) {
        return false;
    }
    b->name[PRESET_NAME_LEN - 1] = '\0';
    b->sensor[SENSOR_KEY_LEN - 1] = '\0';
    return b->name[0] != '\0';
}

static bool slot_is_for(const preset_blob_t *b, const cam_sensor_info_t *s)
{
    return s && strcmp(b->sensor, s->key) == 0;
}

/* Slot holding this module's preset of that name, or -1 */
static int find(nvs_handle_t h, const cam_sensor_info_t *s, const char *name, preset_blob_t *b)
{
    for (int i = 0; i < PRESET_MAX; i++) {
        if (read_slot(h, i, b) && slot_is_for(b, s) && strcmp(b->name, name) == 0) {
            return i;
        }
    }
    return -1;
}

static const builtin_preset_t *find_builtin(const cam_sensor_info_t *s, const char *name)
{
    for (size_t i = 0; s && i < sizeof(s_builtin) / sizeof(s_builtin[0]); i++) {
        if (strcmp(s_builtin[i].sensor, s->key) == 0 && strcmp(s_builtin[i].name, name) == 0) {
            return &s_builtin[i];
        }
    }
    return NULL;
}

static bool valid_name(const char *name)
{
    size_t n = name ? strlen(name) : 0;
    if (n == 0 || n >= PRESET_NAME_LEN) {
        return false;
    }
    for (size_t i = 0; i < n; i++) {
        if ((unsigned char)name[i] < 0x20) {
            return false;
        }
    }
    return true;
}

/* Name of the preset applied last on this module ("" if none). Caller holds the lock. */
static void get_active(nvs_handle_t h, const cam_sensor_info_t *s, char out[PRESET_NAME_LEN])
{
    char key[NVS_KEY_NAME_MAX_SIZE];
    size_t len = PRESET_NAME_LEN;
    module_key("act", s, key);
    if (nvs_get_str(h, key, out, &len) == ESP_OK) {
        return;
    }
    out[0] = '\0';
}

/* Record (name) or forget (NULL) this module's active preset. Caller holds the lock. */
static esp_err_t set_active(nvs_handle_t h, const cam_sensor_info_t *s, const char *name)
{
    char key[NVS_KEY_NAME_MAX_SIZE];
    module_key("act", s, key);
    esp_err_t ret = name ? nvs_set_str(h, key, name) : nvs_erase_key(h, key);
    if (ret == ESP_ERR_NVS_NOT_FOUND) {
        ret = ESP_OK;
    }
    return ret;
}

cJSON *presets_to_json(void)
{
    const cam_sensor_info_t *s = sensor();
    cJSON *root = cJSON_CreateObject();
    cJSON *list = cJSON_AddArrayToObject(root, "presets");
    char active[PRESET_NAME_LEN] = "";
    int used = 0, other = 0;
    nvs_handle_t h;
    lock();
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        preset_blob_t *b = malloc(sizeof(*b));
        for (int i = 0; b && i < PRESET_MAX; i++) {
            if (read_slot(h, i, b)) {
                used++;
                if (slot_is_for(b, s)) {
                    cJSON_AddItemToArray(list, cJSON_CreateString(b->name));
                } else {
                    other++;
                }
            }
        }
        free(b);
        if (s) {
            get_active(h, s, active);
        }
        nvs_close(h);
    }
    unlock();
    /* Built-in presets with no saved copy: selectable, but nothing to delete */
    cJSON *builtin = cJSON_AddArrayToObject(root, "builtin");
    for (size_t i = 0; s && i < sizeof(s_builtin) / sizeof(s_builtin[0]); i++) {
        if (strcmp(s_builtin[i].sensor, s->key) != 0) {
            continue;
        }
        bool saved = false;
        const cJSON *n;
        cJSON_ArrayForEach(n, list) {
            saved = saved || strcmp(n->valuestring, s_builtin[i].name) == 0;
        }
        if (!saved) {
            cJSON_AddItemToArray(list, cJSON_CreateString(s_builtin[i].name));
            cJSON_AddItemToArray(builtin, cJSON_CreateString(s_builtin[i].name));
        }
    }
    cJSON_AddStringToObject(root, "sensor", camera_sensor()->name);
    if (active[0]) {
        cJSON_AddStringToObject(root, "active", active);
    } else {
        cJSON_AddNullToObject(root, "active");
    }
    cJSON_AddNumberToObject(root, "max", PRESET_MAX);
    cJSON_AddNumberToObject(root, "free", PRESET_MAX - used);
    cJSON_AddNumberToObject(root, "other_modules", other);   /* stored, not shown: made on another module */

    presets_auto_t a;
    presets_get_auto(&a);
    cJSON *au = cJSON_AddObjectToObject(root, "auto");
    cJSON_AddBoolToObject(au, "enabled", a.enabled);
    cJSON_AddStringToObject(au, "artificial", a.artificial);
    cJSON_AddStringToObject(au, "natural", a.natural);
    cJSON_AddNumberToObject(au, "hold_s", a.hold_s);
    cJSON_AddNumberToObject(au, "natural_above", (int)(a.natural_above * 1000 + 0.5f) / 1000.0);
    cJSON_AddNumberToObject(au, "artificial_below", (int)(a.artificial_below * 1000 + 0.5f) / 1000.0);
    cJSON_AddStringToObject(au, "low", a.low);
    cJSON_AddNumberToObject(au, "low_exit_blue", (int)(a.low_exit_blue * 100 + 0.5f) / 100.0);
    cJSON_AddNumberToObject(au, "ratio", (int)(s_ratio * 1000 + 0.5f) / 1000.0);
    cJSON_AddStringToObject(au, "light", s_light);
    cJSON_AddNumberToObject(au, "held_s", s_held_s);
    cJSON_AddStringToObject(au, "last_switch", s_last_switch);
    return root;
}

esp_err_t presets_save(const char *name)
{
    const cam_sensor_info_t *s = sensor();
    if (!s) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!valid_name(name)) {
        return ESP_ERR_INVALID_ARG;
    }
    preset_blob_t *b = calloc(1, sizeof(*b));
    if (!b) {
        return ESP_ERR_NO_MEM;
    }
    nvs_handle_t h;
    esp_err_t ret;
    lock();
    if ((ret = nvs_open(NVS_NS, NVS_READWRITE, &h)) == ESP_OK) {
        int slot = find(h, s, name, b);
        for (int i = 0; slot < 0 && i < PRESET_MAX; i++) {
            if (!read_slot(h, i, b)) {
                slot = i;
            }
        }
        if (slot < 0) {
            ret = ESP_ERR_NO_MEM;   /* all slots in use */
        } else {
            char key[4];
            memset(b, 0, sizeof(*b));
            b->wb_size = sizeof(b->wb);
            b->isp_size = sizeof(b->isp);
            strlcpy(b->name, name, sizeof(b->name));
            strlcpy(b->sensor, s->key, sizeof(b->sensor));
            camera_get_wb_settings(&b->wb);
            isp_tuning_get(&b->isp);
            slot_key(slot, key);
            ret = nvs_set_blob(h, key, b, sizeof(*b));
            /* The preset becomes the active one, so also keep its settings as
             * the start-up settings (as presets_apply() does); otherwise a
             * restart runs the previously saved settings under its name. */
            if (ret == ESP_OK) {
                ret = camera_set_wb_settings(&b->wb, true);
            }
            if (ret == ESP_OK) {
                ret = isp_tuning_set(&b->isp, true);
            }
            if (ret == ESP_OK) {
                ret = set_active(h, s, name);
            }
            if (ret == ESP_OK) {
                ret = nvs_commit(h);
            }
            ESP_LOGI(TAG, "saved %s preset \"%s\" in slot %d: %s", s->name, name, slot, esp_err_to_name(ret));
        }
        nvs_close(h);
    }
    unlock();
    free(b);
    return ret;
}

esp_err_t presets_apply(const char *name)
{
    const cam_sensor_info_t *s = sensor();
    if (!s) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!valid_name(name)) {
        return ESP_ERR_INVALID_ARG;
    }
    preset_blob_t *b = malloc(sizeof(*b));
    if (!b) {
        return ESP_ERR_NO_MEM;
    }
    nvs_handle_t h;
    esp_err_t ret;
    lock();
    if ((ret = nvs_open(NVS_NS, NVS_READWRITE, &h)) == ESP_OK) {
        if (find(h, s, name, b) < 0) {
            const builtin_preset_t *bi = find_builtin(s, name);
            if (bi) {
                b->wb = bi->wb;
                b->isp = bi->isp;
            } else {
                ret = ESP_ERR_NOT_FOUND;
            }
        }
        if (ret == ESP_OK) {
            ret = camera_set_wb_settings(&b->wb, true);
            if (ret == ESP_OK) {
                ret = isp_tuning_set(&b->isp, true);
            }
            if (ret == ESP_OK) {
                set_active(h, s, name);
                nvs_commit(h);
            }
            ESP_LOGI(TAG, "applied %s preset \"%s\": %s", s->name, name, esp_err_to_name(ret));
        }
        nvs_close(h);
    }
    unlock();
    free(b);
    return ret;
}

esp_err_t presets_delete(const char *name)
{
    const cam_sensor_info_t *s = sensor();
    if (!s) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!valid_name(name)) {
        return ESP_ERR_INVALID_ARG;
    }
    preset_blob_t *b = malloc(sizeof(*b));
    if (!b) {
        return ESP_ERR_NO_MEM;
    }
    nvs_handle_t h;
    esp_err_t ret;
    lock();
    if ((ret = nvs_open(NVS_NS, NVS_READWRITE, &h)) == ESP_OK) {
        int slot = find(h, s, name, b);
        if (slot < 0) {
            ret = find_builtin(s, name) ? ESP_ERR_NOT_SUPPORTED : ESP_ERR_NOT_FOUND;
        } else {
            char key[4], active[PRESET_NAME_LEN];
            slot_key(slot, key);
            ret = nvs_erase_key(h, key);
            get_active(h, s, active);
            if (strcmp(active, name) == 0) {
                set_active(h, s, NULL);
            }
            nvs_commit(h);
            ESP_LOGI(TAG, "deleted %s preset \"%s\"", s->name, name);
        }
        nvs_close(h);
    }
    unlock();
    free(b);
    return ret;
}

/* -------------------------------------------------------------------------- */
/*  Automatic switching                                                        */
/* -------------------------------------------------------------------------- */

void presets_get_auto(presets_auto_t *out)
{
    lock();
    *out = s_auto;
    unlock();
}

esp_err_t presets_set_auto(const presets_auto_t *cfg)
{
    const cam_sensor_info_t *s = sensor();
    if (!s) {
        return ESP_ERR_INVALID_STATE;
    }
    if (cfg->hold_s < 10 || cfg->hold_s > 3600 ||
        !(cfg->natural_above > cfg->artificial_below) ||
        cfg->artificial_below < 0.2f || cfg->natural_above > 5.0f ||
        cfg->low_exit_blue < 0.5f || cfg->low_exit_blue > 3.9f ||
        (cfg->artificial[0] && !valid_name(cfg->artificial)) ||
        (cfg->natural[0] && !valid_name(cfg->natural)) ||
        (cfg->low[0] && !valid_name(cfg->low))) {
        return ESP_ERR_INVALID_ARG;
    }
    nvs_handle_t h;
    lock();
    s_auto = *cfg;
    s_held_s = 0;
    esp_err_t ret = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (ret == ESP_OK) {
        char key[NVS_KEY_NAME_MAX_SIZE];
        uint8_t blob[1 + sizeof(presets_auto_t)] = { AUTO_NVS_VER };
        memcpy(blob + 1, cfg, sizeof(*cfg));
        module_key("auto", s, key);
        ret = nvs_set_blob(h, key, blob, sizeof(blob));
        if (ret == ESP_OK) {
            ret = nvs_commit(h);
        }
        nvs_close(h);
    }
    unlock();
    ESP_LOGI(TAG, "%s automatic switching %s (\"%s\" below %.2f, \"%s\" above %.2f, "
             "very warm: \"%s\" until blue < %.2f, hold %u s)",
             s->name, cfg->enabled ? "on" : "off", cfg->artificial, cfg->artificial_below,
             cfg->natural, cfg->natural_above, cfg->low, cfg->low_exit_blue, cfg->hold_s);
    return ret;
}

static void active_name(char out[PRESET_NAME_LEN])
{
    const cam_sensor_info_t *s = sensor();
    nvs_handle_t h;
    out[0] = '\0';
    if (!s) {
        return;
    }
    lock();
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        get_active(h, s, out);
        nvs_close(h);
    }
    unlock();
}

static void auto_task(void *arg)
{
    char active[PRESET_NAME_LEN];
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(AUTO_POLL_S * 1000));
        presets_auto_t a;
        presets_get_auto(&a);
        cam_status_t st;
        cam_wb_settings_t set;
        if (camera_get_status(&st) != ESP_OK || camera_get_wb_settings(&set) != ESP_OK) {
            continue;
        }
        if (!set.auto_enabled) {
            s_light = "unknown (automatic adjustments are off)";
            s_held_s = 0;
            continue;
        }
        /* Settled readings count; so do readings pinned at a gain limit, which
         * still show which side the light is on. */
        if ((strcmp(st.awb_state, "balanced") != 0 && strcmp(st.awb_state, "at gain limit") != 0) ||
            st.wb_blue <= 0) {
            continue;   /* not settled: neither counts nor resets */
        }
        s_ratio = st.wb_red / st.wb_blue;
        const char *want = NULL;
        active_name(active);
        if (s_ratio > a.natural_above) {
            s_light = "daylight";
            want = a.natural;
        } else if (s_ratio < a.artificial_below) {
            s_light = "artificial";
            want = a.artificial;
            /* Lamp light too warm for the lamp preset: white balance pinned
             * at a gain limit with the picture still yellow (blue cannot go
             * higher). The low-light preset needs less
             * blue; leave it once its blue gain falls below low_exit_blue
             * (with its CCM, 0.8x what the lamp preset would need), so the
             * two do not alternate. The red/blue ratio cannot tell these
             * apart: it stops moving once blue is pinned. */
            if (a.low[0]) {
                bool in_low = strcmp(active, a.low) == 0;
                bool blue_pinned = strcmp(st.awb_state, "at gain limit") == 0 && st.tint_u < -2.0f;
                if (in_low ? st.wb_blue >= a.low_exit_blue : blue_pinned) {
                    s_light = "artificial, very warm";
                    want = a.low;
                }
            }
        } else {
            s_light = "in between (mixed)";
        }
        if (!a.enabled || !want || !want[0] || strcmp(want, active) == 0) {
            s_held_s = 0;
            continue;
        }
        s_held_s += AUTO_POLL_S;
        if (s_held_s < a.hold_s) {
            continue;
        }
        s_held_s = 0;
        esp_err_t ret = presets_apply(want);
        ESP_LOGW(TAG, "light is %s (red/blue %.2f): switched to \"%s\": %s",
                 s_light, s_ratio, want, esp_err_to_name(ret));
        if (ret == ESP_OK) {
            snprintf(s_last_switch, sizeof(s_last_switch), "%s (red/blue %.2f)", want, s_ratio);
        }
    }
}

static bool read_auto(nvs_handle_t h, const char *key, presets_auto_t *out)
{
    uint8_t blob[1 + sizeof(presets_auto_t)];
    size_t len = sizeof(blob);
    if (nvs_get_blob(h, key, blob, &len) != ESP_OK || len != sizeof(blob) || blob[0] != AUTO_NVS_VER) {
        return false;
    }
    memcpy(out, blob + 1, sizeof(*out));
    out->artificial[PRESET_NAME_LEN - 1] = out->natural[PRESET_NAME_LEN - 1] = out->low[PRESET_NAME_LEN - 1] = '\0';
    return true;
}

/* At start-up, if the active preset is a built-in one (not overridden by a
 * saved preset of the same name), apply it again from the firmware. The
 * camera and ISP restore the values saved when it was last applied, so a
 * built-in preset changed in a firmware update did not take effect until it
 * was applied again by hand. Changes
 * made live since then and saved as settings, not as a preset, are replaced:
 * save them as a preset to keep them. */
static void reload_builtin(const cam_sensor_info_t *s)
{
    if (!s) {
        return;
    }
    char name[PRESET_NAME_LEN];
    nvs_handle_t h;
    const builtin_preset_t *bi = NULL;
    lock();
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        get_active(h, s, name);
        preset_blob_t *b = malloc(sizeof(*b));
        if (name[0] && b && find(h, s, name, b) < 0) {
            bi = find_builtin(s, name);
        }
        free(b);
        nvs_close(h);
    }
    unlock();
    if (!bi) {
        return;
    }
    esp_err_t ret = camera_set_wb_settings(&bi->wb, true);
    if (ret == ESP_OK) {
        ret = isp_tuning_set(&bi->isp, true);
    }
    ESP_LOGI(TAG, "%s: built-in preset \"%s\" reloaded from the firmware: %s",
             s->name, name, esp_err_to_name(ret));
}

esp_err_t presets_start_auto(void)
{
    const cam_sensor_info_t *s = sensor();
    s_auto = s_auto_default_sc2336;
    if (!s || s->model != CAM_SENSOR_SC2336) {
        s_auto.enabled = false;     /* its thresholds have not been measured */
    }
    nvs_handle_t h;
    lock();
    if (s && nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        char key[NVS_KEY_NAME_MAX_SIZE];
        module_key("auto", s, key);
        read_auto(h, key, &s_auto);
        nvs_close(h);
    }
    unlock();
    reload_builtin(s);
    ESP_LOGI(TAG, "%s automatic switching %s", camera_sensor()->name, s_auto.enabled ? "on" : "off");
    return xTaskCreate(auto_task, "preset_auto", 4096, NULL, 2, NULL) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}
