/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/**
 * @file isp_tuning.c
 * @brief Live ISP image-processing controls: CCM, tone curve, denoise,
 *        sharpening, brightness/contrast/saturation/hue.
 *
 * The firmware owns these stages, not the IPA JSON, so they can be changed
 * without a rebuild: they are applied through the ISP device's V4L2 controls
 * at start-up and on every change from /api/isp, and saved to NVS on request.
 *
 * Settings belong to a camera module (camera_sensor()): each module has its
 * own defaults below and its own saved blob (NVS key = the module's key), so
 * a CCM fitted for one sensor is never applied to another.
 *
 * White balance gains are applied by the ISP's own white-balance block (ESP32-P4
 * rev 3), ahead of the CCM; see camera_init.c.
 */
#include "isp_tuning.h"
#include "sdkconfig.h"
#include "camera_init.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "nvs.h"
#include "esp_video_isp_ioctl.h"

#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/param.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

static const char *TAG = "isp_tuning";

#define NVS_NAMESPACE   "isp"
#define NVS_VERSION     2       /* raise when isp_tuning_t changes; older blobs are dropped */
#define CCM_LIMIT       3.9f        /* hardware range is (-4, 4) */

static const uint8_t s_gamma_x[ISP_TUNING_GAMMA_POINTS] = {
    16, 32, 48, 64, 80, 96, 112, 128, 144, 160, 176, 192, 208, 224, 240, 255,
};

/* SC2336: Espressif's reference values for this sensor
 * (esp_cam_sensor sensors/sc2336/cfg/sc2336_default_p4_eco4.json, the
 * lowest-gain entry of each table), with the CCM scaled and the black level
 * matched to a reference camera. The tone curve is its gamma_param 0.518 as
 * y = 255 (x / 255)^0.518. */
static const isp_tuning_t s_defaults_sc2336 = {
    /* Espressif's matrix x 1.30: with rows summing to 1, a clipped raw pixel
     * came out with green lower than red and blue, and blown windows and sky
     * went pink. The AGC target (main/cfg/sc2336_custom.json) is lowered to
     * suit. Then blended 50/50 with 1.3 x identity (rows still sum to 1.3):
     * the large off-diagonal terms amplified noise into dark-blue speckles in
     * blue sky. */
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
    /* At 5 the sharpener amplified the 2x2 Bayer-cell differences in flat
     * sky into a visible grid. */
    .sharpen_l_thresh = 20,
    .sharpen_h_coeff  = 1.925f,
    .sharpen_m_coeff  = 1.825f,
    .sharpen_matrix   = { { 1, 2, 1 }, { 2, 2, 2 }, { 1, 2, 1 } },
    .brightness = 0,
    .contrast   = 132,
    .saturation = 136,
    .hue        = 0,
    .black_level = 4,   /* sensor default 65 (0x3907/8) lifts blacks to grey */
};

/* Neutral settings for an unrecognised module */
static const isp_tuning_t s_defaults_generic = {
    .ccm = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } },
    .gamma = { 16, 32, 48, 64, 80, 96, 112, 128, 144, 160, 176, 192, 208, 224, 240, 255 },
    .denoise_level  = 0,
    .denoise_matrix = { { 1, 2, 1 }, { 2, 4, 2 }, { 1, 2, 1 } },
    .sharpen_enable = false,
    .sharpen_h_thresh = 56,
    .sharpen_l_thresh = 10,
    .sharpen_matrix   = { { 1, 2, 1 }, { 2, 2, 2 }, { 1, 2, 1 } },
    .contrast   = 128,
    .saturation = 128,
};

static const isp_tuning_t *defaults(void)
{
    switch (camera_sensor()->model) {
    case CAM_SENSOR_SC2336: return &s_defaults_sc2336;
    default:                return &s_defaults_generic;
    }
}

typedef struct {
    uint8_t      version;
    isp_tuning_t t;
} nvs_blob_t;

static isp_tuning_t      s_cur;
static SemaphoreHandle_t s_lock;

/* -------------------------------------------------------------------------- */
/*  Applying to the ISP                                                        */
/* -------------------------------------------------------------------------- */

static esp_err_t set_ctrl_ptr(int fd, uint32_t id, void *data, size_t size)
{
    struct v4l2_ext_control c = { .id = id, .p_u8 = data, .size = size };
    struct v4l2_ext_controls cs = { .ctrl_class = V4L2_CTRL_CLASS_USER, .count = 1, .controls = &c };
    return ioctl(fd, VIDIOC_S_EXT_CTRLS, &cs) == 0 ? ESP_OK : ESP_FAIL;
}

static esp_err_t set_ctrl_int(int fd, uint32_t id, int32_t value)
{
    struct v4l2_ext_control c = { .id = id, .value = value };
    struct v4l2_ext_controls cs = { .ctrl_class = V4L2_CTRL_CLASS_USER, .count = 1, .controls = &c };
    return ioctl(fd, VIDIOC_S_EXT_CTRLS, &cs) == 0 ? ESP_OK : ESP_FAIL;
}

static esp_err_t apply(const isp_tuning_t *t)
{
    int fd = camera_get_isp_fd();
    if (fd < 0) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t ret = ESP_OK;

    esp_video_isp_ccm_t ccm = { .enable = true };
    memcpy(ccm.matrix, t->ccm, sizeof(ccm.matrix));
    ret |= set_ctrl_ptr(fd, V4L2_CID_USER_ESP_ISP_CCM, &ccm, sizeof(ccm));

    esp_video_isp_gamma_t gamma = { .enable = true };
    for (int i = 0; i < ISP_TUNING_GAMMA_POINTS; i++) {
        gamma.points[i].x = s_gamma_x[i];
        gamma.points[i].y = t->gamma[i];
    }
    ret |= set_ctrl_ptr(fd, V4L2_CID_USER_ESP_ISP_GAMMA, &gamma, sizeof(gamma));

    esp_video_isp_bf_t bf = { .enable = t->denoise_level >= 2, .level = MAX(t->denoise_level, 2) };
    memcpy(bf.matrix, t->denoise_matrix, sizeof(bf.matrix));
    ret |= set_ctrl_ptr(fd, V4L2_CID_USER_ESP_ISP_BF, &bf, sizeof(bf));

    esp_video_isp_sharpen_t sh = {
        .enable   = t->sharpen_enable,
        .h_thresh = t->sharpen_h_thresh,
        .l_thresh = t->sharpen_l_thresh,
        .h_coeff  = t->sharpen_h_coeff,
        .m_coeff  = t->sharpen_m_coeff,
    };
    memcpy(sh.matrix, t->sharpen_matrix, sizeof(sh.matrix));
    ret |= set_ctrl_ptr(fd, V4L2_CID_USER_ESP_ISP_SHARPEN, &sh, sizeof(sh));

    ret |= set_ctrl_int(fd, V4L2_CID_BRIGHTNESS, t->brightness);
    ret |= set_ctrl_int(fd, V4L2_CID_CONTRAST, t->contrast);
    ret |= set_ctrl_int(fd, V4L2_CID_SATURATION, t->saturation);
    ret |= set_ctrl_int(fd, V4L2_CID_HUE, t->hue);

    if (camera_sensor()->model == CAM_SENSOR_SC2336) {
        /* SC2336 BLC target, {0x3907[4:0], 0x3908}; sensor default 0x41 */
        uint8_t hi = 0, lo = t->black_level;
        ret |= camera_sensor_reg(true, 0x3907, &hi);
        ret |= camera_sensor_reg(true, 0x3908, &lo);
    }
    return ret == ESP_OK ? ESP_OK : ESP_FAIL;
}

static esp_err_t validate(const isp_tuning_t *t)
{
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) {
            if (!isfinite(t->ccm[r][c]) || fabsf(t->ccm[r][c]) > CCM_LIMIT) {
                return ESP_ERR_INVALID_ARG;
            }
            if (t->denoise_matrix[r][c] > 15 || t->sharpen_matrix[r][c] > 31) {
                return ESP_ERR_INVALID_ARG;
            }
        }
    }
    for (int i = 1; i < ISP_TUNING_GAMMA_POINTS; i++) {
        if (t->gamma[i] < t->gamma[i - 1]) {
            return ESP_ERR_INVALID_ARG;     /* tone curve must not fall */
        }
    }
    if ((t->denoise_level != 0 && (t->denoise_level < 2 || t->denoise_level > 20)) ||
        t->sharpen_h_coeff < 0 || t->sharpen_h_coeff > 7.96f ||
        t->sharpen_m_coeff < 0 || t->sharpen_m_coeff > 7.96f ||
        t->sharpen_l_thresh > t->sharpen_h_thresh ||
        t->brightness < -128 || t->brightness > 127 || t->hue > 360 || t->black_level > 64) {
        return ESP_ERR_INVALID_ARG;
    }
    return ESP_OK;
}

/* -------------------------------------------------------------------------- */
/*  NVS                                                                        */
/* -------------------------------------------------------------------------- */

static bool load_key(nvs_handle_t h, const char *key, isp_tuning_t *t)
{
    nvs_blob_t blob;
    size_t len = sizeof(blob);
    memset(&blob, 0, sizeof(blob));
    if (nvs_get_blob(h, key, &blob, &len) != ESP_OK) {
        return false;
    }
    if (len == sizeof(blob) && blob.version == NVS_VERSION && validate(&blob.t) == ESP_OK) {
        *t = blob.t;
        return true;
    }
    return false;
}

static void load(isp_tuning_t *t)
{
    const cam_sensor_info_t *sensor = camera_sensor();
    *t = *defaults();
    nvs_handle_t h;
    if (sensor->model == CAM_SENSOR_UNKNOWN || nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    if (load_key(h, sensor->key, t)) {
        ESP_LOGI(TAG, "%s settings loaded from NVS", sensor->name);
    } else {
        ESP_LOGI(TAG, "%s: using the built-in defaults", sensor->name);
    }
    nvs_close(h);
}

static esp_err_t save(const isp_tuning_t *t)
{
    const cam_sensor_info_t *sensor = camera_sensor();
    if (sensor->model == CAM_SENSOR_UNKNOWN) {
        return ESP_ERR_INVALID_STATE;   /* nothing to tag the settings with */
    }
    nvs_handle_t h;
    esp_err_t ret = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (ret != ESP_OK) {
        return ret;
    }
    if (t) {
        nvs_blob_t blob = { .version = NVS_VERSION, .t = *t };
        ret = nvs_set_blob(h, sensor->key, &blob, sizeof(blob));
    } else {
        ret = nvs_erase_key(h, sensor->key);
        ret = (ret == ESP_ERR_NVS_NOT_FOUND) ? ESP_OK : ret;
    }
    if (ret == ESP_OK) {
        ret = nvs_commit(h);
    }
    nvs_close(h);
    return ret;
}

/* -------------------------------------------------------------------------- */
/*  Public API                                                                 */
/* -------------------------------------------------------------------------- */

esp_err_t isp_tuning_init(void)
{
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) {
            return ESP_ERR_NO_MEM;
        }
    }
    load(&s_cur);
    esp_err_t ret = apply(&s_cur);
    ESP_LOGI(TAG, "applied for %s: contrast %u saturation %u denoise %u sharpen %.2f/%.2f%s",
             camera_sensor()->name, s_cur.contrast, s_cur.saturation, s_cur.denoise_level,
             s_cur.sharpen_h_coeff, s_cur.sharpen_m_coeff, ret == ESP_OK ? "" : " (some controls failed)");
    return ret;
}

void isp_tuning_get(isp_tuning_t *out)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_cur;
    xSemaphoreGive(s_lock);
}

esp_err_t isp_tuning_set(const isp_tuning_t *t, bool persist)
{
    if (!s_lock) {
        return ESP_ERR_INVALID_STATE;
    }
    if (validate(t) != ESP_OK) {
        return ESP_ERR_INVALID_ARG;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cur = *t;
    esp_err_t ret = apply(&s_cur);
    xSemaphoreGive(s_lock);
    if (ret == ESP_OK && persist) {
        ret = save(t);
    }
    return ret;
}

esp_err_t isp_tuning_reset(void)
{
    esp_err_t ret = isp_tuning_set(defaults(), false);
    return ret == ESP_OK ? save(NULL) : ret;
}

void isp_tuning_get_defaults(isp_tuning_t *out)
{
    *out = *defaults();
}

/* -------------------------------------------------------------------------- */
/*  JSON                                                                       */
/* -------------------------------------------------------------------------- */

static int u8_matrix(char *buf, size_t len, const uint8_t m[3][3])
{
    return snprintf(buf, len, "[%u,%u,%u,%u,%u,%u,%u,%u,%u]",
                    m[0][0], m[0][1], m[0][2], m[1][0], m[1][1], m[1][2], m[2][0], m[2][1], m[2][2]);
}

static void gamma_list(char *buf, size_t len, const uint8_t *gamma)
{
    int o = 0;
    for (int i = 0; i < ISP_TUNING_GAMMA_POINTS && o < (int)len; i++) {
        o += snprintf(buf + o, len - o, "%s%u", i ? "," : "", gamma[i]);
    }
}

int isp_tuning_to_json(const isp_tuning_t *t, char *buf, size_t len)
{
    const cam_sensor_info_t *sensor = camera_sensor();
    const isp_tuning_t *d = defaults();
    char dm[48], sm[48], g[96], dg[96];
    u8_matrix(dm, sizeof(dm), t->denoise_matrix);
    u8_matrix(sm, sizeof(sm), t->sharpen_matrix);
    gamma_list(g, sizeof(g), t->gamma);
    gamma_list(dg, sizeof(dg), d->gamma);
    return snprintf(buf, len,
        "{\"sensor\":\"%s\",\"black_level_supported\":%s,"
        "\"defaults\":{\"ccm\":[%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f],\"gamma\":[%s]},"
        "\"ccm\":[%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f],"
        "\"gamma_x\":[16,32,48,64,80,96,112,128,144,160,176,192,208,224,240,255],"
        "\"gamma\":[%s],"
        "\"denoise_level\":%u,\"denoise_matrix\":%s,"
        "\"sharpen_enable\":%s,\"sharpen_h_thresh\":%u,\"sharpen_l_thresh\":%u,"
        "\"sharpen_h_coeff\":%.3f,\"sharpen_m_coeff\":%.3f,\"sharpen_matrix\":%s,"
        "\"brightness\":%d,\"contrast\":%u,\"saturation\":%u,\"hue\":%u,\"black_level\":%u}",
        sensor->name, sensor->black_level ? "true" : "false",
        d->ccm[0][0], d->ccm[0][1], d->ccm[0][2], d->ccm[1][0], d->ccm[1][1], d->ccm[1][2],
        d->ccm[2][0], d->ccm[2][1], d->ccm[2][2], dg,
        t->ccm[0][0], t->ccm[0][1], t->ccm[0][2], t->ccm[1][0], t->ccm[1][1], t->ccm[1][2],
        t->ccm[2][0], t->ccm[2][1], t->ccm[2][2], g,
        t->denoise_level, dm,
        t->sharpen_enable ? "true" : "false", t->sharpen_h_thresh, t->sharpen_l_thresh,
        t->sharpen_h_coeff, t->sharpen_m_coeff, sm,
        t->brightness, t->contrast, t->saturation, t->hue, t->black_level);
}

static bool num(const cJSON *root, const char *key, double *v)
{
    const cJSON *it = cJSON_GetObjectItemCaseSensitive(root, key);
    if (!cJSON_IsNumber(it)) {
        return false;
    }
    *v = it->valuedouble;
    return true;
}

/* Fill n numbers from a JSON array of exactly n numbers; false if absent/wrong */
static bool num_array(const cJSON *root, const char *key, double *out, int n)
{
    const cJSON *a = cJSON_GetObjectItemCaseSensitive(root, key);
    if (!cJSON_IsArray(a) || cJSON_GetArraySize(a) != n) {
        return false;
    }
    for (int i = 0; i < n; i++) {
        const cJSON *it = cJSON_GetArrayItem(a, i);
        if (!cJSON_IsNumber(it)) {
            return false;
        }
        out[i] = it->valuedouble;
    }
    return true;
}

static uint8_t clamp_u8(double v)
{
    return (uint8_t)MAX(0, MIN(255, lround(v)));
}

void isp_tuning_from_json(const cJSON *root, isp_tuning_t *t)
{
    double v, a[ISP_TUNING_GAMMA_POINTS];
    if (num_array(root, "ccm", a, 9)) {
        for (int i = 0; i < 9; i++) {
            t->ccm[i / 3][i % 3] = (float)a[i];
        }
    }
    if (num_array(root, "gamma", a, ISP_TUNING_GAMMA_POINTS)) {
        for (int i = 0; i < ISP_TUNING_GAMMA_POINTS; i++) {
            t->gamma[i] = clamp_u8(a[i]);
        }
    }
    if (num_array(root, "denoise_matrix", a, 9)) {
        for (int i = 0; i < 9; i++) {
            t->denoise_matrix[i / 3][i % 3] = clamp_u8(a[i]);
        }
    }
    if (num_array(root, "sharpen_matrix", a, 9)) {
        for (int i = 0; i < 9; i++) {
            t->sharpen_matrix[i / 3][i % 3] = clamp_u8(a[i]);
        }
    }
    if (num(root, "denoise_level", &v))    t->denoise_level    = clamp_u8(v);
    if (num(root, "sharpen_h_thresh", &v)) t->sharpen_h_thresh = clamp_u8(v);
    if (num(root, "sharpen_l_thresh", &v)) t->sharpen_l_thresh = clamp_u8(v);
    if (num(root, "sharpen_h_coeff", &v))  t->sharpen_h_coeff  = (float)v;
    if (num(root, "sharpen_m_coeff", &v))  t->sharpen_m_coeff  = (float)v;
    if (num(root, "brightness", &v))       t->brightness       = (int16_t)MAX(-128, MIN(127, lround(v)));
    if (num(root, "contrast", &v))         t->contrast         = clamp_u8(v);
    if (num(root, "saturation", &v))       t->saturation       = clamp_u8(v);
    if (num(root, "hue", &v))              t->hue              = (uint16_t)MAX(0, MIN(360, lround(v)));
    if (num(root, "black_level", &v))      t->black_level      = clamp_u8(v);
    const cJSON *en = cJSON_GetObjectItemCaseSensitive(root, "sharpen_enable");
    if (cJSON_IsBool(en)) {
        t->sharpen_enable = cJSON_IsTrue(en);
    }
}
