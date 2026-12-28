/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/**
 * @file audio_init.c
 * @brief ES8311 audio codec initialization.
 *
 * Sets up:
 *   - I2C master bus for ES8311 register control
 *   - I2S full-duplex channel (TX for playback, RX for microphone)
 *   - ES8311 codec via esp_codec_dev abstraction
 */
#include "audio_init.h"
#include "sdkconfig.h"

#include "esp_log.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "es8311_codec.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"

static const char *TAG = "audio";

/* ES8311 I2C address — use the 8-bit form (ES8311_CODEC_DEFAULT_ADDR = 0x30).
 * esp_codec_dev's I2C ctrl layer shifts this right by 1 to obtain the 7-bit
 * device address (0x18) used by i2c_master_bus_add_device(). */
#define ES8311_I2C_ADDR  ES8311_CODEC_DEFAULT_ADDR

static i2c_master_bus_handle_t  s_i2c_bus     = NULL;
static i2s_chan_handle_t         s_i2s_tx      = NULL;
static i2s_chan_handle_t         s_i2s_rx      = NULL;
static esp_codec_dev_handle_t    s_codec_dev   = NULL;
static const audio_codec_data_if_t  *s_data_if  = NULL;
static const audio_codec_ctrl_if_t  *s_ctrl_if  = NULL;
static const audio_codec_if_t       *s_codec_if = NULL;
static const audio_codec_gpio_if_t  *s_gpio_if  = NULL;

/* -------------------------------------------------------------------------- */
/*  Public API                                                                 */
/* -------------------------------------------------------------------------- */

esp_err_t audio_init(void)
{
    esp_err_t ret;

    /* ---- I2C Master Bus ---- */
    i2c_master_bus_config_t i2c_cfg = {
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .i2c_port          = I2C_NUM_0,
        .scl_io_num        = CONFIG_AUDIO_I2C_SCL_GPIO,
        .sda_io_num        = CONFIG_AUDIO_I2C_SDA_GPIO,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ret = i2c_new_master_bus(&i2c_cfg, &s_i2c_bus);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C master bus init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_LOGI(TAG, "I2C bus init OK (SCL=%d, SDA=%d)",
             CONFIG_AUDIO_I2C_SCL_GPIO, CONFIG_AUDIO_I2C_SDA_GPIO);

    /* ---- I2S Channel (full-duplex) ---- */
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0,
                                                            I2S_ROLE_MASTER);
    chan_cfg.auto_clear = true;
    ret = i2s_new_channel(&chan_cfg, &s_i2s_tx, &s_i2s_rx);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2S channel creation failed: %s", esp_err_to_name(ret));
        return ret;
    }

    i2s_std_config_t std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(CONFIG_AUDIO_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                         I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = CONFIG_AUDIO_I2S_MCLK_GPIO,
            .bclk = CONFIG_AUDIO_I2S_BCLK_GPIO,
            .ws   = CONFIG_AUDIO_I2S_WS_GPIO,
            .dout = CONFIG_AUDIO_I2S_DOUT_GPIO,
            .din  = CONFIG_AUDIO_I2S_DIN_GPIO,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv   = false,
            },
        },
    };

    ret = i2s_channel_init_std_mode(s_i2s_tx, &std_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2S TX init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ret = i2s_channel_init_std_mode(s_i2s_rx, &std_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2S RX init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_LOGI(TAG, "I2S init OK (MCLK=%d, BCLK=%d, WS=%d, DOUT=%d, DIN=%d)",
             CONFIG_AUDIO_I2S_MCLK_GPIO, CONFIG_AUDIO_I2S_BCLK_GPIO,
             CONFIG_AUDIO_I2S_WS_GPIO,   CONFIG_AUDIO_I2S_DOUT_GPIO,
             CONFIG_AUDIO_I2S_DIN_GPIO);

    /* ---- Codec abstraction layer ---- */

    /* GPIO interface (used internally by some codec drivers) */
    s_gpio_if = audio_codec_new_gpio();

    /* I2C control interface for ES8311 */
    audio_codec_i2c_cfg_t i2c_ctrl_cfg = {
        .port    = I2C_NUM_0,
        .addr    = ES8311_I2C_ADDR,
        .bus_handle = s_i2c_bus,
    };
    s_ctrl_if = audio_codec_new_i2c_ctrl(&i2c_ctrl_cfg);
    if (!s_ctrl_if) {
        ESP_LOGE(TAG, "Failed to create I2C control interface");
        return ESP_FAIL;
    }

    /* I2S data interface */
    audio_codec_i2s_cfg_t i2s_data_cfg = {
        .port      = I2S_NUM_0,
        .rx_handle = s_i2s_rx,
        .tx_handle = s_i2s_tx,
    };
    s_data_if = audio_codec_new_i2s_data(&i2s_data_cfg);
    if (!s_data_if) {
        ESP_LOGE(TAG, "Failed to create I2S data interface");
        return ESP_FAIL;
    }

    /* ES8311 codec interface */
    es8311_codec_cfg_t es8311_cfg = {
        .ctrl_if     = s_ctrl_if,
        .gpio_if     = s_gpio_if,
        .codec_mode  = ESP_CODEC_DEV_WORK_MODE_BOTH,
        .pa_pin      = CONFIG_AUDIO_PA_GPIO,  /* Speaker amp enable, active high */
        .pa_reverted = false,
        .master_mode = false,   /* ESP32 is I2S master; codec is slave */
        .use_mclk    = true,
    };
    s_codec_if = es8311_codec_new(&es8311_cfg);
    if (!s_codec_if) {
        ESP_LOGE(TAG, "Failed to create ES8311 codec interface");
        return ESP_FAIL;
    }

    /* Codec device */
    esp_codec_dev_cfg_t dev_cfg = {
        .codec_if = s_codec_if,
        .data_if  = s_data_if,
        .dev_type = ESP_CODEC_DEV_TYPE_IN_OUT,
    };
    s_codec_dev = esp_codec_dev_new(&dev_cfg);
    if (!s_codec_dev) {
        ESP_LOGE(TAG, "Failed to create codec device");
        return ESP_FAIL;
    }

    /* Open codec at configured sample rate */
    esp_codec_dev_sample_info_t sample_info = {
        .sample_rate     = CONFIG_AUDIO_SAMPLE_RATE,
        .channel         = 1,   /* ES8311 is mono */
        .bits_per_sample = 16,
    };
    ret = esp_codec_dev_open(s_codec_dev, &sample_info);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_codec_dev_open failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /* Set volume and gain */
    esp_codec_dev_set_out_vol(s_codec_dev, CONFIG_AUDIO_VOLUME);
    esp_codec_dev_set_in_gain(s_codec_dev, CONFIG_AUDIO_MIC_GAIN_DB);

    /* Enable I2S channels */
    i2s_channel_enable(s_i2s_tx);
    i2s_channel_enable(s_i2s_rx);

    ESP_LOGI(TAG, "ES8311 audio init OK (SR=%dHz, vol=%d, mic_gain=%ddB)",
             CONFIG_AUDIO_SAMPLE_RATE,
             CONFIG_AUDIO_VOLUME,
             CONFIG_AUDIO_MIC_GAIN_DB);
    return ESP_OK;
}

void audio_deinit(void)
{
    if (s_i2s_tx) i2s_channel_disable(s_i2s_tx);
    if (s_i2s_rx) i2s_channel_disable(s_i2s_rx);

    if (s_codec_dev) {
        esp_codec_dev_close(s_codec_dev);
        esp_codec_dev_delete(s_codec_dev);
        s_codec_dev = NULL;
    }
    if (s_codec_if)  { audio_codec_delete_codec_if(s_codec_if);  s_codec_if  = NULL; }
    if (s_ctrl_if)   { audio_codec_delete_ctrl_if(s_ctrl_if);    s_ctrl_if   = NULL; }
    if (s_data_if)   { audio_codec_delete_data_if(s_data_if);    s_data_if   = NULL; }
    if (s_gpio_if)   { audio_codec_delete_gpio_if(s_gpio_if);    s_gpio_if   = NULL; }

    if (s_i2s_tx) { i2s_del_channel(s_i2s_tx); s_i2s_tx = NULL; }
    if (s_i2s_rx) { i2s_del_channel(s_i2s_rx); s_i2s_rx = NULL; }

    if (s_i2c_bus) { i2c_del_master_bus(s_i2c_bus); s_i2c_bus = NULL; }
}

i2c_master_bus_handle_t audio_i2c_bus_get(void)
{
    return s_i2c_bus;
}

int audio_mic_read(void *data, int len)
{
    if (!s_codec_dev || !data || len <= 0) {
        return -1;
    }
    /* esp_codec_dev_read() returns ESP_CODEC_DEV_OK (0) after filling all of
     * len, not a byte count; map that onto this function's contract. */
    int ret = esp_codec_dev_read(s_codec_dev, data, len);
    return (ret == ESP_CODEC_DEV_OK) ? len : (ret < 0 ? ret : -1);
}
