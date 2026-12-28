/*
 * SPDX-FileCopyrightText: 2026 Stephen Cox
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/**
 * @file ethernet_init.c
 * @brief Ethernet initialization: ESP32-P4 EMAC with an IP101 PHY over RMII.
 *
 * The board itself has no Ethernet; the optional PoE adapter adds an IP101
 * (pins: CONFIG_ETH_*_GPIO). Without the adapter the PHY does not answer and
 * the camera uses Wi-Fi. Without CONFIG_ETH_ENABLE, ethernet_init() does
 * nothing and the status functions report no link.
 *
 * Configures the ESP32-P4 internal EMAC in RMII mode connected to an IP101
 * PHY. Uses DHCP to obtain an IP address.
 */
#include "ethernet_init.h"
#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_eth.h"
#include "esp_eth_mac.h"
#include "esp_eth_phy.h"
#include "esp_eth_phy_ip101.h"   /* espressif/ip101: out of IDF since v6 */

#include <string.h>

static const char *TAG = "eth";

/* Event group bits: "got IP" and "link up". After a cable is pulled the IP
 * is only reported lost after the IP-lost timer (120 s), so "connected"
 * needs both. */
#define ETH_GOT_IP_BIT  BIT0
#define ETH_LINK_BIT    BIT1

static EventGroupHandle_t s_eth_event_group = NULL;
static char               s_ip_str[16]      = {0};
#if CONFIG_ETH_ENABLE
static esp_eth_handle_t   s_eth_handle      = NULL;
static esp_netif_t       *s_eth_netif        = NULL;
#endif

#if CONFIG_ETH_ENABLE
/* -------------------------------------------------------------------------- */
/*  Event handlers                                                             */
/* -------------------------------------------------------------------------- */

static void eth_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    switch (event_id) {
    case ETHERNET_EVENT_CONNECTED:
        ESP_LOGI(TAG, "Ethernet link up");
        if (s_eth_event_group) {
            xEventGroupSetBits(s_eth_event_group, ETH_LINK_BIT);
        }
        break;
    case ETHERNET_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "Ethernet link down");
        if (s_eth_event_group) {
            xEventGroupClearBits(s_eth_event_group, ETH_LINK_BIT);
        }
        break;
    case ETHERNET_EVENT_START:
        ESP_LOGI(TAG, "Ethernet started");
        break;
    case ETHERNET_EVENT_STOP:
        ESP_LOGI(TAG, "Ethernet stopped");
        break;
    default:
        break;
    }
}

static void ip_event_handler(void *arg, esp_event_base_t event_base,
                              int32_t event_id, void *event_data)
{
    if (event_id == IP_EVENT_ETH_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        snprintf(s_ip_str, sizeof(s_ip_str), IPSTR,
                 IP2STR(&event->ip_info.ip));
        ESP_LOGI(TAG, "Got IP: %s", s_ip_str);
        if (s_eth_event_group) {
            xEventGroupSetBits(s_eth_event_group, ETH_GOT_IP_BIT);
        }
    } else if (event_id == IP_EVENT_ETH_LOST_IP) {
        ESP_LOGW(TAG, "Lost IP address");
        memset(s_ip_str, 0, sizeof(s_ip_str));
        if (s_eth_event_group) {
            xEventGroupClearBits(s_eth_event_group, ETH_GOT_IP_BIT);
        }
    }
}

#endif /* CONFIG_ETH_ENABLE */

/* -------------------------------------------------------------------------- */
/*  Public API                                                                 */
/* -------------------------------------------------------------------------- */

esp_err_t ethernet_init(void)
{
#if !CONFIG_ETH_ENABLE
    ESP_LOGI(TAG, "Ethernet not enabled in this build");
    return ESP_ERR_NOT_SUPPORTED;
#else
    esp_err_t ret;

    s_eth_event_group = xEventGroupCreate();
    if (!s_eth_event_group) {
        return ESP_ERR_NO_MEM;
    }

    /* Create default Ethernet netif */
    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    s_eth_netif = esp_netif_new(&netif_cfg);
    if (!s_eth_netif) {
        return ESP_ERR_NO_MEM;
    }

    /* Register event handlers */
    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID,
                                               eth_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP,
                                               ip_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_LOST_IP,
                                               ip_event_handler, NULL));

    /* Configure MAC */
    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    eth_esp32_emac_config_t emac_config = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    emac_config.smi_gpio.mdc_num  = CONFIG_ETH_MDC_GPIO;
    emac_config.smi_gpio.mdio_num = CONFIG_ETH_MDIO_GPIO;
    emac_config.emac_dataif_gpio.rmii.tx_en_num  = CONFIG_ETH_TX_EN_GPIO;
    emac_config.emac_dataif_gpio.rmii.txd0_num   = CONFIG_ETH_TXD0_GPIO;
    emac_config.emac_dataif_gpio.rmii.txd1_num   = CONFIG_ETH_TXD1_GPIO;
    emac_config.emac_dataif_gpio.rmii.crs_dv_num = CONFIG_ETH_CRS_DV_GPIO;
    emac_config.emac_dataif_gpio.rmii.rxd0_num   = CONFIG_ETH_RXD0_GPIO;
    emac_config.emac_dataif_gpio.rmii.rxd1_num   = CONFIG_ETH_RXD1_GPIO;

    /* 50 MHz reference clock from the PHY */
    emac_config.clock_config.rmii.clock_mode = EMAC_CLK_EXT_IN;
    emac_config.clock_config.rmii.clock_gpio = CONFIG_ETH_CLK_GPIO;

    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&emac_config, &mac_config);
    if (!mac) {
        ESP_LOGE(TAG, "Failed to create ESP32 MAC");
        return ESP_FAIL;
    }

    /* Configure IP101 PHY */
    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();
    phy_config.phy_addr       = CONFIG_ETH_PHY_ADDR;
    phy_config.reset_gpio_num = CONFIG_ETH_PHY_RST_GPIO;

    esp_eth_phy_t *phy = esp_eth_phy_new_ip101(&phy_config);
    if (!phy) {
        ESP_LOGE(TAG, "Failed to create IP101 PHY");
        return ESP_FAIL;
    }

    /* Install Ethernet driver */
    esp_eth_config_t eth_config = ETH_DEFAULT_CONFIG(mac, phy);
    ret = esp_eth_driver_install(&eth_config, &s_eth_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Ethernet driver install failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /* Attach netif glue to Ethernet driver */
    esp_eth_netif_glue_handle_t eth_glue = esp_eth_new_netif_glue(s_eth_handle);
    if (!eth_glue) {
        return ESP_FAIL;
    }
    ret = esp_netif_attach(s_eth_netif, eth_glue);
    if (ret != ESP_OK) {
        return ret;
    }

    /* Start Ethernet */
    ret = esp_eth_start(s_eth_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Ethernet start failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "Ethernet initialized (MDC=%d, MDIO=%d, PHY_RST=%d, PHY_ADDR=%d)",
             CONFIG_ETH_MDC_GPIO, CONFIG_ETH_MDIO_GPIO,
             CONFIG_ETH_PHY_RST_GPIO, CONFIG_ETH_PHY_ADDR);
    return ESP_OK;
#endif /* CONFIG_ETH_ENABLE */
}

esp_err_t ethernet_wait_for_ip(uint32_t timeout_ms)
{
    if (!s_eth_event_group) {
        return ESP_ERR_INVALID_STATE;
    }

    TickType_t ticks = (timeout_ms == 0) ? portMAX_DELAY
                                         : pdMS_TO_TICKS(timeout_ms);
    EventBits_t bits = xEventGroupWaitBits(s_eth_event_group, ETH_GOT_IP_BIT,
                                           pdFALSE, pdTRUE, ticks);
    if (bits & ETH_GOT_IP_BIT) {
        return ESP_OK;
    }
    return ESP_ERR_TIMEOUT;
}

bool ethernet_link_up(void)
{
    return s_eth_event_group && (xEventGroupGetBits(s_eth_event_group) & ETH_LINK_BIT);
}

bool ethernet_has_ip(void)
{
    const EventBits_t both = ETH_GOT_IP_BIT | ETH_LINK_BIT;
    return s_eth_event_group &&
           (xEventGroupGetBits(s_eth_event_group) & both) == both;
}

esp_err_t ethernet_get_ip(char *ip_buf, size_t buf_len)
{
    if (!ip_buf || buf_len < 8) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_ip_str[0] == '\0') {
        return ESP_ERR_INVALID_STATE;
    }
    strlcpy(ip_buf, s_ip_str, buf_len);
    return ESP_OK;
}
