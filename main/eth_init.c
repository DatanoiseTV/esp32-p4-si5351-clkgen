/**
 * @file eth_init.c
 * @brief Ethernet initialisation for ESP32-P4-NANO with IP101 PHY (RMII)
 *
 * Pin mapping (from board schematic):
 *   TXD0  = GPIO34,  TXD1    = GPIO35
 *   RXD0  = GPIO30,  RXD1    = GPIO29
 *   TX_EN = GPIO49,  CRS_DV  = GPIO28
 *   REF_CLK = GPIO50 (50 MHz from PHY, input to ESP32-P4)
 *   MDIO  = GPIO52,  MDC     = GPIO31
 *   RESET = GPIO51
 *
 * Compatible with ESP32-P4 v1.0+
 */

#include "eth_init.h"
#include <string.h>
#include "esp_log.h"
#include "esp_event.h"
#include "esp_eth_mac.h"
#include "esp_eth_phy.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

static const char *TAG = "eth_init";

/* RMII pin definitions for ESP32-P4-NANO */
#define ETH_TXD0_GPIO       34
#define ETH_TXD1_GPIO       35
#define ETH_RXD0_GPIO       30
#define ETH_RXD1_GPIO       29
#define ETH_TX_EN_GPIO      49
#define ETH_CRS_DV_GPIO     28
#define ETH_REF_CLK_GPIO    50
#define ETH_MDC_GPIO        31
#define ETH_MDIO_GPIO       52
#define ETH_RESET_GPIO      51

#define ETH_PHY_ADDR        1    /* IP101 default PHY address */

#define ETH_GOT_IP_BIT      BIT0

static EventGroupHandle_t s_eth_event_group;
static char s_ip_str[20] = { 0 };

static void eth_event_handler(void *arg, esp_event_base_t event_base,
                              int32_t event_id, void *event_data)
{
    switch (event_id) {
    case ETHERNET_EVENT_CONNECTED:
        ESP_LOGI(TAG, "Ethernet link up");
        break;
    case ETHERNET_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "Ethernet link down");
        s_ip_str[0] = '\0';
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
        snprintf(s_ip_str, sizeof(s_ip_str), IPSTR, IP2STR(&event->ip_info.ip));
        ESP_LOGI(TAG, "Got IP: %s", s_ip_str);
        if (s_eth_event_group) {
            xEventGroupSetBits(s_eth_event_group, ETH_GOT_IP_BIT);
        }
    }
}

esp_err_t eth_init(void)
{
    esp_err_t ret;

    s_eth_event_group = xEventGroupCreate();

    /* Register event handlers */
    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID,
                                               &eth_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP,
                                               &ip_event_handler, NULL));

    /* Hardware reset the PHY */
    gpio_config_t rst_cfg = {
        .pin_bit_mask = (1ULL << ETH_RESET_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&rst_cfg);
    gpio_set_level(ETH_RESET_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level(ETH_RESET_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(50));

    /* Configure EMAC */
    eth_esp32_emac_config_t emac_cfg = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    emac_cfg.smi_gpio.mdc_num  = ETH_MDC_GPIO;
    emac_cfg.smi_gpio.mdio_num = ETH_MDIO_GPIO;

    eth_mac_config_t mac_cfg = ETH_MAC_DEFAULT_CONFIG();
    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(
        &emac_cfg, &mac_cfg);

    /* Configure IP101 PHY */
    eth_phy_config_t phy_cfg = ETH_PHY_DEFAULT_CONFIG();
    phy_cfg.phy_addr = ETH_PHY_ADDR;
    phy_cfg.reset_gpio_num = -1;  /* we already did hardware reset */
    esp_eth_phy_t *phy = esp_eth_phy_new_ip101(&phy_cfg);

    /* Install Ethernet driver */
    esp_eth_config_t eth_cfg = ETH_DEFAULT_CONFIG(mac, phy);
    esp_eth_handle_t eth_handle = NULL;
    ret = esp_eth_driver_install(&eth_cfg, &eth_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Ethernet driver install failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /* Create default netif for ethernet */
    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    esp_netif_t *eth_netif = esp_netif_new(&netif_cfg);
    esp_eth_netif_glue_handle_t glue = esp_eth_new_netif_glue(eth_handle);
    esp_netif_attach(eth_netif, glue);

    /* Start */
    ret = esp_eth_start(eth_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Ethernet start failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /* Wait for IP (up to 15 seconds) */
    ESP_LOGI(TAG, "Waiting for IP address...");
    EventBits_t bits = xEventGroupWaitBits(s_eth_event_group, ETH_GOT_IP_BIT,
                                           pdFALSE, pdTRUE,
                                           pdMS_TO_TICKS(15000));
    if (!(bits & ETH_GOT_IP_BIT)) {
        ESP_LOGW(TAG, "Timed out waiting for IP, continuing anyway");
    }

    return ESP_OK;
}

bool eth_get_ip_str(char *buf, size_t len)
{
    if (s_ip_str[0] == '\0') return false;
    strncpy(buf, s_ip_str, len);
    buf[len - 1] = '\0';
    return true;
}
