/**
 * @file eth_init.h
 * @brief Ethernet initialisation for ESP32-P4-NANO with IP101 PHY
 */

#ifndef ETH_INIT_H
#define ETH_INIT_H

#include "esp_err.h"
#include "esp_eth.h"
#include "esp_netif.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialise Ethernet with IP101 PHY on ESP32-P4-NANO RMII pins.
 *
 * Configures RMII interface, creates netif with DHCP, and starts the driver.
 * Blocks until link-up or timeout.
 *
 * @param[out] got_ip  Event group bit set when IP acquired (optional, may be NULL)
 * @return ESP_OK on success
 */
esp_err_t eth_init(void);

/**
 * @brief Get the current IP address as a string.
 * @param buf   Buffer to write IP string into
 * @param len   Buffer length
 * @return true if IP is available
 */
bool eth_get_ip_str(char *buf, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* ETH_INIT_H */
