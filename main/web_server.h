/**
 * @file web_server.h
 * @brief HTTP web server for Si5351 control UI
 */

#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include "esp_err.h"
#include "driver/i2c_master.h"
#include "si5351.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Start the HTTP web server.
 * @param dev       Pointer to initialised Si5351 device (must remain valid)
 * @param i2c_bus   I2C bus handle (for bus scan endpoint)
 * @param dev_present  true if Si5351 was detected on bus
 * @return ESP_OK on success
 */
esp_err_t web_server_start(si5351_dev_t *dev, i2c_master_bus_handle_t i2c_bus,
                           bool dev_present);

#ifdef __cplusplus
}
#endif

#endif /* WEB_SERVER_H */
