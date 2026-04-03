/**
 * @file calibrate.h
 * @brief Si5351 crystal frequency auto-calibration
 *
 * Measures CLK0 output via the frequency counter on GPIO23 to
 * determine the true crystal oscillator frequency.  Stores the
 * calibrated value in NVS for persistence across reboots.
 *
 * Requires CLK0 output wired to GPIO23 (freq counter input).
 */

#ifndef CALIBRATE_H
#define CALIBRATE_H

#include "esp_err.h"
#include "si5351.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    CAL_IDLE,
    CAL_RUNNING,
    CAL_DONE,
    CAL_ERROR,
} cal_state_t;

typedef struct {
    cal_state_t state;
    int         step;
    int         total_steps;
    uint32_t    xtal_before;    /* xtal freq before cal */
    uint32_t    xtal_after;     /* calibrated xtal freq */
    double      error_ppm;      /* final error in ppm */
    char        msg[128];
} cal_status_t;

/**
 * @brief Load calibrated crystal frequency from NVS.
 * @param[out] xtal_hz  Calibrated frequency (0 if not calibrated)
 * @return ESP_OK if found, ESP_ERR_NVS_NOT_FOUND if not
 */
esp_err_t cal_load_from_nvs(uint32_t *xtal_hz);

/**
 * @brief Start calibration (runs in background task).
 * @param dev  Si5351 device handle
 * @return ESP_OK if started
 */
esp_err_t cal_start(si5351_dev_t *dev);

/**
 * @brief Get current calibration status.
 */
cal_status_t cal_get_status(void);

/**
 * @brief Check if calibration is currently running.
 */
bool cal_is_running(void);

/**
 * @brief Erase calibration from NVS (revert to default).
 */
esp_err_t cal_erase_nvs(void);

#ifdef __cplusplus
}
#endif

#endif /* CALIBRATE_H */
