/**
 * @file drift_comp.h
 * @brief Background crystal drift compensation via PI controller
 *
 * Monitors freq counter (CLK0 -> GPIO23), adjusts PLL fractional
 * numerator to keep output locked. Runs silently in the background.
 * Only active when CLK0 is set to a known frequency.
 */

#ifndef DRIFT_COMP_H
#define DRIFT_COMP_H

#include "esp_err.h"
#include "si5351.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Start the drift compensation background task.
 * @param dev  Si5351 device handle
 */
esp_err_t drift_comp_start(si5351_dev_t *dev);

/**
 * @brief Enable/disable drift compensation.
 */
void drift_comp_enable(bool enable);

/**
 * @brief Check if drift comp is active.
 */
bool drift_comp_is_active(void);

/**
 * @brief Get current drift compensation state for display.
 * @param[out] correction_ppb  Current correction in ppb
 * @param[out] integrator      PI integrator value
 */
void drift_comp_get_state(double *correction_ppb, double *integrator);

/**
 * @brief Notify drift comp that frequency changed (resets integrator).
 */
void drift_comp_freq_changed(void);

#ifdef __cplusplus
}
#endif

#endif /* DRIFT_COMP_H */
