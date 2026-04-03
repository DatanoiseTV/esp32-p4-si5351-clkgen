/**
 * @file freq_counter.h
 * @brief Frequency counter using PCNT + gptimer on ESP32-P4
 *
 * Counts pulses on a GPIO pin over a gate time window.
 * Glitch filter disabled for maximum input frequency (~40 MHz).
 * Uses PCNT with software accumulation to extend 16-bit hardware counter.
 */

#ifndef FREQ_COUNTER_H
#define FREQ_COUNTER_H

#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialise the frequency counter.
 * @param gpio_num  GPIO pin to count pulses on
 * @param gate_ms   Gate time in milliseconds (e.g. 1000 for 1 Hz resolution)
 * @return ESP_OK on success
 */
esp_err_t freq_counter_init(int gpio_num, uint32_t gate_ms);

/**
 * @brief Get the last measured frequency in Hz.
 * @return Frequency in Hz (0 if no measurement yet)
 */
uint32_t freq_counter_get_hz(void);

/**
 * @brief Get the last measured frequency with mHz precision.
 * @param[out] hz   Integer Hz part
 * @param[out] mhz  Millihertz fractional part (0-999)
 */
void freq_counter_get_precise(uint32_t *hz, uint32_t *mhz);

/**
 * @brief Check if a new measurement is available since last read.
 */
bool freq_counter_new_reading(void);

/**
 * @brief Take a long-duration precision measurement.
 * Accumulates counts over duration_ms for high resolution.
 * Blocks the calling task. Does not interfere with the fast poller.
 * @param duration_ms  Measurement duration (e.g. 2000 for 0.5 Hz resolution)
 * @return Frequency as double (Hz) for maximum precision
 */
double freq_counter_measure_precise(uint32_t duration_ms);

#ifdef __cplusplus
}
#endif

#endif /* FREQ_COUNTER_H */
