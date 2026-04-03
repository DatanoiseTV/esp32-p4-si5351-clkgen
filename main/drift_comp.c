/**
 * @file drift_comp.c
 * @brief Background PI-controlled drift compensation
 *
 * Every 2 seconds, reads freq counter, computes error vs CLK0 target,
 * applies PI correction by nudging PLL fractional numerator.
 *
 * Only active when CLK0 is enabled and has a target frequency.
 * Resets when user changes frequency.
 *
 * PI parameters tuned for bare crystal oscillator (τ ≈ 100s).
 */

#include "drift_comp.h"
#include "freq_counter.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>

static const char *TAG = "drift";

/* PI controller parameters — very gentle to avoid fighting noise.
 * The 100ms gate counter has ~±10 ppm jitter, so we use a dead zone
 * and long averaging to only correct real thermal drift. */
#define LOOP_INTERVAL_MS    10000   /* check every 10 seconds */
#define IIR_ALPHA           0.1     /* heavy smoothing (τ ≈ 100s) */
#define KP                  0.05    /* very gentle proportional */
#define KI                  0.005   /* very slow integral */
#define DEAD_ZONE_PPM       5.0     /* don't correct if error < 5 ppm */
#define MAX_CORRECTION_PPB  5000.0  /* max ±5 ppm total correction */
#define MIN_SAMPLES         5       /* wait for N loops before correcting */

static si5351_dev_t *s_dev = NULL;
static volatile bool s_enabled = false;
static volatile bool s_active = false;
static volatile bool s_freq_changed = false;
static volatile double s_correction_ppb = 0;
static volatile double s_integrator = 0;
static double s_filtered_error = 0;

/* PPM statistics */
#define PPM_STATS_MAX  600   /* 600 × 10s = ~100 minutes */
static double s_ppm_samples[PPM_STATS_MAX];
static int s_ppm_count = 0;
static double s_ppm_min = 1e9, s_ppm_max = -1e9;
static double s_ppm_sum = 0, s_ppm_sum_sq = 0;

static int cmp_dbl(const void *a, const void *b)
{
    double da = *(const double *)a, db = *(const double *)b;
    return (da > db) - (da < db);
}

void drift_comp_enable(bool enable) { s_enabled = enable; }
bool drift_comp_is_active(void) { return s_active; }

void drift_comp_get_state(double *correction_ppb, double *integrator)
{
    if (correction_ppb) *correction_ppb = s_correction_ppb;
    if (integrator) *integrator = s_integrator;
}

void drift_comp_freq_changed(void)
{
    s_freq_changed = true;
}

static void ppm_stats_reset(void)
{
    s_ppm_count = 0;
    s_ppm_min = 1e9;
    s_ppm_max = -1e9;
    s_ppm_sum = 0;
    s_ppm_sum_sq = 0;
}

static void ppm_stats_add(double ppm)
{
    if (s_ppm_count < PPM_STATS_MAX) {
        s_ppm_samples[s_ppm_count] = ppm;
    }
    s_ppm_count++;
    if (ppm < s_ppm_min) s_ppm_min = ppm;
    if (ppm > s_ppm_max) s_ppm_max = ppm;
    s_ppm_sum += ppm;
    s_ppm_sum_sq += ppm * ppm;
}

static void ppm_stats_log(void)
{
    if (s_ppm_count < 2) return;

    int n = s_ppm_count < PPM_STATS_MAX ? s_ppm_count : PPM_STATS_MAX;
    double avg = s_ppm_sum / s_ppm_count;
    double variance = (s_ppm_sum_sq / s_ppm_count) - (avg * avg);
    double stddev = (variance > 0) ? sqrt(variance) : 0;

    /* Compute percentiles from stored samples */
    double sorted[PPM_STATS_MAX];
    memcpy(sorted, s_ppm_samples, n * sizeof(double));
    qsort(sorted, n, sizeof(double), cmp_dbl);

    double p10 = sorted[(int)(n * 0.10)];
    double p50 = sorted[n / 2];
    double p90 = sorted[(int)(n * 0.90)];
    double p99 = sorted[(int)(n * 0.99)];

    ESP_LOGI(TAG, "=== PPM Stats (N=%d, %.0fs) ===", s_ppm_count,
             (double)s_ppm_count * LOOP_INTERVAL_MS / 1000.0);
    ESP_LOGI(TAG, "  Min: %+.2f  Max: %+.2f  Range: %.2f",
             s_ppm_min, s_ppm_max, s_ppm_max - s_ppm_min);
    ESP_LOGI(TAG, "  Avg: %+.3f  StdDev: %.3f", avg, stddev);
    ESP_LOGI(TAG, "  P10: %+.2f  P50: %+.2f  P90: %+.2f  P99: %+.2f",
             p10, p50, p90, p99);
    ESP_LOGI(TAG, "  Filtered: %+.3f ppm  Integrator: %.3f  Correction: %+.1f ppb",
             s_filtered_error, s_integrator, s_correction_ppb);
}

static void drift_task(void *arg)
{
    int loop_count = 0;
    ESP_LOGI(TAG, "Drift compensation task started (interval=%ds, deadzone=%.0f ppm)",
             LOOP_INTERVAL_MS / 1000, DEAD_ZONE_PPM);

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(LOOP_INTERVAL_MS));

        if (!s_enabled || !s_dev || !s_dev->initialised) {
            s_active = false;
            continue;
        }

        /* Check if CLK0 is enabled and has a target */
        uint32_t target_hz = s_dev->clk[0].freq_hz;
        if (!s_dev->clk[0].enabled || target_hz == 0) {
            s_active = false;
            continue;
        }

        /* Reset on frequency change */
        if (s_freq_changed) {
            s_freq_changed = false;
            s_filtered_error = 0;
            s_integrator = 0;
            s_correction_ppb = 0;
            loop_count = 0;
            ppm_stats_reset();
            s_active = true;
            ESP_LOGI(TAG, "Reset for new target %lu Hz",
                     (unsigned long)target_hz);
            continue;
        }

        /* Read freq counter */
        uint32_t measured = freq_counter_get_hz();
        if (measured == 0) {
            s_active = false;
            continue;
        }

        s_active = true;
        loop_count++;

        /* Error in ppm */
        double error_ppm = ((double)measured - (double)target_hz) /
                           (double)target_hz * 1e6;

        /* Record raw PPM for statistics */
        ppm_stats_add(error_ppm);

        /* Log stats every 6 samples (~1 min) */
        if (s_ppm_count % 6 == 0) {
            ppm_stats_log();
        }

        /* IIR low-pass filter — heavy smoothing to average out noise */
        s_filtered_error = s_filtered_error * (1.0 - IIR_ALPHA) +
                           error_ppm * IIR_ALPHA;

        s_correction_ppb = s_filtered_error * 1000.0; /* display in ppb */

        /* Don't apply corrections until we have enough samples */
        if (loop_count < MIN_SAMPLES) continue;

        /* Dead zone: don't correct small errors (within counter noise) */
        if (fabs(s_filtered_error) < DEAD_ZONE_PPM) continue;

        /* PI controller — only runs when error exceeds dead zone */
        double p_term = KP * s_filtered_error;
        s_integrator += KI * s_filtered_error;

        if (s_integrator > MAX_CORRECTION_PPB) s_integrator = MAX_CORRECTION_PPB;
        if (s_integrator < -MAX_CORRECTION_PPB) s_integrator = -MAX_CORRECTION_PPB;

        double correction = p_term + s_integrator;

        /* Convert ppb correction to PLL b nudge.
         * Each step of b changes VCO by xtal_freq/c Hz.
         * Output change = (xtal_freq/c) / ms_div Hz.
         * In ppb terms: 1 b step = (1/c) / pll_a * 1e9 ppb.
         *
         * Simplified: delta_b = correction_ppb * c / 1e9
         * (since PLL mult ≈ VCO/xtal, and output = VCO/MS) */
        si5351_pll_t pll = s_dev->clk[0].pll;
        int idx = (pll == SI5351_PLL_A) ? 0 : 1;
        uint32_t c = s_dev->pll_c[idx];

        if (c > 1) {
            /* correction_ppb means we need to shift output by that many ppb.
             * delta_b = -correction_ppb * c * pll_a / 1e9
             * (negative because positive error = output too high = reduce PLL) */
            double pll_a = (double)s_dev->pll_a[idx];
            int32_t delta_b = (int32_t)(-correction * (double)c * pll_a / 1e9);

            if (delta_b != 0) {
                si5351_pll_nudge(s_dev, pll, delta_b);
            }
        }
    }
}

esp_err_t drift_comp_start(si5351_dev_t *dev)
{
    s_dev = dev;
    s_enabled = false;  /* disabled by default — enable via API when GPS available */
    BaseType_t ret = xTaskCreate(drift_task, "drift", 8192, NULL, 3, NULL);
    return (ret == pdPASS) ? ESP_OK : ESP_FAIL;
}
