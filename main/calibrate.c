/**
 * @file calibrate.c
 * @brief Si5351 crystal auto-calibration — coarse/fine/surgical
 *
 * With 12 MHz xtal and 10 MHz output:
 *   VCO = 75 * xtal (always integer mult, stays at 75)
 *   MS  = 90 (always integer div)
 *   output = xtal * 75 / 90 = xtal * 5/6
 *
 * So output tracks xtal LINEARLY. We can:
 *   1. Coarse: compute xtal from ratio (one measurement)
 *   2. Fine: apply, re-measure, refine
 *   3. Surgical: binary search xtal ±1 Hz until 10 MHz exact
 */

#include "calibrate.h"
#include "freq_counter.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <math.h>

static const char *TAG = "cal";

#define NVS_NAMESPACE   "si5351_cal"
#define NVS_KEY_XTAL    "xtal_hz"
#define DEFAULT_XTAL    12000000
#define REF_HZ          10000000
#define SETTLE_MS       1000
#define SAMPLE_MS       150

static volatile cal_status_t s_status = { .state = CAL_IDLE };
static si5351_dev_t *s_dev = NULL;

/* ---- NVS ---- */

esp_err_t cal_load_from_nvs(uint32_t *xtal_hz)
{
    nvs_handle_t h;
    esp_err_t ret = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (ret != ESP_OK) return ret;
    ret = nvs_get_u32(h, NVS_KEY_XTAL, xtal_hz);
    nvs_close(h);
    return ret;
}

static esp_err_t cal_save_to_nvs(uint32_t xtal_hz)
{
    nvs_handle_t h;
    esp_err_t ret = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (ret != ESP_OK) return ret;
    ret = nvs_set_u32(h, NVS_KEY_XTAL, xtal_hz);
    if (ret == ESP_OK) ret = nvs_commit(h);
    nvs_close(h);
    return ret;
}

esp_err_t cal_erase_nvs(void)
{
    nvs_handle_t h;
    esp_err_t ret = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (ret != ESP_OK) return ret;
    nvs_erase_key(h, NVS_KEY_XTAL);
    nvs_commit(h);
    nvs_close(h);
    ESP_LOGI(TAG, "Calibration erased");
    return ESP_OK;
}

/* ---- Measurement helpers ---- */

static int cmp_double(const void *a, const void *b)
{
    double da = *(const double *)a, db = *(const double *)b;
    return (da > db) - (da < db);
}

/* Collect n samples from freq counter, return median */
static double measure(int n)
{
    double s[120];
    if (n > 120) n = 120;
    int v = 0;
    for (int i = 0; i < n; i++) {
        vTaskDelay(pdMS_TO_TICKS(SAMPLE_MS));
        uint32_t hz = freq_counter_get_hz();
        if (hz > 0) s[v++] = (double)hz;
    }
    if (v < 2) return 0;
    qsort(s, v, sizeof(double), cmp_double);
    return (v % 2 == 0) ? (s[v/2-1] + s[v/2]) / 2.0 : s[v/2];
}

/* Set xtal, reprogram CLK0 to 10 MHz, wait, measure */
static double set_xtal_and_measure(uint32_t xtal, int samples)
{
    si5351_set_xtal_freq(s_dev, xtal);
    si5351_set_freq_hz(s_dev, SI5351_CLK0, REF_HZ, SI5351_PLL_A);
    vTaskDelay(pdMS_TO_TICKS(SETTLE_MS));
    return measure(samples);
}

static double ppm_err(double measured)
{
    return (measured - (double)REF_HZ) / (double)REF_HZ * 1e6;
}

/* ---- Calibration task ---- */

static void cal_task(void *arg)
{
    s_status.state = CAL_RUNNING;
    s_status.step = 0;
    s_status.total_steps = 6;
    s_status.xtal_before = s_dev->xtal_freq;

    ESP_LOGI(TAG, "=== Calibration started ===");

    /* ======== COARSE: compute from ratio ======== */
    s_status.step = 1;
    snprintf((char *)s_status.msg, sizeof(s_status.msg),
             "Coarse: measuring at 12 MHz baseline (10s)...");

    double m = set_xtal_and_measure(DEFAULT_XTAL, 65); /* ~10s */

    if (m < 5e6 || m > 15e6) {
        snprintf((char *)s_status.msg, sizeof(s_status.msg),
                 "No signal (%.0f Hz). Wire CLK0 -> GPIO23!", m);
        s_status.state = CAL_ERROR;
        goto done;
    }

    /* output = xtal * 5/6, so xtal = output * 6/5 */
    uint32_t xtal = (uint32_t)(m * 1.2 + 0.5);
    ESP_LOGI(TAG, "Coarse: measured=%.0f Hz (%+.0f ppm) => xtal=%lu",
             m, ppm_err(m), (unsigned long)xtal);

    /* ======== FINE: apply coarse, re-measure, refine ======== */
    s_status.step = 2;
    snprintf((char *)s_status.msg, sizeof(s_status.msg),
             "Fine: xtal=%lu, re-measuring (10s)...", (unsigned long)xtal);

    m = set_xtal_and_measure(xtal, 65);
    double err = ppm_err(m);
    ESP_LOGI(TAG, "Fine: measured=%.0f Hz (%+.1f ppm)", m, err);

    if (fabs(err) > 1.0) {
        /* One more ratio correction */
        xtal = (uint32_t)((double)xtal * ((double)REF_HZ / m) + 0.5);
        ESP_LOGI(TAG, "Fine: corrected xtal=%lu", (unsigned long)xtal);
    }

    /* ======== FINE 2: one more pass ======== */
    s_status.step = 3;
    snprintf((char *)s_status.msg, sizeof(s_status.msg),
             "Fine 2: xtal=%lu, measuring (10s)...", (unsigned long)xtal);

    m = set_xtal_and_measure(xtal, 65);
    err = ppm_err(m);
    ESP_LOGI(TAG, "Fine 2: measured=%.0f Hz (%+.1f ppm)", m, err);

    if (fabs(err) > 1.0) {
        xtal = (uint32_t)((double)xtal * ((double)REF_HZ / m) + 0.5);
    }

    /* ======== SURGICAL: binary search ±500 Hz ======== */
    s_status.step = 4;
    snprintf((char *)s_status.msg, sizeof(s_status.msg),
             "Surgical: binary search around %lu...", (unsigned long)xtal);

    uint32_t lo = xtal - 500;
    uint32_t hi = xtal + 500;
    uint32_t best_xtal = xtal;
    double best_abs_err = 1e9;

    for (int iter = 0; iter < 20 && (hi - lo) > 1; iter++) {
        uint32_t mid = (lo + hi) / 2;

        snprintf((char *)s_status.msg, sizeof(s_status.msg),
                 "Surgical [%d]: xtal=%lu (range %lu-%lu)...",
                 iter + 1, (unsigned long)mid,
                 (unsigned long)lo, (unsigned long)hi);

        m = set_xtal_and_measure(mid, 30); /* ~5s per step */
        err = ppm_err(m);

        ESP_LOGI(TAG, "Surgical[%d]: xtal=%lu => %.0f Hz (%+.1f ppm) range=[%lu,%lu]",
                 iter, (unsigned long)mid, m, err,
                 (unsigned long)lo, (unsigned long)hi);

        if (fabs(err) < best_abs_err) {
            best_abs_err = fabs(err);
            best_xtal = mid;
        }

        if (m < REF_HZ) {
            /* Output too low → xtal too low → increase */
            lo = mid;
        } else if (m > REF_HZ) {
            /* Output too high → xtal too high → decrease */
            hi = mid;
        } else {
            /* Exact match */
            best_xtal = mid;
            break;
        }

        if (fabs(err) < 2.0) {
            /* Within 2 ppm, good enough for freq counter resolution */
            best_xtal = mid;
            break;
        }
    }

    xtal = best_xtal;

    /* ======== VERIFY ======== */
    s_status.step = 5;
    snprintf((char *)s_status.msg, sizeof(s_status.msg),
             "Verifying xtal=%lu (15s)...", (unsigned long)xtal);

    m = set_xtal_and_measure(xtal, 100); /* 15s final verify */
    double final_ppm = ppm_err(m);

    ESP_LOGI(TAG, "Final: xtal=%lu, measured=%.0f Hz (%+.1f ppm)",
             (unsigned long)xtal, m, final_ppm);

    /* ======== SAVE ======== */
    s_status.step = 6;
    esp_err_t ret = cal_save_to_nvs(xtal);

    s_status.xtal_after = xtal;
    s_status.error_ppm = final_ppm;
    snprintf((char *)s_status.msg, sizeof(s_status.msg),
             "XTAL = %lu Hz | %+.1f ppm | 10 MHz = %.0f Hz%s",
             (unsigned long)xtal, final_ppm, m,
             ret == ESP_OK ? " | Saved" : " | NVS FAIL");
    s_status.state = CAL_DONE;

    ESP_LOGI(TAG, "=== Cal done: xtal=%lu err=%+.1f ppm ===",
             (unsigned long)xtal, final_ppm);

    si5351_output_enable(s_dev, SI5351_CLK0, false);

done:
    vTaskDelete(NULL);
}

esp_err_t cal_start(si5351_dev_t *dev)
{
    if (s_status.state == CAL_RUNNING) return ESP_ERR_INVALID_STATE;
    s_dev = dev;
    memset((void *)&s_status, 0, sizeof(s_status));
    BaseType_t ret = xTaskCreate(cal_task, "cal", 8192, NULL, 5, NULL);
    return (ret == pdPASS) ? ESP_OK : ESP_FAIL;
}

cal_status_t cal_get_status(void) { return (cal_status_t)s_status; }
bool cal_is_running(void) { return s_status.state == CAL_RUNNING; }
