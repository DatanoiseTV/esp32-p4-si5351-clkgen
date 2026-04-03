/**
 * @file freq_counter.c
 * @brief Precision frequency counter using PCNT + gptimer
 *
 * Proven approach (based on eletrogate reference):
 *   - PCNT counts rising edges, no glitch filter, no accum_count
 *   - Watch point at 20000: ISR increments overflow counter,
 *     hardware auto-clears counter to 0
 *   - Gate timer (1s) reads: total = overflows * 20000 + hw_count
 *   - Diff between gate readings = frequency
 *   - Works reliably up to 40+ MHz
 */

#include "freq_counter.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "driver/pulse_cnt.h"
#include "driver/gptimer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "freq_cnt";

#define OVERFLOW_THRESH  20000

static DRAM_ATTR pcnt_unit_handle_t s_pcnt_unit = NULL;
static DRAM_ATTR gptimer_handle_t   s_timer = NULL;

static DRAM_ATTR volatile int32_t  s_overflows = 0;
static DRAM_ATTR volatile uint32_t s_freq_hz = 0;
static DRAM_ATTR volatile uint32_t s_freq_mhz = 0;
static DRAM_ATTR volatile bool     s_new_reading = false;
static DRAM_ATTR volatile int64_t  s_prev_total = 0;
static DRAM_ATTR uint32_t          s_gate_us = 0;

/* PCNT overflow: counter hit 20000, hardware auto-clears to 0 */
static bool IRAM_ATTR pcnt_on_reach(pcnt_unit_handle_t unit,
                                     const pcnt_watch_event_data_t *edata,
                                     void *user_ctx)
{
    s_overflows++;
    return false;
}

/* Atomic snapshot: read overflow count + hw count consistently.
 * Retries if an overflow happened between the two reads. */
static inline void IRAM_ATTR snapshot_count(int64_t *out_total)
{
    int32_t of1, of2;
    int hw;
    do {
        of1 = s_overflows;
        pcnt_unit_get_count(s_pcnt_unit, &hw);
        of2 = s_overflows;
    } while (of1 != of2);  /* retry if overflow raced us */
    *out_total = (int64_t)of1 * OVERFLOW_THRESH + hw;
}

/* Gate timer: compute frequency from accumulated pulses */
static bool IRAM_ATTR gate_timer_cb(gptimer_handle_t timer,
                                     const gptimer_alarm_event_data_t *edata,
                                     void *user_ctx)
{
    int64_t total;
    snapshot_count(&total);

    int64_t diff = total - s_prev_total;
    s_prev_total = total;

    if (diff < 0) diff = 0;

    s_freq_hz = (uint32_t)((diff * 1000000LL) / s_gate_us);
    uint64_t total_mhz = ((uint64_t)diff * 1000000000ULL) / s_gate_us;
    s_freq_mhz = (uint32_t)(total_mhz - (uint64_t)s_freq_hz * 1000);
    s_new_reading = true;

    return false;
}

esp_err_t freq_counter_init(int gpio_num, uint32_t gate_ms)
{
    s_gate_us = gate_ms * 1000;

    /* PCNT: no accum_count, manual overflow tracking */
    pcnt_unit_config_t unit_cfg = {
        .high_limit = OVERFLOW_THRESH,
        .low_limit = -1,
    };
    ESP_ERROR_CHECK(pcnt_new_unit(&unit_cfg, &s_pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(s_pcnt_unit, NULL));

    pcnt_chan_config_t chan_cfg = {
        .edge_gpio_num = gpio_num,
        .level_gpio_num = -1,
    };
    pcnt_channel_handle_t chan;
    ESP_ERROR_CHECK(pcnt_new_channel(s_pcnt_unit, &chan_cfg, &chan));

    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(chan,
        PCNT_CHANNEL_EDGE_ACTION_INCREASE,
        PCNT_CHANNEL_EDGE_ACTION_HOLD));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(chan,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP));

    /* Watch point triggers ISR and auto-clears counter at threshold */
    ESP_ERROR_CHECK(pcnt_unit_add_watch_point(s_pcnt_unit, OVERFLOW_THRESH));
    pcnt_event_callbacks_t pcnt_cbs = {
        .on_reach = pcnt_on_reach,
    };
    ESP_ERROR_CHECK(pcnt_unit_register_event_callbacks(s_pcnt_unit, &pcnt_cbs, NULL));

    ESP_ERROR_CHECK(pcnt_unit_enable(s_pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(s_pcnt_unit));
    ESP_ERROR_CHECK(pcnt_unit_start(s_pcnt_unit));

    /* Gate timer */
    gptimer_config_t timer_cfg = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&timer_cfg, &s_timer));

    gptimer_alarm_config_t alarm_cfg = {
        .alarm_count = s_gate_us,
        .reload_count = 0,
        .flags.auto_reload_on_alarm = true,
    };
    ESP_ERROR_CHECK(gptimer_set_alarm_action(s_timer, &alarm_cfg));

    gptimer_event_callbacks_t timer_cbs = { .on_alarm = gate_timer_cb };
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(s_timer, &timer_cbs, NULL));
    ESP_ERROR_CHECK(gptimer_enable(s_timer));
    ESP_ERROR_CHECK(gptimer_start(s_timer));

    ESP_LOGI(TAG, "Freq counter GPIO%d gate=%lums overflow=%d",
             gpio_num, (unsigned long)gate_ms, OVERFLOW_THRESH);
    return ESP_OK;
}

uint32_t freq_counter_get_hz(void) { return s_freq_hz; }

void freq_counter_get_precise(uint32_t *hz, uint32_t *mhz)
{
    *hz = s_freq_hz;
    *mhz = s_freq_mhz;
}

bool freq_counter_new_reading(void)
{
    bool r = s_new_reading;
    s_new_reading = false;
    return r;
}

double freq_counter_measure_precise(uint32_t duration_ms)
{
    /* Direct measurement using atomic snapshots — bypasses gate timer.
     * This gives exact count over exact duration. */
    int64_t start_total;
    snapshot_count(&start_total);

    vTaskDelay(pdMS_TO_TICKS(duration_ms));

    int64_t end_total;
    snapshot_count(&end_total);

    int64_t diff = end_total - start_total;
    if (diff < 0) diff = 0;

    return (double)diff * 1000.0 / (double)duration_ms;
}
