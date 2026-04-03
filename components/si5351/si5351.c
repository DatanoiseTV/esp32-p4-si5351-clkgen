/**
 * @file si5351.c
 * @brief Si5351 clock generator driver — ESP-IDF port
 *
 * Based on Etherkit/Si5351Arduino (pu2clr reference) and AN619.
 * Verified register sequences against working Arduino implementations.
 *
 * Architecture:
 *   - PLLs set to fixed 800 MHz at init
 *   - CLK0 -> PLLA, CLK1 -> PLLB, CLK2 -> PLLB
 *   - For freq <= 100 MHz: PLL stays fixed, fractional MS divider
 *   - For freq > 100 MHz: PLL recalculated, integer MS divider
 *   - For freq >= 150 MHz: divide-by-4 mode
 *   - RFRAC_DENOM = 1000000 for all fractional parts
 */

#include "si5351.h"
#include <string.h>
#include <math.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "si5351";

#define RFRAC_DENOM         1000000ULL
#define MS_DIVBY4_FREQ      150000000ULL
#define MS_SHARE_MAX        100000000ULL

/**
 * Compute the best fixed PLL frequency for a given crystal.
 * Picks the highest integer multiple of xtal_freq that fits in VCO range.
 * This ensures the VCO is exact (no fractional PLL error).
 */
static uint64_t best_pll_freq(uint32_t xtal_freq)
{
    uint32_t mult = SI5351_PLL_VCO_MAX / xtal_freq;  /* floor */
    if (mult > SI5351_PLL_A_MAX) mult = SI5351_PLL_A_MAX;
    return (uint64_t)mult * xtal_freq;
}
#define CLKOUT_MIN_FREQ     4000UL
#define MS_MIN_FREQ         500000UL

/* Register 187: Fanout Enable */
#define SI5351_REG_FANOUT       187
#define SI5351_FANOUT_MS_EN     (1 << 4)
#define SI5351_FANOUT_XO_EN     (1 << 6)
#define SI5351_FANOUT_CLKIN_EN  (1 << 7)

static const uint32_t r_div_val[] = { 1, 2, 4, 8, 16, 32, 64, 128 };

/* ------------------------------------------------------------------ */
/*  Low-level I2C                                                     */
/* ------------------------------------------------------------------ */

esp_err_t si5351_write_reg(si5351_dev_t *dev, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(dev->i2c_dev, buf, 2, 100);
}

esp_err_t si5351_write_bulk(si5351_dev_t *dev, uint8_t reg,
                            const uint8_t *data, size_t len)
{
    uint8_t buf[len + 1];
    buf[0] = reg;
    memcpy(&buf[1], data, len);
    return i2c_master_transmit(dev->i2c_dev, buf, len + 1, 100);
}

esp_err_t si5351_read_reg(si5351_dev_t *dev, uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(dev->i2c_dev, &reg, 1, val, 1, 100);
}

/* ------------------------------------------------------------------ */
/*  P1/P2/P3 encoding (AN619)                                        */
/*  All intermediate arithmetic uses uint64_t to avoid overflow.      */
/* ------------------------------------------------------------------ */

typedef struct { uint32_t p1, p2, p3; } reg_set_t;

static void calc_p1p2p3(uint32_t a, uint32_t b, uint32_t c, reg_set_t *r)
{
    uint64_t f = ((uint64_t)128 * b) / c;
    r->p1 = (uint32_t)((uint64_t)128 * a + f - 512);
    r->p2 = (uint32_t)((uint64_t)128 * b - (uint64_t)c * f);
    r->p3 = c;
}

/* Pack P1/P2/P3 into 8-byte register block */
static void pack_regs(const reg_set_t *r, uint8_t out[8])
{
    out[0] = (r->p3 >> 8) & 0xFF;
    out[1] = r->p3 & 0xFF;
    out[2] = (r->p1 >> 16) & 0x03;
    out[3] = (r->p1 >> 8) & 0xFF;
    out[4] = r->p1 & 0xFF;
    out[5] = ((r->p3 >> 12) & 0xF0) | ((r->p2 >> 16) & 0x0F);
    out[6] = (r->p2 >> 8) & 0xFF;
    out[7] = r->p2 & 0xFF;
}

/* ------------------------------------------------------------------ */
/*  PLL calculation: fVCO = fXTAL * (a + b/c)                        */
/*  Returns actual VCO frequency in Hz.                               */
/* ------------------------------------------------------------------ */

static uint64_t pll_calc(uint64_t pll_freq, uint64_t ref_freq, reg_set_t *reg,
                         uint32_t *out_a, uint32_t *out_b, uint32_t *out_c)
{
    if (pll_freq < SI5351_PLL_VCO_MIN) pll_freq = SI5351_PLL_VCO_MIN;
    if (pll_freq > SI5351_PLL_VCO_MAX) pll_freq = SI5351_PLL_VCO_MAX;

    uint32_t a = (uint32_t)(pll_freq / ref_freq);
    if (a < SI5351_PLL_A_MIN) a = SI5351_PLL_A_MIN;
    if (a > SI5351_PLL_A_MAX) a = SI5351_PLL_A_MAX;

    uint64_t rem = pll_freq % ref_freq;
    uint32_t b = (uint32_t)((rem * RFRAC_DENOM) / ref_freq);
    uint32_t c = b ? (uint32_t)RFRAC_DENOM : 1;

    calc_p1p2p3(a, b, c, reg);

    if (out_a) *out_a = a;
    if (out_b) *out_b = b;
    if (out_c) *out_c = c;

    uint64_t actual = ref_freq * a;
    if (b) actual += (ref_freq * b) / c;
    return actual;
}

/* ------------------------------------------------------------------ */
/*  Multisynth calculation: fOUT = fVCO / (a + b/c)                  */
/*                                                                    */
/*  pll_freq==0: auto-calculate PLL; returns required PLL freq        */
/*  pll_freq!=0: use preset PLL; returns actual output freq           */
/* ------------------------------------------------------------------ */

static uint64_t multisynth_calc(uint64_t freq, uint64_t pll_freq,
                                reg_set_t *reg, uint32_t *out_a,
                                uint8_t *out_divby4)
{
    uint32_t a, b, c;
    uint8_t divby4 = (freq >= MS_DIVBY4_FREQ) ? 1 : 0;
    *out_divby4 = divby4;

    if (pll_freq == 0) {
        /* Auto: find largest integer divider for max VCO */
        if (!divby4) {
            a = (uint32_t)(SI5351_PLL_VCO_MAX / freq);
            /* Avoid odd divisors 5 and 7 (hardware limitation) */
            if (a == 5) a = 4;
            else if (a == 7) a = 6;
            if (a < SI5351_MULTISYNTH_A_MIN) a = SI5351_MULTISYNTH_A_MIN;
            if (a > SI5351_MULTISYNTH_A_MAX) a = SI5351_MULTISYNTH_A_MAX;
        } else {
            a = 4;
        }
        b = 0;
        c = 1;
        *out_a = a;
        pll_freq = (uint64_t)a * freq;

        if (divby4) {
            reg->p1 = 0; reg->p2 = 0; reg->p3 = 1;
        } else {
            calc_p1p2p3(a, b, c, reg);
        }
        return pll_freq;
    } else {
        /* Preset PLL: compute fractional MS divider */
        a = (uint32_t)(pll_freq / freq);
        if (a < SI5351_MULTISYNTH_A_MIN) a = SI5351_MULTISYNTH_A_MIN;
        if (a > SI5351_MULTISYNTH_A_MAX) a = SI5351_MULTISYNTH_A_MAX;

        uint64_t rem = pll_freq - (uint64_t)a * freq;
        b = (uint32_t)((rem * RFRAC_DENOM) / freq);
        c = b ? (uint32_t)RFRAC_DENOM : 1;

        /* If b/c is very close to 1, round up to next integer.
         * Fractional MS with b≈c produces poor output due to
         * sigma-delta modulator limitations. */
        if (b > 0 && (c - b) < (c / 1000)) {
            a++;
            b = 0;
            c = 1;
        }
        /* Similarly, if b is very small, snap to integer */
        if (b > 0 && b < (c / 1000)) {
            b = 0;
            c = 1;
        }

        *out_a = a;

        if (divby4) {
            reg->p1 = 0; reg->p2 = 0; reg->p3 = 1;
        } else {
            calc_p1p2p3(a, b, c, reg);
        }

        /* Recalculate actual output freq */
        uint64_t actual_out;
        if (b == 0) {
            actual_out = pll_freq / a;
        } else {
            actual_out = (pll_freq * c) / ((uint64_t)a * c + b);
        }
        return actual_out;
    }
}

/* ------------------------------------------------------------------ */
/*  R-divider (matches reference select_r_div exactly)                */
/* ------------------------------------------------------------------ */

static si5351_r_div_t select_r_div(uint64_t *freq)
{
    if (*freq >= CLKOUT_MIN_FREQ && *freq < CLKOUT_MIN_FREQ * 2) {
        *freq *= 128; return SI5351_R_DIV_128;
    } else if (*freq < CLKOUT_MIN_FREQ * 4) {
        *freq *= 64; return SI5351_R_DIV_64;
    } else if (*freq < CLKOUT_MIN_FREQ * 8) {
        *freq *= 32; return SI5351_R_DIV_32;
    } else if (*freq < CLKOUT_MIN_FREQ * 16) {
        *freq *= 16; return SI5351_R_DIV_16;
    } else if (*freq < CLKOUT_MIN_FREQ * 32) {
        *freq *= 8; return SI5351_R_DIV_8;
    } else if (*freq < CLKOUT_MIN_FREQ * 64) {
        *freq *= 4; return SI5351_R_DIV_4;
    } else if (*freq < CLKOUT_MIN_FREQ * 128) {
        *freq *= 2; return SI5351_R_DIV_2;
    }
    return SI5351_R_DIV_1;
}

/* ------------------------------------------------------------------ */
/*  Hardware register write helpers                                   */
/*  These match the reference library's set_pll/set_ms/ms_div/set_int*/
/* ------------------------------------------------------------------ */

/* Write 8-byte PLL register block (regs 26-33 or 34-41) */
static esp_err_t hw_set_pll(si5351_dev_t *dev, si5351_pll_t pll,
                            const reg_set_t *reg)
{
    uint8_t params[8];
    pack_regs(reg, params);
    /* PLL regs: reg+2 only uses bits [1:0] for P1[17:16] */
    params[2] &= 0x03;

    uint8_t base = (pll == SI5351_PLL_A) ? SI5351_REG_MSNA_BASE
                                         : SI5351_REG_MSNB_BASE;
    return si5351_write_bulk(dev, base, params, 8);
}

/*
 * Write MS register block.
 * Matches reference set_ms(): reads reg+2 first, preserves bits [7:2],
 * only sets P1[17:16] in bits [1:0].
 * Then set_int() and ms_div() are called separately.
 */
static esp_err_t hw_set_ms(si5351_dev_t *dev, si5351_clk_t clk,
                           const reg_set_t *reg)
{
    uint8_t base = SI5351_REG_MS0_BASE + (clk * 8);

    /* Read existing reg+2 to preserve R_DIV and DIVBY4 bits */
    uint8_t existing;
    si5351_read_reg(dev, base + 2, &existing);

    uint8_t params[8];
    pack_regs(reg, params);

    /* Only set P1[17:16] bits, preserve rest */
    params[2] = (existing & ~0x03) | (params[2] & 0x03);

    return si5351_write_bulk(dev, base, params, 8);
}

/* Set integer mode bit (bit 6) in CLK control register via read-modify-write */
static esp_err_t hw_set_int(si5351_dev_t *dev, si5351_clk_t clk, bool enable)
{
    uint8_t val;
    esp_err_t ret = si5351_read_reg(dev, SI5351_REG_CLK0_CTRL + clk, &val);
    if (ret != ESP_OK) return ret;

    if (enable) val |= 0x40;
    else val &= ~0x40;

    return si5351_write_reg(dev, SI5351_REG_CLK0_CTRL + clk, val);
}

/* Set R_DIV[6:4] and DIVBY4[3:2] in MS reg+2 via read-modify-write */
static esp_err_t hw_ms_div(si5351_dev_t *dev, si5351_clk_t clk,
                           si5351_r_div_t r_div, bool div_by_4)
{
    uint8_t reg_addr = SI5351_REG_MS0_BASE + 2 + (clk * 8);
    uint8_t val;
    esp_err_t ret = si5351_read_reg(dev, reg_addr, &val);
    if (ret != ESP_OK) return ret;

    val &= ~0x7C;  /* Clear bits [6:2] */

    if (div_by_4) {
        val |= 0x0C;  /* DIVBY4 = bits [3:2] = 11 */
    }

    val |= ((r_div & 0x07) << 4);

    return si5351_write_reg(dev, reg_addr, val);
}

/* Set PLL source (bit 5) in CLK control register */
static esp_err_t hw_set_ms_source(si5351_dev_t *dev, si5351_clk_t clk,
                                  si5351_pll_t pll)
{
    uint8_t val;
    esp_err_t ret = si5351_read_reg(dev, SI5351_REG_CLK0_CTRL + clk, &val);
    if (ret != ESP_OK) return ret;

    if (pll == SI5351_PLL_B) {
        val |= 0x20;
    } else {
        val &= ~0x20;
    }

    return si5351_write_reg(dev, SI5351_REG_CLK0_CTRL + clk, val);
}

/* ------------------------------------------------------------------ */
/*  Public API: calc_freq                                             */
/* ------------------------------------------------------------------ */

esp_err_t si5351_calc_freq(si5351_dev_t *dev,
                           si5351_clk_t clk,
                           uint32_t freq_hz,
                           si5351_pll_t pll,
                           si5351_output_config_t *cfg)
{
    if (freq_hz < SI5351_OUTPUT_MIN_HZ || freq_hz > SI5351_OUTPUT_MAX_HZ) {
        ESP_LOGE(TAG, "Frequency %lu Hz out of range", (unsigned long)freq_hz);
        return ESP_ERR_INVALID_ARG;
    }

    memset(cfg, 0, sizeof(*cfg));
    cfg->freq_hz = freq_hz;
    cfg->pll = pll;
    cfg->drive = SI5351_DRIVE_8MA;
    cfg->enabled = true;

    uint64_t target = freq_hz;
    cfg->r_div = select_r_div(&target);

    reg_set_t ms_reg;
    uint32_t ms_a;
    uint8_t divby4;
    uint64_t actual_vco;

    if (freq_hz > MS_SHARE_MAX) {
        /* > 100 MHz: auto PLL */
        uint64_t pll_freq = multisynth_calc(target, 0, &ms_reg, &ms_a, &divby4);
        reg_set_t pll_reg;
        actual_vco = pll_calc(pll_freq, dev->xtal_freq, &pll_reg, NULL, NULL, NULL);
    } else {
        /* <= 100 MHz: use fixed PLL */
        uint64_t pll_freq = dev->pll_freq[pll];
        if (pll_freq == 0) pll_freq = best_pll_freq(dev->xtal_freq);
        actual_vco = pll_freq;
        multisynth_calc(target, pll_freq, &ms_reg, &ms_a, &divby4);
    }

    cfg->vco_hz = (uint32_t)actual_vco;
    cfg->ms_div.a = ms_a;
    cfg->ms_div.b = 0; cfg->ms_div.c = 1; /* simplified display */
    cfg->int_mode = (divby4 != 0);

    /* Compute actual output */
    uint64_t actual_out;
    if (divby4) {
        actual_out = actual_vco / 4;
    } else if (ms_reg.p3 <= 1) {
        actual_out = actual_vco / ms_a;
    } else {
        /* Fractional: reconstruct from P values */
        double div_ratio = ((double)ms_reg.p1 + 512.0) / 128.0 +
                           (double)ms_reg.p2 / (128.0 * (double)ms_reg.p3);
        actual_out = (uint64_t)((double)actual_vco / div_ratio);
    }
    cfg->actual_hz = (uint32_t)(actual_out / r_div_val[cfg->r_div]);

    /* Store PLL mult for display */
    cfg->pll_mult.a = (uint32_t)(actual_vco / dev->xtal_freq);
    uint64_t rem = actual_vco % dev->xtal_freq;
    cfg->pll_mult.b = (uint32_t)((rem * RFRAC_DENOM) / dev->xtal_freq);
    cfg->pll_mult.c = cfg->pll_mult.b ? (uint32_t)RFRAC_DENOM : 1;

    double error_ppm = ((double)cfg->actual_hz - (double)freq_hz) /
                       (double)freq_hz * 1e6;

    ESP_LOGI(TAG, "CLK%d: req=%lu actual=%lu err=%.1f ppm VCO=%lu MS=%u R=/%u %s",
             clk, (unsigned long)freq_hz, (unsigned long)cfg->actual_hz,
             error_ppm, (unsigned long)cfg->vco_hz,
             ms_a, r_div_val[cfg->r_div],
             divby4 ? "DIV4" : (ms_reg.p3 <= 1 ? "INT" : "FRAC"));

    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/*  Public API: set_freq — programs hardware                          */
/* ------------------------------------------------------------------ */

esp_err_t si5351_set_freq(si5351_dev_t *dev, si5351_clk_t clk,
                          const si5351_output_config_t *cfg)
{
    esp_err_t ret;

    uint64_t target = cfg->freq_hz;
    si5351_r_div_t r_div = select_r_div(&target);
    uint8_t divby4 = (target >= MS_DIVBY4_FREQ) ? 1 : 0;

    reg_set_t ms_reg;
    uint32_t ms_a;
    uint8_t db4;

    if (cfg->freq_hz > MS_SHARE_MAX) {
        /* > 100 MHz: recalculate PLL */
        uint64_t pll_freq = multisynth_calc(target, 0, &ms_reg, &ms_a, &db4);

        reg_set_t pll_reg;
        uint64_t actual_vco = pll_calc(pll_freq, dev->xtal_freq, &pll_reg, NULL, NULL, NULL);
        ret = hw_set_pll(dev, cfg->pll, &pll_reg);
        if (ret != ESP_OK) return ret;
        dev->pll_freq[cfg->pll] = (uint32_t)actual_vco;

        /* Recalculate MS with actual VCO */
        multisynth_calc(target, actual_vco, &ms_reg, &ms_a, &db4);
    } else {
        /* <= 100 MHz: use existing fixed PLL */
        uint64_t pll_freq = dev->pll_freq[cfg->pll];
        if (pll_freq == 0) pll_freq = best_pll_freq(dev->xtal_freq);
        multisynth_calc(target, pll_freq, &ms_reg, &ms_a, &db4);
    }

    /* Write MS parameters (read-modify-write for reg+2) */
    ret = hw_set_ms(dev, clk, &ms_reg);
    if (ret != ESP_OK) return ret;

    /* Set integer mode — only for divby4 per reference */
    ret = hw_set_int(dev, clk, divby4 != 0);
    if (ret != ESP_OK) return ret;

    /* Set R-divider and divby4 (separate read-modify-write) */
    ret = hw_ms_div(dev, clk, r_div, divby4 != 0);
    if (ret != ESP_OK) return ret;

    /* Set drive strength in CLK control register */
    si5351_set_drive(dev, clk, cfg->drive);

    /* Phase offset */
    if (cfg->phase_offset > 0) {
        si5351_write_reg(dev, SI5351_REG_CLK0_PHOFF + clk,
                         cfg->phase_offset & 0x7F);
    }

    /* Reset PLL on first set or high-freq mode */
    if (cfg->freq_hz > MS_SHARE_MAX || !dev->clk[clk].freq_hz) {
        si5351_pll_reset(dev, cfg->pll);
    }

    /* Enable output */
    if (cfg->enabled) {
        si5351_output_enable(dev, clk, true);
    }

    /* Cache state */
    dev->clk[clk] = *cfg;
    return ESP_OK;
}

esp_err_t si5351_set_freq_hz(si5351_dev_t *dev, si5351_clk_t clk,
                             uint32_t freq_hz, si5351_pll_t pll)
{
    si5351_output_config_t cfg;
    esp_err_t ret = si5351_calc_freq(dev, clk, freq_hz, pll, &cfg);
    if (ret != ESP_OK) return ret;

    if (dev->clk[clk].drive) cfg.drive = dev->clk[clk].drive;
    return si5351_set_freq(dev, clk, &cfg);
}

/* ------------------------------------------------------------------ */
/*  Output control (all read-modify-write)                            */
/* ------------------------------------------------------------------ */

esp_err_t si5351_output_enable(si5351_dev_t *dev, si5351_clk_t clk, bool enable)
{
    uint8_t val;
    esp_err_t ret = si5351_read_reg(dev, SI5351_REG_OUTPUT_EN, &val);
    if (ret != ESP_OK) return ret;
    if (enable) val &= ~(1 << clk); else val |= (1 << clk);
    ret = si5351_write_reg(dev, SI5351_REG_OUTPUT_EN, val);
    if (ret == ESP_OK) dev->clk[clk].enabled = enable;
    return ret;
}

esp_err_t si5351_set_drive(si5351_dev_t *dev, si5351_clk_t clk, si5351_drive_t drive)
{
    uint8_t val;
    esp_err_t ret = si5351_read_reg(dev, SI5351_REG_CLK0_CTRL + clk, &val);
    if (ret != ESP_OK) return ret;
    val = (val & ~0x03) | (drive & 0x03);
    dev->clk[clk].drive = drive;
    return si5351_write_reg(dev, SI5351_REG_CLK0_CTRL + clk, val);
}

esp_err_t si5351_set_phase(si5351_dev_t *dev, si5351_clk_t clk, uint8_t offset)
{
    dev->clk[clk].phase_offset = offset & 0x7F;
    esp_err_t ret = si5351_write_reg(dev, SI5351_REG_CLK0_PHOFF + clk, offset & 0x7F);
    if (ret != ESP_OK) return ret;
    return si5351_pll_reset(dev, dev->clk[clk].pll);
}

esp_err_t si5351_set_invert(si5351_dev_t *dev, si5351_clk_t clk, bool invert)
{
    uint8_t val;
    esp_err_t ret = si5351_read_reg(dev, SI5351_REG_CLK0_CTRL + clk, &val);
    if (ret != ESP_OK) return ret;
    if (invert) val |= 0x10; else val &= ~0x10;
    dev->clk[clk].invert = invert;
    return si5351_write_reg(dev, SI5351_REG_CLK0_CTRL + clk, val);
}

esp_err_t si5351_set_xtal_load(si5351_dev_t *dev, si5351_xtal_load_t load)
{
    dev->xtal_load = load;
    return si5351_write_reg(dev, SI5351_REG_XTAL_CL, (uint8_t)load | 0x12);
}

esp_err_t si5351_set_xtal_freq(si5351_dev_t *dev, uint32_t freq_hz)
{
    ESP_LOGI(TAG, "Changing XTAL freq: %lu -> %lu Hz",
             (unsigned long)dev->xtal_freq, (unsigned long)freq_hz);
    dev->xtal_freq = freq_hz;

    /* Reinit both PLLs to best integer VCO for new crystal */
    uint64_t target_vco = best_pll_freq(freq_hz);
    reg_set_t pll_reg;
    uint32_t pa, pb, pc;
    uint64_t vco = pll_calc(target_vco, freq_hz, &pll_reg, &pa, &pb, &pc);
    hw_set_pll(dev, SI5351_PLL_A, &pll_reg);
    dev->pll_freq[SI5351_PLL_A] = (uint32_t)vco;
    dev->pll_a[0] = pa; dev->pll_b[0] = pb; dev->pll_c[0] = pc;
    hw_set_pll(dev, SI5351_PLL_B, &pll_reg);
    dev->pll_freq[SI5351_PLL_B] = (uint32_t)vco;
    dev->pll_a[1] = pa; dev->pll_b[1] = pb; dev->pll_c[1] = pc;

    /* Reset both PLLs */
    si5351_write_reg(dev, SI5351_REG_PLL_RESET, 0xA0);

    ESP_LOGI(TAG, "PLLs reinit to %lu Hz (mult=%lu)",
             (unsigned long)vco, (unsigned long)(vco / freq_hz));

    return ESP_OK;
}

esp_err_t si5351_pll_nudge(si5351_dev_t *dev, si5351_pll_t pll, int32_t delta)
{
    int idx = (pll == SI5351_PLL_A) ? 0 : 1;
    int32_t new_b = dev->pll_b[idx] + delta;

    /* Clamp to valid range */
    if (new_b < 0) new_b = 0;
    if (new_b >= (int32_t)dev->pll_c[idx]) new_b = dev->pll_c[idx] - 1;

    dev->pll_b[idx] = new_b;

    /* Re-encode and write PLL registers (no reset needed) */
    uint32_t a = dev->pll_a[idx];
    uint32_t b = (uint32_t)new_b;
    uint32_t c = dev->pll_c[idx];

    reg_set_t reg;
    calc_p1p2p3(a, b, c, &reg);
    esp_err_t ret = hw_set_pll(dev, pll, &reg);

    /* Update cached VCO freq */
    uint64_t vco = (uint64_t)dev->xtal_freq * a;
    if (b > 0) vco += ((uint64_t)dev->xtal_freq * b) / c;
    dev->pll_freq[idx] = (uint32_t)vco;

    return ret;
}

esp_err_t si5351_pll_reset(si5351_dev_t *dev, si5351_pll_t pll)
{
    return si5351_write_reg(dev, SI5351_REG_PLL_RESET,
                            (pll == SI5351_PLL_A) ? 0x20 : 0x80);
}

esp_err_t si5351_get_status(si5351_dev_t *dev, uint8_t *status)
{
    return si5351_read_reg(dev, SI5351_REG_STATUS, status);
}

/* ------------------------------------------------------------------ */
/*  Init — matches reference init() + reset() sequence exactly        */
/* ------------------------------------------------------------------ */

esp_err_t si5351_init(si5351_dev_t *dev,
                      i2c_master_bus_handle_t bus,
                      uint8_t addr,
                      uint32_t xtal_freq,
                      si5351_xtal_load_t xtal_load)
{
    memset(dev, 0, sizeof(*dev));
    dev->xtal_freq = xtal_freq;
    dev->xtal_load = xtal_load;

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = 400000,
    };
    esp_err_t ret = i2c_master_bus_add_device(bus, &dev_cfg, &dev->i2c_dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2C add device failed: %s", esp_err_to_name(ret));
        return ret;
    }

    /* 1. Wait for SYS_INIT to clear */
    uint8_t status;
    int retries = 100;
    do {
        vTaskDelay(pdMS_TO_TICKS(10));
        ret = si5351_get_status(dev, &status);
        if (ret != ESP_OK) return ret;
    } while ((status & 0x80) && --retries > 0);

    if (retries == 0) {
        ESP_LOGE(TAG, "SYS_INIT timeout");
        return ESP_ERR_TIMEOUT;
    }
    ESP_LOGI(TAG, "Status=0x%02X REVID=%d", status, status & 0x03);

    /* 2. Set crystal load capacitance */
    si5351_write_reg(dev, SI5351_REG_XTAL_CL,
                     (uint8_t)xtal_load | 0x12);

    /* === reset() sequence from reference === */

    /* 3. Power down all outputs */
    for (int i = 0; i < 8; i++) {
        si5351_write_reg(dev, SI5351_REG_CLK0_CTRL + i, 0x80);
    }

    /* 4. Turn clocks back on: CLK_SRC=MSn (0x0C), powered up */
    for (int i = 0; i < 8; i++) {
        si5351_write_reg(dev, SI5351_REG_CLK0_CTRL + i, 0x0C);
    }

    /* 5. Set PLLA and PLLB to best integer VCO frequency */
    uint64_t target_vco = best_pll_freq(xtal_freq);
    ESP_LOGI(TAG, "PLL target VCO: %lu Hz (mult=%lu)",
             (unsigned long)target_vco,
             (unsigned long)(target_vco / xtal_freq));

    reg_set_t pll_reg;
    uint32_t pa, pb, pc;
    uint64_t vco_a = pll_calc(target_vco, xtal_freq, &pll_reg, &pa, &pb, &pc);
    hw_set_pll(dev, SI5351_PLL_A, &pll_reg);
    dev->pll_freq[SI5351_PLL_A] = (uint32_t)vco_a;
    dev->pll_a[0] = pa; dev->pll_b[0] = pb; dev->pll_c[0] = pc;

    uint64_t vco_b = pll_calc(target_vco, xtal_freq, &pll_reg, &pa, &pb, &pc);
    hw_set_pll(dev, SI5351_PLL_B, &pll_reg);
    dev->pll_freq[SI5351_PLL_B] = (uint32_t)vco_b;
    dev->pll_a[1] = pa; dev->pll_b[1] = pb; dev->pll_c[1] = pc;

    /* 6. Set PLL assignments: CLK0->PLLA, CLK1->PLLB, CLK2->PLLB */
    static const si5351_pll_t pll_assign[] = {
        SI5351_PLL_A, SI5351_PLL_B, SI5351_PLL_B
    };
    for (int i = 0; i < SI5351_CLK_COUNT; i++) {
        hw_set_ms_source(dev, (si5351_clk_t)i, pll_assign[i]);
        dev->clk[i].pll = pll_assign[i];
    }

    /* 7. Enable MS fanout (register 187 bit 4) */
    uint8_t fanout;
    si5351_read_reg(dev, SI5351_REG_FANOUT, &fanout);
    fanout |= SI5351_FANOUT_MS_EN;
    si5351_write_reg(dev, SI5351_REG_FANOUT, fanout);

    /* 8. Reset both PLLs */
    si5351_write_reg(dev, SI5351_REG_PLL_RESET, 0xA0);

    /* 9. Disable all outputs (user enables via set_freq) */
    si5351_write_reg(dev, SI5351_REG_OUTPUT_EN, 0xFF);

    dev->initialised = true;
    ESP_LOGI(TAG, "Init OK (xtal=%luHz VCO=%luHz)",
             (unsigned long)xtal_freq, (unsigned long)vco_a);

    return ESP_OK;
}
