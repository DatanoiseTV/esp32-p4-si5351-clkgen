/**
 * @file si5351.h
 * @brief Si5351 I2C clock generator driver for ESP-IDF
 *
 * Supports Si5351A (3 outputs), Si5351B (3 outputs + VCXO),
 * Si5351C (8 outputs + CLKIN).
 *
 * Reference: Si5351A/B/C datasheet Rev 0.95, AN619
 */

#ifndef SI5351_H
#define SI5351_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

#ifdef __cplusplus
extern "C" {
#endif

/* --------------------------------------------------------------------
 *  Constants
 * ----------------------------------------------------------------- */

#define SI5351_I2C_ADDR_DEFAULT     0x60
#define SI5351_I2C_ADDR_ALT        0x61

#define SI5351_XTAL_25MHZ          25000000UL
#define SI5351_XTAL_27MHZ          27000000UL

#define SI5351_PLL_VCO_MIN         600000000UL
#define SI5351_PLL_VCO_MAX         900000000UL

#define SI5351_MULTISYNTH_A_MIN    6
#define SI5351_MULTISYNTH_A_MAX    1800
#define SI5351_PLL_A_MIN           15
#define SI5351_PLL_A_MAX           90
#define SI5351_MULTISYNTH_C_MAX    1048575UL   /* 20-bit */

#define SI5351_OUTPUT_MIN_HZ       32768UL      /* 32.768 kHz */
#define SI5351_OUTPUT_MAX_HZ       160000000UL  /* 160 MHz div-by-4 */
#define SI5351_CLK_COUNT           3            /* Si5351A */

/* --------------------------------------------------------------------
 *  Register addresses
 * ----------------------------------------------------------------- */

#define SI5351_REG_STATUS           0
#define SI5351_REG_INT_STATUS       1
#define SI5351_REG_INT_MASK         2
#define SI5351_REG_OUTPUT_EN        3
#define SI5351_REG_OEB_EN           9
#define SI5351_REG_PLL_SRC          15
#define SI5351_REG_CLK0_CTRL        16
#define SI5351_REG_CLK3_0_DIS_ST    24
#define SI5351_REG_CLK7_4_DIS_ST    25
#define SI5351_REG_MSNA_BASE        26
#define SI5351_REG_MSNB_BASE        34
#define SI5351_REG_MS0_BASE         42
#define SI5351_REG_MS1_BASE         50
#define SI5351_REG_MS2_BASE         58
#define SI5351_REG_MS6              90
#define SI5351_REG_MS7              91
#define SI5351_REG_R67_DIV          92
#define SI5351_REG_CLK0_PHOFF       165
#define SI5351_REG_PLL_RESET        177
#define SI5351_REG_XTAL_CL          183

/* --------------------------------------------------------------------
 *  Enumerations
 * ----------------------------------------------------------------- */

typedef enum {
    SI5351_PLL_A = 0,
    SI5351_PLL_B = 1,
} si5351_pll_t;

typedef enum {
    SI5351_CLK0 = 0,
    SI5351_CLK1 = 1,
    SI5351_CLK2 = 2,
} si5351_clk_t;

typedef enum {
    SI5351_DRIVE_2MA  = 0,
    SI5351_DRIVE_4MA  = 1,
    SI5351_DRIVE_6MA  = 2,
    SI5351_DRIVE_8MA  = 3,
} si5351_drive_t;

typedef enum {
    SI5351_XTAL_LOAD_6PF  = (1 << 6),
    SI5351_XTAL_LOAD_8PF  = (2 << 6),
    SI5351_XTAL_LOAD_10PF = (3 << 6),
} si5351_xtal_load_t;

typedef enum {
    SI5351_R_DIV_1   = 0,
    SI5351_R_DIV_2   = 1,
    SI5351_R_DIV_4   = 2,
    SI5351_R_DIV_8   = 3,
    SI5351_R_DIV_16  = 4,
    SI5351_R_DIV_32  = 5,
    SI5351_R_DIV_64  = 6,
    SI5351_R_DIV_128 = 7,
} si5351_r_div_t;

typedef enum {
    SI5351_DIS_LOW  = 0,
    SI5351_DIS_HIGH = 1,
    SI5351_DIS_HIZ  = 2,
    SI5351_DIS_NEVER = 3,
} si5351_dis_state_t;

/* --------------------------------------------------------------------
 *  Rational fraction for divider parameters
 * ----------------------------------------------------------------- */

typedef struct {
    uint32_t a;     /* integer part */
    uint32_t b;     /* numerator */
    uint32_t c;     /* denominator (1..1048575) */
} si5351_frac_t;

/* --------------------------------------------------------------------
 *  Per-output configuration (result of frequency calculation)
 * ----------------------------------------------------------------- */

typedef struct {
    uint32_t        freq_hz;        /* requested frequency */
    uint32_t        actual_hz;      /* actual achieved frequency */
    si5351_pll_t    pll;            /* which PLL to use */
    si5351_frac_t   pll_mult;       /* PLL feedback multisynth (a + b/c) */
    uint32_t        vco_hz;         /* resulting VCO frequency */
    si5351_frac_t   ms_div;         /* output multisynth divider (a + b/c) */
    si5351_r_div_t  r_div;          /* post R-divider */
    si5351_drive_t  drive;          /* output drive strength */
    bool            int_mode;       /* true = integer mode (lower jitter) */
    bool            enabled;        /* output enabled */
    bool            invert;         /* output inverted */
    uint8_t         phase_offset;   /* 0-127, units of Tvco/4 */
} si5351_output_config_t;

/* --------------------------------------------------------------------
 *  Device handle
 * ----------------------------------------------------------------- */

typedef struct {
    i2c_master_dev_handle_t i2c_dev;
    uint32_t                xtal_freq;
    si5351_xtal_load_t      xtal_load;
    si5351_output_config_t  clk[SI5351_CLK_COUNT];
    uint32_t                pll_freq[2]; /* cached VCO freq for PLL A, B */
    uint32_t                pll_a[2];    /* current PLL integer mult */
    int32_t                 pll_b[2];    /* current PLL fractional numerator */
    uint32_t                pll_c[2];    /* current PLL fractional denominator */
    bool                    initialised;
} si5351_dev_t;

/* --------------------------------------------------------------------
 *  API
 * ----------------------------------------------------------------- */

/**
 * @brief Initialise Si5351 on an existing I2C master bus.
 *
 * @param dev       Device handle (caller-allocated)
 * @param bus       I2C master bus handle
 * @param addr      7-bit I2C address (0x60 or 0x61)
 * @param xtal_freq Crystal frequency in Hz (25000000 or 27000000)
 * @param xtal_load Crystal load capacitance
 * @return ESP_OK on success
 */
esp_err_t si5351_init(si5351_dev_t *dev,
                      i2c_master_bus_handle_t bus,
                      uint8_t addr,
                      uint32_t xtal_freq,
                      si5351_xtal_load_t xtal_load);

/**
 * @brief Calculate optimal PLL and divider settings for a target frequency.
 *
 * Finds the best integer or fractional divider chain that minimises
 * frequency error.  Does NOT write to hardware.
 *
 * @param dev      Device handle
 * @param clk      Output index (0-2)
 * @param freq_hz  Desired frequency in Hz (8 kHz to 160 MHz)
 * @param pll      Which PLL to use
 * @param[out] cfg Filled with calculated parameters
 * @return ESP_OK if a valid configuration was found
 */
esp_err_t si5351_calc_freq(si5351_dev_t *dev,
                           si5351_clk_t clk,
                           uint32_t freq_hz,
                           si5351_pll_t pll,
                           si5351_output_config_t *cfg);

/**
 * @brief Apply a previously calculated configuration to hardware.
 *
 * Programs PLL feedback multisynth, output multisynth, R divider,
 * drive strength, and output-enable in the correct sequence.
 *
 * @param dev  Device handle
 * @param clk  Output index
 * @param cfg  Configuration from si5351_calc_freq()
 * @return ESP_OK on success
 */
esp_err_t si5351_set_freq(si5351_dev_t *dev,
                          si5351_clk_t clk,
                          const si5351_output_config_t *cfg);

/**
 * @brief Convenience: calculate + apply frequency in one call.
 */
esp_err_t si5351_set_freq_hz(si5351_dev_t *dev,
                             si5351_clk_t clk,
                             uint32_t freq_hz,
                             si5351_pll_t pll);

/**
 * @brief Enable or disable a clock output.
 */
esp_err_t si5351_output_enable(si5351_dev_t *dev, si5351_clk_t clk, bool enable);

/**
 * @brief Set drive strength for a clock output.
 */
esp_err_t si5351_set_drive(si5351_dev_t *dev, si5351_clk_t clk, si5351_drive_t drive);

/**
 * @brief Set phase offset for a clock output (0-127, Tvco/4 units).
 */
esp_err_t si5351_set_phase(si5351_dev_t *dev, si5351_clk_t clk, uint8_t offset);

/**
 * @brief Invert clock output.
 */
esp_err_t si5351_set_invert(si5351_dev_t *dev, si5351_clk_t clk, bool invert);

/**
 * @brief Set crystal load capacitance at runtime.
 */
esp_err_t si5351_set_xtal_load(si5351_dev_t *dev, si5351_xtal_load_t load);

/**
 * @brief Change crystal reference frequency and reinit PLLs.
 */
esp_err_t si5351_set_xtal_freq(si5351_dev_t *dev, uint32_t freq_hz);

/**
 * @brief Nudge PLL fractional numerator by delta_b.
 * Adjusts PLL frequency without reset (glitch-free).
 * Each step of b shifts output by ~xtal/c Hz.
 * @param pll    Which PLL
 * @param delta  Signed adjustment to b (positive = higher freq)
 * @return ESP_OK on success
 */
esp_err_t si5351_pll_nudge(si5351_dev_t *dev, si5351_pll_t pll, int32_t delta);

/**
 * @brief Issue a PLL soft reset.
 */
esp_err_t si5351_pll_reset(si5351_dev_t *dev, si5351_pll_t pll);

/**
 * @brief Read device status register.
 */
esp_err_t si5351_get_status(si5351_dev_t *dev, uint8_t *status);

/**
 * @brief Read a single register.
 */
esp_err_t si5351_read_reg(si5351_dev_t *dev, uint8_t reg, uint8_t *val);

/**
 * @brief Write a single register.
 */
esp_err_t si5351_write_reg(si5351_dev_t *dev, uint8_t reg, uint8_t val);

/**
 * @brief Burst-write multiple registers starting at reg.
 */
esp_err_t si5351_write_bulk(si5351_dev_t *dev, uint8_t reg,
                            const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* SI5351_H */
