/**
 * @file web_server.c
 * @brief HTTP server with REST API and embedded web UI for Si5351 control
 */

#include "web_server.h"
#include "freq_counter.h"
#include "calibrate.h"
#include "drift_comp.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "esp_log.h"
#include "esp_http_server.h"
#include "cJSON.h"

static const char *TAG = "web_srv";
static si5351_dev_t *s_dev = NULL;
static i2c_master_bus_handle_t s_i2c_bus = NULL;
static bool s_dev_present = false;

/* Embedded HTML/JS/CSS UI */
extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[]   asm("_binary_index_html_end");

/* ------------------------------------------------------------------ */
/*  GET /  — serve the web UI                                         */
/* ------------------------------------------------------------------ */

static esp_err_t root_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, index_html_start,
                           index_html_end - index_html_start);
}

/* ------------------------------------------------------------------ */
/*  GET /api/status — return all clock configs + device status        */
/* ------------------------------------------------------------------ */

static const char *drive_str(si5351_drive_t d) {
    static const char *names[] = { "2mA", "4mA", "6mA", "8mA" };
    return names[d & 3];
}

static const char *r_div_str(si5351_r_div_t r) {
    static const int vals[] = { 1, 2, 4, 8, 16, 32, 64, 128 };
    static char buf[8];
    snprintf(buf, sizeof(buf), "%d", vals[r & 7]);
    return buf;
}

static esp_err_t status_get_handler(httpd_req_t *req)
{
    cJSON *root = cJSON_CreateObject();

    cJSON_AddBoolToObject(root, "dev_present", s_dev_present);
    cJSON_AddNumberToObject(root, "xtal_freq", s_dev ? s_dev->xtal_freq : 0);
    cJSON_AddNumberToObject(root, "xtal_load", s_dev ? (int)s_dev->xtal_load : 0);

    /* Frequency counter */
    uint32_t fc_hz, fc_mhz;
    freq_counter_get_precise(&fc_hz, &fc_mhz);
    cJSON_AddNumberToObject(root, "freq_counter_hz", fc_hz);
    cJSON_AddNumberToObject(root, "freq_counter_mhz", fc_mhz);

    /* Drift compensation */
    double dc_ppb = 0, dc_int = 0;
    drift_comp_get_state(&dc_ppb, &dc_int);
    cJSON_AddBoolToObject(root, "drift_active", drift_comp_is_active());
    cJSON_AddNumberToObject(root, "drift_ppb", dc_ppb);
    cJSON_AddNumberToObject(root, "drift_integrator", dc_int);

    uint8_t hw_status = 0xFF;
    if (s_dev_present && s_dev && s_dev->initialised) {
        si5351_get_status(s_dev, &hw_status);
    }

    cJSON_AddNumberToObject(root, "hw_status", hw_status);
    cJSON_AddBoolToObject(root, "sys_init", (hw_status & 0x80) != 0);
    cJSON_AddBoolToObject(root, "lol_a", (hw_status & 0x20) != 0);
    cJSON_AddBoolToObject(root, "lol_b", (hw_status & 0x40) != 0);
    /* Bit 4 = LOS_CLKIN — always set on Si5351A (no CLKIN), not a real error */
    cJSON_AddBoolToObject(root, "los_clkin", (hw_status & 0x10) != 0);

    cJSON *clocks = cJSON_AddArrayToObject(root, "clocks");
    if (s_dev) {
        for (int i = 0; i < SI5351_CLK_COUNT; i++) {
            si5351_output_config_t *c = &s_dev->clk[i];
            cJSON *clk = cJSON_CreateObject();
            cJSON_AddNumberToObject(clk, "id", i);
            cJSON_AddNumberToObject(clk, "freq_hz", c->freq_hz);
            cJSON_AddNumberToObject(clk, "actual_hz", c->actual_hz);
            cJSON_AddNumberToObject(clk, "vco_hz", c->vco_hz);
            cJSON_AddBoolToObject(clk, "enabled", c->enabled);
            cJSON_AddBoolToObject(clk, "int_mode", c->int_mode);
            cJSON_AddBoolToObject(clk, "invert", c->invert);
            cJSON_AddStringToObject(clk, "drive", drive_str(c->drive));
            cJSON_AddNumberToObject(clk, "drive_idx", c->drive);
            cJSON_AddStringToObject(clk, "pll", c->pll == SI5351_PLL_A ? "A" : "B");
            cJSON_AddStringToObject(clk, "r_div", r_div_str(c->r_div));
            cJSON_AddNumberToObject(clk, "phase_offset", c->phase_offset);

            char pll_str[32], ms_str[32];
            snprintf(pll_str, sizeof(pll_str), "%u+%u/%u",
                     (unsigned)c->pll_mult.a, (unsigned)c->pll_mult.b,
                     (unsigned)c->pll_mult.c);
            snprintf(ms_str, sizeof(ms_str), "%u+%u/%u",
                     (unsigned)c->ms_div.a, (unsigned)c->ms_div.b,
                     (unsigned)c->ms_div.c);
            cJSON_AddStringToObject(clk, "pll_mult", pll_str);
            cJSON_AddStringToObject(clk, "ms_div", ms_str);

            cJSON_AddItemToArray(clocks, clk);
        }
    }

    char *json = cJSON_PrintUnformatted(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json);

    free(json);
    cJSON_Delete(root);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/*  GET /api/regs — read back key Si5351 registers for debugging      */
/* ------------------------------------------------------------------ */

static esp_err_t regs_get_handler(httpd_req_t *req)
{
    if (!s_dev_present || !s_dev) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No device");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_CreateObject();

    /* Read key registers and return hex values */
    static const struct { const char *name; uint8_t reg; } entries[] = {
        { "status",     0 },
        { "out_en",     3 },
        { "pll_src",   15 },
        { "clk0_ctrl", 16 },
        { "clk1_ctrl", 17 },
        { "clk2_ctrl", 18 },
        { "plla_0",    26 }, { "plla_1", 27 }, { "plla_2", 28 },
        { "plla_3",    29 }, { "plla_4", 30 }, { "plla_5", 31 },
        { "plla_6",    32 }, { "plla_7", 33 },
        { "pllb_0",    34 }, { "pllb_1", 35 }, { "pllb_2", 36 },
        { "pllb_3",    37 }, { "pllb_4", 38 }, { "pllb_5", 39 },
        { "pllb_6",    40 }, { "pllb_7", 41 },
        { "ms0_0",     42 }, { "ms0_1",  43 }, { "ms0_2",  44 },
        { "ms0_3",     45 }, { "ms0_4",  46 }, { "ms0_5",  47 },
        { "ms0_6",     48 }, { "ms0_7",  49 },
        { "ms1_0",     50 }, { "ms1_1",  51 }, { "ms1_2",  52 },
        { "ms1_3",     53 }, { "ms1_4",  54 }, { "ms1_5",  55 },
        { "ms1_6",     56 }, { "ms1_7",  57 },
        { "ms2_0",     58 }, { "ms2_1",  59 }, { "ms2_2",  60 },
        { "ms2_3",     61 }, { "ms2_4",  62 }, { "ms2_5",  63 },
        { "ms2_6",     64 }, { "ms2_7",  65 },
        { "clk0_phoff", 165 },
        { "clk1_phoff", 166 },
        { "clk2_phoff", 167 },
        { "pll_reset", 177 },
        { "xtal_cl",   183 },
        { "fanout",    187 },
    };

    int n = sizeof(entries) / sizeof(entries[0]);
    for (int i = 0; i < n; i++) {
        uint8_t val;
        if (si5351_read_reg(s_dev, entries[i].reg, &val) == ESP_OK) {
            char hex[8];
            snprintf(hex, sizeof(hex), "0x%02X", val);
            cJSON_AddStringToObject(root, entries[i].name, hex);
        }
    }

    /* Decode xtal_cl for convenience */
    uint8_t xcl;
    if (si5351_read_reg(s_dev, 183, &xcl) == ESP_OK) {
        int pf = (xcl >> 6) & 0x03;
        const char *pf_str = (pf == 1) ? "6pF" : (pf == 2) ? "8pF" :
                             (pf == 3) ? "10pF" : "??";
        cJSON_AddStringToObject(root, "xtal_cl_decoded", pf_str);
    }

    /* Decode output enable */
    uint8_t oen;
    if (si5351_read_reg(s_dev, 3, &oen) == ESP_OK) {
        cJSON_AddBoolToObject(root, "clk0_enabled", !(oen & 0x01));
        cJSON_AddBoolToObject(root, "clk1_enabled", !(oen & 0x02));
        cJSON_AddBoolToObject(root, "clk2_enabled", !(oen & 0x04));
    }

    /* Decode fanout */
    uint8_t fo;
    if (si5351_read_reg(s_dev, 187, &fo) == ESP_OK) {
        cJSON_AddBoolToObject(root, "fanout_ms", (fo & 0x10) != 0);
        cJSON_AddBoolToObject(root, "fanout_xo", (fo & 0x40) != 0);
        cJSON_AddBoolToObject(root, "fanout_clkin", (fo & 0x80) != 0);
    }

    char *json = cJSON_PrintUnformatted(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json);
    free(json);
    cJSON_Delete(root);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/*  GET /api/i2c_scan — scan the I2C bus, return found addresses      */
/* ------------------------------------------------------------------ */

static esp_err_t i2c_scan_get_handler(httpd_req_t *req)
{
    if (!s_i2c_bus) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No I2C bus");
        return ESP_FAIL;
    }

    cJSON *root = cJSON_CreateObject();
    cJSON *devices = cJSON_AddArrayToObject(root, "devices");
    int count = 0;

    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        if (i2c_master_probe(s_i2c_bus, addr, 50) == ESP_OK) {
            cJSON *dev = cJSON_CreateObject();
            char hex[8];
            snprintf(hex, sizeof(hex), "0x%02X", addr);
            cJSON_AddStringToObject(dev, "addr", hex);
            cJSON_AddNumberToObject(dev, "addr_num", addr);

            /* Identify known devices */
            const char *name = "Unknown";
            if (addr == 0x60) name = "Si5351 (default)";
            else if (addr == 0x61) name = "Si5351 (alt)";
            else if (addr >= 0x50 && addr <= 0x57) name = "EEPROM";
            else if (addr >= 0x20 && addr <= 0x27) name = "PCF8574 / MCP23008";
            else if (addr >= 0x48 && addr <= 0x4F) name = "ADS1115 / TMP102";
            else if (addr == 0x68 || addr == 0x69) name = "DS3231 / MPU6050";
            else if (addr == 0x76 || addr == 0x77) name = "BME280 / BMP280";
            else if (addr == 0x3C || addr == 0x3D) name = "SSD1306 OLED";
            cJSON_AddStringToObject(dev, "name", name);

            cJSON_AddItemToArray(devices, dev);
            count++;
        }
    }

    cJSON_AddNumberToObject(root, "count", count);

    char *json = cJSON_PrintUnformatted(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json);
    free(json);
    cJSON_Delete(root);

    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/*  POST /api/clk — set frequency / enable / drive / invert / phase   */
/* ------------------------------------------------------------------ */

static esp_err_t clk_post_handler(httpd_req_t *req)
{
    if (!s_dev_present || !s_dev) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                           "Si5351 not present");
        return ESP_FAIL;
    }

    char buf[512];
    int len = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (len <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty body");
        return ESP_FAIL;
    }
    buf[len] = '\0';

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *j_clk = cJSON_GetObjectItem(root, "clk");
    if (!j_clk || !cJSON_IsNumber(j_clk)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing 'clk'");
        return ESP_FAIL;
    }

    int clk_id = j_clk->valueint;
    if (clk_id < 0 || clk_id >= SI5351_CLK_COUNT) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid clk id");
        return ESP_FAIL;
    }

    si5351_clk_t clk = (si5351_clk_t)clk_id;
    esp_err_t ret = ESP_OK;

    /* Handle frequency change */
    cJSON *j_freq = cJSON_GetObjectItem(root, "freq_hz");
    if (j_freq && cJSON_IsNumber(j_freq)) {
        uint32_t freq = (uint32_t)j_freq->valuedouble;

        si5351_pll_t pll = s_dev->clk[clk].pll;
        cJSON *j_pll = cJSON_GetObjectItem(root, "pll");
        if (j_pll && cJSON_IsString(j_pll)) {
            pll = (j_pll->valuestring[0] == 'B') ? SI5351_PLL_B : SI5351_PLL_A;
        }

        ret = si5351_set_freq_hz(s_dev, clk, freq, pll);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "set_freq_hz failed: %s", esp_err_to_name(ret));
        } else {
            drift_comp_freq_changed();
        }
    }

    /* Handle enable/disable */
    cJSON *j_en = cJSON_GetObjectItem(root, "enabled");
    if (j_en && cJSON_IsBool(j_en)) {
        ret = si5351_output_enable(s_dev, clk, cJSON_IsTrue(j_en));
    }

    /* Handle drive strength */
    cJSON *j_drive = cJSON_GetObjectItem(root, "drive");
    if (j_drive && cJSON_IsNumber(j_drive)) {
        int d = j_drive->valueint;
        if (d >= 0 && d <= 3) {
            ret = si5351_set_drive(s_dev, clk, (si5351_drive_t)d);
        }
    }

    /* Handle invert */
    cJSON *j_inv = cJSON_GetObjectItem(root, "invert");
    if (j_inv && cJSON_IsBool(j_inv)) {
        ret = si5351_set_invert(s_dev, clk, cJSON_IsTrue(j_inv));
    }

    /* Handle phase offset */
    cJSON *j_phase = cJSON_GetObjectItem(root, "phase");
    if (j_phase && cJSON_IsNumber(j_phase)) {
        ret = si5351_set_phase(s_dev, clk, (uint8_t)j_phase->valueint);
    }

    cJSON_Delete(root);

    if (ret != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                           esp_err_to_name(ret));
        return ESP_FAIL;
    }

    return status_get_handler(req);
}

/* ------------------------------------------------------------------ */
/*  POST /api/reset — reset a PLL                                     */
/* ------------------------------------------------------------------ */

static esp_err_t reset_post_handler(httpd_req_t *req)
{
    char buf[64];
    int len = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (len <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty body");
        return ESP_FAIL;
    }
    buf[len] = '\0';

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *j_pll = cJSON_GetObjectItem(root, "pll");
    si5351_pll_t pll = SI5351_PLL_A;
    if (j_pll && cJSON_IsString(j_pll) && j_pll->valuestring[0] == 'B') {
        pll = SI5351_PLL_B;
    }
    cJSON_Delete(root);

    esp_err_t ret = si5351_pll_reset(s_dev, pll);
    if (ret != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                           esp_err_to_name(ret));
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"ok\":true}");
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/*  POST /api/xtal — set crystal frequency and/or load capacitance    */
/*  Body: { "freq": 25000000, "load": 192 }                          */
/*  freq: crystal frequency in Hz (e.g. 25000000, 27000000)          */
/*  load: 64=6pF, 128=8pF, 192=10pF                                  */
/* ------------------------------------------------------------------ */

static esp_err_t xtal_post_handler(httpd_req_t *req)
{
    if (!s_dev_present || !s_dev) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                           "Si5351 not present");
        return ESP_FAIL;
    }

    char buf[128];
    int len = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (len <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty body");
        return ESP_FAIL;
    }
    buf[len] = '\0';

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    esp_err_t ret = ESP_OK;

    /* Handle load capacitance */
    cJSON *j_load = cJSON_GetObjectItem(root, "load");
    if (j_load && cJSON_IsNumber(j_load)) {
        int load_val = j_load->valueint;
        si5351_xtal_load_t load;
        switch (load_val) {
            case 64:  load = SI5351_XTAL_LOAD_6PF;  break;
            case 128: load = SI5351_XTAL_LOAD_8PF;  break;
            case 192: load = SI5351_XTAL_LOAD_10PF; break;
            default:
                cJSON_Delete(root);
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "load: 64 (6pF), 128 (8pF), 192 (10pF)");
                return ESP_FAIL;
        }
        ret = si5351_set_xtal_load(s_dev, load);
    }

    /* Handle crystal frequency */
    cJSON *j_freq = cJSON_GetObjectItem(root, "freq");
    if (j_freq && cJSON_IsNumber(j_freq)) {
        uint32_t freq = (uint32_t)j_freq->valuedouble;
        if (freq < 10000000 || freq > 40000000) {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                               "freq must be 10-40 MHz");
            return ESP_FAIL;
        }
        ret = si5351_set_xtal_freq(s_dev, freq);
    }

    cJSON_Delete(root);

    if (ret != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                           esp_err_to_name(ret));
        return ESP_FAIL;
    }

    return status_get_handler(req);
}

/* ------------------------------------------------------------------ */
/*  POST /api/calc — dry-run frequency calculation (no HW write)      */
/* ------------------------------------------------------------------ */

static esp_err_t calc_post_handler(httpd_req_t *req)
{
    char buf[256];
    int len = httpd_req_recv(req, buf, sizeof(buf) - 1);
    if (len <= 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Empty body");
        return ESP_FAIL;
    }
    buf[len] = '\0';

    cJSON *root = cJSON_Parse(buf);
    if (!root) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *j_freq = cJSON_GetObjectItem(root, "freq_hz");
    if (!j_freq || !cJSON_IsNumber(j_freq)) {
        cJSON_Delete(root);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing freq_hz");
        return ESP_FAIL;
    }

    uint32_t freq = (uint32_t)j_freq->valuedouble;
    si5351_pll_t pll = SI5351_PLL_A;
    cJSON *j_pll = cJSON_GetObjectItem(root, "pll");
    if (j_pll && cJSON_IsString(j_pll) && j_pll->valuestring[0] == 'B') {
        pll = SI5351_PLL_B;
    }
    cJSON_Delete(root);

    si5351_output_config_t cfg;
    esp_err_t ret = si5351_calc_freq(s_dev, SI5351_CLK0, freq, pll, &cfg);
    if (ret != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Cannot calculate");
        return ESP_FAIL;
    }

    cJSON *resp = cJSON_CreateObject();
    cJSON_AddNumberToObject(resp, "freq_hz", freq);
    cJSON_AddNumberToObject(resp, "actual_hz", cfg.actual_hz);
    cJSON_AddNumberToObject(resp, "vco_hz", cfg.vco_hz);
    cJSON_AddBoolToObject(resp, "int_mode", cfg.int_mode);

    char pll_str[32], ms_str[32];
    snprintf(pll_str, sizeof(pll_str), "%u+%u/%u",
             (unsigned)cfg.pll_mult.a, (unsigned)cfg.pll_mult.b,
             (unsigned)cfg.pll_mult.c);
    snprintf(ms_str, sizeof(ms_str), "%u+%u/%u",
             (unsigned)cfg.ms_div.a, (unsigned)cfg.ms_div.b,
             (unsigned)cfg.ms_div.c);
    cJSON_AddStringToObject(resp, "pll_mult", pll_str);
    cJSON_AddStringToObject(resp, "ms_div", ms_str);

    int r_val = 1 << cfg.r_div;
    cJSON_AddNumberToObject(resp, "r_div", r_val);

    double error_ppm = 0;
    if (freq > 0) {
        error_ppm = ((double)cfg.actual_hz - (double)freq) / (double)freq * 1e6;
    }
    cJSON_AddNumberToObject(resp, "error_ppm", error_ppm);

    char *json = cJSON_PrintUnformatted(resp);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json);
    free(json);
    cJSON_Delete(resp);

    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/*  POST /api/calibrate — start crystal calibration                   */
/*  GET  /api/calibrate — get calibration status                      */
/* ------------------------------------------------------------------ */

static esp_err_t cal_post_handler(httpd_req_t *req)
{
    if (!s_dev_present || !s_dev) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No device");
        return ESP_FAIL;
    }
    if (cal_is_running()) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Already running");
        return ESP_FAIL;
    }

    esp_err_t ret = cal_start(s_dev);
    if (ret != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Failed to start");
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"ok\":true}");
    return ESP_OK;
}

static esp_err_t cal_get_handler(httpd_req_t *req)
{
    cal_status_t st = cal_get_status();
    cJSON *root = cJSON_CreateObject();

    const char *state_str = "idle";
    switch (st.state) {
        case CAL_RUNNING: state_str = "running"; break;
        case CAL_DONE:    state_str = "done"; break;
        case CAL_ERROR:   state_str = "error"; break;
        default: break;
    }
    cJSON_AddStringToObject(root, "state", state_str);
    cJSON_AddNumberToObject(root, "step", st.step);
    cJSON_AddNumberToObject(root, "total_steps", st.total_steps);
    cJSON_AddNumberToObject(root, "xtal_before", st.xtal_before);
    cJSON_AddNumberToObject(root, "xtal_after", st.xtal_after);
    cJSON_AddNumberToObject(root, "error_ppm", st.error_ppm);
    cJSON_AddStringToObject(root, "msg", st.msg);

    char *json = cJSON_PrintUnformatted(root);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, json);
    free(json);
    cJSON_Delete(root);
    return ESP_OK;
}

static esp_err_t cal_delete_handler(httpd_req_t *req)
{
    cal_erase_nvs();
    if (s_dev) {
        si5351_set_xtal_freq(s_dev, 12000000);
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr(req, "{\"ok\":true,\"msg\":\"Calibration erased, reset to 12 MHz\"}");
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/*  Server start                                                      */
/* ------------------------------------------------------------------ */

esp_err_t web_server_start(si5351_dev_t *dev, i2c_master_bus_handle_t i2c_bus,
                           bool dev_present)
{
    s_dev = dev;
    s_i2c_bus = i2c_bus;
    s_dev_present = dev_present;

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 16;
    config.uri_match_fn = httpd_uri_match_wildcard;

    httpd_handle_t server = NULL;
    esp_err_t ret = httpd_start(&server, &config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start HTTP server: %s", esp_err_to_name(ret));
        return ret;
    }

    static const httpd_uri_t uri_root = {
        .uri = "/", .method = HTTP_GET, .handler = root_get_handler
    };
    static const httpd_uri_t uri_status = {
        .uri = "/api/status", .method = HTTP_GET, .handler = status_get_handler
    };
    static const httpd_uri_t uri_i2c_scan = {
        .uri = "/api/i2c_scan", .method = HTTP_GET, .handler = i2c_scan_get_handler
    };
    static const httpd_uri_t uri_clk = {
        .uri = "/api/clk", .method = HTTP_POST, .handler = clk_post_handler
    };
    static const httpd_uri_t uri_reset = {
        .uri = "/api/reset", .method = HTTP_POST, .handler = reset_post_handler
    };
    static const httpd_uri_t uri_calc = {
        .uri = "/api/calc", .method = HTTP_POST, .handler = calc_post_handler
    };
    static const httpd_uri_t uri_xtal = {
        .uri = "/api/xtal", .method = HTTP_POST, .handler = xtal_post_handler
    };
    static const httpd_uri_t uri_regs = {
        .uri = "/api/regs", .method = HTTP_GET, .handler = regs_get_handler
    };

    httpd_register_uri_handler(server, &uri_root);
    httpd_register_uri_handler(server, &uri_status);
    httpd_register_uri_handler(server, &uri_i2c_scan);
    httpd_register_uri_handler(server, &uri_regs);
    httpd_register_uri_handler(server, &uri_clk);
    httpd_register_uri_handler(server, &uri_reset);
    httpd_register_uri_handler(server, &uri_calc);
    httpd_register_uri_handler(server, &uri_xtal);

    static const httpd_uri_t uri_cal_post = {
        .uri = "/api/calibrate", .method = HTTP_POST, .handler = cal_post_handler
    };
    static const httpd_uri_t uri_cal_get = {
        .uri = "/api/calibrate", .method = HTTP_GET, .handler = cal_get_handler
    };
    static const httpd_uri_t uri_cal_delete = {
        .uri = "/api/calibrate", .method = HTTP_DELETE, .handler = cal_delete_handler
    };
    httpd_register_uri_handler(server, &uri_cal_post);
    httpd_register_uri_handler(server, &uri_cal_get);
    httpd_register_uri_handler(server, &uri_cal_delete);

    ESP_LOGI(TAG, "HTTP server started on port %d", config.server_port);
    return ESP_OK;
}
