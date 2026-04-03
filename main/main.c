/**
 * @file main.c
 * @brief Si5351 clock generator web control — ESP32-P4-NANO example
 *
 * I2C:  SDA=GPIO7, SCL=GPIO8 (board reserved I2C bus)
 * ETH:  IP101 via RMII (see eth_init.c for pin map)
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "driver/i2c_master.h"

#include "si5351.h"
#include "eth_init.h"
#include "web_server.h"
#include "freq_counter.h"
#include "calibrate.h"
#include "drift_comp.h"

static const char *TAG = "main";

/* I2C pins (ESP32-P4-NANO reserved I2C bus) */
#define I2C_SDA_GPIO    7
#define I2C_SCL_GPIO    8
#define FREQ_CNT_GPIO   23  /* ADC1_CH7, left header */
#define I2C_FREQ_HZ     400000

static si5351_dev_t s_si5351;

/**
 * @brief Scan the I2C bus and log all responding addresses.
 * @return Number of devices found.
 */
static int i2c_scan(i2c_master_bus_handle_t bus)
{
    int found = 0;
    ESP_LOGI(TAG, "---- I2C bus scan (SDA=%d SCL=%d) ----", I2C_SDA_GPIO, I2C_SCL_GPIO);
    ESP_LOGI(TAG, "     0  1  2  3  4  5  6  7  8  9  A  B  C  D  E  F");

    for (int row = 0; row < 8; row++) {
        char line[64];
        int pos = snprintf(line, sizeof(line), "%02X: ", row << 4);

        for (int col = 0; col < 16; col++) {
            uint8_t addr = (row << 4) | col;

            /* Skip reserved addresses (0x00-0x07, 0x78-0x7F) */
            if (addr < 0x08 || addr > 0x77) {
                pos += snprintf(line + pos, sizeof(line) - pos, " . ");
                continue;
            }

            esp_err_t ret = i2c_master_probe(bus, addr, 50);
            if (ret == ESP_OK) {
                pos += snprintf(line + pos, sizeof(line) - pos, "%02X ", addr);
                found++;
                ESP_LOGI(TAG, "  -> Device found at 0x%02X%s", addr,
                         addr == 0x60 ? " (Si5351 default)" :
                         addr == 0x61 ? " (Si5351 alt)" : "");
            } else {
                pos += snprintf(line + pos, sizeof(line) - pos, "-- ");
            }
        }
        ESP_LOGI(TAG, "%s", line);
    }

    ESP_LOGI(TAG, "---- Scan complete: %d device(s) found ----", found);
    return found;
}

void app_main(void)
{
    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, "  Si5351 Web Control — ESP32-P4-NANO");
    ESP_LOGI(TAG, "========================================");

    /* NVS (required by some components) */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    /* Event loop */
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    /* Netif init */
    ESP_ERROR_CHECK(esp_netif_init());

    /* ---- I2C master bus ---- */
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t i2c_bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &i2c_bus));
    ESP_LOGI(TAG, "I2C bus initialised (SDA=%d, SCL=%d)", I2C_SDA_GPIO, I2C_SCL_GPIO);

    /* ---- I2C bus scan ---- */
    int devices = i2c_scan(i2c_bus);

    /* ---- Si5351 probe + init ---- */
    bool si5351_present = false;
    uint8_t si5351_addr = SI5351_I2C_ADDR_DEFAULT;

    /* Try default address first, then alternate */
    if (i2c_master_probe(i2c_bus, SI5351_I2C_ADDR_DEFAULT, 50) == ESP_OK) {
        si5351_addr = SI5351_I2C_ADDR_DEFAULT;
        si5351_present = true;
        ESP_LOGI(TAG, "Si5351 detected at 0x%02X", si5351_addr);
    } else if (i2c_master_probe(i2c_bus, SI5351_I2C_ADDR_ALT, 50) == ESP_OK) {
        si5351_addr = SI5351_I2C_ADDR_ALT;
        si5351_present = true;
        ESP_LOGI(TAG, "Si5351 detected at 0x%02X (alternate)", si5351_addr);
    } else {
        ESP_LOGW(TAG, "Si5351 NOT found on I2C bus (checked 0x60, 0x61)");
        if (devices == 0) {
            ESP_LOGW(TAG, "No I2C devices at all — check wiring / pull-ups");
        }
    }

    if (si5351_present) {
        /* Load calibrated xtal freq from NVS, fallback to 12 MHz */
        uint32_t xtal_hz = 12000000;
        if (cal_load_from_nvs(&xtal_hz) == ESP_OK) {
            ESP_LOGI(TAG, "Loaded calibrated XTAL from NVS: %lu Hz",
                     (unsigned long)xtal_hz);
        } else {
            ESP_LOGI(TAG, "No calibration in NVS, using default %lu Hz",
                     (unsigned long)xtal_hz);
        }

        ret = si5351_init(&s_si5351, i2c_bus, si5351_addr,
                          xtal_hz, SI5351_XTAL_LOAD_10PF);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Si5351 init failed: %s", esp_err_to_name(ret));
            si5351_present = false;
        }
    }

    if (!si5351_present) {
        ESP_LOGW(TAG, "Continuing without Si5351 — web UI will show device absent");
    }

    /* ---- Ethernet ---- */
    ret = eth_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Ethernet init failed: %s", esp_err_to_name(ret));
    }

    /* ---- Frequency counter on GPIO23 ---- */
    freq_counter_init(FREQ_CNT_GPIO, 100);  /* 100ms gate = 10 updates/sec */

    /* ---- Drift compensation (background PI loop) ---- */
    if (si5351_present) {
        drift_comp_start(&s_si5351);
    }

    /* ---- Web server ---- */
    ESP_ERROR_CHECK(web_server_start(&s_si5351, i2c_bus, si5351_present));

    char ip[20];
    if (eth_get_ip_str(ip, sizeof(ip))) {
        ESP_LOGI(TAG, "Web UI available at http://%s/", ip);
    }

    /* Main loop — periodic status check */
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(10000));

        if (si5351_present) {
            uint8_t status;
            if (si5351_get_status(&s_si5351, &status) == ESP_OK) {
                if (status & 0x80) ESP_LOGW(TAG, "SYS_INIT asserted");
                if (status & 0x20) ESP_LOGW(TAG, "PLL A loss of lock");
                if (status & 0x40) ESP_LOGW(TAG, "PLL B loss of lock");
                /* Note: bit 4 (LOS) is CLKIN loss — always set on Si5351A
                   since it has no CLKIN input.  Not a real error. */
            }
        }
    }
}
