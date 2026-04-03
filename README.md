# Si5351 Clock Generator — ESP32-P4-NANO

ESP-IDF component and web-based control interface for the Si5351A clock generator, designed for the Waveshare ESP32-P4-NANO board with IP101 Ethernet PHY.

## Features

### Si5351 Driver (`components/si5351/`)
- Full Si5351A driver (3 clock outputs) based on [Etherkit/Si5351Arduino](https://github.com/etherkit/Si5351Arduino) and AN619
- Proper PLL/Multisynth/R-divider calculation with integer-optimized VCO selection
- Auto-selects highest integer PLL multiplier for the crystal frequency (eliminates fractional PLL error)
- Near-integer MS divider rounding (avoids sigma-delta jitter for near-integer ratios)
- Frequency range: 32.768 kHz — 160 MHz
- Per-output: drive strength (2/4/6/8 mA), phase offset, invert, PLL source selection
- Read-modify-write register access (preserves existing bits per reference implementation)
- Glitch-free PLL nudge API for drift compensation

### Web Control UI
- Dark-themed responsive single-page app served over Ethernet
- Per-clock controls: frequency, PLL source, drive strength, phase, invert, enable/disable
- Frequency presets: Common, I2S, Video, Radio, MCU/Bus categories
- Live frequency counter display with min/max/avg/P90/stddev statistics and real-time graph
- PPM error display (color-coded: green < 2 ppm, orange < 20 ppm, red > 20 ppm)
- Crystal configuration: frequency selector + load capacitance (6/8/10 pF)
- Auto-calibration with progress display
- Register dump for debugging
- I2C bus scanner with device identification

### Frequency Counter
- Hardware pulse counting via ESP32-P4 PCNT peripheral
- No glitch filter — supports up to 40+ MHz input
- Overflow tracking with atomic ISR-safe snapshots (no lost counts)
- 100 ms gate time, 10 updates/second
- All timing-critical code in IRAM, variables in DRAM

### Crystal Auto-Calibration
- Self-tuning: measures CLK0 output via frequency counter (wire CLK0 → GPIO23)
- Three-phase: coarse (ratio), fine (re-measure), surgical (binary search ±500 Hz)
- Achieves ~1 ppm accuracy against the frequency counter resolution
- Persistent: stores calibrated crystal frequency in NVS flash
- One-button operation from the web UI

### Drift Compensation
- Background PI controller monitors frequency counter and nudges PLL fractional divider
- Compensates crystal thermal drift over minutes/hours
- Very conservative: 10s loop, 5 ppm dead zone, heavy IIR smoothing (τ ≈ 100s)
- Resets automatically on frequency change
- PPM statistics logging (min/max/avg/stddev/percentiles) every 60s

### Ethernet
- IP101 PHY via RMII on ESP32-P4-NANO
- DHCP with auto-connect
- Hardware PHY reset via GPIO51

## Hardware

### Board
Waveshare ESP32-P4-NANO with ESP32-P4 rev 1.x

### Si5351 Connection
| Signal | GPIO |
|--------|------|
| SDA    | 7    |
| SCL    | 8    |
| I2C Address | 0x60 (default) |

### Frequency Counter Input
| Signal | GPIO |
|--------|------|
| CLK input | 23 |

Wire Si5351 CLK0 output to GPIO23 for auto-calibration and frequency monitoring.

### Ethernet (IP101 RMII)
| Signal   | GPIO |
|----------|------|
| TXD0     | 34   |
| TXD1     | 35   |
| RXD0     | 30   |
| RXD1     | 29   |
| TX_EN    | 49   |
| CRS_DV   | 28   |
| REF_CLK  | 50   |
| MDC      | 31   |
| MDIO     | 52   |
| RESET    | 51   |

## Building

Requires ESP-IDF v5.5.

```bash
# Set target
idf.py set-target esp32p4

# Build
idf.py build

# Flash
idf.py -p /dev/ttyUSBx flash monitor
```

## Configuration

Key settings in `sdkconfig.defaults`:
- `CONFIG_ESP32P4_SELECTS_REV_LESS_V3=y` — Support ESP32-P4 rev 1.x silicon
- `CONFIG_ESP32P4_REV_MIN_100=y` — Minimum rev 1.0
- `CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_360=y` — Max CPU frequency for rev <3.0
- `CONFIG_FREERTOS_HZ=1000` — 1 kHz tick for precise timing

## REST API

| Endpoint | Method | Description |
|----------|--------|-------------|
| `/` | GET | Web UI |
| `/api/status` | GET | Device status, clock configs, freq counter, drift comp |
| `/api/clk` | POST | Set frequency/enable/drive/invert/phase |
| `/api/calc` | POST | Dry-run frequency calculation |
| `/api/reset` | POST | PLL soft reset |
| `/api/xtal` | POST | Set crystal frequency and/or load capacitance |
| `/api/regs` | GET | Register dump (decoded) |
| `/api/i2c_scan` | GET | Scan I2C bus |
| `/api/calibrate` | POST | Start auto-calibration |
| `/api/calibrate` | GET | Calibration status |
| `/api/calibrate` | DELETE | Erase calibration from NVS |

## Project Structure

```
├── CMakeLists.txt
├── sdkconfig.defaults
├── components/
│   └── si5351/
│       ├── include/si5351.h      # Driver API
│       └── si5351.c              # Driver implementation
└── main/
    ├── main.c                    # Application entry point
    ├── web_server.c/h            # HTTP server + REST API
    ├── eth_init.c/h              # Ethernet (IP101 RMII)
    ├── freq_counter.c/h          # PCNT frequency counter
    ├── calibrate.c/h             # Crystal auto-calibration
    ├── drift_comp.c/h            # Background drift compensation
    └── index.html                # Embedded web UI
```

## Acknowledgments

- Si5351 register programming based on [Etherkit Si5351Arduino](https://github.com/etherkit/Si5351Arduino) and [pu2clr/SI5351](https://github.com/pu2clr/SI5351)
- Frequency counter overflow approach inspired by [eletrogate](https://blog.eletrogate.com/esp32-frequencimetro-de-precisao/)
- Drift compensation PI loop concepts from Lars GPSDO design

## License

MIT
