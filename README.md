# SDG 9: Edge AI Predictive Maintenance Node for Defense SMEs

An air-gapped, zero-cloud predictive maintenance prototype built on the **ESP32-C3 Super Mini** to prevent unplanned equipment downtime in Tier-2/Tier-3 defense manufacturing SMEs.

## Features
- **5-Second Auto-Calibration:** Learns normal vibration (`g`) and current (`A`) baselines on startup.
- **Two-Tier Local Protection Loop:**
  - **Tier 1 (Warning):** OLED alert, intermittent buzzer chirp, and local Wi-Fi dashboard warning.
  - **Tier 2 (Critical Cutoff):** Trips the 5V relay to cut power to the 12V DC motor and latches a continuous alarm.
- **Air-Gapped Wi-Fi Dashboard:** Connect to `Defense_SME_EdgeAI` (password: `sdg9project`) and open `http://192.168.4.1` with zero internet required.
- **Live Serial Plotter:** Streams CSV telemetry at `115200` baud.

## Hardware Wiring (ESP32-C3 Super Mini)

| Component | Pin | ESP32-C3 Pin | Notes |
| :--- | :--- | :--- | :--- |
| MPU6050 | `SDA` / `SCL` | `GPIO 6` / `GPIO 7` | Shared I2C bus (`3V3` / `GND`) |
| 0.96" OLED (SSD1306) | `SDA` / `SCL` | `GPIO 6` / `GPIO 7` | Parallel with MPU6050 (`3V3` / `GND`) |
| DS18B20 | `DQ` | `GPIO 4` | 4.7 kΩ pull-up resistor to `3V3` |
| ACS712 | `OUT` | `GPIO 0` | 1 kΩ + 2 kΩ voltage divider (`5V` / `GND`) |
| 5V Relay Module | `IN` | `GPIO 3` | Cuts `+12V` motor loop via `COM`/`NO` |
| 3-Pin Buzzer | `S` / middle / `-` | `GPIO 10` / `3V3` / `GND` | Warning chirp & cutoff alarm |
| Fault Reset | Onboard `BOOT` | `GPIO 9` | Built-in button |

### 12V DC Motor Loop (Isolated Side)
`12V (+)` → Relay `COM` → Relay `NO` → ACS712 `IP+` → ACS712 `IP-` → Motor `(+)` → Motor `(-)` → `12V (-)`
