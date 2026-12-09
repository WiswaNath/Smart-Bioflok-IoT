# Smart Biofloc — IoT Water Circulation Control System (FSM–Hysteresis)

An ESP32-based automated water quality monitoring and circulation control firmware designed for **Biofloc Nile Tilapia (*Oreochromis niloticus*) aquaculture ponds**. Developed and field-validated over a 91-day continuous trial at the **Living Lab aquaculture facility** as part of an undergraduate Computer Science thesis.

---

## System Overview

Biofloc aquaculture requires strict water quality stability—especially pH, Total Dissolved Solids (TDS), temperature, and pond water level—to sustain beneficial microbial flocs and prevent fish mortality. This firmware implements a deterministic **4-state Finite State Machine (FSM) combined with Hysteresis thresholds**, proportional servo-actuated ball valves, digital signal filtering, and bidirectional **MQTT telemetry** to automate water drainage and fresh water refilling while preventing actuator oscillation.

---

## Key Engineering Features

- **Deterministic FSM–Hysteresis Controller:** Operates across four states (`STANDBY`, `DRAIN`, `REFILL`, and `FAIL_SAFE`) with dual-threshold hysteresis bands to prevent rapid valve chattering.
- **Proportional Valve Opening:** Dynamically adjusts drain valve angles (`45°` for pH anomalies, `60°` for high TDS, `90°` for excess water level) based on the active trigger parameter.
- **Digital Signal Filtering & Calibration:**
  - **15-Sample Median & Trimmed-Mean Filter** for analog pH and TDS readings via a 16-bit `ADS1115` external ADC.
  - **2-Point Linear Calibration** for pH (`pH 7.00` & `pH 9.18`) and **Temperature-Compensated Piecewise Calibration** for TDS.
  - **3-Strike Sensor Debounce** to prevent false `NAN` alarms from transient electrical noise.
- **Servo Thermal Protection:** Automatically cuts PWM holding torque (`writeMicroseconds(0)`) 2 seconds after reaching target valve angles, preventing servo motor overheating during prolonged pond operation.
- **Multi-Layer Fail-Safe Mechanisms:** Enforces a 30-minute maximum process timeout (`FSM_TIMEOUT_MS`), a daily cap of 5 drain cycles (`MAX_DRAIN_CYCLES`), low-water drain interlocks, and automatic transition to `FAIL_SAFE` upon persistent sensor failure.
- **Bidirectional MQTT & Serial Simulation:** Streams JSON telemetry and state-transition alerts (`livinglab/stream`), accepts remote auto/manual commands (`livinglab/cmd`), and supports Serial sensor spoofing (`PH:`, `TDS:`, `WL:`) for bench testing.

---

## Control Logic & Hysteresis Thresholds

| Parameter | Trigger Condition (Activate) | Normal Target (Deactivate) | Control Action |
| :--- | :--- | :--- | :--- |
| **pH Level** | `pH <= 6.5` or `pH >= 9.0` | `7.25 <= pH <= 8.5` | `DRAIN` (Valve `45°`) |
| **TDS** | `TDS >= 700 ppm` | `TDS <= 650 ppm` | `DRAIN` (Valve `60°`) |
| **Water Level (High)** | `WL >= 80 cm` | `WL <= 75 cm` | `DRAIN` (Valve `90°`) |
| **Water Level (Low)** | `WL <= 70 cm` (for `> 15s`) | `WL >= 75 cm` | `REFILL` (Valve `90°`) |

---

## Hardware Pinout & Components

| Component | Interface / Pin | Function |
| :--- | :--- | :--- |
| **ESP32 DevKit** | Main MCU | Core controller, WiFi, MQTT client, and FSM engine |
| **ADS1115 (16-Bit ADC)** | I2C (`GPIO 21` SDA, `GPIO 22` SCL) | High-precision analog conversion (`A0`: pH, `A1`: TDS) |
| **LCD 16x2 I2C** | I2C (`0x27`) | Rotating local display for sensor metrics, FSM state & NTP time |
| **DS18B20** | OneWire (`GPIO 4`) | Waterproof pond temperature sensing & TDS compensation |
| **JSN-SR04T** | `GPIO 12` (TRIG), `GPIO 13` (ECHO) | Waterproof ultrasonic water level measurement (Tank height: `98.5 cm`) |
| **YF-S201** | Interrupt (`GPIO 14`) | Water flow rate (`L/min`) and refill volume (`L`) calculation |
| **Servo Refill Actuator** | PWM (`GPIO 18`) | Controls fresh water intake valve (`175°` closed / `88°` open) |
| **Servo Drain Actuator** | PWM (`GPIO 19`) | Controls pond drainage valve (`175°` closed / `88°` open) |

---

## Required Arduino Libraries

Install the following libraries via the Arduino IDE Library Manager before compiling:
- `Adafruit ADS1X15`
- `LiquidCrystal I2C`
- `OneWire` & `DallasTemperature`
- `ESP32Servo`
- `PubSubClient`
- `ArduinoJson`

---

## Getting Started

1. Open `smart_biofloc_fsm.ino` in **Arduino IDE** (with ESP32 board support installed).
2. Update your network and MQTT broker credentials at the top of the sketch:

       const char* ssid = "YOUR_WIFI_SSID";
       const char* password = "YOUR_WIFI_PASSWORD";
       const char* mqtt_server = "YOUR_MQTT_BROKER_IP";

3. Select your ESP32 board and COM port, then click **Upload**.
4. Open the **Serial Monitor** at `115200 baud` to view live sensor diagnostics or run bench simulations (`PH:9.2`, `TDS:750`, `WL:68`, `RESET`).
