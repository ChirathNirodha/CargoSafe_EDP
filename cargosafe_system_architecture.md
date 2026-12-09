# CargoSafe IoT Gateway: System Architecture & Technical Specifications

This document provides a comprehensive, high-fidelity breakdown of the architecture, multitasking task scheduling, threshold evaluation engines, state management logic, hardware peripherals, and communications flow implemented in the CargoSafe IoT Gateway firmware.

---

## 1. System Overview & Hardware Layout

The CargoSafe Gateway is a safety-critical tracking device designed to monitor environmental and structural conditions of cargo during transport. The core controller is an **ESP32-S3 Dual-Core microcontroller** running **FreeRTOS** to coordinate several hardware peripherals.

### 1.1 Hardware Components
* **Environmental Sensor (SHT30-D)**: Measures temperature and relative humidity. Communicates via the shared I2C bus and provides a hardware interrupt line to wake the ESP32 from deep sleep on threshold violations.
* **3-Axis Accelerometer (ADXL345)**: Detects physical shock (single tap), free-fall, vibration (using software RMS calculations), and tilt angle relative to gravity. Communicates via I2C and uses two hardware interrupt lines mapped to GPIOs.
* **OLED Display (SSD1306)**: Provides local visual feedback of sensor data, connection status, signal strength, and active system alerts. Communicates via I2C.
* **SD Card Reader**: Logs telemetry locally in a comma-separated value (CSV) format. Communicates via the SPI bus.
* **Cellular & GNSS Module (A7670SA)**: Multi-mode LTE CAT1 module with integrated GNSS. Manages network registration, parses GPS coordinates, falls back to GSM cell tower triangulation (LBS), syncs network clock (NITZ), and uploads JSON-formatted data to a web server via UART.
* **User Push Button**: Multi-purpose button used to wake the screen from the screen saver, trigger manual display wake-up, or initiate manual system power shutdown (long-press).
* **Status LED**: Visual heartbeat indicator to show system activity.

### 1.2 Physical GPIO Pin Mapping

The physical ESP32-S3 pins are configured in [config.h](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/include/config.h) as follows:

| Peripheral / Interface | Pin Name | ESP32-S3 GPIO | Direction / Mode | Details |
|---|---|---|---|---|
| **I2C Bus** | `I2C_SDA_PIN` | GPIO 8 | Bidirectional | Shared SDA line (SHT30, ADXL345, OLED) |
| | `I2C_SCL_PIN` | GPIO 9 | Output | Shared SCL clock line |
| **SPI Bus (SD Card)** | `SPI_CS_PIN` | GPIO 10 | Output | SPI chip select line |
| | `SPI_MOSI_PIN` | GPIO 11 | Output | SPI Master Out Slave In |
| | `SPI_SCK_PIN` | GPIO 12 | Output | SPI serial clock |
| | `SPI_MISO_PIN` | GPIO 13 | Input | SPI Master In Slave Out |
| **Cellular (A7670SA)** | `GSM_PWRKEY_PIN`| GPIO 7 | Output | MOSFET gate control for modem power toggling |
| | `GSM_TX_PIN` | GPIO 15 | Input | UART1 RX (connected to A7670SA TX) |
| | `GSM_RX_PIN` | GPIO 16 | Output | UART1 TX (connected to A7670SA RX) |
| | `GSM_SLEEP_PIN` | GPIO 14 | Output | DTR hardware line for cellular sleep control |
| **GNSS Module** | `GNSS_RX_PIN` | GPIO 18 | Output | Connected to A7670SA GNSS RX |
| | `GNSS_TX_PIN` | GPIO 17 | Input | Connected to A7670SA GNSS TX |
| **Interrupts / Buttons**| `SHT_ALERT_PIN` | GPIO 6 | Input (RTC) | Hardware alert signal from SHT30-D |
| | `ADXL_INT1_PIN` | GPIO 4 | Input (RTC) | Interrupt 1 from ADXL345 (Shock/Freefall) |
| | `ADXL_INT2_PIN` | GPIO 5 | Input | Interrupt 2 from ADXL345 (Optional route) |
| | `PUSH_BUTTON_PIN`| GPIO 21 | Input (RTC) | Active LOW push button |
| **User Indicators** | `LED_PIN` | GPIO 48 | Output | Heartbeat & system status indicator LED |

---

## 2. Hybrid Execution Architecture (FSM vs. Multitasking)

The device operates on a **hybrid firmware architecture** designed to balance extreme low-power sleep efficiency with high-frequency real-time sampling and cellular communications. The behavior changes dynamically based on the configured profile mode:

```mermaid
graph TD
    A[ESP32 Power On / Reset] --> B[doInit In StateManager]
    B --> C{Profile Mode?}
    
    C -->|MODE_LARGE_INTERVAL| D[FSM: Sequential Run-to-Sleep]
    C -->|MODE_CONTINUOUS| E[FreeRTOS: Multitasking Active Monitor]
    
    %% FSM Execution
    subgraph Profile A: FSM Run-to-Sleep
        D --> D1[doPoll: Sample environmental & motion sensors]
        D1 --> D2[doLog: Write data to SD Card CSV]
        D2 --> D3[doCommunicate: Turn on GSM, sync time, get GPS, post JSON]
        D3 --> D4[doSleep: Configure EXT1/EXT0/Timer wakeups, enter deep sleep]
        D4 -->|Wakeup Event| A
    end
    
    %% Multitasking Execution
    subgraph Profile B: RTOS Multitasking
        E --> E1[Create Mutexes, Queue, & Alarm Semaphore]
        E1 --> E2[Spawn 4 Tasks on Core 0 & Core 1]
        
        E2 --> T1[vSensorSamplingTask - Core 1, Pri 3]
        E2 --> T2[vDataLoggingTask - Core 1, Pri 2]
        E2 --> T3[vCellularTelemetryTask - Core 0, Pri 2]
        E2 --> T4[vUserInterfaceTask - Core 0, Pri 1]
    end
```

### Profile A: Sequential Run-to-Sleep (Large Interval Mode)
When `config.mode = SystemMode::MODE_LARGE_INTERVAL` (designed for long logging intervals, e.g. $\ge 1\text{ minute}$):
1. **Boot**: The system wakes up or boots. It runs a single sequential run-through of the legacy finite state machine (FSM) methods inside [StateManager.cpp](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/src/StateManager.cpp): [doInit](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/src/StateManager.cpp#L191) $\rightarrow$ [doPoll](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/src/StateManager.cpp#L318) $\rightarrow$ [doLog](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/src/StateManager.cpp#L405) $\rightarrow$ [doCommunicate](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/src/StateManager.cpp#L419) $\rightarrow$ [doSleep](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/src/StateManager.cpp#L535).
2. **Deep Sleep**: The device configures the real-time clock (RTC) wakeup controllers and enters deep sleep immediately, turning off the CPU cores, RAM (except RTC fast/slow memory), and flash, maximizing battery life. No concurrent background tasks are spawned.

### Profile B: Multitasking Active Monitor (Continuous Mode)
When `config.mode = SystemMode::MODE_CONTINUOUS` (designed for high-frequency tracking and instant response to motion/environmental alarms):
1. **Startup**: The legacy sequential FSM logic is bypassed in [begin](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/src/StateManager.cpp#L123) after initialization.
2. **Task Spawning**: The system registers four concurrent FreeRTOS tasks distributed across the dual cores of the ESP32-S3 CPU.
3. **Execution**: The main CPU loop in [main.cpp](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/src/main.cpp) remains idle except for toggling a heartbeat LED, letting FreeRTOS manage scheduling and resource locks.

---

## 3. Core Task Multitasking Design (FreeRTOS)

To ensure real-time alert responsiveness and prevent blocking I/O (such as cellular registration and network retries) from stalling sensor sampling, the multitasking architecture separates concerns into tasks with designated priorities and core affinity:

```
                      ┌──────────────────────────────────────────┐
                      │             ESP32-S3 CPU Cores           │
                      └────────────────────┬─────────────────────┘
                                           │
                ┌──────────────────────────┴──────────────────────────┐
                ▼ (Core 0 - Communications & UI)                      ▼ (Core 1 - Real-Time Sensors)
     ┌───────────────────────────────────────┐             ┌───────────────────────────────────────┐
     │ vCellularTelemetryTask [Priority 2]   │             │ vSensorSamplingTask [Priority 3]      │
     │  - Network Registration & CSQ Caching │             │  - Reads Temperature & Humidity       │
     │  - GNSS Location Queries              │             │  - Reads Acceleration & Vibration     │
     │  - HTTP JSON Payloads                 │             │  - Calculates Tilt Vector & Checks    │
     └──────────────────┬────────────────────┘             └──────────────────┬────────────────────┘
                        │                                                     │
     ┌──────────────────▼────────────────────┐                                │ Sends Struct via
     │ vUserInterfaceTask [Priority 1]       │                                │ Telemetry Queue
     │  - Push Button Polling (GPIO 21)      │                                ▼
     │  - OLED Page Rendering                │             ┌───────────────────────────────────────┐
     │  - Screen Saver Idle Timeout (30s)    │             │ vDataLoggingTask [Priority 2]         │
     └───────────────────────────────────────┘             │  - Receives Telemetry via Queue       │
                                                           │  - Appends to local SD CSV log (SPI)  │
                                                           └───────────────────────────────────────┘
```

### 1. `vSensorSamplingTask` (Core 1, Priority 3 - High)
* **Frequency**: Runs periodically every `samplingIntervalMs` (e.g., 2000ms normal / 500ms alert).
* **Role**: It secures the physical I2C bus lock `xI2CMutex`, fetches environmental samples from the SHT30-D, and acceleration data from the ADXL345. It computes tilt angle and vibration RMS values.
* **Notification**: It packages the telemetry parameters into a [TelemetryData](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/include/StateManager.h#L32) struct and pushes it to `xTelemetryQueue` (with `xTicksToWait = 0` to prevent sensor blockages). If a violation threshold is detected, it signals `xAlertSemaphore` to trigger an immediate server upload.

### 2. `vDataLoggingTask` (Core 1, Priority 2 - Medium)
* **Frequency**: Event-driven (Blocks on `xTelemetryQueue` using `portMAX_DELAY`).
* **Role**: Stays suspended at 0% CPU until a telemetry struct is pushed into `xTelemetryQueue`. Upon waking, it reads the latest cached GPS coordinates in a thread-safe manner and appends the CSV data row to the SD Card over the SPI bus.

### 3. `vCellularTelemetryTask` (Core 0, Priority 2 - Medium)
* **Frequency**: Timed Timeout OR Emergency Semaphore.
* **Role**: Blocks on `xSemaphoreTake(xAlertSemaphore, uploadIntervalMs)`.
  * **Emergency wake**: If `xAlertSemaphore` is given (emergency alert), it wakes up **instantly**.
  * **Periodic wake**: If no alert occurs, it times out (periodic upload).
  It powers on the A7670SA modem and GNSS transceivers (if asleep or powered off), verifies cellular network registration, retrieves GNSS location, syncs system time, and uploads the JSON payload via HTTP POST. It then executes the designated power-saving strategy (fully power off, low-power sleep, or keep active) based on the configured intervals.

### 4. `vUserInterfaceTask` (Core 0, Priority 1 - Low)
* **Frequency**: Polls every 100ms.
* **Role**: Polls the physical push button (GPIO 21). If held for $\ge 3\text{ seconds}$, it invokes `enterPowerOffMode()`. Otherwise, it handles screen savers (blanking the OLED display after 30 seconds of inactivity). If an alert is active, it wakes up the screen immediately. It refreshes the OLED pages every 1 second under the protection of `xI2CMutex` using cached network data to avoid UART blocks.

---

## 4. Synchronization & Thread Safety

To prevent I/O conflicts and memory corruption across asynchronous cores, the system uses five synchronization primitives:

1. **`xI2CMutex` (I2C Bus Lock)**: Protects the shared physical I2C bus (SDA/SCL on GPIOs 8/9). The bus is shared by the SHT30-D, ADXL345, and the SSD1306 OLED display. Every read/write operation is wrapped inside `xSemaphoreTake(xI2CMutex)` to prevent core collisions.
2. **`xGPSMutex` (Coordinates Lock)**: Protects the global GPS coordinate string variables `lat` and `lon`. Core 0 (Cellular Task) writes coordinates, while Core 1 (Data Logging Task) reads them. Access is protected by the thread-safe functions `readGPSThreadSafe()` and `writeGPSThreadSafe()`.
3. **`xTelemetryQueue` (FIFO Queue)**: Safely passes sensor structures from the high-priority sampler task on Core 1 to the data logging task on Core 1. It acts as an asynchronous buffer to ensure writing to the SPI SD Card does not block the sensor sampling loop. To prevent heap corruption and use-after-free pointer corruption, the timestamp parameter inside [TelemetryData](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/include/StateManager.h#L32) is stored as a fixed-size `char[25]` array instead of an Arduino `String` object, ensuring the queue performs a complete self-contained binary copy.
4. **`xAlertSemaphore` (Inter-Core Notification)**: A binary semaphore used to wake the cellular upload task on Core 0 immediately when a crash, thermal limit violation, or tilt threshold is caught on Core 1.
5. **AT Serial Cache**: The cellular task caches connection parameters (`netConnected` and `signalStrength`) in memory, protecting the physical UART (`Serial1`) from access conflicts by other threads.

---

## 5. Peripherals, Drivers, and Internal Algorithms

### 5.1 Environmental Sensor: SHT30-D
* **Initialization**: Inside [SHT30D_Manager.cpp](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/src/SHT30D_Manager.cpp), [sht30_init](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/src/SHT30D_Manager.cpp#L12) configures GPIO 6 as an input pin. It starts the SHT30-D in periodic mode at 10Hz with high repeatability (`periodicStart`).
* **Hardware Alert Thresholds**: Writes hardware limits to the sensor registers.
  * High-limit set: $37.0^\circ\text{C}$ / $85.0\%\text{ RH}$
  * High-limit clear: $35.0^\circ\text{C}$ / $80.0\%\text{ RH}$
  * Low-limit set: $29.0^\circ\text{C}$ / $65.0\%\text{ RH}$
  * Low-limit clear: $31.0^\circ\text{C}$ / $70.0\%\text{ RH}$
* **Alert Resolution**: If a hardware alarm triggers, the SHT30-D latches the physical `ALERT` pin (GPIO 6) HIGH. To clear the latch and prevent interrupt bootloops, the state machine calls `sht30_clear_alerts()` which sends the clear status command (`clearAll`) and a break command (`sht30_soft_reset()`) before entering sleep.

### 5.2 Accelerometer: ADXL345
* **Initialization**: The sensor is configured for Full-Resolution mode, +/-16g range (`0x0B`). The output data rate (ODR) is configured to 100Hz in low-power mode (`0x1A`). 
* **Hardware Interrupt Config**: Single-tap (shock) parameters are set with a threshold of $3.0\text{ g}$ (`threshTap`) and duration of $16\text{ ms}$ (`durTap`). Free-fall parameters are set with a threshold of $0.35\text{ g}$ (`threshFF`) and time of $150\text{ ms}$ (`timeFF`). Interrupts are enabled and routed to `INT1` (GPIO 4).
* **Vibration Analysis Algorithm**: Implemented in software by sampling the sensor 15 times at 5ms intervals. It calculates the Root Mean Square (RMS) deviation of the combined acceleration vector to isolate dynamic AC acceleration components from static Earth gravity:
  $$\text{Mean Magnitude } (\mu) = \frac{1}{N} \sum_{i=1}^{N} \sqrt{x_i^2 + y_i^2 + z_i^2}$$
  $$\text{Vibration RMS} = \sqrt{\frac{1}{N} \sum_{i=1}^{N} (\sqrt{x_i^2 + y_i^2 + z_i^2} - \mu)^2}$$
* **Tilt Vector Algorithm**: The tilt deviation relative to gravity is computed mathematically on every sample:
  $$\theta_{raw} = \arccos\left(\frac{z}{\sqrt{x^2 + y^2 + z^2}}\right) \times \frac{180}{\pi}$$
  To zero the resting baseline tilt offset (e.g., due to mounting angles), a static offset `TILT_OFFSET` (defined in [config.h](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/include/config.h)) is subtracted:
  $$\theta = \max(0.0, \theta_{raw} - \text{TILT\_OFFSET})$$
  If $\theta > \text{tiltThreshold}$ (configured to $20.0^\circ$), the `ALERT_TILT` alarm flag is active.

### 5.3 Cellular & GNSS: A7670SA
* **Robust Power-On Sequence**: Implemented in [A7670SA_Manager.cpp](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/src/A7670SA_Manager.cpp). It pulls the cellular sleep pin (DTR) LOW to wake the UART. It then tests responsiveness by sending `AT` commands. If unresponsive for 5 seconds, it toggles the `PWRKEY` pin with a 1-second pulse to power cycle the modem.
* **Network & GPRS Configuration**: Configures GPRS network profiles using the APN configured in [config.h](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/include/config.h) (`AT+CGDCONT=1,"IP","mobitel"`). It queries registration status using `AT+CREG?` and `AT+CEREG?` to handle circuit-switched and LTE packet domains.
* **Location Fix Fallback Logic**:
  1. **Primary GNSS Fix**: Powers on GNSS (`AT+CGNSSPWR=1`) and queries positioning coordinates using `AT+CGNSSINFO`. It parses standard NMEA latitude and longitude sentences and converts them to decimal degrees, validating the fix type (requires prefix `2` for 2D or `3` for 3D fix).
  2. **Secondary Cell-Tower Triangulation**: If GNSS lacks a line-of-sight satellite fix, the driver falls back to Location-Based Services (LBS) via `AT+CLBS=1,1`. It triangulates the latitude and longitude using cell tower IDs and signal strengths.
  3. **Default Location Fallback**: If both primary GNSS and secondary cell-tower triangulation fail to yield a valid fix, the State Manager writes the application-wide configuration defaults `DEFAULT_LATITUDE` and `DEFAULT_LONGITUDE` (defined in [config.h](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/include/config.h)) to the thread-safe coordinate caches to guarantee data uniformity across logs and server payloads.
* **NITZ Clock Sync**: Syncs the ESP32 internal system time with the cellular network using the NITZ time command `AT+CCLK?`. It parses the timestamp and timezone offset, converts it to a UTC epoch, and configures the ESP32 RTC using `settimeofday()`.
* **HTTP POST Upload**:
  1. Activates the network connection context via `AT+CGACT=1,1`.
  2. Initializes the HTTP client via `AT+HTTPINIT`.
  3. Sets connection parameters and binds context 1 (`AT+HTTPPARA="CID",1`).
  4. Specifies payload size via `AT+HTTPDATA` and waits for the modem `DOWNLOAD` prompt.
  5. Transmits the JSON telemetry payload directly.
  6. Submits the POST request via `AT+HTTPACTION=1` and evaluates the HTTP status code (success if $2xx$).
  7. Closes the session cleanly via `AT+HTTPTERM`.
* **HTTP GET Configuration Sync**:
  1. Activates the network connection context via `AT+CGACT=1,1`.
  2. Initializes the HTTP client via `AT+HTTPINIT`.
  3. Sets the configuration GET URL via `AT+HTTPPARA="URL",...`.
  4. Binds context 1 (`AT+HTTPPARA="CID",1`) and sets user headers.
  5. Executes the GET request via `AT+HTTPACTION=0` and evaluates the HTTP status code (success if $2xx$).
  6. Reads the response JSON body using `AT+HTTPREAD=0,<dataLen>`.
  7. Closes the session cleanly via `AT+HTTPTERM`.

### 5.4 SD Card Reader
* **Initialization**: Configures the SPI interface using the custom pins defined in [config.h](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/include/config.h) and mounts the file system.
* **File Appending**: Appends data rows to the CSV log. It verifies card presence via `SD.cardType()` before opening files. If the destination log file `/sensor_log.csv` is missing, it creates the file and writes the CSV header.

### 5.5 OLED Display: SSD1306
* **Page-Cycling Algorithm**:
  To protect the OLED from screen burn-in and display multi-dimensional data, the display cycles between four pages:
  * `PAGE_ENVIRONMENTAL`: Temperature and Humidity.
  * `PAGE_MOTION`: Real-time X/Y/Z acceleration, vibration RMS, and tilt angle.
  * `PAGE_ALERTS`: Shows active alerts if thresholds are exceeded.
  * `PAGE_NETWORK`: Cellular carrier registration, signal strength in CSQ (0-31), and a 5-bar signal indicator.
* **Alert display behavior**:
  * **No Alerts Active**: Cycles between `PAGE_ENVIRONMENTAL` and `PAGE_MOTION` every 5 seconds (`PAGE_GENERAL_SWITCH_INTERVAL`).
  * **Alerts Active**: Displays the `PAGE_ALERTS` screen immediately for 5 seconds (`PAGE_ALERT_SWITCH_INTERVAL`), then cycles to `PAGE_ENVIRONMENTAL` and `PAGE_MOTION` for 2 seconds each, before returning to the alert screen to ensure warning visibility.
* **Screen Saver**: If no user interaction (button press or sensor alert) occurs for 30 seconds (`SCREEN_TIMEOUT_MS`), the screen goes to sleep (`SSD1306_DISPLAYOFF`) to save power.

---

## 6. Data Schemas & Payload Specifications

### 6.1 SD Card CSV Log Schema
Telemetry is logged locally in the following format:
```csv
UTC_Time,Timestamp_MS,Temperature_C,Humidity_Percent,Accel_X,Accel_Y,Accel_Z,Latitude,Longitude,Alert_Flags,Shock_Active,Freefall_Active,Tilt_Active
2026-06-30T15:10:45Z,124850,26.40,68.50,0.112,-0.045,9.802,6.9271,79.8612,0,0,0,0
```

### 6.2 HTTP JSON Telemetry Payload
The cellular module uploads a standard JSON structure to the server:
```json
{
  "device_id": "Your_Device_ID_Here",
  "api_key": "Your_API_Key_Here",
  "timestamp": "2026-06-30T15:10:45Z",
  "temp": 26.40,
  "hum": 68.50,
  "shock_x": 0.112,
  "shock_y": -0.045,
  "shock_z": 9.802,
  "vibration": 0.015,
  "tilt": 1.250,
  "lat": 6.927123,
  "lon": 79.861234,
  "flags": []
}
```
If alerts are active, the `"flags"` array contains one or more alarm strings: `"TEMP_HI"`, `"TEMP_LO"`, `"HUM_HI"`, `"HUM_LO"`, `"SHOCK"`, `"FREEFALL"`, or `"TILT"`.

---

## 7. Wakeup & Sleep State Management

### 7.1 Boot Cause Evaluation
On boot, [doInit](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/src/StateManager.cpp#L191) queries the ESP32 reset reason using `esp_sleep_get_wakeup_cause()` to determine the start trigger:
* **EXT1 (Sensor Wakeup)**: Woken up by a sensor interrupt. The system reads the wakeup status bitmask (`esp_sleep_get_ext1_wakeup_status()`).
  * If the bitmask indicates `ADXL_INT1_PIN` (GPIO 4), it queries the ADXL345 interrupt source register over I2C and caches the value in `savedAdxlInterrupt` before the initialization clears the sensor register.
  * If the bitmask indicates `SHT_ALERT_PIN` (GPIO 6), it sets the RTC-safe variable `rtcShtAlertTriggered` to true.
* **EXT0 (Button Wakeup)**: Woken up by a push-button press (GPIO 21). In sequential FSM mode, it polls the pin for 5 seconds; if the button remains pressed, it assumes a manual shutdown request and powers down.
* **Timer Wakeup**: Woken by the internal RTC timer when the sleep interval expires.

### 7.2 Dynamic EXT1 Wakeup Mask
To prevent disconnected or floating sensor pins from causing infinite bootloops, the wakeup mask is constructed dynamically.
During [configureDeepSleepWakeups](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/src/StateManager.cpp#L638):
* `ADXL_INT1_PIN` (GPIO 4) is added to the EXT1 wakeup mask only if `adxlInitialized` is true.
* `SHT_ALERT_PIN` (GPIO 6) is added to the EXT1 wakeup mask only if `shtInitialized` is true.
* The system calls `esp_sleep_enable_ext1_wakeup(ext1_bitmask, ESP_EXT1_WAKEUP_ANY_HIGH)`.

### 7.3 SHT30 Pull-Up and Latch Suppression
The SHT30-D breakout boards often include physical pull-up resistors on the `ALERT` line. When the sensor is reset or stopped, the pin enters a high-impedance state, allowing the pull-up to pull the line HIGH and trigger an instant wake-up.
To prevent this, the firmware keeps the SHT30-D running during deep sleep but temporarily writes high limits ($100.0^\circ\text{C}$ temp / $100.0\%$ humidity) to the registers. The sensor's active internal push-pull drivers remain enabled and pull the pin LOW (0V), preventing false wake-ups.

### 7.4 Push-Button Manual Power Off
When the user holds the push button for 3 seconds:
1. `enterPowerOffMode()` shuts down the cellular modem and GPS.
2. It sends I2C commands to disable SHT30-D alerts and clears the ADXL345 interrupt enable register (`REG_INT_ENABLE = 0x00`).
3. It displays a "SYSTEM POWER OFF" message on the OLED and turns the display off.
4. It waits until the button is released and remains HIGH for 200ms (debounce).
5. It disables all wakeup sources except EXT0 (Push Button on GPIO 21, active LOW).
6. It locks the GSM `PWRKEY` pin LOW using RTC GPIO configurations to prevent the modem from turning on during sleep.
7. It calls `esp_deep_sleep_start()`, putting the gateway into a $5\mu\text{A}$ sleep state until the button is pressed again to trigger a reboot.

---

## 8. Dynamic Configuration Validation & Web Syncing Logic

To prevent configuration errors (such as selecting a sleep interval that is too short for cellular power-cycling) from causing excessive battery drain or system instability, the system runs [validateAndCorrectConfig](file:///Users/chirathnirodha/Documents/Programming/IOT/CargoSafe_EDP/src/StateManager.cpp#L86) on startup:

### 8.1 GSM Sleep Strategy Auto-Selection
In `MODE_LARGE_INTERVAL`, the optimal GSM power-saving strategy is calculated based on the configured `samplingIntervalMs`:

1. **`GsmSleepStrategy::POWER_OFF`** (Modem fully shuts down during sleep):
   * *Condition*: `samplingIntervalMs` $\ge 30\text{ seconds}$ (`CYCLE_TIME_GSM_OFF_MS`).
   * *Rationale*: Provides maximum power savings (0mA modem draw) since there is enough time to boot and register on the network during the next cycle.
2. **`GsmSleepStrategy::SLEEP`** (Modem enters UART sleep mode):
   * *Condition*: $30\text{ seconds} >$ `samplingIntervalMs` $\ge 15\text{ seconds}$ (`CYCLE_TIME_GSM_SLEEP_MS`).
   * *Rationale*: Puts the modem into a low-power sleep state without shutting it down, allowing fast wake-ups and handshakes.
3. **`GsmSleepStrategy::KEEP_ON`** (Modem remains fully active):
   * *Condition*: $15\text{ seconds} >$ `samplingIntervalMs` $\ge 5\text{ seconds}$ (`CYCLE_TIME_GSM_ON_MS`).
   * *Rationale*: Keeps the modem fully active to allow immediate uploads since the sleep duration is too short to justify power savings.
4. **Fallback to Continuous Mode**:
   * *Condition*: `samplingIntervalMs` $< 5\text{ seconds}$ (`CYCLE_TIME_GSM_ON_MS`).
   * *Rationale*: The sleep interval is too short for deep sleep cycle overhead. The system automatically switches `config.mode` to `SystemMode::MODE_CONTINUOUS`.

### 8.2 Interval Corrections
In `MODE_CONTINUOUS`, if the upload interval is configured to be faster than the sensor sampling rate:
* The system enforces `uploadIntervalMs = samplingIntervalMs` to prevent empty upload cycles.

### 8.3 Web Dashboard Configuration Syncing & Persistence Engine
To allow parameters and thresholds to be updated remotely, the device integrates a Web Dashboard configuration synchronization mechanism.

#### GET Configuration Endpoint
The device queries the configuration endpoint:
`/api/devices/config?device_id=YOUR_ID&api_key=YOUR_KEY`
It receives a flat JSON response defining the following operational limits:
* Temp/Humidity thresholds: `temp_hi_set_limit`, `temp_hi_clear_limit`, `temp_lo_set_limit`, `temp_lo_clear_limit`, `hum_hi_set_limit`, `hum_hi_clear_limit`, `hum_lo_set_limit`, `hum_lo_clear_limit`.
* Mechanical limits: `tilt_limit` (in degrees), `accelerometer_thresh` (shock threshold in Gs).
* Timing & Mode details: `sampling_interval`, `upload_interval` (both in seconds), and `mode` (`1` = Continuous Mode, other = Large-Interval Deep Sleep Mode).

#### Dual Operational Mode Syncing Logic
The synchronization strategy differs according to the system's power/profile profile:
1. **Continuous Mode (Multitasking)**:
   * Telemetry is uploaded frequently. To conserve cellular data and system power, config fetches are throttled to a maximum of **once every 5 minutes**.
   * When a change is detected, new values are saved to NVS and applied dynamically. The SHT30 and ADXL345 registers are rewritten on-the-fly under `xI2CMutex` protection.
   * If the operational mode changes, the ESP32 executes `ESP.restart()` to cleanly boot into the new task schedule.
2. **Large-Interval Mode (Sequential Deep Sleep)**:
   * Since the ESP32 wakes up only for a brief active phase before returning to deep sleep, the modem is already registered to the network and active during the `doCommunicate` state.
   * The system fetches configuration details **on every wakeup cycle** right after uploading telemetry. This ensures configuration changes are applied immediately on the next sleep interval without draining additional battery power.
   * Any change is saved to NVS. If a mode change is detected, the device reboots immediately. Otherwise, the new limits are written to the sensors and the new sleep duration determines the next deep sleep cycle.

#### Non-Volatile Storage (NVS) Persistence
Because RAM is lost during ESP32 deep sleep cycles, configuration parameters are stored in the internal flash memory using the ESP32 `<Preferences.h>` library (under NVS namespace `"cargosafe"`). This preserves the fetched parameters across deep sleep boots, hardware resets, and battery replacements.

---

## 9. Firmware Working Principle Flow Diagram

The flowchart below illustrates the complete execution logic from a cold boot, detailing configuration validation, profile path branch, and the loops for both sequential and multitasking modes:

```mermaid
flowchart TD
    %% Start
    Start([Cold Boot / Wakeup]) --> InitRegisters[Clear RTC Interrupt Latches]
    InitRegisters --> ReadWakeup[Read wakeup cause: esp_sleep_get_wakeup_cause]
    
    ReadWakeup --> WakeupCheck{Wakeup cause?}
    WakeupCheck -->|EXT1 Sensor Alert| CacheSensors[Read & Cache Sensor registers: savedAdxlInterrupt / rtcShtAlertTriggered]
    WakeupCheck -->|EXT0 Button Wake| CheckManualShutdown{Btn held 5s in Large Interval?}
    WakeupCheck -->|Timer / Power On| RunInit[Run standard I2C, SPI, & OLED setups]
    
    CacheSensors --> RunInit
    CheckManualShutdown -->|Yes| PowerOff[Call enterPowerOffMode & Deep Sleep]
    CheckManualShutdown -->|No| RunInit
    
    RunInit --> LoadConfig[Load NVS Config & Run validateAndCorrectConfig]
    LoadConfig --> ModeBranch{Profile Mode?}
    
    %% Sequential Profile A
    ModeBranch -->|MODE_LARGE_INTERVAL| FSM_Poll[doPoll: Sample environmental & motion sensors]
    FSM_Poll --> FSM_Log[doLog: Append row to SD Card CSV]
    FSM_Log --> FSM_Comm[doCommunicate: Power ON GSM, wait for network, get GPS/LBS fix, HTTP POST, HTTP GET Config Sync]
    FSM_Comm --> FSM_Sleep[doSleep: Set temporary safe thresholds on SHT30, clear interrupts, set EXT1/EXT0/Timer wake, enter Deep Sleep]
    FSM_Sleep --> DeepSleepState[[Deep Sleep: CPU OFF, GSM SLEEP/OFF]]
    DeepSleepState -->|Wakeup Event| Start
    
    %% Multitasking Profile B
    ModeBranch -->|MODE_CONTINUOUS| RTOS_Init[Create Mutexes: xI2CMutex, xGPSMutex\nCreate Queue: xTelemetryQueue\nCreate Semaphore: xAlertSemaphore]
    RTOS_Init --> RTOS_Tasks[Spawn 4 Tasks on Core 0 & Core 1]
    
    subgraph Core1 [Core 1 - Sensor Sampling & Logging]
        direction TB
        Task1[vSensorSamplingTask: Priority 3] -->|vTaskDelay| PollSensors[Lock xI2CMutex: read SHT30 & ADXL345]
        PollSensors --> CheckAlarm{Thresholds exceeded?}
        CheckAlarm -->|Yes| SetAlert[Set Alert Flag & Give xAlertSemaphore]
        CheckAlarm -->|No| PackTelemetry[Package readings into TelemetryData]
        SetAlert --> PackTelemetry
        PackTelemetry --> PushQueue[Push TelemetryData to xTelemetryQueue]
        PushQueue --> Task1
        
        Task2[vDataLoggingTask: Priority 2] --> BlockQueue[Block on xTelemetryQueue: portMAX_DELAY]
        BlockQueue --> ReceiveQueue{Data received?}
        ReceiveQueue -->|Yes| LogSD[Lock xGPSMutex: read lat/lon & write CSV to SD]
        LogSD --> BlockQueue
    end
    
    subgraph Core0 [Core 0 - Communications & UI]
        direction TB
        Task3[vCellularTelemetryTask: Priority 2] --> BlockAlert[Block on xAlertSemaphore: uploadIntervalMs timeout]
        BlockAlert --> WakeModem[Wake/Power ON GSM and GNSS]
        WakeModem --> RegisterNet[Register on network & cache CSQ signal]
        RegisterNet --> TimeSync[Sync system clock with NITZ]
        TimeSync --> GetGPS[Query GPS or LBS cell triangulation location]
        GetGPS --> SaveGPS[Lock xGPSMutex: write lat/lon]
        SaveGPS --> PostServer[HTTP POST JSON telemetry payload]
        PostServer --> GetConfig[HTTP GET Dashboard Config Sync & NVS Save]
        GetConfig --> SleepModem[Apply power-saving strategy: SLEEP/POWER_OFF/KEEP_ON]
        SleepModem --> BlockAlert
        
        Task4[vUserInterfaceTask: Priority 1] --> PollButton[Poll Push Button: active LOW]
        PollButton --> BtnHold{Held >= 3s?}
        BtnHold -->|Yes| CallOff[Call enterPowerOffMode & Deep Sleep]
        BtnHold -->|No| CheckActivity[Update screensaver timer]
        CheckActivity --> RenderOLED[Lock xI2CMutex: refresh OLED pages every 1s]
        RenderOLED --> ScreenSaver{Inactivity >= 30s?}
        ScreenSaver -->|Yes| DisplayOff[OLED display OFF]
        ScreenSaver -->|No| DelayUI[vTaskDelay 100ms]
        DisplayOff --> DelayUI
        DelayUI --> PollButton
    end
    
    RTOS_Tasks --> Core1
    RTOS_Tasks --> Core0
```

