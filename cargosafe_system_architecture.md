# CargoSafe IoT Gateway: System Architecture & Technical Specifications

This document provides a comprehensive breakdown of the architecture, multitasking task scheduling, threshold evaluation engines, and state management logic implemented in the CargoSafe IoT Gateway firmware.

---

## 1. System Overview & Hardware Layout
The CargoSafe Gateway is a safety-critical tracking device designed to monitor cargo conditions during transport. It utilizes an **ESP32-S3 Dual-Core microcontroller** running **FreeRTOS** to coordinate several hardware peripherals:
* **Environmental Sensor (SHT30)**: Measures temperature and humidity via I2C.
* **3-Axis Accelerometer (ADXL345)**: Detects physical shock, free-fall, vibration, and tilt angles via I2C.
* **OLED Display (SSD1306)**: Provides local visual output of conditions, alerts, and connection stats.
* **SD Card Reader**: Appends telemetry logs locally to a CSV file (`/sensor_log.csv`) via SPI.
* **Cellular & GNSS Module (A7670SA)**: Handles network registration, syncs time, grabs GPS coordinates, and posts JSON telemetry data to a remote HTTP server via UART.
* **User Push Button**: Handles page wakes and long-press power shutdowns.

---

## 2. Hybrid Architecture (FSM vs. Multitasking)

The device operates on a **hybrid architecture** that switches behavior depending on the configured profile mode:

```mermaid
graph TD
    A[ESP32 Boot] --> B{Profile Mode?}
    B -->|Large Interval Mode| C[Sequential FSM]
    B -->|Continuous Mode| D[FreeRTOS Multitasking Tasks]
    
    C --> C1[Init -> Poll -> Log -> Upload -> Sleep]
    C1 --> C2[Deep Sleep Wakeup] --> A
    
    D --> D1[4 Tasks Running Concurrently on Core 0 & Core 1]
```

### Profile A: Sequential Run-to-Sleep (Large Interval Mode)
When `config.mode = SystemMode::MODE_LARGE_INTERVAL` (designed for sparse intervals, e.g., >= 1 minute):
1. **Boot**: The system boots up.
2. **Execute**: It runs a single sequential run-through of the legacy FSM methods: `doInit()`, `doPoll()`, `doLog()`, `doCommunicate()`, and `doSleep()`.
3. **Shutdown**: It enters a deep sleep state immediately. **No concurrent tasks are ever spawned**, maximizing power savings.

### Profile B: Multitasking Active Monitor (Continuous Mode)
When `config.mode` is set to `MODE_CONTINUOUS` (designed for real-time tracking):
* No sequential FSM loop runs. `loop()` in `main.cpp` is emptied except for a heartbeat LED.
* The system spawns **4 concurrent FreeRTOS tasks** distributed across the two ESP32 cores.

---

## 3. Core Task Multitasking Design (FreeRTOS)

To ensure real-time alert responsiveness and prevent slow operations (like cellular registration) from blocking sensor sampling, the workload is split as follows:

```
                  ┌──────────────────────────────────────────┐
                  │               ESP32-S3 CPU               │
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
 ┌──────────────────▼────────────────────┐                                │ Sends Struct
 │ vUserInterfaceTask [Priority 1]       │                                ▼
 │  - Push Button Polling (GPIO 21)      │             ┌───────────────────────────────────────┐
 │  - OLED Page Rendering                │             │ vDataLoggingTask [Priority 2]         │
 │  - Screen Saver Idle Timeout (30s)    │             │  - Receives Telemetry via Queue       │
 └───────────────────────────────────────┘             │  - Appends to local SD CSV log (SPI)  │
                                                       └───────────────────────────────────────┘
```

### 1. `vSensorSamplingTask` (Core 1, Priority 3 - High)
* **Frequency**: Runs periodically every `samplingIntervalMs` (e.g., 100ms).
* **Role**: It takes `xI2CMutex`, queries SHT30 and ADXL345 raw registers, calculates tilt/vibration, packages data into a `TelemetryData` struct, and pushes it to `xTelemetryQueue` (with `xTicksToWait = 0` to prevent blocking). If an alert is detected (including thermal limits, shock, freefall, or tilt threshold), it signals `xAlertSemaphore`.
* **Variable Safety**: It writes directly to the class variables (`temp`, `hum`, `ax`, etc.) so they are available for other tasks to read.

### 2. `vDataLoggingTask` (Core 1, Priority 2 - Medium)
* **Frequency**: Event-driven (Blocks on `xTelemetryQueue` using `portMAX_DELAY`).
* **Role**: Sleeps at 0% CPU until a telemetry struct is pushed into the queue. It then wakes up, grabs the latest thread-safe GPS coordinates, and appends the CSV data row to the SD Card over the SPI bus.

### 3. `vCellularTelemetryTask` (Core 0, Priority 2 - Medium)
* **Frequency**: Timed Timeout OR Emergency Signal.
* **Role**: Blocks on `xSemaphoreTake(xAlertSemaphore, uploadIntervalMs)`. 
  * If the semaphore is given (emergency alert), it wakes up **instantly**.
  * If no alert occurs, it times out (periodic upload).
  It verifies modem power, confirms network registration, queries GNSS location (saving it via `writeGPSThreadSafe`), caches connection status/signal strength, and uploads the JSON payload via HTTP.

### 4. `vUserInterfaceTask` (Core 0, Priority 1 - Low)
* **Frequency**: Polls every 100ms.
* **Role**: Checks the push button. If held for 3 seconds, it triggers `enterPowerOffMode()`. Otherwise, it keeps track of inactivity. It refreshes the OLED page using `oled_update_display()` every 1 second under `xI2CMutex`. If no button is pressed for 30 seconds, it shuts down OLED pixels (Screen Saver). If an alert is active, it wakes the screen up immediately.

---

## 4. Synchronization & Thread Safety

To prevent data corruption and resource conflicts across cores, the system uses five primitives:

1. **`xI2CMutex` (I2C Bus Lock)**: Protects the physical SDA/SCL lines. The I2C bus is shared by the SHT30, ADXL345, and SSD1306 OLED display. Every read/write operation is wrapped inside `xSemaphoreTake(xI2CMutex)` to prevent core collisions.
2. **`xGPSMutex` (Coordinates Lock)**: Protects the GPS coordinate string variables (`lat`, `lon`). Core 0 (Cellular Task) writes coordinates, while Core 1 (Data Logging Task) reads coordinates. `readGPSThreadSafe` and `writeGPSThreadSafe` wrap these reads/writes to ensure consistency.
3. **`xTelemetryQueue` (FIFO Data Transfer)**: Transfers data structures from the Sensor Task to the Data Logging Task. Pushes are non-blocking (`0` wait), while pops block until data is available (`portMAX_DELAY`).
4. **`xAlertSemaphore` (Emergency Inter-Core Signal)**: An instant signaling path. It allows the high-priority sensor task on Core 1 to wake up the cellular upload task on Core 0 immediately when a crash or thermal threshold violation is caught.
5. **AT Serial Cache**: The cellular task caches `netConnected` and `signalStrength` variables in memory, protecting `Serial1` from multi-task collisions.

---

## 5. Threshold Decision & Alert Engine

Alert evaluation happens at the sensor register level inside the sensor tasks (either during FSM poll or RTOS task loop):

```
Telemetry Sample ───►  [Thermal Guard] ──────► Temp >= High Limit ? ──► ALERT_TEMP_HI
                 ├───►  [Thermal Guard] ──────► Temp <= Low Limit ?  ──► ALERT_TEMP_LO
                 ├───►  [Shock Guard] ────────► Single Tap Register? ──► ALERT_SHOCK
                 ├───►  [Free-Fall Guard] ────► Free-fall Register?  ──► ALERT_FREEFALL
                 └───►  [Tilt Calculation] ───► Vector Angle > Thr?  ──► ALERT_TILT
```

* **SHT30 Alerting**: The driver configures SHT30 hardware alert registers on boot (`writeAlertHigh`/`writeAlertLow`). Inside `sht30_get_alert_cause`, the status register is read. If the alert bit is active, the measured value is matched against the `SHT30_CONFIG` limits to raise `ALERT_TEMP_HI`, `ALERT_TEMP_LO`, `ALERT_HUM_HI`, or `ALERT_HUM_LO`.
* **ADXL345 Shock/Freefall**: Configured with hardware interrupts. Single-tap parameters (`durTap = 16ms`, `threshTap = 3.0g`) and free-fall parameters (`timeFF = 150ms`, `threshFF = 0.35g`) register directly inside the ADXL345 interrupt registers.
* **ADXL345 Tilt Vector Math**: Calculated geometrically on every reading:
  $$\text{Tilt Angle} = \arccos\left(\frac{z}{\sqrt{x^2 + y^2 + z^2}}\right) \times \frac{180}{\pi}$$
  If the angle deviates from gravity by more than `adxlConfig.tiltThreshold` (e.g. 20 degrees), `ALERT_TILT` is appended to the alarm state. This comparison runs in both sequential FSM and multitasking continuous mode loops.

---

## 6. Wakeup & Sleep State Management

To conserve power in remote environments, the system manages boot causes and register caching:

1. **Dynamic EXT1 Wakeup Mask (Deep Sleep Wakeup)**:
   In `MODE_LARGE_INTERVAL`, before entering deep sleep, the ESP32 configures `esp_sleep_enable_ext1_wakeup()`. The wakeup bitmask is dynamically constructed based on whether the sensors were successfully initialized (`adxlInitialized` and `shtInitialized`). If a sensor is disconnected or missing, its corresponding GPIO is excluded from the wakeup mask. This prevents floating input pins from causing infinite bootloops during sleep.
2. **SHT30 Pull-Up / Latch Suppression**:
   SHT30 breakout boards typically contain physical onboard pull-up resistors on the `ALERT` pin. When the SHT30 is stopped (using Break command `0x3093`) or soft-reset, its internal pin driver goes into a high-impedance (floating) state, allowing the pull-up resistor to pull the line HIGH and instantly wake the ESP32.
   To bypass this conflict, the system keeps the SHT30 in active periodic mode during deep sleep, but writes temporary "safe" limits (100°C / 100% RH) and clears the status register. The SHT30's active push-pull driver remains enabled and drives the `ALERT` pin LOW (0V), overriding the pull-up and keeping the ESP32 asleep cleanly.
3. **Wakeup Register Caching**:
   When waking from Deep Sleep, the drivers must be re-initialized. However, re-initializing the sensors resets their interrupt status registers.
   To bypass this, `doInit()` checks the wakeup source *before* running sensor setups. If woken by an external pin, it queries the I2C registers immediately and caches them in RTC-safe RAM (`savedAdxlInterrupt`/`savedShtStatus`). The subsequent poll uses these cached registers to report the exact trigger reason.
4. **Push-Button Power Off**:
   When the button is held for 3 seconds, `enterPowerOffMode()` shuts down the GSM transceivers, OLED display, and sensor interrupts. It configures the push button pin (GPIO 21) as an `ext0` wakeup pin and calls `esp_deep_sleep_start()`. The device enters a 5µA sleep state until the button is pressed again, initiating a clean reboot.
