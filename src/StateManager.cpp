#include <Arduino.h>
#include <Wire.h>
#include "StateManager.h"
#include "utility.h"
#include "driver/rtc_io.h"

// RTC Memory variables to persist across Deep Sleep cycles (MODE_LARGE_INTERVAL)
RTC_DATA_ATTR static uint32_t bootCount = 0;
RTC_DATA_ATTR static unsigned long rtcLastUploadTime = 0;
RTC_DATA_ATTR static bool rtcAlertTriggered = false;
RTC_DATA_ATTR static bool rtcShtAlertTriggered = false;

// Static instance pointer to allow the callback to access StateManager members
static StateManager* stateManagerInstance = nullptr;

// Wait callback that updates the OLED screen in the background while the GSM module is waiting
void StateManager::oledWaitCallback(uint32_t ms) {
    if (stateManagerInstance == nullptr) {
        delay(ms);
        return;
    }

    // AVOID CONFLICT IN CONTINUOUS MODE:
    // If running in multitasking mode, let the dedicated vUserInterfaceTask handle OLED refreshes.
    if (stateManagerInstance->config.mode == SystemMode::MODE_CONTINUOUS) {
        delay(ms);
        return;
    }

    // LARGE INTERVAL MODE: Cycle display pages while the CPU is otherwise idle/waiting
    unsigned long start = millis();
    while (millis() - start < ms) {
        if (stateManagerInstance->config.enableOLED && stateManagerInstance->xI2CMutex != NULL) {
            bool connected = stateManagerInstance->gsmInitialized ? stateManagerInstance->gsm->isNetworkConnected() : false;
            if (xSemaphoreTake(stateManagerInstance->xI2CMutex, 0) == pdTRUE) {
                oled_update_display(
                    stateManagerInstance->temp, stateManagerInstance->hum,
                    stateManagerInstance->ax, stateManagerInstance->ay, stateManagerInstance->az,
                    stateManagerInstance->vibration, stateManagerInstance->tilt,
                    stateManagerInstance->alertState,
                    connected, "Cellular", 99
                );
                xSemaphoreGive(stateManagerInstance->xI2CMutex);
            }
        }
        delay(100); // Poll and yield CPU
    }
}

StateManager::StateManager(const SystemConfig& cfg, A7670SA_Manager& gsmInstance) {
    config = cfg;
    gsm = &gsmInstance;
    
    currentState = SystemState::STATE_INIT;
    temp = 0.0f;
    hum = 0.0f;
    ax = ay = az = 0.0f;
    tilt = 0.0f;
    vibration = 0.0f;
    alertState = ALERT_NONE;
    
    gsmInitialized = false;
    sdInitialized = false;
    adxlInitialized = false;
    shtInitialized = false;
    netConnected = false;
    signalStrength = 99;
    
    lat = "0.0";
    lon = "0.0";
    savedAdxlInterrupt = 0;
    savedShtStatus = 0;
    
    lastSampleTime = 0;
    lastUploadTime = 0;
    lastAlertTriggerTime = 0;
    sampleTimeMillis = 0;
    sampleTimeUTC = "";

    xI2CMutex = NULL;
    xGPSMutex = NULL;
    xTelemetryQueue = NULL;
    xAlertSemaphore = NULL;
}

void StateManager::validateAndCorrectConfig(SystemConfig& config) {
    // 1. If Large Interval Mode (Deep Sleep) is selected:
    if (config.mode == SystemMode::MODE_LARGE_INTERVAL) {
        // Cascade Check A: Can we afford to turn the GSM fully OFF during sleep?
        if (config.samplingIntervalMs >= CYCLE_TIME_GSM_OFF_MS) {
            config.gsmStrategy = GsmSleepStrategy::POWER_OFF;
            Serial.println("[FSM Config] Strategy Selected: GSM Power ON/OFF (Max Power Savings)");
        }
        // Cascade Check B: Can we afford to put the GSM to sleep?
        else if (config.samplingIntervalMs >= CYCLE_TIME_GSM_SLEEP_MS) {
            config.gsmStrategy = GsmSleepStrategy::SLEEP;
            Serial.println("[FSM Config] Strategy Selected: GSM Sleep/Wake (Medium Power Savings)");
        }
        // Cascade Check C: Can we afford to keep the GSM fully ON?
        else if (config.samplingIntervalMs >= CYCLE_TIME_GSM_ON_MS) {
            config.gsmStrategy = GsmSleepStrategy::KEEP_ON;
            Serial.println("[FSM Config] Strategy Selected: GSM Keep ON (Short Sleep)");
        }
        // Else: The sampling interval is too short even for GSM Keep ON with deep sleep
        else {
            config.mode = SystemMode::MODE_CONTINUOUS;
            Serial.printf("[FSM Warning] Sampling interval (%u ms) is too short for Deep Sleep. "
                          "Falling back to MODE_CONTINUOUS.\n", config.samplingIntervalMs);
        }
    }
    
    // 2. If Continuous Mode is selected (or fell back to it):
    if (config.mode == SystemMode::MODE_CONTINUOUS) {
        // Enforce uploadIntervalMs >= samplingIntervalMs
        if (config.uploadIntervalMs < config.samplingIntervalMs) {
            config.uploadIntervalMs = config.samplingIntervalMs;
            Serial.printf("[FSM Warning] Continuous Mode upload interval was smaller than sampling. "
                          "Adjusted upload interval to %u ms.\n", config.uploadIntervalMs);
        }
    }
}

void StateManager::begin(const SystemConfig& cfg) {
    config = cfg;
    
    // Set static instance pointer and register OLED wait callback with the GSM module
    stateManagerInstance = this;
    gsm->setWaitCallback(oledWaitCallback);
    
    // Set SHT and ADXL driver configs to match our system settings
    shtConfig.i2c_address = SHT30_I2C_ADDRESS;
    shtConfig.alert_pin = SHT_ALERT_PIN;
    adxlConfig.i2c_address = ADXL345_I2C_ADDRESS;
    
    // Load config from NVS if available, or write current defaults
    loadPersistedConfig();
    
    // Validate and correct any potential configuration errors in-place
    validateAndCorrectConfig(config);
    
    bootCount++;
    Serial.printf("[SYSTEM] Boot Count: %d\n", bootCount);
    
    // Configure push button GPIO
    pinMode(PUSH_BUTTON_PIN, INPUT_PULLUP);

    // Create RTOS synchronization primitives
    xI2CMutex = xSemaphoreCreateMutex();
    if (xI2CMutex == NULL) {
        Serial.println("[ERROR] Failed to create I2C mutex.");
    }

    xGPSMutex = xSemaphoreCreateMutex();
    if (xGPSMutex == NULL) {
        Serial.println("[ERROR] Failed to create GPS mutex.");
    }

    xTelemetryQueue = xQueueCreate(10, sizeof(TelemetryData));
    if (xTelemetryQueue == NULL) {
        Serial.println("[ERROR] Failed to create telemetry queue.");
    }

    xAlertSemaphore = xSemaphoreCreateBinary();
    if (xAlertSemaphore == NULL) {
        Serial.println("[ERROR] Failed to create alert semaphore.");
    }

    // Initialize I2C bus and hardware peripherals for ALL modes
    // This ensures that drivers are fully ready before any tasks start running.
    doInit();

    // Hybrid Architecture Check:
    // If in Large Interval Mode, run a single sequential cycle and Deep Sleep.
    // This avoids task startup overhead, prevents race conditions, and maximizes battery life.
    if (config.mode == SystemMode::MODE_LARGE_INTERVAL) {
        doPoll();
        doLog();
        doCommunicate();
        doSleep(); // Enters deep sleep, execution stops here
    } else {
        // Spawn background tasks for simple and continuous active tracking modes
        xTaskCreatePinnedToCore(vSensorSamplingTask, "SensorSamplingTask", 4096, this, 3, NULL, 1);
        xTaskCreatePinnedToCore(vDataLoggingTask, "DataLoggingTask", 4096, this, 2, NULL, 1);
        xTaskCreatePinnedToCore(vCellularTelemetryTask, "CellularTelemetryTask", 4096, this, 2, NULL, 0);
        xTaskCreatePinnedToCore(vUserInterfaceTask, "UserInterfaceTask", 4096, this, 1, NULL, 0);
    }
}

void StateManager::update() {
    // Left empty: System runs concurrently via FreeRTOS tasks.
}

void StateManager::doInit() {
    Serial.println("[FSM] Entering STATE_INIT");
    
    // Turn ON status LED to indicate active wake state
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, HIGH);
    
    // Release pad hold on GSM sleep and PWRKEY pins so they can be controlled normally
    gpio_hold_dis((gpio_num_t)GSM_SLEEP_PIN);
    gpio_hold_dis((gpio_num_t)GSM_PWRKEY_PIN);
    
    // 1. Initialize I2C bus first
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    
    // 2. Initialize OLED driver structure immediately (avoids null pointer dereference on early shutdown)
    if (config.enableOLED) {
        if (xI2CMutex != NULL && xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
            oled_init();
            xSemaphoreGive(xI2CMutex);
        }
    }
    
    // Read early wakeup sources if we woke up from EXT1 (Deep Sleep Wakeup)
    esp_sleep_wakeup_cause_t wakeup_cause = esp_sleep_get_wakeup_cause();
    savedAdxlInterrupt = 0;
    savedShtStatus = 0;
    
    if (wakeup_cause == ESP_SLEEP_WAKEUP_EXT1) {
        uint64_t ext1_status = esp_sleep_get_ext1_wakeup_status();
        Serial.printf("[FSM] Woke up from EXT1. Wakeup status bitmask: 0x%llX\n", ext1_status);
        
        // 1. Check if ADXL345 triggered the wakeup
        if (ext1_status & (1ULL << ADXL_INT1_PIN)) {
            if (xI2CMutex != NULL && xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
                savedAdxlInterrupt = adxl345_read_interrupt_source(&Wire, ADXL345_I2C_ADDRESS);
                xSemaphoreGive(xI2CMutex);
            } 
            Serial.printf("[FSM] Wakeup caused by ADXL345. Saved early INT_SOURCE: 0x%02X\n", savedAdxlInterrupt);
        }
        
        // 2. Check if SHT30D triggered the wakeup
        if (ext1_status & (1ULL << SHT_ALERT_PIN)) {
            rtcShtAlertTriggered = true;
            Serial.println("[FSM] Wakeup caused by SHT30D Alert pin.");
        }
        rtcAlertTriggered = true;
    } else if (wakeup_cause == ESP_SLEEP_WAKEUP_EXT0) {
        if (config.mode == SystemMode::MODE_LARGE_INTERVAL) {
            // Need to check if a long press detected on the push button, which is connected to EXT0 (RTC_IO)
            unsigned long pressStart = millis();
            bool isLongPress = true;
            
            while (millis() - pressStart < 3000) {
                if (digitalRead(PUSH_BUTTON_PIN) == HIGH) { // Button was released early
                    isLongPress = false;
                    break;
                }
                delay(50);
            }
            
            if (isLongPress) {
                // User held button for 5s right after wakeup -> Turn OFF immediately
                Serial.println("[FSM] Long press detected on Push Button. Entering Power OFF mode.");
                enterPowerOffMode(); 
                return; // Execution stops here as it enters deep sleep
            }
        }
        Serial.println("[FSM] Woke up from Deep Sleep due to Push Button press.");
    }
    
    // Draw OLED boot screen if OLED is enabled and we are proceeding to boot
    if (config.enableOLED) {
        if (xI2CMutex != NULL && xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
            oled_draw_boot_screen();
            xSemaphoreGive(xI2CMutex);
        } 
    }
    
    // 3. Initialize SHT30
    if (xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
        shtInitialized = sht30_init(shtConfig);
        xSemaphoreGive(xI2CMutex);
    }
    if (!shtInitialized) {
        Serial.println("[FSM Error] SHT30 Init Failed.");
    }
    
    // If woke up from SHT30 alert, disable the alert now to prevent alert boot-loop.
    // It will be re-enabled on the next timer wakeup (when rtcShtAlertTriggered remains false).
    if (rtcShtAlertTriggered && shtInitialized) {
        Serial.println("[FSM] Woke up on SHT Alert. Disabling SHT30 periodic alerts for this cycle.");
        if (xI2CMutex != NULL && xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
            sht30_soft_reset(); // Stop periodic mode / disables alert pin
            xSemaphoreGive(xI2CMutex);
        }
    }
    
    // 4. Initialize ADXL345
    // Enable Single Tap (Shock) and Free-fall interrupts for all modes to capture transient shocks
    adxlConfig.intEnable = 0x44; // Single_Tap (0x40) + Free_Fall (0x04)
    adxlConfig.intMap = 0x00;    // Route to INT1
    
    if (xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
        adxlInitialized = adxl345_init(&Wire, adxlConfig);
        xSemaphoreGive(xI2CMutex);
    }
    if (!adxlInitialized) {
        Serial.println("[FSM Error] ADXL345 Init Failed.");
    }
    
    // 5. Initialize SD Card
    if (config.enableSDLogging) {
        sdInitialized = sd_init();
    }
    
    // 6. Initialize GSM module (Large interval mode powers it on only during TX to save battery)
    if (config.mode != SystemMode::MODE_LARGE_INTERVAL) {
        gsm->begin(115200);
        gsm->powerOn();
        gsm->powerOnGPS();
        gsmInitialized = true;
    }
    
    lastSampleTime = millis();
    currentState = SystemState::STATE_POLL;
}

void StateManager::doPoll() {
    // Capture the exact moment of sampling
    sampleTimeMillis = millis();
    sampleTimeUTC = getUTCFormattedTime(getSampleUTCEpoch(sampleTimeMillis));
    
    
    Serial.println("[FSM] Entering STATE_POLL");
    
    // 1. Read SHT30 Temperature and Humidity
    if (shtInitialized) {
        if (xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
            sht30_fetch_data(temp, hum);
            xSemaphoreGive(xI2CMutex);
        }
    }
    
    // 2. Read ADXL345 Acceleration, Tilt, and Vibration
    if (adxlInitialized) {
        if (xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
            adxl345_read_accel(ax, ay, az);
            vibration = adxl345_measure_vibration(&Wire, adxlConfig.i2c_address);
            xSemaphoreGive(xI2CMutex);
        }
        tilt = adxl345_calculate_tilt(ax, ay, az);        
    }
    
    // 3. Determine active alerts (utilizing cached interrupt on wakeup to prevent driver reset clearing)
    alertState = ALERT_NONE;
    if (shtInitialized) {
        alertState |= sht30_get_alert_cause(temp, hum, shtConfig);
    }
    if (adxlInitialized) {
        uint8_t source = 0;
        if (savedAdxlInterrupt != 0) {
            source = savedAdxlInterrupt;
            savedAdxlInterrupt = 0; // Clear cached interrupt after reading
            Serial.printf("[FSM] Using saved early ADXL interrupt source: 0x%02X\n", source);
        } else {
            if (xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
                source = adxl345_read_interrupt_source(&Wire, adxlConfig.i2c_address);
                xSemaphoreGive(xI2CMutex);
            }
        }
        
        if (source != 0 && source != 0xFF) {
            if (adxl345_is_shock_event(source)) {
                alertState |= ALERT_SHOCK;
            }
            if (adxl345_is_freefall_event(source)) {
                alertState |= ALERT_FREEFALL;
            }
        }

        if (tilt > adxlConfig.tiltThreshold) {
            alertState |= ALERT_TILT;
        }
    }
    
    // 4. Update display
    if (config.enableOLED) {
        bool connected = gsmInitialized ? gsm->isNetworkConnected() : false;
        int csq = 99;
        if (connected) {
            String csqRes = gsm->sendCustomAT("AT+CSQ", 1000, false);
            int pos = csqRes.indexOf("+CSQ: ");
            if (pos != -1) {
                csq = csqRes.substring(pos + 6, csqRes.indexOf(',', pos)).toInt();
            }
        }
        
        if (xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
            oled_update_display(
                temp, hum, 
                ax, ay, az, 
                vibration, tilt, 
                alertState, 
                connected, "Cellular", csq
            );
            xSemaphoreGive(xI2CMutex);
        } else {
            Serial.println("[ERROR] Failed to take I2C mutex for OLED update.");
        }
    }
    
    currentState = SystemState::STATE_LOG_DATA;
}

void StateManager::doLog() {
    Serial.println("[FSM] Entering STATE_LOG_DATA");
    
    // Read latitude and longitude in a thread-safe manner
    String currentLat, currentLon;
    readGPSThreadSafe(currentLat, currentLon);
    if (config.enableSDLogging && sdInitialized) {
        sd_log_data("/sensor_log.csv", sampleTimeUTC, temp, hum, ax, ay, az, currentLat, currentLon, alertState);
    }
    
    // Large intervals always communicate and sleep on every cycle
    currentState = SystemState::STATE_COMMUNICATE;
}

void StateManager::doCommunicate() {
    Serial.println("[FSM] Entering STATE_COMMUNICATE");
    
    // In Large Interval mode, wake up or boot the GSM module
    if (config.mode == SystemMode::MODE_LARGE_INTERVAL && !gsmInitialized) {
        gsm->begin(115200);
        gsm->powerOn();
        gsm->powerOnGPS();
        gsmInitialized = true;
        
        Serial.println("[FSM] Waiting up to 20s for GSM network registration...");
        unsigned long startNetWait = millis();
        bool registered = false;
        while (millis() - startNetWait < 20000) {
            if (gsm->isNetworkConnected()) {
                registered = true;
                Serial.println("[FSM] GSM registered on network.");
                break;
            }
            gsm->waitDelay(1000);
        }
        if (!registered) {
            Serial.println("[FSM Warning] GSM registration timeout.");
        }
    }
    
    // Sync system clock if connected to network
    if (gsmInitialized && gsm->isNetworkConnected()) {
        if (gsm->syncSystemTimeWithNetwork()) {
            sampleTimeUTC = getUTCFormattedTime(getSampleUTCEpoch(sampleTimeMillis));
            Serial.printf("[FSM] Adjusted sample UTC time to: %s\n", sampleTimeUTC.c_str());
        }
    }
    
    // If GSM is initialized, retrieve GPS location first before sending
    if (gsmInitialized) {
        String currentLat = DEFAULT_LATITUDE;
        String currentLon = DEFAULT_LONGITUDE;
        if (gsm->getGPSLocation(currentLat, currentLon)) {
            writeGPSThreadSafe(currentLat, currentLon);
            Serial.printf("[FSM GPS] Location acquired: %s, %s\n", currentLat.c_str(), currentLon.c_str());
        } else if (gsm->getTriangulationLocation(currentLat, currentLon)) {
            writeGPSThreadSafe(currentLat, currentLon);
            Serial.printf("[FSM Triangulation] Location acquired: %s, %s\n", currentLat.c_str(), currentLon.c_str());
        } else {
            writeGPSThreadSafe(DEFAULT_LATITUDE, DEFAULT_LONGITUDE);
            Serial.println("[FSM Location] No fix obtained. Setting to default coordinates.");
        }
    }
    
    if (gsmInitialized && gsm->isNetworkConnected()) {
        // Construct standard JSON payload
        String currentLat, currentLon;
        readGPSThreadSafe(currentLat, currentLon);
        String payload = buildJSONPayload(
            sampleTimeUTC,
            temp, hum, ax, ay, az, 
            vibration, tilt, 
            currentLat, currentLon, 
            alertState
        );
        
        Serial.println("[FSM] Uploading HTTP Payload...");
        bool success = gsm->sendHTTPPost(SERVER_URL, GSM_HTTP_HEADERS, payload);
        
        if (success) {
            Serial.println("[FSM] HTTP Upload Successful.");
            lastUploadTime = millis();
            rtcLastUploadTime = lastUploadTime;
        } else {
            Serial.println("[FSM Error] HTTP Upload Failed.");
        }
        
        // Fetch new configuration details from the web dashboard
        fetchConfiguration();
    } else {
        Serial.println("[FSM Error] GSM Offline. Cannot upload.");
    }
    
    // Manage cellular transceivers in Large Interval Mode before sleep
    if (config.mode == SystemMode::MODE_LARGE_INTERVAL) {
        if (config.gsmStrategy == GsmSleepStrategy::POWER_OFF) {
            Serial.println("[FSM] Powering off GSM module for deep sleep.");    
            gsm->powerOffGPS();
            gsm->powerOff();
            gsmInitialized = false;
        }
        else if (config.gsmStrategy == GsmSleepStrategy::SLEEP) {
            Serial.println("[FSM] Putting GSM module to sleep.");
            gsm->setSleepMode(true);
        }
        else if (config.gsmStrategy == GsmSleepStrategy::KEEP_ON) {
            Serial.println("[FSM] Keeping GSM module fully ON.");
            gsm->setSleepMode(false);
        }
        
        // Refresh the display to show the second page (since connection/upload took >5s)
        // and hold it for 4 seconds so the user can read the environment/motion stats before sleep.
        if (config.enableOLED) {
            bool connected = gsmInitialized ? gsm->isNetworkConnected() : false;
            if (xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
                oled_update_display(
                    temp, hum, 
                    ax, ay, az, 
                    vibration, tilt, 
                    alertState, 
                    connected, "Cellular", 99
                );
                xSemaphoreGive(xI2CMutex);
            }
            delay(4000); // 4-second visibility delay
        }
        
        currentState = SystemState::STATE_SLEEP_PREPARE;
    } else {
        lastSampleTime = millis();
        currentState = SystemState::STATE_POLL;
    }
}

void StateManager::doSleep() {
    Serial.println("[FSM] Entering STATE_SLEEP_PREPARE");
    
    if (config.mode == SystemMode::MODE_LARGE_INTERVAL) {
        // Turn off OLED display if enabled
        if (config.enableOLED) {
            if (xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
                oled_clear();
                oled_set_sleep(true);
                xSemaphoreGive(xI2CMutex);
            }
        }
        
        // If SHT30 alert triggered wakeup or we detected an SHT alert during this run,
        // perform a hardware soft-reset on the SHT30 to clear the alert pin and prevent loops.
        bool hasShtAlert = (alertState & (ALERT_TEMP_HI | ALERT_TEMP_LO | ALERT_HUM_HI | ALERT_HUM_LO)) != 0;
        if (rtcShtAlertTriggered) {
            Serial.println("[FSM] SHT30 Alert condition detected. Clearing SHT30 ALERT register latch.");
            if (xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
                sht30_clear_alerts();
                xSemaphoreGive(xI2CMutex);
            }
            rtcShtAlertTriggered = false; // Reset the flag
        }
        
        // Clear any stale ADXL345 interrupts right before sleep to pull INT1 pin LOW and prevent loops
        if (adxlInitialized) {
            if (xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
                adxl345_read_interrupt_source(&Wire, adxlConfig.i2c_address);
                xSemaphoreGive(xI2CMutex);
            }
        }
        
        // Map wakeup pins and timer
        configureDeepSleepWakeups();
        
        // Hold GSM sleep pin HIGH and PWRKEY LOW during deep sleep to keep the modem stable
        gpio_hold_en((gpio_num_t)GSM_SLEEP_PIN);
        gpio_hold_en((gpio_num_t)GSM_PWRKEY_PIN);
        gpio_deep_sleep_hold_en();
        
        // Turn OFF status LED to save power during sleep
        digitalWrite(LED_PIN, LOW);
        
        Serial.println("[FSM] Entering Deep Sleep.");
        esp_deep_sleep_start();
    } else if (config.mode == SystemMode::MODE_CONTINUOUS) {
        // Compute remaining milliseconds in this sampling frame
        long sleepTimeMs = config.samplingIntervalMs - (millis() - lastSampleTime);
        if (sleepTimeMs > 10) {
            // Enable GPIO wakeup for push button (LOW) and sensors (HIGH)
            gpio_wakeup_enable((gpio_num_t)PUSH_BUTTON_PIN, GPIO_INTR_LOW_LEVEL);
            gpio_wakeup_enable((gpio_num_t)ADXL_INT1_PIN, GPIO_INTR_HIGH_LEVEL);
            gpio_wakeup_enable((gpio_num_t)SHT_ALERT_PIN, GPIO_INTR_HIGH_LEVEL);
            
            esp_sleep_enable_gpio_wakeup();
            esp_sleep_enable_timer_wakeup(sleepTimeMs * 1000);
            
            Serial.printf("[FSM] Entering Light Sleep for %d ms.\n", sleepTimeMs);
            esp_light_sleep_start();
            
            // Clean up wakeup configurations after waking up
            gpio_wakeup_disable((gpio_num_t)PUSH_BUTTON_PIN);
            gpio_wakeup_disable((gpio_num_t)ADXL_INT1_PIN);
            gpio_wakeup_disable((gpio_num_t)SHT_ALERT_PIN);
        }
        
        // Check wakeup cause and cache details if it was triggered by a sensor
        esp_sleep_wakeup_cause_t wakeup_cause = esp_sleep_get_wakeup_cause();
        if (wakeup_cause == ESP_SLEEP_WAKEUP_GPIO) {
            if (digitalRead(ADXL_INT1_PIN) == HIGH) {
                if (xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
                    savedAdxlInterrupt = adxl345_read_interrupt_source(&Wire, adxlConfig.i2c_address);
                    xSemaphoreGive(xI2CMutex);
                }
                Serial.printf("[FSM] Woken by ADXL345. Saved early INT_SOURCE: 0x%02X\n", savedAdxlInterrupt);
            }
            if (digitalRead(SHT_ALERT_PIN) == HIGH) {
                if (xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
                    Wire.beginTransmission(SHT30_I2C_ADDRESS);
                    Wire.write(0xF3);
                    Wire.write(0x2D);
                    if (Wire.endTransmission() == 0 && Wire.requestFrom((uint8_t)SHT30_I2C_ADDRESS, (uint8_t)3) == 3) {
                        uint8_t msb = Wire.read();
                        uint8_t lsb = Wire.read();
                        Wire.read();
                        savedShtStatus = (msb << 8) | lsb;
                        Serial.printf("[FSM] Woken by SHT30D. Saved early Status: 0x%04X\n", savedShtStatus);
                    }
                    xSemaphoreGive(xI2CMutex);
                }
            }
            if (digitalRead(PUSH_BUTTON_PIN) == LOW) {
                Serial.println("[FSM] Woken by Push Button.");
            }
        }
        
        // Resume operations seamlessly (RAM kept intact)
        lastSampleTime = millis();
        currentState = SystemState::STATE_POLL;
    }
}

void StateManager::configureDeepSleepWakeups() {
    // 1. Clear all previous wakeup sources
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
    
    uint64_t ext1_bitmask = 0;
    
    // Configure ADXL345 interrupt pin only if initialized
    if (adxlInitialized) {
        rtc_gpio_init((gpio_num_t)ADXL_INT1_PIN);
        rtc_gpio_set_direction((gpio_num_t)ADXL_INT1_PIN, RTC_GPIO_MODE_INPUT_ONLY);
        rtc_gpio_pulldown_en((gpio_num_t)ADXL_INT1_PIN);
        rtc_gpio_pullup_dis((gpio_num_t)ADXL_INT1_PIN);
        ext1_bitmask |= (1ULL << ADXL_INT1_PIN);
    }
    
    // Configure SHT30 alert pin only if initialized
    if (shtInitialized) {
        rtc_gpio_init((gpio_num_t)SHT_ALERT_PIN);
        rtc_gpio_set_direction((gpio_num_t)SHT_ALERT_PIN, RTC_GPIO_MODE_INPUT_ONLY);
        rtc_gpio_pulldown_en((gpio_num_t)SHT_ALERT_PIN);
        rtc_gpio_pullup_dis((gpio_num_t)SHT_ALERT_PIN);
        ext1_bitmask |= (1ULL << SHT_ALERT_PIN);
    }
    
    // 2. Enable ext1 wakeup if at least one sensor pin is active
    if (ext1_bitmask != 0) {
        esp_sleep_enable_ext1_wakeup(ext1_bitmask, ESP_EXT1_WAKEUP_ANY_HIGH);
    }
    
    // 3. Configure ext0 wakeup for Active LOW Push Button (pin 21)
    rtc_gpio_init((gpio_num_t)PUSH_BUTTON_PIN);
    rtc_gpio_set_direction((gpio_num_t)PUSH_BUTTON_PIN, RTC_GPIO_MODE_INPUT_ONLY);
    rtc_gpio_pullup_en((gpio_num_t)PUSH_BUTTON_PIN);
    rtc_gpio_pulldown_dis((gpio_num_t)PUSH_BUTTON_PIN);
    esp_sleep_enable_ext0_wakeup((gpio_num_t)PUSH_BUTTON_PIN, 0); // Wake on LOW
    
    // 4. Enable timer wakeup based on configured sampling interval
    uint64_t sleepTimeUs = (uint64_t)config.samplingIntervalMs * 1000;
    esp_sleep_enable_timer_wakeup(sleepTimeUs);
}

void StateManager::enterPowerOffMode() {
    Serial.println("[FSM] Powering off components and disabling interrupts...");
    // 1. Put all components in lowest power state and turn off sensor interrupts
    // Power off GSM transceivers unconditionally
    gsm->powerOffGPS();
    gsm->powerOff();
    gsmInitialized = false;
    
    if (xI2CMutex != NULL && xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
        // 2. Disable SHT30D alert generator via soft-reset
        sht30_soft_reset();
        
        // 3. Disable ADXL345 hardware interrupts by writing 0x00 to REG_INT_ENABLE
        if (adxlInitialized) {
            Wire.beginTransmission(adxlConfig.i2c_address);
            Wire.write(0x2E); // REG_INT_ENABLE register
            Wire.write(0x00); // Clear all bits to disable interrupts
            Wire.endTransmission();
        }
        
        // 4. Turn off display message
        if (config.enableOLED) {
            oled_clear();
            oled_print_text("SYSTEM POWER OFF", 15, 20);
            oled_print_text("Press btn to wake", 12, 36);
            delay(2000);
            oled_clear();
            oled_set_sleep(true);
        }
        xSemaphoreGive(xI2CMutex);
    }
    
    // 2. Configure PUSH_BUTTON_PIN (GPIO 21) as the absolute ONLY wakeup source
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
    
    // Wait until the button is released and remains stably HIGH (not pressed) for 200ms
    // This handles contact bounces and slow line rise times perfectly
    unsigned long highStartTime = millis();
    while (millis() - highStartTime < 200) {
        if (digitalRead(PUSH_BUTTON_PIN) == LOW) {
            highStartTime = millis(); // Reset timer if button bounces or is held LOW
        }
        delay(10);
    }
    
    // Explicitly configure RTC pullup to prevent pin 21 from floating during deep sleep
    rtc_gpio_init((gpio_num_t)PUSH_BUTTON_PIN);
    rtc_gpio_set_direction((gpio_num_t)PUSH_BUTTON_PIN, RTC_GPIO_MODE_INPUT_ONLY);
    rtc_gpio_pullup_en((gpio_num_t)PUSH_BUTTON_PIN);
    rtc_gpio_pulldown_dis((gpio_num_t)PUSH_BUTTON_PIN);
    
    // Hold GSM PWRKEY low to prevent it from booting during power-off sleep
    gpio_hold_en((gpio_num_t)GSM_PWRKEY_PIN);
    gpio_deep_sleep_hold_en();
    
    // Turn OFF status LED during manual power-off sleep
    digitalWrite(LED_PIN, LOW);
    
    // Configure ext0 wakeup: Wake up when PUSH_BUTTON_PIN goes LOW (0)
    esp_sleep_enable_ext0_wakeup((gpio_num_t)PUSH_BUTTON_PIN, 0);
    
    Serial.println("[SYSTEM] Entering Power Off Sleep (Deep Sleep).");
    Serial.flush();
    delay(100);
    
    // Enter Deep Sleep (RAM is powered down, execution halts here)
    esp_deep_sleep_start();
}


// RTOS Task Functions
void StateManager::writeGPSThreadSafe(const String& newlat, const String& newlon) {
   if (xGPSMutex != NULL) {
        if (xSemaphoreTake(xGPSMutex, portMAX_DELAY) == pdTRUE) {
            lat = newlat;
            lon = newlon;
            xSemaphoreGive(xGPSMutex);
        }
    }
}

void StateManager::readGPSThreadSafe(String& outlat, String& outlon) {
    outlat = "0.0";
    outlon = "0.0";
    if (xGPSMutex != NULL) {
        if (xSemaphoreTake(xGPSMutex, portMAX_DELAY) == pdTRUE) {
            outlat = lat;
            outlon = lon;
            xSemaphoreGive(xGPSMutex);
        }
    }
}

void StateManager::vSensorSamplingTask(void* pvParameters){
    // Cast the void pointer back to StateManager class
    StateManager* self = static_cast<StateManager*>(pvParameters);
    // Now access all the memebers using "self->"

    // Local variables to hold values within the task
    float localTemp = 0.0f;
    float localHum = 0.0f;
    float localAx = 0.0f, localAy = 0.0f, localAz = 0.0f;
    float localTilt = 0.0f;
    float localVibration = 0.0f;   
    uint8_t localAlertState = ALERT_NONE;

    while (1) {
        // 2. Periodic samling delay (Yields CPU to other tasks)
        vTaskDelay(pdMS_TO_TICKS(self->config.samplingIntervalMs)); 

        localAlertState = ALERT_NONE;

        // 3. Lock I2C Mutexx and read SHT30 
        if (self->shtInitialized && self->xI2CMutex != NULL) {
            if (xSemaphoreTake(self->xI2CMutex, portMAX_DELAY) == pdTRUE) {
                // Data Acquisition from SHT30
                sht30_fetch_data(localTemp, localHum);
                
                // Get alert cause from SHT30 and update localAlertState
                localAlertState |= sht30_get_alert_cause(localTemp, localHum, self->shtConfig);

                xSemaphoreGive(self->xI2CMutex);
            }
        }

        // 4. Lock I2C Mutex and read ADXL345
        if (self->adxlInitialized && self->xI2CMutex != NULL) {
            if (xSemaphoreTake(self->xI2CMutex, portMAX_DELAY) == pdTRUE) {
                // Data Acquisition from ADXL345
                adxl345_read_accel(localAx, localAy, localAz);
                localVibration = adxl345_measure_vibration(&Wire, self->adxlConfig.i2c_address);
                localTilt = adxl345_calculate_tilt(localAx, localAy, localAz);

                // Check tilt threshold and update localAlertState
                if (localTilt > self->adxlConfig.tiltThreshold) {
                    localAlertState |= ALERT_TILT;
                }

                // Get alert cause from ADXL345 and update localAlertState
                localAlertState |= adxl345_get_alert_cause(&Wire, self->adxlConfig.i2c_address);
        
                xSemaphoreGive(self->xI2CMutex);
            }
        }

        // 5. Capture sampling timestamp in UTC format
        unsigned long sampleTimeMillis = millis();
        String sampleTimeUTC = getUTCFormattedTime(getSampleUTCEpoch(sampleTimeMillis));

        // 6. Package data into TelemetryData struct and send to queue
        TelemetryData telemetry = {
            .temp = localTemp,
            .hum = localHum,
            .ax = localAx, .ay = localAy, .az = localAz,
            .tilt = localTilt,
            .vibration = localVibration,
            .alertState = localAlertState
        };
        strncpy(telemetry.timestamp, sampleTimeUTC.c_str(), sizeof(telemetry.timestamp) - 1);
        telemetry.timestamp[sizeof(telemetry.timestamp) - 1] = '\0';

        if (self->xTelemetryQueue != NULL) {
            xQueueSend(self->xTelemetryQueue, &telemetry, 0);
        }

        if (localAlertState != ALERT_NONE && self->xAlertSemaphore != NULL) {
            xSemaphoreGive(self->xAlertSemaphore);
        }

        // 7. Update StateManager's member variables with the latest readings
        self-> temp = localTemp;
        self-> hum = localHum;
        self-> ax = localAx;
        self-> ay = localAy;
        self-> az = localAz;
        self-> tilt = localTilt;
        self-> vibration = localVibration;
        self-> alertState = localAlertState;
        self-> sampleTimeMillis = sampleTimeMillis;
        self-> sampleTimeUTC = sampleTimeUTC;

    }

}

void StateManager::vDataLoggingTask(void* pvParameters) {
    StateManager* self = static_cast<StateManager*>(pvParameters);
    TelemetryData telemetry;

    while (1) {
        // Wait for telemetry data to be available in the queue
        if (self->xTelemetryQueue != NULL && xQueueReceive(self->xTelemetryQueue, &telemetry, portMAX_DELAY) == pdTRUE) {
            // Log data to SD card if enabled and initialized
            if (self->config.enableSDLogging && self->sdInitialized) {
                String currentLat, currentLon;
                self->readGPSThreadSafe(currentLat, currentLon);
                bool success = sd_log_data("/sensor_log.csv", telemetry.timestamp, telemetry.temp, telemetry.hum,
                            telemetry.ax, telemetry.ay, telemetry.az,
                            currentLat, currentLon, telemetry.alertState);
                if (!success) {
                    Serial.println("[DataLoggingTask Error] Failed to log data to SD card.");
                }
            }
        }
    }
}

void StateManager::vCellularTelemetryTask(void* pvParameters) {
    StateManager* self = static_cast<StateManager*>(pvParameters);

    while (1) {
        // Block waiting for the Alert Semaphore OR the Upload Interval Timeout
        // If xAlertSemaphore is given, it means an alert has been triggered and we should upload immediately
        // If no alert is triggered, we wait for the upload interval to elapse before uploading the latest telemetry data
        TickType_t xUploadTimeout = pdMS_TO_TICKS(self->config.uploadIntervalMs);

        if (xSemaphoreTake(self->xAlertSemaphore, xUploadTimeout) == pdTRUE) {
            Serial.println("[CommTask] Alert triggered. Preparing immediate upload.");
        } else {
            Serial.println("[CommTask] Upload interval elapsed. Preparing periodic upload.");
        }

        // Wakes up the UART sleep line, checks AT, boots if off, and configures standard values
        self->gsm->powerOn();
        self->gsm->powerOnGPS();
        self->gsmInitialized = true;

        // Check Network Registration 
        if (self->gsm->isNetworkConnected()) {
            self->netConnected = true;
            Serial.println("[CommTask] GSM is connected to the network.");
            
            // Read and cache CSQ signal strength
            String csqRes = self->gsm->sendCustomAT("AT+CSQ", 500, false);
            int pos = csqRes.indexOf("+CSQ: ");
            if (pos != -1) {
                self->signalStrength = csqRes.substring(pos + 6, csqRes.indexOf(',', pos)).toInt();
            }
        } else {
            self->netConnected = false;
            self->signalStrength = 99;
            // Wait for network registration with a timeout of 20 seconds
            Serial.println("[CommTask] GSM offline. Waiting up to 20s for network registration...");
            unsigned long startNetWait = millis();
            bool registered = false;
            while (millis() - startNetWait < 20000) {
                if (self->gsm->isNetworkConnected()) {
                    registered = true;
                    self->netConnected = true;
                    Serial.println("[CommTask] GSM registered on network.");
                    
                    // Read and cache CSQ signal strength on successful registration
                    String csqRes = self->gsm->sendCustomAT("AT+CSQ", 500, false);
                    int pos = csqRes.indexOf("+CSQ: ");
                    if (pos != -1) {
                        self->signalStrength = csqRes.substring(pos + 6, csqRes.indexOf(',', pos)).toInt();
                    }
                    break;
                }
                vTaskDelay(pdMS_TO_TICKS(1000)); // Delay for 1 second before checking again
            }
            if (!registered) {
                Serial.println("[CommTask Error] GSM registration timeout. Cannot upload data.");
                continue; // Skip this upload cycle
            }
        }

        // Retrieve and sync UTC time with the network if GSM is connected
        self->gsm->syncSystemTimeWithNetwork();

        // Query GPS coordinates from modem and write them thread-safely
        String currentLat = DEFAULT_LATITUDE;
        String currentLon = DEFAULT_LONGITUDE;
        if (self->gsm->getGPSLocation(currentLat, currentLon)) {
            self->writeGPSThreadSafe(currentLat, currentLon);
            Serial.printf("[CommTask GPS] Location acquired: %s, %s\n", currentLat.c_str(), currentLon.c_str());
        } else if (self->gsm->getTriangulationLocation(currentLat, currentLon)) {
            self->writeGPSThreadSafe(currentLat, currentLon);
            Serial.printf("[CommTask Triangulation] Location acquired: %s, %s\n", currentLat.c_str(), currentLon.c_str());
        } else {
            self->writeGPSThreadSafe(DEFAULT_LATITUDE, DEFAULT_LONGITUDE);
            Serial.println("[CommTask GPS] No fix obtained. Setting to default coordinates.");
        }

        // Read the latest thread-safe coordinates
        String localLat, localLon;
        self->readGPSThreadSafe(localLat, localLon);

        // Build JSON payload for the latest telemetry data
        String payload = buildJSONPayload(
            self->sampleTimeUTC,
            self->temp, self->hum,
            self->ax, self->ay, self->az,
            self->vibration, self->tilt,
            localLat, localLon,
            self->alertState
        );

        // Send HTTP POST request to the server
        Serial.println("[CommTask] Uploading HTTP Payload...");
        bool success = self->gsm->sendHTTPPost(SERVER_URL, GSM_HTTP_HEADERS, payload);
        if (success) {
            Serial.println("[CommTask] HTTP Upload Successful.");  
            self->lastUploadTime = millis();
        } else {
            Serial.println("[CommTask Error] HTTP Upload Failed.");
        }

        // Fetch configuration from the web dashboard
        self->fetchConfiguration();

        // Put GSM to sleep/power off between continuous uploads if the upload interval is large
        if (self->config.uploadIntervalMs >= CYCLE_TIME_GSM_OFF_MS) {
            Serial.println("[CommTask] Powering off GSM module between uploads.");
            self->gsm->powerOffGPS();
            self->gsm->powerOff();
            self->gsmInitialized = false;
        }
        else if (self->config.uploadIntervalMs >= CYCLE_TIME_GSM_SLEEP_MS) {
            self->gsm->setSleepMode(true); // Put GSM into sleep mode
            Serial.println("[CommTask] GSM module put into sleep mode between uploads.");
        }
        else {
            self->gsm->setSleepMode(false);
            Serial.println("[CommTask] GSM module remains ON (active mode) between uploads.");
        }
    } 
}

void StateManager::vUserInterfaceTask(void* pvParameters) {
    StateManager* self = static_cast<StateManager*>(pvParameters);

    // Task-local persistent variables
    unsigned long buttonPressStartTime = 0;
    bool buttonHandled = false;
    unsigned long lastOLEDUpdateTime = 0;
    unsigned long lastInteractionTime = millis();
    bool screenActive = true;

    // Initial OLED status check
    if (self->config.enableOLED && self->xI2CMutex != NULL) {
        if (xSemaphoreTake(self->xI2CMutex, portMAX_DELAY) == pdTRUE) {
            oled_set_sleep(false);
            oled_draw_boot_screen();
            xSemaphoreGive(self->xI2CMutex);
        }
    }

    while (1) {
        unsigned long currentMillis = millis();

        // --- 1. Emergency Wakeup: Turn screen ON if a hardware alert triggers ---
        if (!screenActive && self->alertState != ALERT_NONE) {
            screenActive = true;
            lastInteractionTime = currentMillis; // Reset inactivity timer
            if (self->xI2CMutex != NULL && xSemaphoreTake(self->xI2CMutex, portMAX_DELAY) == pdTRUE) {
                oled_set_sleep(false);
                oled_clear();
                xSemaphoreGive(self->xI2CMutex);
            }
            Serial.println("[UI Task] OLED awakened by active sensor alarm!");
        }

        // --- 2. Push Button Polling (GPIO 21) ---
        bool buttonPressed = (digitalRead(PUSH_BUTTON_PIN) == LOW);
        if (buttonPressed) {
            if (buttonPressStartTime == 0) {
                buttonPressStartTime = currentMillis;
                buttonHandled = false;
            } else if (!buttonHandled && (currentMillis - buttonPressStartTime >= 3000)) {
                Serial.println("[Button] Long press detected. Entering Power Off Mode.");
                buttonHandled = true;
                self->enterPowerOffMode();
            }
        } else {
            // Button released
            if (buttonPressStartTime != 0 && !buttonHandled) {
                unsigned long pressDuration = currentMillis - buttonPressStartTime;
                if (pressDuration >= 50) { // Debounce threshold
                    lastInteractionTime = currentMillis;
                    
                    if (!screenActive) {
                        // Wake display up from screen saver
                        if (self->xI2CMutex != NULL && xSemaphoreTake(self->xI2CMutex, portMAX_DELAY) == pdTRUE) {
                            oled_set_sleep(false);
                            oled_clear();
                            xSemaphoreGive(self->xI2CMutex);
                        }
                        screenActive = true;
                        Serial.println("[UI Task] Display awakened by button press.");
                    }
                }
            }
            buttonPressStartTime = 0;
            buttonHandled = false;
        }

        // --- 3. OLED Display Timeout Handling ---
        if (screenActive && (currentMillis - lastInteractionTime >= SCREEN_TIMEOUT_MS)) {
            if (self->config.enableOLED && self->xI2CMutex != NULL) {
                if (xSemaphoreTake(self->xI2CMutex, portMAX_DELAY) == pdTRUE) {
                    oled_clear();
                    oled_set_sleep(true);
                    xSemaphoreGive(self->xI2CMutex);
                }
            }
            screenActive = false;
            Serial.println("[UI Task] Display timed out and entered sleep mode.");
        }

        // --- 4. OLED Rendering (Using cached network parameters, zero serial port overhead) ---
        if (self->config.enableOLED && self->xI2CMutex != NULL && (currentMillis - lastOLEDUpdateTime >= 1000)) {
            if (xSemaphoreTake(self->xI2CMutex, portMAX_DELAY) == pdTRUE) {
                oled_update_display(
                    self->temp, self->hum,
                    self->ax, self->ay, self->az,
                    self->vibration, self->tilt,
                    self->alertState,
                    self->netConnected, "Cellular", self->signalStrength
                );
                xSemaphoreGive(self->xI2CMutex);
            }
            lastOLEDUpdateTime = currentMillis;
        }

        vTaskDelay(pdMS_TO_TICKS(100)); // Poll every 100 ms
    }
}

// Global variable/static timer to throttle config fetches in Continuous Mode
static unsigned long lastConfigFetchTime = 0;

static float getJsonFloatValue(const String& json, const String& key) {
    int keyPos = json.indexOf("\"" + key + "\"");
    if (keyPos == -1) return -999.0f; // Indicate key not found
    int colonPos = json.indexOf(':', keyPos);
    if (colonPos == -1) return -999.0f;
    // Find next comma or closing brace
    int commaPos = json.indexOf(',', colonPos);
    int bracePos = json.indexOf('}', colonPos);
    int endPos = (commaPos != -1 && (bracePos == -1 || commaPos < bracePos)) ? commaPos : bracePos;
    if (endPos == -1) endPos = json.length();
    
    String valStr = json.substring(colonPos + 1, endPos);
    valStr.trim();
    return valStr.toFloat();
}

static String extractJson(const String& response) {
    int start = response.indexOf('{');
    int end = response.lastIndexOf('}');
    if (start != -1 && end != -1 && end > start) {
        return response.substring(start, end + 1);
    }
    return "";
}

void StateManager::loadPersistedConfig() {
    Preferences prefs;
    prefs.begin("cargosafe", true); // Open in read-only mode

    // Check if configuration exists by looking for a sentinel key
    if (prefs.isKey("initialized")) {
        config.samplingIntervalMs = prefs.getUInt("sample_int", config.samplingIntervalMs);
        config.uploadIntervalMs = prefs.getUInt("upload_int", config.uploadIntervalMs);
        config.mode = (SystemMode)prefs.getInt("sys_mode", (int)config.mode);
        
        shtConfig.temp_hi_set_limit = prefs.getFloat("t_hi_set", shtConfig.temp_hi_set_limit);
        shtConfig.temp_hi_clear_limit = prefs.getFloat("t_hi_clr", shtConfig.temp_hi_clear_limit);
        shtConfig.temp_lo_set_limit = prefs.getFloat("t_lo_set", shtConfig.temp_lo_set_limit);
        shtConfig.temp_lo_clear_limit = prefs.getFloat("t_lo_clr", shtConfig.temp_lo_clear_limit);
        
        shtConfig.hum_hi_set_limit = prefs.getFloat("h_hi_set", shtConfig.hum_hi_set_limit);
        shtConfig.hum_hi_clear_limit = prefs.getFloat("h_hi_clr", shtConfig.hum_hi_clear_limit);
        shtConfig.hum_lo_set_limit = prefs.getFloat("h_lo_set", shtConfig.hum_lo_set_limit);
        shtConfig.hum_lo_clear_limit = prefs.getFloat("h_lo_clr", shtConfig.hum_lo_clear_limit);
        
        adxlConfig.tiltThreshold = prefs.getFloat("tilt_lim", adxlConfig.tiltThreshold);
        adxlConfig.threshTap = prefs.getFloat("accel_th", adxlConfig.threshTap);
        
        Serial.println("[Config] Persisted configuration loaded from NVS.");
    } else {
        prefs.end();
        Serial.println("[Config] No NVS configuration found. Writing current defaults...");
        savePersistedConfig();
        return;
    }
    prefs.end();
}

void StateManager::savePersistedConfig() {
    Preferences prefs;
    prefs.begin("cargosafe", false); // Open in read-write mode
    
    prefs.putBool("initialized", true);
    prefs.putUInt("sample_int", config.samplingIntervalMs);
    prefs.putUInt("upload_int", config.uploadIntervalMs);
    prefs.putInt("sys_mode", (int)config.mode);
    
    prefs.putFloat("t_hi_set", shtConfig.temp_hi_set_limit);
    prefs.putFloat("t_hi_clr", shtConfig.temp_hi_clear_limit);
    prefs.putFloat("t_lo_set", shtConfig.temp_lo_set_limit);
    prefs.putFloat("t_lo_clr", shtConfig.temp_lo_clear_limit);
    
    prefs.putFloat("h_hi_set", shtConfig.hum_hi_set_limit);
    prefs.putFloat("h_hi_clr", shtConfig.hum_hi_clear_limit);
    prefs.putFloat("h_lo_set", shtConfig.hum_lo_set_limit);
    prefs.putFloat("h_lo_clr", shtConfig.hum_lo_clear_limit);
    
    prefs.putFloat("tilt_lim", adxlConfig.tiltThreshold);
    prefs.putFloat("accel_th", adxlConfig.threshTap);
    
    prefs.end();
    Serial.println("[Config] Configuration successfully saved to NVS.");
}

bool StateManager::fetchConfiguration() {
    if (!gsmInitialized || !gsm->isNetworkConnected()) {
        Serial.println("[Config] GSM not ready or offline. Skipping config fetch.");
        return false;
    }
    
    // Throttle config fetches in Continuous Mode to avoid excessive network traffic
    if (config.mode == SystemMode::MODE_CONTINUOUS) {
        if (lastConfigFetchTime != 0 && (millis() - lastConfigFetchTime < 300000)) {
            return false;
        }
    }
    lastConfigFetchTime = millis();
    
    // Construct config endpoint URL: /api/devices/config?device_id=YOUR_ID&api_key=YOUR_KEY
    String configUrl = "http://devicemanager.enetlk.com/api/devices/config?device_id=" + String(DEVICE_ID) + "&api_key=" + String(API_KEY);
    
    Serial.printf("[Config] Fetching configuration from: %s\n", configUrl.c_str());
    
    String responseBody = "";
    bool getSuccess = gsm->sendHTTPGet(configUrl, GSM_HTTP_HEADERS, responseBody);
    if (!getSuccess || responseBody.length() == 0) {
        Serial.println("[Config Error] Failed to fetch configuration from server.");
        return false;
    }
    
    // Extract JSON string from response body
    String jsonStr = extractJson(responseBody);
    if (jsonStr.length() == 0) {
        Serial.println("[Config Error] Response body does not contain valid JSON.");
        return false;
    }
    
    Serial.printf("[Config] Received JSON: %s\n", jsonStr.c_str());
    
    // Parse values from JSON
    float temp_hi_set = getJsonFloatValue(jsonStr, "temp_hi_set_limit");
    float temp_hi_clr = getJsonFloatValue(jsonStr, "temp_hi_clear_limit");
    float temp_lo_set = getJsonFloatValue(jsonStr, "temp_lo_set_limit");
    float temp_lo_clr = getJsonFloatValue(jsonStr, "temp_lo_clear_limit");
    
    float hum_hi_set = getJsonFloatValue(jsonStr, "hum_hi_set_limit");
    float hum_hi_clr = getJsonFloatValue(jsonStr, "hum_hi_clear_limit");
    float hum_lo_set = getJsonFloatValue(jsonStr, "hum_lo_set_limit");
    float hum_lo_clr = getJsonFloatValue(jsonStr, "hum_lo_clear_limit");
    
    float tilt_lim = getJsonFloatValue(jsonStr, "tilt_limit");
    float accel_th = getJsonFloatValue(jsonStr, "accelerometer_thresh");
    
    float sampling_int = getJsonFloatValue(jsonStr, "sampling_interval");
    float upload_int = getJsonFloatValue(jsonStr, "upload_interval");
    float mode_val = getJsonFloatValue(jsonStr, "mode");
    
    bool changed = false;
    bool modeChanged = false;
    
    // Update SHT30 alert settings
    if (temp_hi_set != -999.0f && temp_hi_set != shtConfig.temp_hi_set_limit) { shtConfig.temp_hi_set_limit = temp_hi_set; changed = true; }
    if (temp_hi_clr != -999.0f && temp_hi_clr != shtConfig.temp_hi_clear_limit) { shtConfig.temp_hi_clear_limit = temp_hi_clr; changed = true; }
    if (temp_lo_set != -999.0f && temp_lo_set != shtConfig.temp_lo_set_limit) { shtConfig.temp_lo_set_limit = temp_lo_set; changed = true; }
    if (temp_lo_clr != -999.0f && temp_lo_clr != shtConfig.temp_lo_clear_limit) { shtConfig.temp_lo_clear_limit = temp_lo_clr; changed = true; }
    
    if (hum_hi_set != -999.0f && hum_hi_set != shtConfig.hum_hi_set_limit) { shtConfig.hum_hi_set_limit = hum_hi_set; changed = true; }
    if (hum_hi_clr != -999.0f && hum_hi_clr != shtConfig.hum_hi_clear_limit) { shtConfig.hum_hi_clear_limit = hum_hi_clr; changed = true; }
    if (hum_lo_set != -999.0f && hum_lo_set != shtConfig.hum_lo_set_limit) { shtConfig.hum_lo_set_limit = hum_lo_set; changed = true; }
    if (hum_lo_clr != -999.0f && hum_lo_clr != shtConfig.hum_lo_clear_limit) { shtConfig.hum_lo_clear_limit = hum_lo_clr; changed = true; }
    
    // Update ADXL345 alert settings
    if (tilt_lim != -999.0f && tilt_lim != adxlConfig.tiltThreshold) { adxlConfig.tiltThreshold = tilt_lim; changed = true; }
    if (accel_th != -999.0f && accel_th != adxlConfig.threshTap) { adxlConfig.threshTap = accel_th; changed = true; }
    
    // Update intervals (convert seconds to milliseconds)
    if (sampling_int != -999.0f) {
        uint32_t newSampIntMs = (uint32_t)(sampling_int * 1000.0f);
        if (newSampIntMs != config.samplingIntervalMs) {
            config.samplingIntervalMs = newSampIntMs;
            changed = true;
        }
    }
    
    if (upload_int != -999.0f) {
        uint32_t newUploadIntMs = (uint32_t)(upload_int * 1000.0f);
        if (newUploadIntMs != config.uploadIntervalMs) {
            config.uploadIntervalMs = newUploadIntMs;
            changed = true;
        }
    }
    
    // Update system mode
    if (mode_val != -999.0f) {
        SystemMode newMode = (mode_val == 1.0f) ? SystemMode::MODE_CONTINUOUS : SystemMode::MODE_LARGE_INTERVAL;
        if (newMode != config.mode) {
            config.mode = newMode;
            changed = true;
            modeChanged = true;
        }
    }
    
    if (changed) {
        Serial.println("[Config] Settings updated from server. Saving to NVS...");
        savePersistedConfig();
        
        // Re-validate and correct configuration
        validateAndCorrectConfig(config);
        
        if (modeChanged) {
            Serial.println("[Config] System Mode changed! Restarting ESP32 to apply...");
            delay(1000);
            ESP.restart();
        } else {
            // Apply sensor changes dynamically to hardware registers (with mutex protection)
            if (shtInitialized && xI2CMutex != NULL) {
                if (xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
                    sht30_init(shtConfig);
                    xSemaphoreGive(xI2CMutex);
                    Serial.println("[Config] SHT30 hardware alert limits updated.");
                }
            }
            if (adxlInitialized && xI2CMutex != NULL) {
                if (xSemaphoreTake(xI2CMutex, portMAX_DELAY) == pdTRUE) {
                    adxl345_init(&Wire, adxlConfig);
                    xSemaphoreGive(xI2CMutex);
                    Serial.println("[Config] ADXL345 hardware thresholds updated.");
                }
            }
        }
    } else {
        Serial.println("[Config] Fetch complete. No changes detected.");
    }
    
    return true;
}