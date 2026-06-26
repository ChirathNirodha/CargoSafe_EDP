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
    
    lat = "0.0";
    lon = "0.0";
    savedAdxlInterrupt = 0;
    savedShtStatus = 0;
    buttonPressStartTime = 0;
    buttonHandled = false;
    
    lastSampleTime = 0;
    lastUploadTime = 0;
    lastAlertTriggerTime = 0;
    sampleTimeMillis = 0;
    sampleTimeUTC = "";
}

void StateManager::begin(const SystemConfig& cfg) {
    config = cfg;
    bootCount++;
    Serial.printf("[SYSTEM] Boot Count: %d\n", bootCount);
    
    // Configure push button GPIO
    pinMode(PUSH_BUTTON_PIN, INPUT_PULLUP);
    
    // Set SHT and ADXL driver configs to match our system settings
    shtConfig.i2c_address = SHT30_I2C_ADDRESS;
    shtConfig.alert_pin = SHT_ALERT_PIN;
    
    adxlConfig.i2c_address = ADXL345_I2C_ADDRESS;

    // Transition to init state immediately
    currentState = SystemState::STATE_INIT;
}

void StateManager::update() {
    // 1. Monitor push button for long press (3 seconds -> Power Off)
    bool currentButtonState = digitalRead(PUSH_BUTTON_PIN);
    if (currentButtonState == LOW) {
        if (buttonPressStartTime == 0) {
            buttonPressStartTime = millis();
            buttonHandled = false;
        } else if (!buttonHandled && (millis() - buttonPressStartTime >= 3000)) {
            buttonHandled = true;
            Serial.println("[SYSTEM] Long press detected! Entering Power Off Mode...");
            enterPowerOffMode();
        }
    } else {
        if (buttonPressStartTime != 0 && !buttonHandled) {
            unsigned long pressDuration = millis() - buttonPressStartTime;
            if (pressDuration >= 50 && pressDuration < 3000) {
                Serial.println("[Button] Short press detected.");
            }
        }
        buttonPressStartTime = 0;
        buttonHandled = false;
    }

    // 2. FSM Execution
    switch (currentState) {
        case SystemState::STATE_INIT:
            doInit();
            break;
        case SystemState::STATE_POLL:
            doPoll();
            break;
        case SystemState::STATE_LOG_DATA:
            doLog();
            break;
        case SystemState::STATE_COMMUNICATE:
            doCommunicate();
            break;
        case SystemState::STATE_SLEEP_PREPARE:
            doSleep();
            break;
    }
}

void StateManager::doInit() {
    Serial.println("[FSM] Entering STATE_INIT");
    
    // 1. Initialize I2C bus
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    
    // Read early wakeup sources if we woke up from EXT1 (Deep Sleep Wakeup)
    esp_sleep_wakeup_cause_t wakeup_cause = esp_sleep_get_wakeup_cause();
    savedAdxlInterrupt = 0;
    savedShtStatus = 0;
    
    if (wakeup_cause == ESP_SLEEP_WAKEUP_EXT1) {
        uint64_t ext1_status = esp_sleep_get_ext1_wakeup_status();
        Serial.printf("[FSM] Woke up from EXT1. Wakeup status bitmask: 0x%llX\n", ext1_status);
        
        // 1. Check if ADXL345 triggered the wakeup
        if (ext1_status & (1ULL << ADXL_INT1_PIN)) {
            savedAdxlInterrupt = adxl345_read_interrupt_source(&Wire, ADXL345_I2C_ADDRESS);
            Serial.printf("[FSM] Wakeup caused by ADXL345. Saved early INT_SOURCE: 0x%02X\n", savedAdxlInterrupt);
        }
        
        // 2. Check if SHT30D triggered the wakeup
        if (ext1_status & (1ULL << SHT_ALERT_PIN)) {
            rtcShtAlertTriggered = true;
            Wire.beginTransmission(SHT30_I2C_ADDRESS);
            Wire.write(0xF3); // Read Status Command MSB
            Wire.write(0x2D); // Read Status Command LSB
            if (Wire.endTransmission() == 0 && Wire.requestFrom((uint8_t)SHT30_I2C_ADDRESS, (uint8_t)3) == 3) {
                uint8_t msb = Wire.read();
                uint8_t lsb = Wire.read();
                Wire.read(); // CRC
                savedShtStatus = (msb << 8) | lsb;
                Serial.printf("[FSM] Wakeup caused by SHT30D. Saved early Status: 0x%04X\n", savedShtStatus);
            }
        }
        rtcAlertTriggered = true;
    }
    
    // 2. Initialize OLED if enabled
    if (config.enableOLED) {
        oled_init();
        oled_draw_boot_screen();
    }
    
    // 3. Initialize SHT30
    shtInitialized = sht30_init(shtConfig);
    if (!shtInitialized) {
        Serial.println("[FSM Error] SHT30 Init Failed.");
    }
    
    // 4. Initialize ADXL345
    // Enable Single Tap (Shock) and Free-fall interrupts for all modes to capture transient shocks
    adxlConfig.intEnable = 0x44; // Single_Tap (0x40) + Free_Fall (0x04)
    adxlConfig.intMap = 0x00;    // Route to INT1
    
    adxlInitialized = adxl345_init(&Wire, adxlConfig);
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
    if (config.mode == SystemMode::MODE_SIMPLE) {
        if (millis() - lastSampleTime < config.samplingIntervalMs) {
            return;
        }
    }
    
    // Capture the exact moment of sampling
    sampleTimeMillis = millis();
    sampleTimeUTC = getUTCFormattedTime(getSampleUTCEpoch(sampleTimeMillis));
    
    Serial.println("[FSM] Entering STATE_POLL");
    
    // 1. Read SHT30 Temperature and Humidity
    if (shtInitialized) {
        sht30_fetch_data(temp, hum);
    }
    
    // 2. Read ADXL345 Acceleration, Tilt, and Vibration
    if (adxlInitialized) {
        adxl345_read_accel(ax, ay, az);
        tilt = adxl345_calculate_tilt(ax, ay, az);
        
        // Measure vibration dynamically
        vibration = adxl345_measure_vibration(&Wire, adxlConfig.i2c_address);
    }
    
    // 3. Determine active alerts (utilizing cached interrupt on wakeup to prevent driver reset clearing)
    alertState = ALERT_NONE;
    if (shtInitialized) {
        uint16_t status = 0;
        if (savedShtStatus != 0) {
            status = savedShtStatus;
            savedShtStatus = 0; // Clear cached register after reading
            Serial.printf("[FSM] Using saved early SHT30D status: 0x%04X\n", status);
        } else {
            Wire.beginTransmission(SHT30_I2C_ADDRESS);
            Wire.write(0xF3); // Read Status Command MSB
            Wire.write(0x2D); // Read Status Command LSB
            if (Wire.endTransmission() == 0 && Wire.requestFrom((uint8_t)SHT30_I2C_ADDRESS, (uint8_t)3) == 3) {
                uint8_t msb = Wire.read();
                uint8_t lsb = Wire.read();
                Wire.read(); // CRC
                status = (msb << 8) | lsb;
            }
        }
        
        if (status != 0) {
            bool tempAlert = (status & (1 << 10)) != 0;
            bool humAlert = (status & (1 << 11)) != 0;
            if (tempAlert) {
                if (temp >= shtConfig.temp_hi_set_limit) {
                    alertState |= ALERT_TEMP_HI;
                } else if (temp <= shtConfig.temp_lo_set_limit) {
                    alertState |= ALERT_TEMP_LO;
                }
            }
            if (humAlert) {
                if (hum >= shtConfig.hum_hi_set_limit) {
                    alertState |= ALERT_HUM_HI;
                } else if (hum <= shtConfig.hum_lo_set_limit) {
                    alertState |= ALERT_HUM_LO;
                }
            }
        }
    }
    if (adxlInitialized) {
        uint8_t source = 0;
        if (savedAdxlInterrupt != 0) {
            source = savedAdxlInterrupt;
            savedAdxlInterrupt = 0; // Clear cached interrupt after reading
            Serial.printf("[FSM] Using saved early ADXL interrupt source: 0x%02X\n", source);
        } else {
            source = adxl345_read_interrupt_source(&Wire, adxlConfig.i2c_address);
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
        
        oled_update_display(
            temp, hum, 
            ax, ay, az, 
            vibration, tilt, 
            alertState, 
            connected, "Cellular", csq
        );
    }
    
    currentState = SystemState::STATE_LOG_DATA;
}

void StateManager::doLog() {
    Serial.println("[FSM] Entering STATE_LOG_DATA");
    
    if (config.enableSDLogging && sdInitialized) {
        sd_log_data("/sensor_log.csv", sampleTimeUTC, temp, hum, ax, ay, az, lat, lon, alertState);
    }
    
    // State transition logic based on mode configurations
    if (config.mode == SystemMode::MODE_LARGE_INTERVAL) {
        // Large intervals always communicate and sleep on every cycle
        currentState = SystemState::STATE_COMMUNICATE;
    } else if (config.mode == SystemMode::MODE_SIMPLE) {
        // Simple mode: check if it's time to upload periodic data
        if (millis() - lastUploadTime >= config.uploadIntervalMs) {
            currentState = SystemState::STATE_COMMUNICATE;
        } else {
            lastSampleTime = millis();
            currentState = SystemState::STATE_POLL;
        }
    } else if (config.mode == SystemMode::MODE_CONTINUOUS) {
        // Continuous mode: upload immediately on exceptions (shock/thermal/tilt alarms)
        if (alertState != ALERT_NONE) {
            currentState = SystemState::STATE_COMMUNICATE;
            lastAlertTriggerTime = millis();
        } else if (millis() - lastUploadTime >= config.uploadIntervalMs) {
            currentState = SystemState::STATE_COMMUNICATE;
        } else {
            currentState = SystemState::STATE_SLEEP_PREPARE; // Enter light sleep until next sample
        }
    }
}

void StateManager::doCommunicate() {
    Serial.println("[FSM] Entering STATE_COMMUNICATE");
    
    // In Large Interval mode, the GSM transceiver was off; power it on now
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
            delay(1000);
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
        String currentLat = "0.0";
        String currentLon = "0.0";
        if (gsm->getGPSLocation(currentLat, currentLon)) {
            lat = currentLat;
            lon = currentLon;
            Serial.printf("[FSM GPS] Location acquired: %s, %s\n", lat.c_str(), lon.c_str());
        } else if (gsm->getTriangulationLocation(currentLat, currentLon)) {
            lat = currentLat;
            lon = currentLon;
            Serial.printf("[FSM Triangulation] Location acquired: %s, %s\n", lat.c_str(), lon.c_str());
        } else {
            Serial.println("[FSM Location] No fix obtained.");
        }
    }
    
    if (gsmInitialized && gsm->isNetworkConnected()) {
        // Construct standard JSON payload
        String payload = buildJSONPayload(
            sampleTimeUTC,
            temp, hum, ax, ay, az, 
            vibration, tilt, 
            lat, lon, 
            alertState
        );
        
        Serial.println("[FSM] Uploading HTTP Payload...");
        bool success = gsm->sendHTTPPost(SERVER_URL, "", payload);
        
        if (success) {
            Serial.println("[FSM] HTTP Upload Successful.");
            lastUploadTime = millis();
            rtcLastUploadTime = lastUploadTime;
        } else {
            Serial.println("[FSM Error] HTTP Upload Failed.");
        }
    } else {
        Serial.println("[FSM Error] GSM Offline. Cannot upload.");
    }
    
    // Shut down cellular transceivers in Large Interval Mode before sleep
    if (config.mode == SystemMode::MODE_LARGE_INTERVAL) {
        if (config.samplingIntervalMs > GSM_POWER_OFF_THRESHOLD_MS) { // Only power off if the next sample is more than 5 minutes away
            Serial.println("[FSM] Powering off GSM module for deep sleep.");    
            gsm->powerOffGPS();
            gsm->powerOff();
            gsmInitialized = false;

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
            oled_clear();
            oled_set_sleep(true);
        }
        
        // If SHT30 alert triggered wakeup, stop SHT30 alerts to clear the pin level and prevent loops
        if (rtcShtAlertTriggered) {
            Serial.println("[FSM] SHT30 Alert wakeup detected. Stopping SHT30 alerts for this sleep cycle.");
            sht30_stop_alerts();
            rtcShtAlertTriggered = false; // Reset the flag
        }
        
        // Map wakeup pins and timer
        configureDeepSleepWakeups();
        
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
                savedAdxlInterrupt = adxl345_read_interrupt_source(&Wire, adxlConfig.i2c_address);
                Serial.printf("[FSM] Woken by ADXL345. Saved early INT_SOURCE: 0x%02X\n", savedAdxlInterrupt);
            }
            if (digitalRead(SHT_ALERT_PIN) == HIGH) {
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
    
    // Initialize ADXL_INT1_PIN (GPIO 4) as RTC input with pull-down
    rtc_gpio_init((gpio_num_t)ADXL_INT1_PIN);
    rtc_gpio_set_direction((gpio_num_t)ADXL_INT1_PIN, RTC_GPIO_MODE_INPUT_ONLY);
    rtc_gpio_pulldown_en((gpio_num_t)ADXL_INT1_PIN);
    rtc_gpio_pullup_dis((gpio_num_t)ADXL_INT1_PIN);
    
    // Initialize SHT_ALERT_PIN (GPIO 6) as RTC input with pull-down
    rtc_gpio_init((gpio_num_t)SHT_ALERT_PIN);
    rtc_gpio_set_direction((gpio_num_t)SHT_ALERT_PIN, RTC_GPIO_MODE_INPUT_ONLY);
    rtc_gpio_pulldown_en((gpio_num_t)SHT_ALERT_PIN);
    rtc_gpio_pullup_dis((gpio_num_t)SHT_ALERT_PIN);
    
    // 2. Enable ext1 wakeup for both ADXL INT1 (GPIO 4) and SHT Alert (GPIO 6) pins (both active high)
    uint64_t ext1_bitmask = (1ULL << ADXL_INT1_PIN) | (1ULL << SHT_ALERT_PIN);
    esp_sleep_enable_ext1_wakeup(ext1_bitmask, ESP_EXT1_WAKEUP_ANY_HIGH);
    
    // 3. Enable timer wakeup based on configured upload interval
    uint64_t sleepTimeUs = (uint64_t)config.uploadIntervalMs * 1000;
    esp_sleep_enable_timer_wakeup(sleepTimeUs);
}

void StateManager::enterPowerOffMode() {
    Serial.println("[FSM] Powering off components and disabling interrupts...");
    // 1. Put all components in lowest power state and turn off sensor interrupts
        // 1. Turn off GSM module transceivers and GPS
    if (gsmInitialized) {
        gsm->powerOffGPS();
        gsm->powerOff();
        gsmInitialized = false;
    }
    
        // 2. Disable SHT30D alert generator
    sht30_stop_alerts();
    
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
    
    // 2. Configure PUSH_BUTTON_PIN as the absolute ONLY wakeup source
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
    
    // Since PUSH_BUTTON_PIN (GPIO 48) is not an RTC GPIO, we use light sleep for power off mode:
    gpio_wakeup_enable((gpio_num_t)PUSH_BUTTON_PIN, GPIO_INTR_LOW_LEVEL);
    esp_sleep_enable_gpio_wakeup();
    
    Serial.println("[SYSTEM] Entering Power Off Sleep (Light Sleep).");
    Serial.flush();
    delay(100);
    
    // Enter Light Sleep
    esp_light_sleep_start();
    
    // Clean up wakeup configuration
    gpio_wakeup_disable((gpio_num_t)PUSH_BUTTON_PIN);
    
    // Wake up: clear OLED sleep and restart/reinitialize
    if (config.enableOLED) {
        oled_set_sleep(false);
        oled_clear();
        oled_print_text("System waking...", 12, 16);
    }
    
    Serial.println("[SYSTEM] Woken up from Power Off Sleep. Reinitializing...");
    
    // Call begin() to reconfigure pins and variables, then enter STATE_INIT
    begin(config);
}