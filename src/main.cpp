#include <Arduino.h>
#include "StateManager.h"
#include "A7670SA_Manager.h"
#include "config.h"

// Instantiate GSM Manager using HW Serial
A7670SA_Manager gsm(Serial1, GSM_PWRKEY_PIN, GSM_TX_PIN, GSM_RX_PIN);

// FSM Configuration Structure
SystemConfig config;

// Create State Manager instance
StateManager stateManager(config, gsm);

void setup() {
    Serial.begin(115200);
    // Give Serial connection time to stabilize
    delay(1000);
    
    // Initialize standard status LED pin
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
    config.mode = SystemMode::MODE_LARGE_INTERVAL; // Explicitly choose SystemMode::MODE_LARGE_INTERVAL or SystemMode::MODE_CONTINUOUS
    
    // --- Configure intervals & features ---
    config.samplingIntervalMs  = 30000;    // Poll sensors every 2s (normal sample rate)
    config.uploadIntervalMs    = 30000;  // Upload telemetry every 2 minutes (120s)
    config.activeMonitorTimeMs = 60000;   // Keep-awake duration after alert
    config.enableSDLogging     = true;
    config.enableOLED          = true;
    
    // =========================================================================
    // INTERVAL CONFIGURATION EXAMPLES:
    // 
    // --- LARGE INTERVAL MODE (FSM / Deep Sleep Cycles) ---
    // 1. GSM Power ON/OFF Method (Modem turns fully off during sleep, saves max power)
    //    Strategy chosen: POWER_OFF (Requires Sampling >= 30 seconds)
    //    config.samplingIntervalMs = 60000; // Deep sleep for 10 minutes
    //    config.uploadIntervalMs   = 60000; 
    // 
    // 2. GSM Sleep Method (Modem sleeps and wakes up, faster connections)
    //    Strategy chosen: SLEEP (Requires 30 seconds > Sampling >= 10 seconds)
    //    config.samplingIntervalMs = 30000;  // Deep sleep for 20 seconds
    //    config.uploadIntervalMs   = 30000;  
    // 
    // 3. GSM Fully ON Method (Modem remains active, short deep sleep)
    //    Strategy chosen: KEEP_ON (Requires 10 seconds > Sampling >= 5 seconds)
    //    config.samplingIntervalMs = 15000;   // Deep sleep for 8 seconds
    //    config.uploadIntervalMs   = 15000;   
    // 
    // --- CONTINUOUS MODE (RTOS Multitasking / Awake continuously) ---
    // 4. High Sampling Frequency (Fast active tracking)
    //    config.samplingIntervalMs = 100;    // Poll sensors at 10Hz
    //    config.uploadIntervalMs   = 10000;  // Upload telemetry every 10 seconds
    // 
    // 5. Normal Continuous Frequency (Standard responsive tracking)
    //    config.samplingIntervalMs = 2000;   // Poll sensors every 2 seconds
    //    config.uploadIntervalMs   = 30000;  // Upload telemetry every 30 seconds
    // =========================================================================
    
    Serial.println("[MAIN] Starting CargoSafe State Machine...");
    stateManager.begin(config);
}

void loop() {
    // Toggle status LED (heartbeat)
    static unsigned long lastLEDToggle = 0;
    if (millis() - lastLEDToggle >= 500) {
        lastLEDToggle = millis();
        digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    }
    
    // Yield the loopTask to let FreeRTOS tasks run smoothly
    delay(10);
}