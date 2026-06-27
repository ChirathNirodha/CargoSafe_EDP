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
    config.mode = SystemMode::MODE_CONTINUOUS; // Explicitly choose SystemMode::MODE_LARGE_INTERVAL or SystemMode::MODE_CONTINUOUS
    
    // --- Configure intervals & features ---
    config.samplingIntervalMs  = 100;    // Poll sensors every 2s (normal sample rate)
    config.uploadIntervalMs    = 10000;  // Upload telemetry every 2 minutes (120s)
    config.activeMonitorTimeMs = 60000;   // Keep-awake duration after alert
    config.enableSDLogging     = true;
    config.enableOLED          = true;
    
    // =========================================================================
    // INTERVAL CONFIGURATION EXAMPLES:
    // 
    // --- LARGE INTERVAL MODE (FSM / Deep Sleep Cycles) ---
    // 1. GSM Power ON/OFF Method (Modem turns fully off during sleep, saves max power)
    //    Sampling: 2000 ms | Upload: 600000 ms (10 minutes)
    // 
    // 2. GSM Sleep Method (Modem sleeps and wakes up, faster connections)
    //    Sampling: 2000 ms | Upload: 120000 ms (2 minutes)
    // 
    // 3. GSM Fully ON Method (Modem stays connected, edge case FSM)
    //    Sampling: 5000 ms | Upload: 65000 ms (65 seconds)
    // 
    // --- CONTINUOUS MODE (RTOS Multitasking / Awake continuously) ---
    // 4. High Sampling Frequency (Fast active tracking)
    //    Sampling: 100 ms  | Upload: 10000 ms (10 seconds)
    // 
    // 5. Normal Continuous Frequency (Standard responsive tracking)
    //    Sampling: 2000 ms | Upload: 30000 ms (30 seconds)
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