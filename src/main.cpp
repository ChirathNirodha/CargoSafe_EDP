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
    
    // --- Select Operational Profile Mode ---
    // - SystemMode::MODE_SIMPLE: Continuous active polling, no sleep.
    // - SystemMode::MODE_LARGE_INTERVAL: Deep sleep between sparse upload cycles (>5 min).
    // - SystemMode::MODE_CONTINUOUS: Fast sampling/SD logging, light sleep, event-driven cellular uploads.
    config.mode = SystemMode::MODE_LARGE_INTERVAL; 
    
    // --- Configure intervals & features ---
    config.samplingIntervalMs  = 60000;    // Poll sensors every 60s
    config.uploadIntervalMs    = 60000;   // Post telemetry to server every 60s
    config.activeMonitorTimeMs = 60000;   // Keep-awake duration after alert
    config.enableSDLogging     = true;
    config.enableOLED          = true;
    
    Serial.println("[MAIN] Starting CargoSafe State Machine...");
    stateManager.begin(config);
}

void loop() {
    // Orcherstrate sensor sampling, SD logging, network uploads, and sleep sequences
    stateManager.update();
    
    // Toggle status LED (heartbeat)
    static unsigned long lastLEDToggle = 0;
    if (millis() - lastLEDToggle >= 500) {
        lastLEDToggle = millis();
        digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    }
}