#ifndef STATE_MANAGER_H
#define STATE_MANAGER_H

#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "SHT30D_Manager.h"
#include "ADXL345_Manager.h"
#include "OLED_Manager.h"
#include "SDCARD_Manager.h"
#include "A7670SA_Manager.h"

enum class SystemMode {
    MODE_SIMPLE,            // Active polling, no sleep
    MODE_LARGE_INTERVAL,    // Deep sleep between sparse cycles (>5 min)
    MODE_CONTINUOUS         // Fast sampling, SD log, light sleep, exception cellular
};

enum class SystemState {
    STATE_INIT,
    STATE_POLL,
    STATE_LOG_DATA,
    STATE_COMMUNICATE,
    STATE_SLEEP_PREPARE
};

struct SystemConfig {
    SystemMode mode              = SystemMode::MODE_SIMPLE;
    uint32_t samplingIntervalMs  = 5000;    // Time between polls
    uint32_t uploadIntervalMs    = 60000;   // Time between normal server posts
    uint32_t activeMonitorTimeMs = 60000;   // Stay awake duration after alert (Continuous Mode)
    bool enableSDLogging         = true;
    bool enableOLED              = true;
};

class StateManager {
private:
    SystemState currentState;
    SystemConfig config;

    // Peripheral Managers
    A7670SA_Manager* gsm;
    ADXL345_CONFIG adxlConfig;
    SHT30_CONFIG shtConfig;

    // Telemetry and state variables
    float temp;
    float hum;
    float ax, ay, az;
    float tilt;
    float vibration;
    uint8_t alertState;
    
    bool gsmInitialized;
    bool sdInitialized;
    bool adxlInitialized;
    bool shtInitialized;

    String lat;
    String lon;
    uint8_t savedAdxlInterrupt;
    uint16_t savedShtStatus;

    // Button tracking variables
    unsigned long buttonPressStartTime;
    bool buttonHandled;

    // Time tracking variables
    unsigned long lastSampleTime;
    unsigned long lastUploadTime;
    unsigned long lastAlertTriggerTime;
    unsigned long sampleTimeMillis;
    String sampleTimeUTC;

    // Internal FSM action methods
    void doInit();
    void doPoll();
    void doLog();
    void doCommunicate();
    void doSleep();

    // Helper functions
    void configureDeepSleepWakeups();
    void enterPowerOffMode();

public:
    StateManager(const SystemConfig& cfg, A7670SA_Manager& gsmInstance);

    // Initializer called in main setup()
    void begin(const SystemConfig& cfg);

    // Core state loop update called in main loop()
    void update();
};

#endif // STATE_MANAGER_H
