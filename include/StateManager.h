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
#include <Preferences.h>

// Include FreeRTOS library headers
#include "freertos/FreeRTOS.h"
#include "freertos/task.h" 
#include "freertos/semphr.h"
#include "freertos/queue.h"

enum class SystemMode {
    MODE_LARGE_INTERVAL,    // Deep sleep between sparse cycles (>5 min)
    MODE_CONTINUOUS         // Fast sampling, SD log, event-driven cellular
};

enum class SystemState {
    STATE_INIT,
    STATE_POLL,
    STATE_LOG_DATA,
    STATE_COMMUNICATE,
    STATE_SLEEP_PREPARE
};

struct TelemetryData {
    float temp;
    float hum;
    float ax, ay, az;
    float tilt;
    float vibration;
    uint8_t alertState;
    char timestamp[25];
};

enum class GsmSleepStrategy {
    POWER_OFF,  // Power OFF modem completely during sleep (Sufficient time)
    SLEEP,      // Put modem to low-power Sleep mode during sleep
    KEEP_ON     // Keep modem fully ON and active (Short interval)
};

struct SystemConfig {
    SystemMode mode              = SystemMode::MODE_CONTINUOUS;
    uint32_t samplingIntervalMs  = 5000;    // Time between polls
    uint32_t uploadIntervalMs    = 60000;   // Time between normal server posts
    uint32_t activeMonitorTimeMs = 60000;   // Stay awake duration after alert (Continuous Mode)
    bool enableSDLogging         = true;
    bool enableOLED              = true;
    GsmSleepStrategy gsmStrategy = GsmSleepStrategy::KEEP_ON; // Automatically set by validation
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
    
    // Cached cellular network values to prevent serial port contention
    bool netConnected;
    int signalStrength;

    String lat;
    String lon;
    uint8_t savedAdxlInterrupt;
    uint16_t savedShtStatus;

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
    
    // Configuration persistence and retrieval
    void loadPersistedConfig();
    void savePersistedConfig();
    bool fetchConfiguration();

    // FreeRTOS Handles
    SemaphoreHandle_t xI2CMutex;
    SemaphoreHandle_t xGPSMutex;
    QueueHandle_t xTelemetryQueue;
    SemaphoreHandle_t xAlertSemaphore;

public:
    StateManager(const SystemConfig& cfg, A7670SA_Manager& gsmInstance);

    // Initializer called in main setup()
    void begin(const SystemConfig& cfg);

    // Validates and corrects user configuration parameters in-place on startup
    static void validateAndCorrectConfig(SystemConfig& config);

    // Static wait callback to handle OLED page cycling during blocking network pauses
    static void oledWaitCallback(uint32_t ms);

    // Core state loop update called in main loop()
    void update();
    
    // Thread-safe method to read GPS data
    void readGPSThreadSafe(String& outlat, String& outlon);
    // Thread-safe method to write GPS data
    void writeGPSThreadSafe(const String& newlat, const String& newlon);

    // FreeRTOS tasks
    static void vSensorSamplingTask(void* pvParameters);
    static void vDataLoggingTask(void* pvParameters);
    static void vCellularTelemetryTask(void* pvParameters);
    static void vUserInterfaceTask(void* pvParameters);
};

#endif // STATE_MANAGER_H
