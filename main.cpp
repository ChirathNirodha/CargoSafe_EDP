#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "SDCARD_Manager.h"
#include "OLED_Manager.h"
#include "SHT30D_Manager.h"
#include "ADXL345_Manager.h"
#include "A7670SA_Manager.h"
#include "utility.h"

// Telemetry & Timing States
unsigned long lastSampleTime = 0;
unsigned long lastTelemetryTime = 0;
unsigned long lastLocationTime = 0;
#define TELEMETRY_INTERVAL 60000 // Send telemetry every 60 seconds

// SHT30-D States
bool lastAlertState = false;
float currentTemp = 0.0;
float currentHum = 0.0;
bool hasReadings = false;

// ADXL345 States
bool adxlInitialized = false;
float currentX = 0.0;
float currentY = 0.0;
float currentZ = 0.0;
unsigned long lastShockTime = 0;
float lastShockG = 0.0;

// Cellular & Location States
A7670SA_Manager gsm(Serial1, GSM_PWRKEY_PIN, GSM_TX_PIN, GSM_RX_PIN);
bool gsmInitialized = false;
String currentLat = "0.0";
String currentLon = "0.0";
bool hasLocationFix = false;

// SD and Button States
bool sdInitialized = false;
bool lastButtonState = HIGH;

// OLED Page Cycling State
enum OLEDPage {
    PAGE_SENSOR,
    PAGE_NETWORK
};
OLEDPage currentPage = PAGE_SENSOR;


// Helper to dynamically display either the current raw sensor values or a detailed alert page
void displayAlertOrSensorData(bool alertActive) {
    bool shockActive = (lastShockTime != 0 && (millis() - lastShockTime < 5000));
    
    if (alertActive || shockActive) {
        String alerts[4];
        int alertCount = 0;
        
        if (alertActive) {
            uint8_t cause = sht30_get_alert_cause(currentTemp, currentHum);
            if (cause & SHT30_ALERT_TEMP_HI) {
                char buf[32];
                snprintf(buf, sizeof(buf), "TEMP HI: %.1f C", currentTemp);
                alerts[alertCount++] = String(buf);
            }
            if (cause & SHT30_ALERT_TEMP_LO) {
                char buf[32];
                snprintf(buf, sizeof(buf), "TEMP LO: %.1f C", currentTemp);
                alerts[alertCount++] = String(buf);
            }
            if (cause & SHT30_ALERT_HUM_HI) {
                char buf[32];
                snprintf(buf, sizeof(buf), "HUM HI: %.1f %%", currentHum);
                alerts[alertCount++] = String(buf);
            }
            if (cause & SHT30_ALERT_HUM_LO) {
                char buf[32];
                snprintf(buf, sizeof(buf), "HUM LO: %.1f %%", currentHum);
                alerts[alertCount++] = String(buf);
            }
        }
        
        if (shockActive) {
            char buf[32];
            snprintf(buf, sizeof(buf), "SHOCK: %.2f G", lastShockG);
            alerts[alertCount++] = String(buf);
        }
        
        // Pass up to 4 alerts to the display
        oled_show_alert_page(
            alertCount > 0 ? alerts[0].c_str() : "",
            alertCount > 1 ? alerts[1].c_str() : "",
            alertCount > 2 ? alerts[2].c_str() : "",
            alertCount > 3 ? alerts[3].c_str() : ""
        );
    } else {
        if (currentPage == PAGE_SENSOR) {
            oled_show_sensor_page(currentTemp, currentHum, currentX, currentY, currentZ);
        } else if (currentPage == PAGE_NETWORK) {
            bool connected = false;
            int csq = 99;
            if (gsmInitialized) {
                connected = gsm.isNetworkConnected();
                String csqRes = gsm.sendCustomAT("AT+CSQ", 1000, false);
                int pos = csqRes.indexOf("+CSQ: ");
                if (pos != -1) {
                    csq = csqRes.substring(pos + 6, csqRes.indexOf(',', pos)).toInt();
                }
            }
            oled_show_network_page(connected, "Cellular", csq);
        }
    }
}

void setup() {
    Serial.begin(115200);
    while (!Serial) { delay(10); }

    pinMode(PUSH_BUTTON_PIN, INPUT_PULLUP);
    pinMode(LED_PIN, OUTPUT);

    Serial.println("Initializing SHT30-D Sensor, OLED, SD Card, and GSM...");

    // 1. Initialize I2C Bus using pins from config.h
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

    // 2. Initialize OLED Display
    if (!oled_init()) {
        Serial.println("OLED initialization failed");
        for (;;); // Halt
    }
    oled_print_text("CargoSafe Monitor", 12, 2);
    oled_print_text("Initializing...", 8, 24);

    // 3. Initialize SHT30 Sensor
    if (sht30_init()) {
        Serial.println("SHT30 Periodic mode started successfully. Alerts are active.");
    } else {
        Serial.println("Failed to start SHT30.");
        oled_clear();
        oled_print_text("SHT30 Start Failed!", 0, 0);
        delay(1000);
    }

    // 4. Initialize ADXL345 Accelerometer & Configure Interrupts
    pinMode(ADXL_INT1_PIN, INPUT);
    adxlInitialized = adxl345_init(&Wire);
    if (adxlInitialized) {
        Serial.println("ADXL345 Accelerometer initialized successfully.");
    } else {
        Serial.println("Failed to initialize ADXL345.");
        oled_clear();
        oled_print_text("ADXL345 Start Failed!", 0, 0);
        delay(1000);
    }

    // 5. Initialize GSM Module
    oled_clear();
    oled_print_text("Booting GSM...", 12, 24);
    gsm.begin(115200);
    gsm.powerOn();
    gsm.powerOnGPS();
    gsmInitialized = true;

     // 6. Initialize SD Card
    sdInitialized = sd_init();
    if (sdInitialized) {
        Serial.println("[SD] SD Card successfully initialized.");
        // Initialize CSV file if not exists
        const char* csvPath = "/sensor_log.csv";
        if (!sd_file_exists(csvPath)) {
            sd_log_data(csvPath, 0.0, 0.0, 0.0, 0.0, 0.0, "0.0", "0.0", 0, false);
        }
    } else {
        Serial.println("[SD Error] SD Card initialization failed!");
    }

    // Initial display update
    bool alertActive = sht30_is_alert_active();
    lastAlertState = alertActive;
    displayAlertOrSensorData(alertActive);
}

void loop() {
    // Toggle status LED (heartbeat)
    static unsigned long lastLEDToggle = 0;
    if (millis() - lastLEDToggle >= 500) {
        lastLEDToggle = millis();
        digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    }

    // --- 1. Monitor the Hardware Alert Pin (SHT30) ---
    bool alertActive = sht30_is_alert_active();
    if (alertActive != lastAlertState) {
        lastAlertState = alertActive;
        
        // Fetch fresh readings immediately to ensure accurate reporting
        sht30_fetch_data(currentTemp, currentHum);
        if (adxlInitialized) {
            adxl345_read_accel(currentX, currentY, currentZ, &Wire);
        }
        
        displayAlertOrSensorData(alertActive);
        
        Serial.printf("[Alert Change] Alert state transitioned to: %s. Logging and Telemetry...\n", alertActive ? "ACTIVE" : "INACTIVE");
        if (sdInitialized) {
            uint8_t cause = sht30_get_alert_cause(currentTemp, currentHum);
            bool shockActive = (lastShockTime != 0 && (millis() - lastShockTime < 5000));
            sd_log_data("/sensor_log.csv", currentTemp, currentHum, currentX, currentY, currentZ, currentLat, currentLon, cause, shockActive);
        }
        
        // Immediate event-driven report on SHT30 Alert state change
        if (gsmInitialized) {
            uint8_t shtCause = sht30_get_alert_cause(currentTemp, currentHum);
            bool shockActive = (lastShockTime != 0 && (millis() - lastShockTime < 5000));
            String payload = buildJSONPayload(currentTemp, currentHum, currentX, currentY, currentZ, currentLat, currentLon, shtCause, shockActive);
            
            Serial.println("[Telemetry Alert] Sending Immediate HTTP Post...");
            gsm.sendHTTPPost(SERVER_URL, "", payload);
            
            // Also send SMS Alert
            String smsMsg = "CargoSafe ALERT!\n";
            smsMsg += "Temp: " + String(currentTemp, 1) + " C\n";
            smsMsg += "Hum: " + String(currentHum, 1) + " %\n";
            smsMsg += "GPS: " + currentLat + ", " + currentLon + "\n";
            if (shockActive) smsMsg += "SHOCK: " + String(lastShockG, 2) + " G\n";
            gsm.sendSMS(MOBILE_NUMBER, smsMsg);
        }
    }

    // Check if the shock alert has expired to refresh display
    if (lastShockTime != 0 && (millis() - lastShockTime >= 5000)) {
        lastShockTime = 0;
        displayAlertOrSensorData(alertActive);
    }

    // --- 2. Sample Data at Custom Interval ---
    uint32_t currentInterval = alertActive ? SAMPLING_INTERVAL_ALERT : SAMPLING_INTERVAL_NORMAL;
    if (millis() - lastSampleTime >= currentInterval) {
        lastSampleTime = millis();

        // Fetch SHT30 data using modular SHT30D_Manager
        bool shtReadSuccess = sht30_fetch_data(currentTemp, currentHum);
        
        // Fetch ADXL345 acceleration if initialized
        if (adxlInitialized) {
            adxl345_read_accel(currentX, currentY, currentZ, &Wire);
        }

        if (shtReadSuccess) {
            hasReadings = true;
            
            // Only serial print time interrupt signals
            Serial.print("[Time Interrupt] Temp: ");
            Serial.print(currentTemp);
            Serial.print(" C | Hum: ");
            Serial.print(currentHum);
            Serial.printf(" %% | X: %.2f Y: %.2f Z: %.2f m/s2\n", currentX, currentY, currentZ);
            
            // Log to SD card
            if (sdInitialized) {
                uint8_t cause = sht30_get_alert_cause(currentTemp, currentHum);
                bool shockActive = (lastShockTime != 0 && (millis() - lastShockTime < 5000));
                if (sd_log_data("/sensor_log.csv", currentTemp, currentHum, currentX, currentY, currentZ, currentLat, currentLon, cause, shockActive)) {
                    Serial.println("[SD Log] Successfully logged reading to /sensor_log.csv");
                } else {
                    Serial.println("[SD Log] Failed to log reading to /sensor_log.csv");
                }
            }
            
            // Refresh screen with new reading
            displayAlertOrSensorData(alertActive);
        } else {
            Serial.println("[Time Interrupt] SHT30 Read Error occurred.");
        }
    }

    // --- 3. Periodic Location Fetching (Every 10 seconds) ---
    if (gsmInitialized && (millis() - lastLocationTime >= 10000)) {
        lastLocationTime = millis();
        if (gsm.getGPSLocation(currentLat, currentLon)) {
            hasLocationFix = true;
            Serial.printf("[GPS] Fix acquired: Lat: %s, Lon: %s\n", currentLat.c_str(), currentLon.c_str());
        } else {
            // Fallback to GSM Triangulation
            if (gsm.getTriangulationLocation(currentLat, currentLon)) {
                hasLocationFix = true;
                Serial.printf("[Triangulation] Location: Lat: %s, Lon: %s\n", currentLat.c_str(), currentLon.c_str());
            } else {
                hasLocationFix = false;
                currentLat = "0.0";
                currentLon = "0.0";
                Serial.println("[Location] No GPS or Triangulation fix yet.");
            }
        }
    }

    // --- 4. Periodic Telemetry Reports (Every 60 seconds) ---
    if (millis() - lastTelemetryTime >= TELEMETRY_INTERVAL) {
        lastTelemetryTime = millis();
        
        if (gsmInitialized) {
            uint8_t shtCause = sht30_get_alert_cause(currentTemp, currentHum);
            bool shockActive = (lastShockTime != 0 && (millis() - lastShockTime < 5000));
            String payload = buildJSONPayload(currentTemp, currentHum, currentX, currentY, currentZ, currentLat, currentLon, shtCause, shockActive);
            
            Serial.println("[Telemetry] Sending Periodic HTTP Post...");
            if (gsm.sendHTTPPost(SERVER_URL, "", payload)) {
                Serial.println("[Telemetry] HTTP Post successful.");
            } else {
                Serial.println("[Telemetry] HTTP Post failed!");
            }
        }
    }

    // --- 5. Monitor the Push Button for Page Cycling ---
    bool currentButtonState = digitalRead(PUSH_BUTTON_PIN);
    if (currentButtonState == LOW && lastButtonState == HIGH) {
        Serial.println("[Button] Page button pressed.");
        currentPage = (currentPage == PAGE_SENSOR) ? PAGE_NETWORK : PAGE_SENSOR;
        displayAlertOrSensorData(alertActive);
        delay(200); // Debounce
    }
    lastButtonState = currentButtonState;

    // --- 6. Monitor ADXL345 Interrupts ---
    if (adxlInitialized && digitalRead(ADXL_INT1_PIN) == HIGH) {
        uint8_t intSource = adxl345_read_interrupt_source(&Wire);
        if (intSource == 0xFF) {
            Serial.println("[ADXL Error] Failed to read interrupt source over I2C!");
        } else {
            if (adxl345_is_shock_event(intSource)) {
                // Read acceleration immediately to get the shock force
                adxl345_read_accel(currentX, currentY, currentZ, &Wire);
                float totalG = sqrt(currentX*currentX + currentY*currentY + currentZ*currentZ) / 9.80665f;
                
                Serial.printf("[ADXL Alert] SHOCK DETECTED! Force: %.2fg\n", totalG);
                
                // Track shock alert state
                lastShockTime = millis();
                lastShockG = totalG;
                

                displayAlertOrSensorData(alertActive);
                
                // Fetch fresh SHT data immediately to couple with shock telemetry
                sht30_fetch_data(currentTemp, currentHum);

                if (sdInitialized) {
                    uint8_t cause = sht30_get_alert_cause(currentTemp, currentHum);
                    sd_log_data("/sensor_log.csv", currentTemp, currentHum, currentX, currentY, currentZ, currentLat, currentLon, cause, true);
                }

                // Immediate event-driven report on shock event
                if (gsmInitialized) {
                    uint8_t shtCause = sht30_get_alert_cause(currentTemp, currentHum);
                    String payload = buildJSONPayload(currentTemp, currentHum, currentX, currentY, currentZ, currentLat, currentLon, shtCause, true);
                    
                    Serial.println("[Telemetry Alert] Sending Immediate HTTP Post for Shock...");
                    gsm.sendHTTPPost(SERVER_URL, "", payload);
                    
                    // Also send SMS Alert
                    String smsMsg = "CargoSafe ALERT!\n";
                    smsMsg += "Temp: " + String(currentTemp, 1) + " C\n";
                    smsMsg += "Hum: " + String(currentHum, 1) + " %\n";
                    smsMsg += "GPS: " + currentLat + ", " + currentLon + "\n";
                    smsMsg += "SHOCK: " + String(lastShockG, 2) + " G\n";
                    gsm.sendSMS(MOBILE_NUMBER, smsMsg);
                }
            }
            
            if (adxl345_is_motion_event(intSource)) {
                Serial.println("[ADXL Info] Motion detected!");
            }
            
            if (adxl345_is_stationary_event(intSource)) {
                Serial.println("[ADXL Info] Cargo is stationary.");
            }
        }
    }
}