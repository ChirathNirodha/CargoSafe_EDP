#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "SDCARD_Manager.h"
#include "OLED_Manager.h"
#include "SHT30D_Manager.h"
#include "ADXL345_Manager.h"
#include "A7670SA_Manager.h"
#include "utility.h"

// Component States
bool sht30Initialized = false;
bool adxlInitialized = false;
bool oledInitialized = false;
bool sdInitialized = false;
bool gsmInitialized = false;

// Cellular & Location States
A7670SA_Manager gsm(Serial1, GSM_PWRKEY_PIN, GSM_TX_PIN, GSM_RX_PIN);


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
    oled_clear();
    oled_print_text("CargoSafe Monitor", 12, 2);
    oled_print_text("System Ready", 20, 24);
}

void loop() {
   /*
   Implementation for sampling intervals large enough(eg: > 10 minutes) to allow for power saving can be used.
   The ESP32 can be put into deep sleep and GSM module can be powered down or put into sleep mode.
   At each sampling interval, the ESP32 can wake up, power on the GSM module, acquire GPS location, send & save data, and then go back to sleep.
   */
}