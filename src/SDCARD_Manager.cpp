#include "SDCARD_Manager.h"
#include <SPI.h>
#include <SD.h>
#include <FS.h>
#include "config.h"

bool sd_init() {
    Serial.println("[SD] Initializing SPI bus...");
    // Initialize SPI bus with custom pins defined in config.h
    SPI.begin(SPI_SCK_PIN, SPI_MISO_PIN, SPI_MOSI_PIN, SPI_CS_PIN);
    
    Serial.println("[SD] Initializing SD Card...");
    if (!SD.begin(SPI_CS_PIN, SPI)) {
        Serial.println("[SD] Card Mount Failed!");
        return false;
    }
    
    uint8_t cardType = SD.cardType();
    if (cardType == CARD_NONE) {
        Serial.println("[SD] No SD card attached!");
        return false;
    }
    
    Serial.print("[SD] Card Type: ");
    if (cardType == CARD_MMC) {
        Serial.println("MMC");
    } else if (cardType == CARD_SD) {
        Serial.println("SDSC");
    } else if (cardType == CARD_SDHC) {
        Serial.println("SDHC");
    } else {
        Serial.println("UNKNOWN");
    }
    
    uint64_t cardSize = SD.cardSize() / (1024 * 1024);
    Serial.printf("[SD] Card Size: %llu MB\n", cardSize);
    return true;
}

bool sd_is_present() {
    return (SD.cardType() != CARD_NONE);
}

bool sd_file_exists(const char* filepath) {
    if (!filepath) return false;
    return SD.exists(filepath);
}

bool sd_write_file(const char* filepath, const char* message) {
    if (!filepath || !message) return false;
    File file = SD.open(filepath, FILE_WRITE);
    if (!file) {
        Serial.printf("[SD] Failed to open file %s for writing\n", filepath);
        return false;
    }
    if (file.print(message)) {
        file.close();
        return true;
    } else {
        Serial.printf("[SD] Write to %s failed\n", filepath);
        file.close();
        return false;
    }
}

bool sd_append_file(const char* filepath, const char* message) {
    if (!filepath || !message) return false;
    File file = SD.open(filepath, FILE_APPEND);
    if (!file) {
        Serial.printf("[SD] Failed to open file %s for appending\n", filepath);
        return false;
    }
    if (file.print(message)) {
        file.close();
        return true;
    } else {
        Serial.printf("[SD] Append to %s failed\n", filepath);
        file.close();
        return false;
    }
}

bool sd_delete_file(const char* filepath) {
    if (!filepath) return false;
    if (!SD.exists(filepath)) {
        return true; // File doesn't exist, count as deleted
    }
    if (SD.remove(filepath)) {
        Serial.printf("[SD] File %s deleted successfully\n", filepath);
        return true;
    } else {
        Serial.printf("[SD] Delete %s failed\n", filepath);
        return false;
    }
}

bool sd_log_data(const char* filepath, const String& utcTime, float temp, float hum, float ax, float ay, float az, const String& lat, const String& lon, uint8_t alertFlags) {
    if (!filepath) return false;
    
    // If file doesn't exist, create it and write the CSV header
    if (!SD.exists(filepath)) {
        Serial.printf("[SD] %s does not exist. Creating and writing header...\n", filepath);
        if (!sd_write_file(filepath, "UTC_Time,Timestamp_MS,Temperature_C,Humidity_Percent,Accel_X,Accel_Y,Accel_Z,Latitude,Longitude,Alert_Flags,Shock_Active,Freefall_Active,Tilt_Active\n")) {
            return false;
        }
    }
    
    bool shockActive = (alertFlags & ALERT_SHOCK) != 0;
    bool freefallActive = (alertFlags & ALERT_FREEFALL) != 0;
    bool tiltActive = (alertFlags & ALERT_TILT) != 0;
    
    // Format the log line (utcTime, timestamp_ms, temp, hum, ax, ay, az, lat, lon, alertFlags, shockActive, freefallActive, tiltActive)
    char buffer[256];
    snprintf(buffer, sizeof(buffer), "%s,%lu,%.2f,%.2f,%.3f,%.3f,%.3f,%s,%s,%d,%d,%d,%d\n", 
             utcTime.c_str(), millis(), temp, hum, ax, ay, az, lat.c_str(), lon.c_str(), alertFlags, shockActive ? 1 : 0, freefallActive ? 1 : 0, tiltActive ? 1 : 0);
    
    return sd_append_file(filepath, buffer);
}

void sd_print_file(const char* filepath) {
    if (!filepath) return;
    Serial.printf("[SD] Reading file: %s\n", filepath);
    
    File file = SD.open(filepath, FILE_READ);
    if (!file) {
        Serial.printf("[SD] Failed to open file %s for reading\n", filepath);
        return;
    }
    
    Serial.println("--- FILE CONTENT START ---");
    while (file.available()) {
        Serial.write(file.read());
    }
    Serial.println("--- FILE CONTENT END ---");
    file.close();
}
