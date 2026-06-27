#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "OLED_Manager.h"

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
#define SSD1306_I2C_ADDRESS 0x3C

#define PAGE_GENERAL_SWITCH_INTERVAL 5000 // 5 seconds
#define PAGE_ALERT_SWITCH_INTERVAL 5000 // 3 seconds
#define PAGE_GENERAL_IN_ALERT_SWITCH_INTERVAL 2000 // 2 seconds


// Local translation unit static instance of the SSD1306 display
static Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

static OLED_Page currentPage = OLED_Page::PAGE_ENVIRONMENTAL;
static unsigned long lastPageSwitchTime = -PAGE_GENERAL_SWITCH_INTERVAL; // Initialize to allow immediate first switch
static uint8_t lastAlertMask = 0;

bool oled_init() {
    Serial.println(F("[OLED] Starting SSD1306 initialization..."));
    // SSD1306_I2C_ADDRESS is defined in config.h (typically 0x3C)
    if (!display.begin(SSD1306_SWITCHCAPVCC, SSD1306_I2C_ADDRESS)) {
        Serial.println(F("[OLED Error] SSD1306 allocation failed. Check I2C address/connections."));
        return false;
    }
    
    Serial.println(F("[OLED] SSD1306 initialized successfully."));
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.display();
    return true;
}

void oled_draw_boot_screen() {
    display.clearDisplay();
    
    // 1. Draw outer double frame border for a premium logistics look
    display.drawRect(0, 0, 128, 64, SSD1306_WHITE);
    display.drawRect(2, 2, 124, 60, SSD1306_WHITE);
    
    // 2. Draw Shield Logo representing security/safety
    display.drawLine(64, 6, 76, 9, SSD1306_WHITE);
    display.drawLine(76, 9, 76, 18, SSD1306_WHITE);
    display.drawLine(76, 18, 64, 26, SSD1306_WHITE);
    display.drawLine(64, 26, 52, 18, SSD1306_WHITE);
    display.drawLine(52, 18, 52, 9, SSD1306_WHITE);
    display.drawLine(52, 9, 64, 6, SSD1306_WHITE);
    
    // 3. Draw Cargo Box inside shield representing cargo tracking
    display.drawRect(59, 12, 11, 8, SSD1306_WHITE);
    display.drawLine(64, 12, 64, 19, SSD1306_WHITE); // door slit
    
    // 4. Draw Title "CargoSafe" (size 2)
    display.setTextSize(2);
    display.setTextColor(SSD1306_WHITE);
    // Centered title: each size 2 char is 12px wide. 9 chars * 12px = 108px. Margin = (128 - 108)/2 = 10px.
    display.setCursor(10, 31);
    display.print(F("CargoSafe"));
    
    // 5. Draw Subtitle (size 1)
    display.setTextSize(1);
    // Centered subtitle: each size 1 char is 6px wide. 11 chars * 6px = 66px. Margin = (128 - 66)/2 = 31px.
    display.setCursor(31, 49);
    display.print(F("IoT GATEWAY"));
    
    display.display();
}

void oled_clear() {
    display.clearDisplay();
    display.display();
}

void oled_set_sleep(bool enable) {
    if (enable) {
        display.ssd1306_command(SSD1306_DISPLAYOFF);
    } else {
        display.ssd1306_command(SSD1306_DISPLAYON);
    }
}

void oled_print_text(const char* text, int16_t x, int16_t y, uint8_t textSize) {
    display.setTextSize(textSize);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(x, y);
    display.print(text);
    display.display();
}

void draw_environmental_page(float temp, float hum) {
    display.clearDisplay();
    
    // Header
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(25, 2);
    display.print(F("ENV TELEMETRY"));
    display.drawLine(0, 12, 128, 12, SSD1306_WHITE);
    
    // Temperature
    display.setCursor(8, 18);
    display.print(F("Temp: "));
    display.print(temp, 2);
    display.print(F(" C")); 

    // Humidity
    display.setCursor(8, 28);
    display.print(F("Hum:  "));
    display.print(hum, 2);
    display.print(F(" %"));

    display.display();
}

void draw_motion_page(float shockX, float shockY, float shockZ, float vibration, float tilt) {
    display.clearDisplay();
    
    // Header
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(16, 2);
    display.print(F("MOTION TELEMETRY"));
    display.drawLine(0, 12, 128, 12, SSD1306_WHITE);
    
    // Shock Acceleration
    display.setCursor(8, 16);
    display.print(F("X:"));
    display.print(shockX, 2);
    display.print(F("  Y:"));
    display.print(shockY, 2);
    
    display.setCursor(8, 26);
    display.print(F("Z:"));
    display.print(shockZ, 2);
    display.print(F(" m/s2"));
    
    // Vibration and Tilt
    display.setCursor(8, 38);
    display.print(F("Vib: "));
    display.print(vibration, 2);
    
    display.setCursor(8, 48);
    display.print(F("Tilt: "));
    display.print(tilt, 2);
    
    display.display();
}

void draw_alert_page(const char* alert1, const char* alert2, const char* alert3, const char* alert4) {
    display.clearDisplay();
    
    // Inverted header banner for visual attention
    display.fillRect(0, 0, 128, 16, SSD1306_WHITE);
    display.setTextColor(SSD1306_BLACK);
    display.setTextSize(1);
    
    // Center "ALARM ACTIVE"
    display.setCursor(28, 4);
    display.print(F("ALARM ACTIVE"));
    
    display.setTextColor(SSD1306_WHITE);
    display.setTextSize(1);
    
    int y = 22;
    if (alert1 && strlen(alert1) > 0) {
        display.setCursor(4, y);
        display.print(F("- "));
        display.print(alert1);
        y += 10;
    }
    if (alert2 && strlen(alert2) > 0) {
        display.setCursor(4, y);
        display.print(F("- "));
        display.print(alert2);
        y += 10;
    }
    if (alert3 && strlen(alert3) > 0) {
        display.setCursor(4, y);
        display.print(F("- "));
        display.print(alert3);
        y += 10;
    }
    if (alert4 && strlen(alert4) > 0) {
        display.setCursor(4, y);
        display.print(F("- "));
        display.print(alert4);
        y += 10;
    }
    
    display.display();
}

void draw_network_page(bool connected, const char* provider, int csq) {
    display.clearDisplay();
    
    // Header
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(16, 2);
    display.print(F("NETWORK STATUS"));
    display.drawLine(0, 12, 128, 12, SSD1306_WHITE);
    
    // Connectivity details
    display.setCursor(8, 18);
    display.print(F("Status: "));
    if (connected) {
        display.print(F("CONNECTED"));
        
        display.setCursor(8, 28);
        display.print(F("Carrier: "));
        display.print(provider);
        
        display.setCursor(8, 38);
        display.print(F("Signal:  "));
        if (csq == 99 || csq < 0) {
            display.print(F("UNKNOWN"));
        } else {
            display.print(csq);
            display.print(F(" / 31"));
        }
    } else {
        display.print(F("OFFLINE"));
        display.setCursor(8, 28);
        display.print(F("Searching network..."));
    }
    
    // Draw visual signal strength bars (5 bars)
    int numBars = 0;
    if (connected && csq >= 0 && csq <= 31) {
        if (csq < 7) numBars = 1;
        else if (csq < 14) numBars = 2;
        else if (csq < 20) numBars = 3;
        else if (csq < 25) numBars = 4;
        else numBars = 5;
    }
    
    // Position of signal strength bars (bottom-right corner)
    for (int i = 0; i < 5; i++) {
        int w = 3;
        int h = 4 + i * 4;
        int x = 106 + i * 4;
        int y = 60 - h;
        if (i < numBars) {
            display.fillRect(x, y, w, h, SSD1306_WHITE);
        } else {
            display.drawRect(x, y, w, h, SSD1306_WHITE);
        }
    }
    
    display.display();
}

void oled_update_display(float temp, float hum, float shockX, float shockY, float shockZ, float vibration, float tilt, uint8_t alertState, bool connected, const char* provider, int csq) {
    /*
        If no alerts are active, cycle through the environmental and motion pages with PAGE_GENERAL_SWITCH_INTERVAL.
        If any alerts are active, display the alert page for PAGE_ALERT_SWITCH_INTERVAL, then cycle through the environmental and motion pages with PAGE_GENERAL_IN_ALERT_SWITCH_INTERVAL.
    */
    if (alertState == ALERT_NONE) {
        // No alerts active
        if (millis() - lastPageSwitchTime >= PAGE_GENERAL_SWITCH_INTERVAL) {
            lastPageSwitchTime = millis();
            if (currentPage == OLED_Page::PAGE_ENVIRONMENTAL) {
                currentPage = OLED_Page::PAGE_MOTION;
            } else {
                currentPage = OLED_Page::PAGE_ENVIRONMENTAL;
            }
        }
    } else {
        // Alerts are active
        if (lastAlertMask != alertState) {
            // New alert detected, reset to alert page
            currentPage = OLED_Page::PAGE_ALERTS;
            lastPageSwitchTime = millis();
        } else {
            if (currentPage == OLED_Page::PAGE_ALERTS && millis() - lastPageSwitchTime >= PAGE_ALERT_SWITCH_INTERVAL) {
                // Switch to general pages after showing alerts
                currentPage = OLED_Page::PAGE_ENVIRONMENTAL;
                lastPageSwitchTime = millis();
            } else if (currentPage != OLED_Page::PAGE_ALERTS && millis() - lastPageSwitchTime >= PAGE_GENERAL_IN_ALERT_SWITCH_INTERVAL) {
                // Cycle through general pages and alert page
                lastPageSwitchTime = millis();
                if (currentPage == OLED_Page::PAGE_ENVIRONMENTAL) {
                    currentPage = OLED_Page::PAGE_MOTION;
                } else {
                    currentPage = OLED_Page::PAGE_ALERTS; 
                }
            }
        }
    }
    
    lastAlertMask = alertState;

    if ( currentPage == OLED_Page::PAGE_ENVIRONMENTAL ) {
        draw_environmental_page(temp, hum);
    } else if ( currentPage == OLED_Page::PAGE_MOTION ) {
        draw_motion_page(shockX, shockY, shockZ, vibration, tilt);
    } else if ( currentPage == OLED_Page::PAGE_ALERTS ) {
        // Prepare alert strings
        char alerts[4][32] = { "", "", "", "" };
    
        int alertIndex = 0;
        if (alertState & ALERT_TEMP_HI) {
            snprintf(alerts[alertIndex], sizeof(alerts[alertIndex]), "TEMP HI: %.1f C", temp);
            alertIndex++;
        }
        if (alertState & ALERT_TEMP_LO) {
            snprintf(alerts[alertIndex], sizeof(alerts[alertIndex]), "TEMP LO: %.1f C", temp);
            alertIndex++;
        }
        if (alertState & ALERT_HUM_HI) {
            snprintf(alerts[alertIndex], sizeof(alerts[alertIndex]), "HUM HI: %.1f %%", hum);
            alertIndex++;
        }
        if (alertState & ALERT_HUM_LO) {
            snprintf(alerts[alertIndex], sizeof(alerts[alertIndex]), "HUM LO: %.1f %%", hum);
            alertIndex++;
        }
        
        // If ADXL alerts are active and we have space for more alerts
        if (alertState & ALERT_SHOCK && alertIndex < 4) {
            snprintf(alerts[alertIndex], sizeof(alerts[alertIndex]), "SHOCK DETECTED");
            alertIndex++;
        }
        if (alertState & ALERT_FREEFALL && alertIndex < 4) {
            snprintf(alerts[alertIndex], sizeof(alerts[alertIndex]), "FREEFALL DETECTED");
            alertIndex++;
        }
        if (alertState & ALERT_TILT && alertIndex < 4) {
            snprintf(alerts[alertIndex], sizeof(alerts[alertIndex]), "TILT DETECTED");
            alertIndex++;
        }
        
        draw_alert_page(
            strlen(alerts[0]) > 0 ? alerts[0] : nullptr,
            strlen(alerts[1]) > 0 ? alerts[1] : nullptr,
            strlen(alerts[2]) > 0 ? alerts[2] : nullptr,
            strlen(alerts[3]) > 0 ? alerts[3] : nullptr
        );
    } else if ( currentPage == OLED_Page::PAGE_NETWORK ) {
        draw_network_page(connected, provider, csq);
    }
}