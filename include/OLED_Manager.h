#ifndef OLED_MANAGER_H
#define OLED_MANAGER_H

#include <Arduino.h>
#include "config.h"

// Enumeration for OLED display pages
enum class OLED_Page {
    PAGE_ENVIRONMENTAL,
    PAGE_MOTION,
    PAGE_ALERTS,
    PAGE_NETWORK,
};

/**
 * @brief Initializes the OLED display using config.h definitions.
 * @return true if initialization succeeded, false otherwise.
 */
bool oled_init();

/**
 * @brief Draws a premium CargoSafe brand logo and details on boot.
 */
void oled_draw_boot_screen();

/**
 * @brief Clears the display screen.
 */
void oled_clear();

/**
 * @brief Enables or disables display sleep mode to save power.
 * @param enable True to turn off display (sleep), false to turn it on.
 */
void oled_set_sleep(bool enable);

/**
 * @brief Displays a given text at a specific cursor position.
 * @param text The text to display.
 * @param x Horizontal pixel position (0-127).
 * @param y Vertical pixel position (0-63).
 * @param textSize Font size (default is 1).
 */
void oled_print_text(const char* text, int16_t x, int16_t y, uint8_t textSize = 1);

/**
 * @brief Page 1: Shows raw sensor data (temp, hum, and 3-axis acceleration).
 * @param temp Temperature in Celsius.
 * @param hum Relative humidity in %.
 */
void draw_environmental_page(float temp, float hum);

/*
 * @brief Page 2: Shows motion sensor data (shock and vibration).
 * @param shockX X-axis shock acceleration in m/s^2.
 * @param shockY Y-axis shock acceleration in m/s^2.
 * @param shockZ Z-axis shock acceleration in m/s^2.
 * @param vibration Vibration level.
 * @param tilt Tilt angle.
 */
void draw_motion_page(float shockX, float shockY, float shockZ, float vibration, float tilt);

/**
 * @brief Page 2: Shows alert details when thresholds are exceeded.
 *        Supports up to 4 concurrent sensor alerts.
 * @param alert1 First alert description string (e.g. "TEMP HI: 38.5 C").
 * @param alert2 Second optional alert description.
 * @param alert3 Third optional alert description.
 * @param alert4 Fourth optional alert description.
 */
void draw_alert_page(const char* alert1, const char* alert2 = nullptr, const char* alert3 = nullptr, const char* alert4 = nullptr);

/**
 * @brief Page 3: Shows network connectivity status.
 * @param connected True if network is connected, false otherwise.
 * @param provider Cellular network provider name or status.
 * @param csq Signal strength indicator (CSQ 0-31, or 99 if unknown).
 */
void draw_network_page(bool connected, const char* provider, int csq);


/**
 * @brief Manages the OLED display pages based on the current state of the system.
 */
void oled_update_display(float temp, float hum, float shockX, float shockY, float shockZ, float vibration, float tilt, uint8_t alertState, bool connected, const char* provider, int csq);
#endif // OLED_MANAGER_H
