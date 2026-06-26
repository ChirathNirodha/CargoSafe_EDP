#ifndef SDCARD_MANAGER_H
#define SDCARD_MANAGER_H

#include <Arduino.h>

/**
 * @brief Initializes the SD card using SPI pins configured in config.h.
 * @return true if initialization succeeded, false otherwise.
 */
bool sd_init();

/**
 * @brief Checks if the SD card is physically present and initialized.
 * @return true if present, false otherwise.
 */
bool sd_is_present();

/**
 * @brief Checks if a file exists on the SD card.
 * @param filepath The absolute path to the file (e.g. "/log.csv").
 * @return true if the file exists, false otherwise.
 */
bool sd_file_exists(const char* filepath);

/**
 * @brief Writes (overwrites or creates) a message to a file.
 * @param filepath The absolute path to the file.
 * @param message The string content to write.
 * @return true if successful, false otherwise.
 */
bool sd_write_file(const char* filepath, const char* message);

/**
 * @brief Appends a message to a file.
 * @param filepath The absolute path to the file.
 * @param message The string content to append.
 * @return true if successful, false otherwise.
 */
bool sd_append_file(const char* filepath, const char* message);

/**
 * @brief Deletes a file from the SD card.
 * @param filepath The absolute path to the file.
 * @return true if successful, false otherwise.
 */
bool sd_delete_file(const char* filepath);

/**
 * @brief Logs telemetry data (temperature, humidity, acceleration, GPS location, and alarm status) as a CSV row.
 *        If the file doesn't exist, it automatically creates it and writes the header:
 *        "Timestamp_MS,Temperature_C,Humidity_Percent,Accel_X,Accel_Y,Accel_Z,Latitude,Longitude,Alert_Flags,Shock_Active,Freefall_Active,Tilt_Active"
 * @param filepath The absolute path to the CSV log file.
 * @param utcTime The UTC formatted timestamp.
 * @param temp Temperature value.
 * @param hum Humidity value.
 * @param ax X-axis acceleration.
 * @param ay Y-axis acceleration.
 * @param az Z-axis acceleration.
 * @param lat Latitude coordinate.
 * @param lon Longitude coordinate.
 * @param alertFlags Byte representing active alert flags (unified alertState).
 * @return true if logging succeeded, false otherwise.
 */
bool sd_log_data(const char* filepath, const String& utcTime, float temp, float hum, float ax, float ay, float az, const String& lat, const String& lon, uint8_t alertFlags);

/**
 * @brief Prints the contents of a file on the SD card to the Serial output.
 * @param filepath The absolute path to the file.
 */
void sd_print_file(const char* filepath);

#endif // SDCARD_MANAGER_H
