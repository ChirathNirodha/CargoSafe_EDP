#ifndef ADXL345_MANAGER_H
#define ADXL345_MANAGER_H

#include <Arduino.h>
#include <Wire.h>
#include "config.h"

// Alert cause flags 
#define ADX345_ALERT_NONE        ALERT_NONE
#define ADX345_ALERT_SHOCK       ALERT_SHOCK
#define ADX345_ALERT_FREEFALL    ALERT_FREEFALL
#define ADX345_ALERT_TILT        ALERT_TILT

struct ADXL345_CONFIG {
    // Hardware Details
    uint8_t i2c_address          = 0x53;

    // Calibration offsets (applied during init)
    int8_t offsetX               = 0;
    int8_t offsetY               = 0;
    int8_t offsetZ               = 0;

    // Shock (Single Tap) Detection
    float threshTap              = 3.0f;     // in g (triggers on severe shocks)
    float durTap                 = 16.0f;    // in ms (max duration of shock transient)
    uint8_t tapAxes              = 0x07;     // Enable X, Y, Z axes for tap detection

    // Free-Fall Detection
    float threshFF               = 0.35f;    // in g (typically 0.3g - 0.6g)
    float timeFF                 = 150.0f;   // in ms (typically 100ms - 350ms)

    // Motion (Activity) Detection
    float threshAct              = 0.25f;    // in g
    uint8_t actInactCtl          = 0xFF;     // AC Activity, DC Inactivity, XYZ enabled
    float threshInact            = 0.1875f;  // in g
    uint8_t timeInact            = 10;       // in seconds
    float tiltThreshold          = 20.0f;    // in degrees (used for display alert, not hardware)

    // System Settings
    uint8_t bwRate               = 0x1A;     // Low Power mode, ODR = 100Hz
    uint8_t powerCtl             = 0x38;     // Link + Auto-Sleep + Measure
    uint8_t dataFormat           = 0x0B;     // Full-Res, +/-16g range
    uint8_t intEnable            = 0x44;     // Single_Tap (0x40) + Free_Fall (0x04)
    uint8_t intMap               = 0x00;     // Route everything to INT1 pin
};

/**
 * @brief Initializes the ADXL345 sensor over I2C using the injected bus and config.
 * @param bus Pointer to the TwoWire bus to use. Defaults to standard Wire bus.
 * @param config Decoupled config structure with threshold and register values.
 * @return true if initialization succeeded, false otherwise.
 */
bool adxl345_init(TwoWire* bus = &Wire, const ADXL345_CONFIG& config = ADXL345_CONFIG());

/**
 * @brief Reads the raw 3-axis acceleration in m/s^2.
 */
bool adxl345_read_accel(float& x, float& y, float& z, TwoWire* bus = &Wire, uint8_t i2c_address = 0x53);

/**
 * @brief Reads and returns the interrupt source register.
 */
uint8_t adxl345_read_interrupt_source(TwoWire* bus = &Wire, uint8_t i2c_address = 0x53);

/**
 * @brief Checks if a shock (single tap) event is flag-active.
 */
bool adxl345_is_shock_event(uint8_t intSource);

/**
 * @brief Checks if a Free-Fall event is flag-active.
 */
bool adxl345_is_freefall_event(uint8_t intSource);

/**
 * @brief Calculates the angle of tilt (in degrees) relative to the earth's gravity vector.
 */
float adxl345_calculate_tilt(float x, float y, float z);

/**
 * @brief Samples the sensor repeatedly in a short window to calculate vibration magnitude.
 */
float adxl345_measure_vibration(TwoWire* bus = &Wire, uint8_t i2c_address = 0x53);

/**
 * @brief Reads the interrupt source and returns a bitmask of active alerts.
 * @return A bitmask combining ADX345_ALERT_xxx flags.
 */
uint8_t adxl345_get_alert_cause(TwoWire* bus = &Wire, uint8_t i2c_address = 0x53);

#endif // ADXL345_MANAGER_H
