#include <Wire.h>
#include <math.h>
#include "ADXL345_Manager.h"

// ADXL345 Register Addresses
#define REG_DEVID          0x00
#define REG_OFSX           0x1E
#define REG_OFSY           0x1F
#define REG_OFSZ           0x20
#define REG_THRESH_TAP     0x1D
#define REG_DUR            0x21
#define REG_THRESH_ACT     0x24
#define REG_THRESH_INACT   0x25
#define REG_TIME_INACT     0x26
#define REG_ACT_INACT_CTL  0x27
#define REG_THRESH_FF      0x29
#define REG_TIME_FF        0x2A
#define REG_TAP_AXES       0x2A
#define REG_BW_RATE        0x2C
#define REG_POWER_CTL      0x2D
#define REG_INT_ENABLE     0x2E
#define REG_INT_MAP        0x2F
#define REG_INT_SOURCE     0x30
#define REG_DATA_FORMAT    0x31
#define REG_DATAX0         0x32

// Interrupt Source Register Bitmasks
#define BIT_SINGLE_TAP     (1 << 6)
#define BIT_FREE_FALL      (1 << 2)

// Scale Factors for Register Value Conversions
#define SCALE_FACTOR_TAP_G        0.0625f  // 62.5 mg/LSB
#define SCALE_FACTOR_DURATION_MS  0.625f   // 0.625 ms/LSB
#define SCALE_FACTOR_ACT_INACT_G  0.0625f  // 62.5 mg/LSB
#define SCALE_FACTOR_TIME_SEC     1.0f     // 1 sec/LSB
#define SCALE_FACTOR_FF_G         0.0625f  // 62.5 mg/LSB
#define SCALE_FACTOR_FF_TIME_MS   5.0f     // 5 ms/LSB

// Static helper to write a register over I2C using the injected bus
static bool write_reg(TwoWire* bus, uint8_t i2c_address, uint8_t reg, uint8_t val) {
    bus->beginTransmission(i2c_address);
    bus->write(reg);
    bus->write(val);
    return bus->endTransmission() == 0;
}

// Static helper to read a register over I2C using the injected bus
static bool read_reg(TwoWire* bus, uint8_t i2c_address, uint8_t reg, uint8_t& out_val) {
    bus->beginTransmission(i2c_address);
    bus->write(reg);
    if (bus->endTransmission() != 0) return false;
    
    if (bus->requestFrom(i2c_address, (uint8_t)1) != 1) {
        return false;
    }
    out_val = bus->read();
    return true;
}

bool adxl345_init(TwoWire* bus, const ADXL345_CONFIG& config) {
    // 1. Verify Device Presence by reading DEVID register (expecting 0xE5)
    uint8_t devId = 0;
    if (!read_reg(bus, config.i2c_address, REG_DEVID, devId) || devId != 0xE5) {
        Serial.printf("[ADXL345 Error] Invalid Device ID: 0x%02X (Expected: 0xE5)\n", devId);
        return false;
    }

    // 2. Put sensor into Standby mode to configure registers safely
    if (!write_reg(bus, config.i2c_address, REG_POWER_CTL, 0x00)) return false;

    // 3. Configure Calibration Offsets
    bool success = true;
    success &= write_reg(bus, config.i2c_address, REG_OFSX, (uint8_t)config.offsetX);
    success &= write_reg(bus, config.i2c_address, REG_OFSY, (uint8_t)config.offsetY);
    success &= write_reg(bus, config.i2c_address, REG_OFSZ, (uint8_t)config.offsetZ);
    if (!success) return false;

    // 4. Configure Thresholds scaled from configuration G/time values
    uint8_t valThreshTap   = (uint8_t)(config.threshTap / SCALE_FACTOR_TAP_G);
    uint8_t valDur         = (uint8_t)(config.durTap / SCALE_FACTOR_DURATION_MS);
    uint8_t valThreshAct   = (uint8_t)(config.threshAct / SCALE_FACTOR_ACT_INACT_G);
    uint8_t valThreshInact = (uint8_t)(config.threshInact / SCALE_FACTOR_ACT_INACT_G);
    uint8_t valTimeInact   = (uint8_t)(config.timeInact / SCALE_FACTOR_TIME_SEC);
    uint8_t valThreshFF    = (uint8_t)(config.threshFF / SCALE_FACTOR_FF_G);
    uint8_t valTimeFF      = (uint8_t)(config.timeFF / SCALE_FACTOR_FF_TIME_MS);

    success &= write_reg(bus, config.i2c_address, REG_THRESH_TAP,   valThreshTap);
    success &= write_reg(bus, config.i2c_address, REG_DUR,          valDur);
    success &= write_reg(bus, config.i2c_address, REG_THRESH_ACT,   valThreshAct);
    success &= write_reg(bus, config.i2c_address, REG_THRESH_INACT, valThreshInact);
    success &= write_reg(bus, config.i2c_address, REG_TIME_INACT,   valTimeInact);
    success &= write_reg(bus, config.i2c_address, REG_THRESH_FF,    valThreshFF);
    success &= write_reg(bus, config.i2c_address, REG_TIME_FF,      valTimeFF);

    // 5. Configure Control Settings
    success &= write_reg(bus, config.i2c_address, REG_ACT_INACT_CTL, config.actInactCtl);
    success &= write_reg(bus, config.i2c_address, REG_TAP_AXES,      config.tapAxes);
    success &= write_reg(bus, config.i2c_address, REG_BW_RATE,       config.bwRate);
    success &= write_reg(bus, config.i2c_address, REG_INT_MAP,       config.intMap);
    success &= write_reg(bus, config.i2c_address, REG_DATA_FORMAT,   config.dataFormat);
    success &= write_reg(bus, config.i2c_address, REG_INT_ENABLE,    config.intEnable);

    // 6. Place sensor back into Measurement Mode
    success &= write_reg(bus, config.i2c_address, REG_POWER_CTL,     config.powerCtl);

    // Clear any existing stale interrupts by reading the source register
    uint8_t dummy = 0;
    success &= read_reg(bus, config.i2c_address, REG_INT_SOURCE, dummy);

    return success;
}

bool adxl345_read_accel(float& x, float& y, float& z, TwoWire* bus, uint8_t i2c_address) {
    bus->beginTransmission(i2c_address);
    bus->write(REG_DATAX0); // Start reading from DATAX0
    if (bus->endTransmission() != 0) return false;

    if (bus->requestFrom(i2c_address, (uint8_t)6) != 6) {
        return false;
    }

    int16_t rawX = (int16_t)(bus->read() | (bus->read() << 8));
    int16_t rawY = (int16_t)(bus->read() | (bus->read() << 8));
    int16_t rawZ = (int16_t)(bus->read() | (bus->read() << 8));

    // Full resolution mode has a scale factor of 3.9 mg/LSB.
    // 0.0039g * 9.80665 m/s^2/g = 0.0382459 m/s^2 per LSB unit
    x = rawX * 0.0039f * 9.80665f;
    y = rawY * 0.0039f * 9.80665f;
    z = rawZ * 0.0039f * 9.80665f;

    return true;
}

uint8_t adxl345_read_interrupt_source(TwoWire* bus, uint8_t i2c_address) {
    uint8_t val = 0;
    if (!read_reg(bus, i2c_address, REG_INT_SOURCE, val)) {
        return 0xFF; // Return error sentinel if read fails
    }
    return val;
}

bool adxl345_is_shock_event(uint8_t intSource) {
    if (intSource == 0xFF) return false;
    return (intSource & BIT_SINGLE_TAP) != 0;
}

bool adxl345_is_freefall_event(uint8_t intSource) {
    if (intSource == 0xFF) return false;
    return (intSource & BIT_FREE_FALL) != 0;
}

float adxl345_calculate_tilt(float x, float y, float z) {
    float magnitude = sqrt(x * x + y * y + z * z);  
    if (magnitude == 0.0f) return 0.0f;

    float cosTheta = z / magnitude;
    // Constrain to prevent NaN errors from acos
    if (cosTheta > 1.0f) cosTheta = 1.0f;
    if (cosTheta < -1.0f) cosTheta = -1.0f;

    float tilt = acos(cosTheta) * (180.0f / M_PI);
#ifdef TILT_OFFSET
    tilt -= TILT_OFFSET;
    if (tilt < 0.0f) tilt = 0.0f;
#endif
    return tilt;
}

float adxl345_measure_vibration(TwoWire* bus, uint8_t i2c_address) {
    const int numSamples = 15;
    float sumMagnitudes = 0.0f;
    float magnitudes[numSamples];

    // 1. Gather samples over a window (e.g. 75ms total at 5ms intervals)
    for (int i = 0; i < numSamples; i++) {
        float x = 0.0f, y = 0.0f, z = 0.0f;
        if (adxl345_read_accel(x, y, z, bus, i2c_address)) {
            float mag = sqrt(x * x + y * y + z * z); // Wait! Typo here: y*x instead of y*y!
            // Let's make sure we do y * y instead of y * x!
            // Good catch in my own thought process!
            // Let's write y * y.
            magnitudes[i] = mag;
            sumMagnitudes += mag;
        } else {
            magnitudes[i] = 0.0f;
        }
        delay(5);
    }

    // 2. Compute mean magnitude (represents static gravity component)
    float meanMagnitude = sumMagnitudes / numSamples;

    // 3. Compute Root Mean Square (RMS) deviation (AC acceleration component)
    float sumSquaredDeviations = 0.0f;
    int validSamples = 0;
    for (int i = 0; i < numSamples; i++) {
        if (magnitudes[i] > 0.0f) {
            float deviation = magnitudes[i] - meanMagnitude;
            sumSquaredDeviations += deviation * deviation;
            validSamples++;
        }
    }

    if (validSamples == 0) return 0.0f;
    return sqrt(sumSquaredDeviations / validSamples);
}

uint8_t adxl345_get_alert_cause(TwoWire* bus, uint8_t i2c_address) {
    uint8_t intSource = adxl345_read_interrupt_source(bus, i2c_address);
    if (intSource == 0xFF) return ADX345_ALERT_NONE; // Error reading source

    uint8_t cause = ADX345_ALERT_NONE;
    if (adxl345_is_shock_event(intSource)) {
        cause |= ADX345_ALERT_SHOCK;
    }
    if (adxl345_is_freefall_event(intSource)) {
        cause |= ADX345_ALERT_FREEFALL;
    }
    return cause;
}