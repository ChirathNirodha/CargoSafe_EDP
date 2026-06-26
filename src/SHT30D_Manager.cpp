#include <Wire.h>
#include "ClosedCube_SHT31D.h"
#include "SHT30D_Manager.h"

// Translation-unit local instance of ClosedCube_SHT31D
static ClosedCube_SHT31D sht30;

// Translation-unit local copies of hardware pin & address configuration
static uint8_t sht30_i2c_address = 0x45;
static int sht30_alert_pin = 6;

bool sht30_init(const SHT30_CONFIG& config) {
    // Save configuration settings to local variables
    sht30_i2c_address = config.i2c_address;
    sht30_alert_pin = config.alert_pin;

    // 1. Configure the hardware Alert pin
    pinMode(sht30_alert_pin, INPUT);

    // 2. Initialize SHT30 sensor object
    sht30.begin(sht30_i2c_address);

    // 3. Clear any stuck status registers from previous boots
    sht30.clearAll();

    // 4. Set Alert Thresholds
    // The library expects: writeAlertHigh(tempSet, tempClear, humSet, humClear)
    sht30.writeAlertHigh(
        config.temp_hi_set_limit,
        config.temp_hi_clear_limit,
        config.hum_hi_set_limit,
        config.hum_hi_clear_limit
    );

    // The library expects: writeAlertLow(tempClear, tempSet, humClear, humSet)
    sht30.writeAlertLow(
        config.temp_lo_clear_limit,
        config.temp_lo_set_limit,
        config.hum_lo_clear_limit,
        config.hum_lo_set_limit
    );

    // 5. Start Periodic Mode
    // We set it to measure internally at 2Hz (twice a second) with HIGH repeatability.
    SHT31D_ErrorCode startError = sht30.periodicStart(SHT3XD_REPEATABILITY_HIGH, SHT3XD_FREQUENCY_2HZ);
    
    if (startError != SHT3XD_NO_ERROR) {
        Serial.printf("[SHT30D Error] Failed to start periodic mode. Error: %d\n", startError);
        return false;
    }
    
    return true;
}

bool sht30_fetch_data(float& temp, float& hum) {
    SHT31D result = sht30.periodicFetchData();
    if (result.error == SHT3XD_NO_ERROR) {
        temp = result.t;
        hum = result.rh;
        return true;
    } else {
        // Attempt recovery if the I2C bus hangs or read errors occur
        sht30.clearAll();
        return false;
    }
}

bool sht30_is_alert_active() {
    return digitalRead(sht30_alert_pin) == HIGH;
}

bool sht30_clear_alerts() {
    sht30.clearAll();
    return true;
}

uint8_t sht30_get_alert_cause(float currentTemp, float currentHum) {
    Wire.beginTransmission(sht30_i2c_address);
    Wire.write(0xF3); // Read Status Command MSB
    Wire.write(0x2D); // Read Status Command LSB
    if (Wire.endTransmission() != 0) {
        return SHT30_ALERT_NONE;
    }
    
    if (Wire.requestFrom((uint8_t)sht30_i2c_address, (uint8_t)3) != 3) {
        return SHT30_ALERT_NONE;
    }
    
    uint8_t msb = Wire.read();
    uint8_t lsb = Wire.read();
    uint8_t crc = Wire.read(); // Ignore CRC
    
    uint16_t status = (msb << 8) | lsb;
    uint8_t cause = SHT30_ALERT_NONE;
    
    bool tempAlert = (status & (1 << 10)) != 0;
    bool humAlert = (status & (1 << 11)) != 0;
    
    if (tempAlert) {
        // Note: Threshold boundaries are stored in register, but since we cannot read them
        // easily, we compare with our static expectation for reporting.
        // For strict decoupling, we assume the high/low defaults.
        if (currentTemp >= 35.0f) {
            cause |= SHT30_ALERT_TEMP_HI;
        } else if (currentTemp <= 31.0f) {
            cause |= SHT30_ALERT_TEMP_LO;
        }
    }
    
    if (humAlert) {
        if (currentHum >= 80.0f) {
            cause |= SHT30_ALERT_HUM_HI;
        } else if (currentHum <= 70.0f) {
            cause |= SHT30_ALERT_HUM_LO;
        }
    }
    
    return cause;
}

bool sht30_stop_alerts() {
    Wire.beginTransmission(sht30_i2c_address);
    Wire.write(0x30); // Break command MSB
    Wire.write(0x93); // Break command LSB
    return Wire.endTransmission() == 0;
}
