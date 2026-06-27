#ifndef SHT30D_MANAGER_H
#define SHT30D_MANAGER_H

#include <Arduino.h>
#include "config.h"

// Alert Cause Flags
#define SHT30_ALERT_NONE     ALERT_NONE
#define SHT30_ALERT_TEMP_HI  ALERT_TEMP_HI
#define SHT30_ALERT_TEMP_LO  ALERT_TEMP_LO
#define SHT30_ALERT_HUM_HI   ALERT_HUM_HI
#define SHT30_ALERT_HUM_LO   ALERT_HUM_LO

struct SHT30_CONFIG {
    uint8_t i2c_address = 0x45;
    int alert_pin = 6;

    float temp_hi_set_limit = 45.0;
    float temp_hi_clear_limit = 40.0;
    float temp_lo_set_limit = 15.0;
    float temp_lo_clear_limit = 20.0;
    float hum_hi_set_limit = 100.0;
    float hum_hi_clear_limit = 98.0;
    float hum_lo_set_limit = 10.0;
    float hum_lo_clear_limit = 15.0;
};

bool sht30_init(const SHT30_CONFIG& config = SHT30_CONFIG());

bool sht30_fetch_data(float& temp, float& hum);

bool sht30_is_alert_active();

bool sht30_clear_alerts();

uint16_t sht30_get_status_register();

uint8_t sht30_get_alert_cause(float currentTemp, float currentHum, const SHT30_CONFIG& config = SHT30_CONFIG());

bool sht30_soft_reset();

#endif // SHT30D_MANAGER_H
