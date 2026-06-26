#ifndef UTILITY_H
#define UTILITY_H

#include <Arduino.h>
// This file contains utility functions that act as helpers to the main functionality

// Helper to construct the standardized JSON telemetry payload
String buildJSONPayload(const String& utcTime, float temp, float hum, float sx, float sy, float sz, float vibration, float tilt, String lat, String lon, uint8_t alertState);

// Helper to format a Unix epoch timestamp as an ISO 8601 UTC string
String getUTCFormattedTime(time_t epoch);

// Helper to calculate the sampling Unix epoch from the monotonic millis timestamp
time_t getSampleUTCEpoch(unsigned long sampleMillis);


#endif // UTILITY_H
