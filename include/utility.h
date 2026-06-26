#ifndef UTILITY_H
#define UTILITY_H

#include <Arduino.h>
// This file contains utility functions that act as helpers to the main functionality

// Helper to construct the standardized JSON telemetry payload
String buildJSONPayload(float temp, float hum, float sx, float sy, float sz, float vibration, float tilt, String lat, String lon, uint8_t alertState);


#endif // UTILITY_H
