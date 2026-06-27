#include <Arduino.h>
#include "config.h"
#include "SHT30D_Manager.h"
#include "ADXL345_Manager.h"
#include "utility.h"

#include <time.h>
#include <sys/time.h>

// Helper to construct the standardized JSON telemetry payload
/*
Json Format
{
  "device_id": "Your_Device_ID_Here",
  "api_key": "Your_API_Key_Here",
  "timestamp": "2023-08-01T12:34:56Z",
  "temp": 25.5,
  "hum": 60.2,
  "shock_x": 0.123,
  "shock_y": -0.456,
  "shock_z": 0.789,
  "vibration": 0.012,
  "tilt": 15.3,
  "lat": 12.345678,
  "lon": 98.765432,
  "flags": ["TEMP_HI", "HUM_LO", "SHOCK"]
}
*/
String buildJSONPayload(const String& utcTime, float temp, float hum, float sx, float sy, float sz, float vibration, float tilt, String lat, String lon, uint8_t alertState) {
    String json = "{\n";
    json += "  \"device_id\": \"" + String(DEVICE_ID) + "\",\n";
    json += "  \"api_key\": \"" + String(API_KEY) + "\",\n";
    json += "  \"timestamp\": \"" + utcTime + "\",\n";
    json += "  \"temp\": " + String(temp, 2) + ",\n";
    json += "  \"hum\": " + String(hum, 2) + ",\n";
    json += "  \"shock_x\": " + String(sx, 3) + ",\n";
    json += "  \"shock_y\": " + String(sy, 3) + ",\n";
    json += "  \"shock_z\": " + String(sz, 3) + ",\n";
    json += "  \"vibration\": " + String(vibration, 3) + ",\n";
    json += "  \"tilt\": " + String(tilt, 3) + ",\n";
    
    // Fallbacks if location is empty
    String latVal = (lat == "" || lat == "No Fix" || lat == "Acquiring Fix...") ? "0.0" : lat;
    String lonVal = (lon == "" || lon == "No Fix" || lon == "Acquiring Fix...") ? "0.0" : lon;
    json += "  \"lat\": " + latVal + ",\n";
    json += "  \"lon\": " + lonVal + ",\n";
    
    // Flags array
    json += "  \"flags\": [";
    if (alertState & ALERT_TEMP_HI) {
        json += "\"TEMP_HI\", ";
    }
    if (alertState & ALERT_TEMP_LO) {
        json += "\"TEMP_LO\", ";
    }
    if (alertState & ALERT_HUM_HI) {
        json += "\"HUM_HI\", ";
    }
    if (alertState & ALERT_HUM_LO) {
        json += "\"HUM_LO\", ";
    }
    if (alertState & ALERT_SHOCK) {
        json += "\"SHOCK\", ";
    }
    if (alertState & ALERT_FREEFALL) {
        json += "\"FREEFALL\", ";
    }
    if (alertState & ALERT_TILT) {
        json += "\"TILT\", ";
    }
    // Remove trailing comma and space if any flags were added
    if (json.endsWith(", ")) {
        json.remove(json.length() - 2);
    }
    json += "]\n";
    json += "}";
    return json;
}

// Helper to format a Unix epoch timestamp as an ISO 8601 UTC string
String getUTCFormattedTime(time_t epoch) {
    struct tm timeinfo;
    gmtime_r(&epoch, &timeinfo);
    char buffer[25];
    // ISO 8601 extended format: YYYY-MM-DDTHH:MM:SSZ
    strftime(buffer, sizeof(buffer), "%Y-%m-%dT%H:%M:%SZ", &timeinfo);
    return String(buffer);
}

// Helper to calculate the sampling Unix epoch from the monotonic millis timestamp
time_t getSampleUTCEpoch(unsigned long sampleMillis) {
    time_t now;
    time(&now);
    unsigned long elapsed = millis() - sampleMillis;
    return now - (elapsed / 1000);
}


