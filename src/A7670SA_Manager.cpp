#include "A7670SA_Manager.h"
#include "config.h"
#include <time.h>
#include <sys/time.h>

A7670SA_Manager::A7670SA_Manager(HardwareSerial& serial, int pwrKey, int rx, int tx) {
    gsmSerial = &serial;
    pwrKeyPin = pwrKey;
    rxPin = rx;
    txPin = tx;
}

void A7670SA_Manager::setWaitCallback(WaitCallback cb) {
    waitCallback = cb;
}

void A7670SA_Manager::waitDelay(uint32_t ms) {
    if (waitCallback != nullptr) {
        waitCallback(ms);
    } else {
        delay(ms);
    }
}

void A7670SA_Manager::begin(long baudRate) {
    pinMode(pwrKeyPin, OUTPUT);
    digitalWrite(pwrKeyPin, LOW); // Gate LOW = MOSFET OFF = PWRKEY HIGH
    
    // Configure cellular DTR sleep pin as output and set LOW (active awake) by default
    pinMode(GSM_SLEEP_PIN, OUTPUT);
    digitalWrite(GSM_SLEEP_PIN, LOW);
    
    gsmSerial->begin(baudRate, SERIAL_8N1, rxPin, txPin);
}

void A7670SA_Manager::flushSerial() {
    while (gsmSerial->available()) {
        gsmSerial->read();
    }
}

// Helper to convert NMEA (DDMM.MMMM) to Decimal Degrees (DD.DDDD)
double A7670SA_Manager::convertNMEAtoDecimal(const String& nmea, const String& dir) {
    if (nmea.length() < 4) return 0.0;
    
    int dotPos = nmea.indexOf('.');
    if (dotPos == -1) return 0.0;
    
    // Minutes start 2 characters before the decimal point
    int minStart = dotPos - 2;
    if (minStart < 0) return 0.0;
    
    double degrees = nmea.substring(0, minStart).toDouble();
    double minutes = nmea.substring(minStart).toDouble();
    double decimal = degrees + (minutes / 60.0);
    
    if (dir == "S" || dir == "W") {
        decimal = -decimal;
    }
    return decimal;
}

String A7670SA_Manager::sendCustomAT(const String& cmd, unsigned long timeout, bool debug, const String& expectedTermination) {
    flushSerial(); // Clear stale URCs/responses
    String response = "";
    response.reserve(256); // Prevent heap fragmentation during concatenation
    
    gsmSerial->println(cmd);
    
    unsigned long startTime = millis();
    
    // Overflow-safe subtraction and early exits
    while (millis() - startTime < timeout) {
        while (gsmSerial->available()) {
            char c = gsmSerial->read();
            response += c;
        }
        
        vTaskDelay(pdMS_TO_TICKS(1)); // Yield to FreeRTOS to prevent Watchdog resets
        
        if (expectedTermination.length() > 0) {
            if (response.indexOf(expectedTermination) != -1 || response.indexOf("ERROR") != -1) {
                break;
            }
        } else {
            if (response.indexOf("OK\r\n") != -1 || response.indexOf("ERROR") != -1) {
                break; 
            }
        }
    }
    
    if (debug) {
        Serial.print("Cmd: "); Serial.println(cmd);
        Serial.print("Rsp: "); Serial.println(response);
    }
    return response;
}

void A7670SA_Manager::powerOn() {
    Serial.println(F("[GSM] Running robust Power ON sequence..."));

    // 1. Ensure the UART clock is awake by pulling DTR (GSM_SLEEP_PIN) LOW
    digitalWrite(GSM_SLEEP_PIN, LOW);

    // 2. Wait up to 5 seconds for the modem to respond (in case it was already ON but sleeping)
    // This prevents false PWRKEY toggles from turning the modem OFF
    bool responsive = false;
    unsigned long checkStart = millis();
    while (millis() - checkStart < 5000) {
        String res = sendCustomAT("AT", 300, false);
        if (res.indexOf("OK") != -1) {
            responsive = true;
            break;
        }
        delay(200);
    }

    if (responsive) {
        Serial.println(F("[GSM] Modem is already awake. Disabling sleep mode (CSCLK=0)..."));
        sendCustomAT("AT+CSCLK=0", 1000, false);
    } else {
        Serial.println(F("[GSM] Modem is unresponsive. Attempting PWRKEY toggle..."));
        
        // PWRKEY toggle sequence (MOSFET gate high to pull key low)
        digitalWrite(pwrKeyPin, LOW);
        delay(200);
        digitalWrite(pwrKeyPin, HIGH);
        delay(1000); // 1-second pulse to toggle power
        digitalWrite(pwrKeyPin, LOW);
        
        // Wait up to 10 seconds for the modem to boot, checking AT responsiveness periodically
        unsigned long bootStart = millis();
        bool bootSuccess = false;
        while (millis() - bootStart < 10000) {
            String res = sendCustomAT("AT", 300, false);
            if (res.indexOf("OK") != -1) {
                bootSuccess = true;
                break;
            }
            waitDelay(500);
        }

        if (bootSuccess) {
            Serial.println(F("[GSM] A7670SA booted successfully."));
            sendCustomAT("AT+CSCLK=0", 1000, false);
        } else {
            Serial.println(F("[GSM Error] Failed to turn A7670SA ON after PWRKEY toggle!"));
        }
    }

    // 3. Perform standard configuration to ensure it is in a clean working state
    sendCustomAT("ATE0", 1000, false);             // Disable echo
    sendCustomAT("AT+CFUN=1", 2000, false);         // RF ON
    sendCustomAT("AT+CTZU=1", 1000, false);         // NITZ Auto-time
    
    #ifdef GSM_APN
    String apnCmd = "AT+CGDCONT=1,\"IP\",\"" + String(GSM_APN) + "\"";
    sendCustomAT(apnCmd, 2000, false);
    #else
    sendCustomAT("AT+CGDCONT=1,\"IP\",\"dialogbb\"", 2000, false); // Default APN
    #endif
}

void A7670SA_Manager::powerOff() {
    Serial.println(F("Powering off A7670SA..."));
    sendCustomAT("AT+CPOF", 2000);
    
    unsigned long offWait = millis();
    while(millis() - offWait < 3000) {
        delay(10);
    }
}

bool A7670SA_Manager::setSleepMode(bool enable) {
    if (enable) {
        // Going to sleep: send command first, then set sleep pin HIGH
        String res = sendCustomAT("AT+CSCLK=1", 1000);
        if (res.indexOf("OK") != -1) {
            digitalWrite(GSM_SLEEP_PIN, HIGH); // Drive high to drop current
            return true;
        }
    } else {
        // Waking up: drive sleep pin LOW first to wake UART, delay, then configure
        digitalWrite(GSM_SLEEP_PIN, LOW);  // Drive low to stay awake
        delay(50);                         // Stabilization window for UART interface to wake
        String res = sendCustomAT("AT+CSCLK=0", 1000);
        return (res.indexOf("OK") != -1);
    }
    return false;
}

bool A7670SA_Manager::isNetworkConnected() {
    static bool cachedStatus = false;
    static unsigned long lastCheckTime = 0;

    // Return cached result if queried within 3 seconds of the last actual check
    if (millis() - lastCheckTime < 3000 && lastCheckTime != 0) {
        return cachedStatus;
    }
    lastCheckTime = millis();

    bool registered = false;

    // Check AT+CREG? (Circuit Switched GSM/UMTS registration status)
    String res = sendCustomAT("AT+CREG?", 2000, true);
    int pos = res.indexOf("+CREG: ");
    if (pos != -1) {
        int commaPos = res.indexOf(',', pos);
        if (commaPos != -1) {
            int secondComma = res.indexOf(',', commaPos + 1);
            String statStr = (secondComma != -1) ? 
                             res.substring(commaPos + 1, secondComma) : 
                             res.substring(commaPos + 1);
            statStr.trim();
            int stat = statStr.toInt();
            if (stat == 1 || stat == 5) {
                registered = true;
            }
        }
    }

    // Check AT+CEREG? (EPS/LTE registration status) if not already registered on CREG
    if (!registered) {
        res = sendCustomAT("AT+CEREG?", 2000, true);
        pos = res.indexOf("+CEREG: ");
        if (pos != -1) {
            int commaPos = res.indexOf(',', pos);
            if (commaPos != -1) {
                int secondComma = res.indexOf(',', commaPos + 1);
                String statStr = (secondComma != -1) ? 
                                 res.substring(commaPos + 1, secondComma) : 
                                 res.substring(commaPos + 1);
                statStr.trim();
                int stat = statStr.toInt();
                if (stat == 1 || stat == 5) {
                    registered = true;
                }
            }
        }
    }

    cachedStatus = registered;
    return registered;
}

bool A7670SA_Manager::powerOnGPS() {
    String res = sendCustomAT("AT+CGNSSPWR=1", 2000);
    return res.indexOf("OK") != -1;
}

bool A7670SA_Manager::powerOffGPS() {
    String res = sendCustomAT("AT+CGNSSPWR=0", 2000);
    return res.indexOf("OK") != -1;
}

bool A7670SA_Manager::getGPSLocation(String& latitude, String& longitude) {
    String gpsData = sendCustomAT("AT+CGNSSINFO", 2000, false);
    
    // Validate Fix correctly by checking for the fix mode prefix (2 = 2D fix, 3 = 3D fix)
    if ((gpsData.indexOf("+CGNSSINFO: 2,") == -1 && gpsData.indexOf("+CGNSSINFO: 3,") == -1) || gpsData.indexOf("ERROR") != -1) {
        return false; 
    }
    
    int startIndex = gpsData.indexOf("+CGNSSINFO: ");
    if (startIndex != -1) {
        startIndex += 12;
        int endIndex = gpsData.indexOf("\r", startIndex);
        
        if (endIndex > startIndex) {
            String rawGPS = gpsData.substring(startIndex, endIndex);
            
            int commaCount = 0;
            int lastComma = 0;
            String rawLat = "", rawLon = "", latDir = "", lonDir = "";
            
            for (int i = 0; i < rawGPS.length(); i++) {
                if (rawGPS.charAt(i) == ',') {
                    commaCount++;
                    if (commaCount == 4) {
                        lastComma = i;
                    } else if (commaCount == 5) {
                        rawLat = rawGPS.substring(lastComma + 1, i);
                        lastComma = i;
                    } else if (commaCount == 6) {
                        latDir = rawGPS.substring(lastComma + 1, i);
                        lastComma = i;
                    } else if (commaCount == 7) {
                        rawLon = rawGPS.substring(lastComma + 1, i);
                        lastComma = i;
                    } else if (commaCount == 8) {
                        lonDir = rawGPS.substring(lastComma + 1, i);
                        break;
                    }
                }
            }
            
            if (rawLat.length() > 0 && rawLon.length() > 0) {
                // Convert NMEA DDMM.MMMM to Decimal Degrees
                latitude = String(convertNMEAtoDecimal(rawLat, latDir), 6);
                longitude = String(convertNMEAtoDecimal(rawLon, lonDir), 6);
                return true;
            }
        }
    }
    return false;
}

bool A7670SA_Manager::getTriangulationLocation(String& latitude, String& longitude) {
    String res = sendCustomAT("AT+CLBS=1,1", 5000);
    
    // Search relative to the response tag to bypass any accidental AT command echo
    int startPos = res.indexOf("+CLBS: 0");
    if (startPos != -1) {
        int firstComma = res.indexOf(',', startPos);
        int secondComma = res.indexOf(',', firstComma + 1);
        int thirdComma = res.indexOf(',', secondComma + 1);
        
        if (firstComma != -1 && secondComma != -1 && thirdComma != -1) {
            longitude = res.substring(firstComma + 1, secondComma);
            latitude = res.substring(secondComma + 1, thirdComma);
            return true;
        }
    }
    return false;
}

bool A7670SA_Manager::sendSMS(const String& number, const String& text) {
    sendCustomAT("AT+CMGF=1", 1000); 
    
    flushSerial(); // Flush serial buffer to prevent prompt detection glitches
    gsmSerial->print("AT+CMGS=\"");
    gsmSerial->print(number);
    gsmSerial->println("\"");
    
    // Wait for prompt '>'
    bool promptReady = false;
    unsigned long startTime = millis();
    while (millis() - startTime < 2000) {
        if (gsmSerial->available()) {
            char c = gsmSerial->read();
            if (c == '>') {
                promptReady = true;
                break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    
    if (!promptReady) return false;
    
    gsmSerial->print(text);
    gsmSerial->write(26); // Send CTRL+Z
    
    startTime = millis();
    String smsResponse = "";
    smsResponse.reserve(64);
    
    while (millis() - startTime < 10000) {
        while (gsmSerial->available()) {
            char c = gsmSerial->read();
            smsResponse += c;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
        
        // Early exit on Success or Error
        if (smsResponse.indexOf("+CMGS:") != -1 || smsResponse.indexOf("OK\r\n") != -1) {
            return true;
        }
        if (smsResponse.indexOf("ERROR\r\n") != -1) {
            return false;
        }
    }
    return false;
}

bool A7670SA_Manager::sendHTTPPost(const String& url, const String& headers, const String& jsonData) {
    // Activate PDP context 1 to ensure a valid connection context is open
    sendCustomAT("AT+CGACT=1,1", 3000);

    sendCustomAT("AT+HTTPTERM", 1000, false); // Terminate previous sessions
    sendCustomAT("AT+HTTPINIT", 2000);
    
    String urlCmd = "AT+HTTPPARA=\"URL\",\"" + url + "\"";
    sendCustomAT(urlCmd, 1000);
    
    sendCustomAT("AT+HTTPPARA=\"CID\",1", 1000); // Bind PDP Context (Required)
    
    String cTypeCmd = "AT+HTTPPARA=\"CONTENT\",\"application/json\"";
    if (headers.length() > 0) {
        String headerCmd = "AT+HTTPPARA=\"USERDATA\",\"" + headers + "\"";
        sendCustomAT(headerCmd, 1000);
    }
    sendCustomAT(cTypeCmd, 1000);

    // Specify exact payload size
    String dataCmd = "AT+HTTPDATA=" + String(jsonData.length()) + ",5000";
    gsmSerial->println(dataCmd);
    
    bool readyToDownload = false;
    unsigned long startTime = millis();
    String dlRes = "";
    dlRes.reserve(32);
    
    while (millis() - startTime < 2000) {
        while (gsmSerial->available()) {
            dlRes += (char)gsmSerial->read();
        }
        if (dlRes.indexOf("DOWNLOAD") != -1) {
            readyToDownload = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    if (!readyToDownload) {
        sendCustomAT("AT+HTTPTERM", 1000);
        return false;
    }

    // Send payload EXACTLY (without appended \r\n to prevent command corruption)
    gsmSerial->print(jsonData);
    
    // Wait for OK acknowledgement of data feed
    bool dataAccepted = false;
    startTime = millis();
    String dataResponse = "";
    dataResponse.reserve(32);
    
    while (millis() - startTime < 3000) {
        while (gsmSerial->available()) {
            dataResponse += (char)gsmSerial->read();
        }
        if (dataResponse.indexOf("OK\r\n") != -1) {
            dataAccepted = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    
    if (!dataAccepted) {
        sendCustomAT("AT+HTTPTERM", 1000);
        return false;
    }

    // Execute POST
    String actionRes = sendCustomAT("AT+HTTPACTION=1", 10000, true, "+HTTPACTION:");
    bool success = false;
    int actionPos = actionRes.indexOf("+HTTPACTION:");
    if (actionPos != -1) {
        int firstComma = actionRes.indexOf(',', actionPos);
        int secondComma = actionRes.indexOf(',', firstComma + 1);
        if (firstComma != -1 && secondComma != -1) {
            String statusCodeStr = actionRes.substring(firstComma + 1, secondComma);
            statusCodeStr.trim();
            int statusCode = statusCodeStr.toInt();
            
            // Parse data length
            String dataLenStr = actionRes.substring(secondComma + 1);
            dataLenStr.trim();
            int dataLen = dataLenStr.toInt();
            
            if (statusCode >= 200 && statusCode < 300) {
                success = true;
            } else {
                Serial.printf("[GSM Debug] HTTP Error Status: %d, Data Length: %d\n", statusCode, dataLen);
                if (dataLen > 0) {
                    String readCmd = "AT+HTTPREAD=0," + String(dataLen);
                    String responseBody = sendCustomAT(readCmd, 5000, true);
                    Serial.println("[GSM Debug] Error Response Body:");
                    Serial.println(responseBody);
                }
            }
        }
    }

    sendCustomAT("AT+HTTPTERM", 1000);
    return success;
}

bool A7670SA_Manager::sendHTTPGet(const String& url, const String& headers, String& responseBody) {
    responseBody = "";

    // Activate PDP context 1 to ensure a valid connection context is open
    sendCustomAT("AT+CGACT=1,1", 3000);

    sendCustomAT("AT+HTTPTERM", 1000, false); // Terminate previous sessions
    sendCustomAT("AT+HTTPINIT", 2000);
    
    String urlCmd = "AT+HTTPPARA=\"URL\",\"" + url + "\"";
    sendCustomAT(urlCmd, 1000);
    
    sendCustomAT("AT+HTTPPARA=\"CID\",1", 1000); // Bind PDP Context (Required)
    
    if (headers.length() > 0) {
        String headerCmd = "AT+HTTPPARA=\"USERDATA\",\"" + headers + "\"";
        sendCustomAT(headerCmd, 1000);
    }

    // Execute GET
    String actionRes = sendCustomAT("AT+HTTPACTION=0", 10000, true, "+HTTPACTION:");
    bool success = false;
    int actionPos = actionRes.indexOf("+HTTPACTION:");
    if (actionPos != -1) {
        int firstComma = actionRes.indexOf(',', actionPos);
        int secondComma = actionRes.indexOf(',', firstComma + 1);
        if (firstComma != -1 && secondComma != -1) {
            String statusCodeStr = actionRes.substring(firstComma + 1, secondComma);
            statusCodeStr.trim();
            int statusCode = statusCodeStr.toInt();
            
            // Parse data length
            String dataLenStr = actionRes.substring(secondComma + 1);
            dataLenStr.trim();
            int dataLen = dataLenStr.toInt();
            
            if (statusCode >= 200 && statusCode < 300) {
                success = true;
                if (dataLen > 0) {
                    String readCmd = "AT+HTTPREAD=0," + String(dataLen);
                    responseBody = sendCustomAT(readCmd, 5000, true);
                }
            } else {
                Serial.printf("[GSM Debug] HTTP GET Error Status: %d, Data Length: %d\n", statusCode, dataLen);
            }
        }
    }

    sendCustomAT("AT+HTTPTERM", 1000);
    return success;
}

bool A7670SA_Manager::syncSystemTimeWithNetwork() {
    String res = sendCustomAT("AT+CCLK?", 2000, true);
    int cclkPos = res.indexOf("+CCLK:");
    if (cclkPos == -1) return false;
    
    int commaPos = res.indexOf(',', cclkPos);
    if (commaPos == -1) return false;
    
    // Check if we have enough characters before and after the comma
    if (commaPos - 8 < 0 || commaPos + 9 >= res.length()) {
        return false;
    }
    
    int year = res.substring(commaPos - 8, commaPos - 6).toInt() + 2000;
    int month = res.substring(commaPos - 5, commaPos - 3).toInt();
    int day = res.substring(commaPos - 2, commaPos).toInt();
    int hour = res.substring(commaPos + 1, commaPos + 3).toInt();
    int minute = res.substring(commaPos + 4, commaPos + 6).toInt();
    int second = res.substring(commaPos + 7, commaPos + 9).toInt();
    
    // Validate parsing ranges (ensure year is at least 2026, matching current timeline)
    if (year < 2026 || month < 1 || month > 12 || day < 1 || day > 31 || 
        hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 59) {
        Serial.println("[TimeSync] Parse validation failed (invalid network clock).");
        return false;
    }
    
    int tz_offset = 0;
    char tz_sign = '+';
    // Check if timezone offset is available after the seconds
    if (commaPos + 12 < res.length()) {
        char possibleSign = res.charAt(commaPos + 9);
        if (possibleSign == '+' || possibleSign == '-') {
            tz_sign = possibleSign;
            String tzStr = res.substring(commaPos + 10, commaPos + 12);
            // Verify that tzStr is numeric
            if (tzStr.charAt(0) >= '0' && tzStr.charAt(0) <= '9' && tzStr.charAt(1) >= '0' && tzStr.charAt(1) <= '9') {
                tz_offset = tzStr.toInt();
            }
        }
    }
    
    // Convert components to UTC Epoch using the standard C library mktime()
    struct tm tm_time;
    tm_time.tm_year = year - 1900; // tm_year is years since 1900
    tm_time.tm_mon  = month - 1;   // tm_mon is 0-11
    tm_time.tm_mday = day;
    tm_time.tm_hour = hour;
    tm_time.tm_min  = minute;
    tm_time.tm_sec  = second;
    tm_time.tm_isdst = -1;         // Determine DST automatically
    
    time_t epoch = mktime(&tm_time);

    long offset_seconds = (long)tz_offset * 15 * 60;
    if (tz_sign == '+') {
        epoch -= offset_seconds;
    } else if (tz_sign == '-') {
        epoch += offset_seconds;
    }
    
    // Set ESP32 system time
    struct timeval tv;
    tv.tv_sec = epoch;
    tv.tv_usec = 0;
    settimeofday(&tv, NULL);
    
    char utc_buf[32];
    struct tm utc_tm;
    gmtime_r(&epoch, &utc_tm);
    strftime(utc_buf, sizeof(utc_buf), "%Y-%m-%dT%H:%M:%SZ", &utc_tm);
    Serial.printf("[TimeSync] Synchronized system clock to UTC: %s (Epoch: %ld)\n", utc_buf, (long)epoch);
    
    return true;
}
