#ifndef A7670SA_MANAGER_H
#define A7670SA_MANAGER_H

#include <Arduino.h>

// Define callback type for non-blocking page cycling updates during modem waiting states
typedef void (*WaitCallback)(uint32_t ms);

class A7670SA_Manager {
private:
    HardwareSerial* gsmSerial;
    int pwrKeyPin;
    int rxPin;
    int txPin;
    WaitCallback waitCallback = nullptr;

    // Internal helpers
    void flushSerial();
    double convertNMEAtoDecimal(const String& nmea, const String& dir);

public:
    void setWaitCallback(WaitCallback cb);
    void waitDelay(uint32_t ms);
    A7670SA_Manager(HardwareSerial& serial, int pwrKey, int rx, int tx);

    // Initialization & Power
    void begin(long baudRate = 115200);
    void powerOn();
    void powerOff();
    bool setSleepMode(bool enable);

    // Network & AT Control
    String sendCustomAT(const String& cmd, unsigned long timeout = 1000, bool debug = true, const String& expectedTermination = "");
    bool isNetworkConnected();

    // Location Services
    bool powerOnGPS();
    bool powerOffGPS();
    bool getGPSLocation(String& latitude, String& longitude);
    bool getTriangulationLocation(String& latitude, String& longitude);

    // Communications
    bool sendSMS(const String& number, const String& text);
    bool sendHTTPPost(const String& url, const String& headers, const String& jsonData);
    bool sendHTTPGet(const String& url, const String& headers, String& responseBody);
    
    // Time Synchronization
    bool syncSystemTimeWithNetwork();
};

#endif // A7670SA_MANAGER_H
