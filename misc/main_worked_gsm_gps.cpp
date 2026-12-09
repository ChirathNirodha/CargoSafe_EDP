#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL345_U.h>
#include <Adafruit_SHT31.h>

// --- Corrected Pin Definitions ---
#define I2C_SDA_PIN 8  
#define I2C_SCL_PIN 9  
#define LED_PIN 21

// A7670SA UART & Control Pins
#define GSM_RX_PIN 15      // ESP32 RX <- A7670 TX
#define GSM_TX_PIN 16      // ESP32 TX -> A7670 RX
#define GSM_PWRKEY_PIN 7   // Drives N-CH MOSFET Gate

// --- Configuration ---
#define TARGET_PHONE_NUMBER "+94776550433" 
#define TARGET_PHONE_NUMBER1 "+94703421882" 
#define TARGET_PHONE_NUMBER2 "+94767588712"

const char *targetNumbers[] = {TARGET_PHONE_NUMBER, TARGET_PHONE_NUMBER1, TARGET_PHONE_NUMBER2};

#define TELEMETRY_INTERVAL 60000           // Send SMS every 60 seconds

// --- Global Objects ---
Adafruit_SSD1306 display(128, 64, &Wire, -1);
Adafruit_ADXL345_Unified accel = Adafruit_ADXL345_Unified(12345); 
Adafruit_SHT31 sht30 = Adafruit_SHT31();

unsigned long lastTelemetryTime = 0;
String currentGPS = "No Fix";

// --- Helper: Send AT Command and Wait for Response ---
String sendATCommand(String command, const int timeout, boolean debug = true) {
  String response = "";
  Serial1.println(command);
  long int time = millis();
  
  while ((time + timeout) > millis()) {
    while (Serial1.available()) {
      char c = Serial1.read();
      response += c;
    }
  }
  if (debug) {
    Serial.print("Cmd: "); Serial.println(command);
    Serial.print("Rsp: "); Serial.println(response);
  }
  return response;
}

// --- Power Up A7670SA ---
void powerUpGSM() {
  Serial.println(F("Initiating A7670SA Power Sequence..."));
  pinMode(GSM_PWRKEY_PIN, OUTPUT);
  
  digitalWrite(GSM_PWRKEY_PIN, LOW); 
  delay(200);
  
  digitalWrite(GSM_PWRKEY_PIN, HIGH);
  delay(1000); 
  
  digitalWrite(GSM_PWRKEY_PIN, LOW);
  
  Serial.println(F("Pulse sent. Waiting for module to boot (10s)..."));
  delay(10000); 

  sendATCommand("AT", 1000);
  sendATCommand("AT", 1000);
  sendATCommand("ATE0", 1000); 

  Serial.println(F("Waiting for Network Registration..."));
  bool registered = false;
  for(int i = 0; i < 20; i++) {
    String reg = sendATCommand("AT+CREG?", 2000, false);
    if(reg.indexOf("0,1") != -1 || reg.indexOf("0,5") != -1) {
      registered = true;
      Serial.println(F("Network Registered!"));
      break;
    }
    delay(1000);
  }
  
  if(!registered) Serial.println(F("Warning: Network registration timeout."));

  sendATCommand("AT+CGNSSPWR=1", 2000);
  delay(500); 
}

// --- Fetch GPS Data ---
void updateGPS() {
  String gpsData = sendATCommand("AT+CGNSSINFO", 2000, false);
  
  if (gpsData.indexOf(",,,,,,,,") != -1 || gpsData.indexOf("ERROR") != -1) {
    currentGPS = "Acquiring Fix...";
  } else {
    int startIndex = gpsData.indexOf("+CGNSSINFO: ");
    if (startIndex != -1) {
      startIndex += 12; // Offset for "+CGNSSINFO: " length
      int endIndex = gpsData.indexOf("\r", startIndex);
      if(endIndex > startIndex) {
        String rawGPS = gpsData.substring(startIndex, endIndex);
        
        // Parse the raw string by counting commas to isolate Lat/Lon
        // Format: <mode>,<GPS_sat>,<GLONASS_sat>,<BEIDOU_sat>,<lat>,<N/S>,<lon>,<E/W>...
        int commaCount = 0;
        int lastComma = 0;
        String lat = "", latDir = "", lon = "", lonDir = "";
        
        for(int i = 0; i < rawGPS.length(); i++) {
          if(rawGPS.charAt(i) == ',') {
            commaCount++;
            if(commaCount == 5) lastComma = i; // Before Latitude
            else if(commaCount == 6) { lat = rawGPS.substring(lastComma+1, i); lastComma = i; }
            else if(commaCount == 7) { latDir = rawGPS.substring(lastComma+1, i); lastComma = i; }
            else if(commaCount == 8) { lon = rawGPS.substring(lastComma+1, i); lastComma = i; }
            else if(commaCount == 9) { lonDir = rawGPS.substring(lastComma+1, i); break; }
          }
        }
        
        // Rebuild into a clean, compact string to save SMS characters
        if(lat.length() > 0 && lon.length() > 0) {
          currentGPS = lat + latDir + ", " + lon + lonDir; 
        } else {
          // Fallback truncation if formatting acts up
          currentGPS = rawGPS.substring(0, min((int)rawGPS.length(), 35));
        }
      }
    }
  }
}

// --- Compile and Send SMS ---
void sendTelemetrySMS(const char *targetNumber) {
  float temp = sht30.readTemperature();
  float humidity = sht30.readHumidity();
  sensors_event_t event; 
  accel.getEvent(&event);

  String sms = "CargoSafe Telemetry\n";
  sms += "Temp: " + String(temp, 1) + " C\n";
  sms += "Hum: " + String(humidity, 1) + " %\n";
  sms += "Shock [X,Y,Z]: " + String(event.acceleration.x, 1) + ", " + 
         String(event.acceleration.y, 1) + ", " + 
         String(event.acceleration.z, 1) + " m/s^2\n";
  sms += "GPS: " + currentGPS;

  Serial.println(F("\n--- Sending SMS ---"));
  Serial.println(sms);

  sendATCommand("AT+CMGF=1", 1000); 
  
  Serial1.print("AT+CMGS=\"");
  Serial1.print(targetNumber);
  Serial1.println("\"");
  delay(500);
  
  Serial1.print(sms);
  delay(500);
  
  Serial1.write(26); 
  
  long timeout = millis() + 10000;
  while(millis() < timeout) {
    if(Serial1.available()) {
      Serial.write(Serial1.read());
    }
  }
  Serial.println(F("\n--- SMS Routine Complete ---"));
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(115200, SERIAL_8N1, GSM_RX_PIN, GSM_TX_PIN);
  pinMode(LED_PIN, OUTPUT);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

  if(display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    display.clearDisplay();
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println(F("Booting CargoSafe..."));
    display.display();
  }

  accel.begin();
  sht30.begin(0x45); 

  display.println(F("Powering A7670SA..."));
  display.display();
  powerUpGSM();

  display.clearDisplay();
  display.setCursor(0, 0);
  display.println(F("System Active"));
  display.display();
}

void loop() {
  digitalWrite(LED_PIN, !digitalRead(LED_PIN)); 
  
  updateGPS();

  if (millis() - lastTelemetryTime > TELEMETRY_INTERVAL) {
    sendTelemetrySMS(targetNumbers[0]);
    // sendTelemetrySMS(targetNumbers[1]);
    // sendTelemetrySMS(targetNumbers[2]);
    // sendTelemetrySMS(targetNumbers[3]);

    lastTelemetryTime = millis();
  }

  display.clearDisplay();
  display.setCursor(0, 0);
  display.println(F("CargoSafe Live"));
  display.print(F("GPS: "));
  display.println(currentGPS.substring(0, 15)); 
  display.display();

  delay(500);
}