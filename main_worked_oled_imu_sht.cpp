#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_ADXL345_U.h>
#include <Adafruit_SHT31.h>

// I2C Pin Definitions (Update these to match your Altium routing)
#define I2C_SDA_PIN 8  
#define I2C_SCL_PIN 9  

// Target LED Pin
#define LED_PIN 21

// OLED Configuration
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// Sensor Objects
// Using the standard constructor to prevent library definition errors
Adafruit_ADXL345_Unified accel = Adafruit_ADXL345_Unified(12345); 
Adafruit_SHT31 sht30 = Adafruit_SHT31();

void setup() {
  // Initialize native USB CDC serial
  Serial.begin(115200);
  
  // Initialize LED
  pinMode(LED_PIN, OUTPUT);

  // Initialize the single shared I2C bus
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);

  // 1. Initialize OLED (Address 0x3C)
  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("SSD1306 allocation failed"));
    for(;;); // Halt
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(F("CargoSafe Init..."));
  display.display();

  // 2. Initialize ADXL345 (Default Address 0x53)
  if(!accel.begin()) {
    Serial.println(F("ADXL345 not detected. Check wiring."));
    display.println(F("ADXL345 Error!"));
    display.display();
    for(;;); 
  }
  accel.setRange(ADXL345_RANGE_16_G); // Set appropriate shock range

  // 3. Initialize SHT30 (Default Address 0x44)
  if (!sht30.begin(0x45)) {
    Serial.println(F("SHT30 not detected. Check wiring."));
    display.println(F("SHT30 Error!"));
    display.display();
    for(;;);
  }

  display.println(F("All Sensors OK!"));
  display.display();
  delay(1500);
}

void loop() {
  // Toggle LED for heartbeat
  digitalWrite(LED_PIN, !digitalRead(LED_PIN));

  // --- Poll SHT30 ---
  float temp = sht30.readTemperature();
  float humidity = sht30.readHumidity();

  // --- Poll ADXL345 ---
  sensors_event_t event; 
  accel.getEvent(&event);

  // --- Update Serial Monitor ---
  Serial.print(F("Temp: ")); Serial.print(temp); Serial.print(F(" C \t"));
  Serial.print(F("Hum: ")); Serial.print(humidity); Serial.println(F(" %"));
  Serial.print(F("X: ")); Serial.print(event.acceleration.x); Serial.print(F(" \t"));
  Serial.print(F("Y: ")); Serial.print(event.acceleration.y); Serial.print(F(" \t"));
  Serial.print(F("Z: ")); Serial.print(event.acceleration.z); Serial.println(F(" m/s^2\n"));

  // --- Update OLED Display ---
  display.clearDisplay();
  display.setCursor(0, 0);
  
  // Header
  display.println(F("CargoSafe Telemetry"));
  display.drawLine(0, 10, 128, 10, SSD1306_WHITE);
  
  // Environment Data
  display.setCursor(0, 15);
  display.print(F("Temp: "));
  if (!isnan(temp)) { display.print(temp, 1); display.print(F(" C")); }
  else { display.print(F("ERR")); }

  display.setCursor(0, 25);
  display.print(F("Hum:  "));
  if (!isnan(humidity)) { display.print(humidity, 1); display.print(F(" %")); }
  else { display.print(F("ERR")); }

  // Shock/Tilt Data
  display.setCursor(0, 40);
  display.print(F("X: ")); display.print(event.acceleration.x, 2);
  display.setCursor(0, 48);
  display.print(F("Y: ")); display.print(event.acceleration.y, 2);
  display.setCursor(0, 56);
  display.print(F("Z: ")); display.print(event.acceleration.z, 2);

  display.display();

  // Delay before next poll
  delay(200); 
}