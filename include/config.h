#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// --- Pin Configuration ---

// I2C Bus Pins
#define I2C_SDA_PIN 8
#define I2C_SCL_PIN 9

// LED Pin
#define LED_PIN 48

// SHT Alerts
#define SHT_ALERT_PIN 6

// Push button
#define PUSH_BUTTON_PIN 21

// SPI Bus Pins (SD Card)
#define SPI_CS_PIN   10
#define SPI_MOSI_PIN 11
#define SPI_SCK_PIN  12
#define SPI_MISO_PIN 13

// Cellular Module (A7670SA_Manager) UART & Control
#define GSM_PWRKEY_PIN 7
#define GSM_TX_PIN     15  // ESP32 RX, connected to A7670 TX
#define GSM_RX_PIN     16  // ESP32 TX, connected to A7670 RX
#define GSM_SLEEP_PIN  14

// GNSS Module (A7670SA_Manager GPS)
#define GNSS_RX_PIN    18   // ESP32 TX, connected to A7670 GNSS RX
#define GNSS_TX_PIN    17   // ESP32 RX, connected to A7670 GNSS TX

// ADXL345 Interrupts
#define ADXL_INT1_PIN 4
#define ADXL_INT2_PIN 5

// --- Sensor Settings ---
#define SHT30_I2C_ADDRESS 0x45
#define ADXL345_I2C_ADDRESS 0x53
#define SSD1306_I2C_ADDRESS 0x3C
#define TILT_OFFSET 6.65

// --- Sampling Intervals ---
#define SAMPLING_INTERVAL_NORMAL 2000
#define SAMPLING_INTERVAL_ALERT 500


// --- NETWORK CONNECTIVITY ---
#define SERVER_URL "http://devicemanager.enetlk.com/telemetry_relay.php"
#define DEVICE_ID "TRK-2544"
#define API_KEY "YKsfzCEIgYssPRlM6ALEny7Lvu40myQMdP4xtLRgfB4"
#define MOBILE_NUMBER "+94771234567"
#define GSM_APN "mobitel"
#define DEFAULT_LATITUDE "6.79664"
#define DEFAULT_LONGITUDE "79.90118"
#define GSM_HTTP_HEADERS "User-Agent: CargoSafe-IoT/1.0|x-api-key: YKsfzCEIgYssPRlM6ALEny7Lvu40myQMdP4xtLRgfB4|Accept: */*|Cache-Control: no-cache\",\"|"


// --- System-wide Alert Bitmasks ---
#define ALERT_NONE         0x00
#define ALERT_TEMP_HI      (1 << 0) // 0x01
#define ALERT_TEMP_LO      (1 << 1) // 0x02
#define ALERT_HUM_HI       (1 << 2) // 0x04
#define ALERT_HUM_LO       (1 << 3) // 0x08
#define ALERT_SHOCK        (1 << 4) // 0x10
#define ALERT_FREEFALL     (1 << 5) // 0x20
#define ALERT_TILT         (1 << 6) // 0x40

// --- Time interval ranges ---
#define MIN_LONG_INTERVAL_MS 1000
#define CYCLE_TIME_GSM_OFF_MS   30000 // Boot, UART sync, network register, GPS, post, sleep (30s)
#define CYCLE_TIME_GSM_SLEEP_MS 15000 // Wake, handshake, post, sleep (15s)
#define CYCLE_TIME_GSM_ON_MS    5000  // Direct post (5s)
#define SCREEN_TIMEOUT_MS 30000 // OLED display timeout after 30 seconds of inactivity
#endif // CONFIG_H
