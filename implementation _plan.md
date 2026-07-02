## Main components to control separately
1. OLED Display
2. A7670SA GSM+GPS Module
3. ADXL345 Accelerometer
4. SHT30-D Temeperature Sensor
5. SD Card for Data logging

## Functionalties for each module

### OLED Display
- CLearing off the display
- Enable/Disable Sleep mode
- Display a given text at a given cursor position
- Add all the main Page strucutures used:    
    1. Page that shows the raw sensor data
    2. Page in an Alert (this should show the Alert reason and the values related to the alert)
    3. Page for network connectivity status(with connectivity details)

### A7670SA GSM+GPS Module
- Initializing the module
- Powering on and off the module
- Powering on and off the GPS
- Sleep mode on and off of the module
- Sending a custom AT command
- Checking network connection status
- Getting location (latitude and longitude) using GPS
- Sending a HTTP POST request (URL, headers, JSON data as parameters)
- Sending a SMS (given text to a given number as parameters)
- Get the location using triangulation using GSM 

### ADXL345 Accelerometer
- Initializing the module(Configure the threshholds for the interrupts)
- Reading the acceleration in 3 axis
- Vibrations detection (using software processing method)
- Interrupts:
    - TAP
    - DOUBLE TAP
    - 


### SHT30-D Temeperature Sensor
- Initializing the module
    - Set the temperature and humidity High and Low Clear and Set thresholds given in the config.h file
    - Turn on the periodic mode for interrupts and all other initlaization steps 
- Fetch sensor data


### SD Card for Data logging
- Initializing the SD Card
- Checking if the SD Card is present
- Creating and opening a file
- Writing data to the file
- Closing the file
- Deleting a file


# Main Functionality
- Device will be in deep sleep mode in most of the time
- ADXL345 and SHT30-D sensors will draw current(as it is very low we can ignore that)
- GSM Module will be kept in the sleep mode or in the pwr off mode
    - This is decided based on the sampling frequency of the device
    - If the sampling duration is less than a value, do not turn off the module using pwr key turn off using th 
- Data Logging should be done on two main incidents
    1. Time based 
        - Device should wake up for after a given time interval and sample data
    2. Interrup based
        - Interupts are coming from ADXL345 and SHT30-D sensors
        - For each of these should wake up and should sample data and depends on the interrupt type the duratin and sampling frequencey should be changed
- After sampling data should be saved on the sd card and sent http request to a given server url
    - The JSON payload sent to the server should have the following format
        {
            "device_id": [String],
            "api_key": [String],
            "temp": [Float],
            "hum": [Float],
            "shock_x": [Float],
            "shock_y": [Float],
            "shock_z: [Float],
            "lat": [Float],
            "lon": [Float],
            "flags": [String array] // Any information regarding an alert 
        }
- Interrupt procedure
    - SHT30D:
        - In an alert mode(when the alert pin goes high) it should wake the esp32 from sleep(deep or light)
        - Then should start sampling data at a higher frequency and get send data
        - Keep the esp32 turned on for a while(this needs to be added as a macro in config.h) if the alert goes off should go back to sleep
        - If alert is persistant exceedign that time interval should go to sleep but reduce sampling time interval that samples data usually in a time interrupt and turn back to normal operation


## Implementation guide
1. First look at the codes main_worked_gsm_gps.cpp and main_worked_oled_display.cpp 
2. I need you to use these libraries and methods for the implementations of the system
3. I need a config.h file in the include folder
    - This should contain all the hardware pins in for this, I will add a config.h with hardwre pins 
    - Also this file should have those thresholds and other such parameters, use const and macros accordingly
4. Use the 
    - ClosedCube_SHT31D library in the lib folder for SHT30D sensor
    - Use A7670SA cpp and header file for the GSM module 
    - Use standard libraries for the rest of the sensors and modules
5. Implement the 

curl -X POST "https://cargosafe-v2.vercel.app/api/telemetry" \
      -H "Content-Type: application/json" \
      -d '{
      "device_id": "TRK-2544",
      "api_key": "YKsfzCEIgYssPRlM6ALEny7Lvu40myQMdP4xtLRgfB4",
      "timestamp": "2026-07-02T02:30:00Z",
      "temp": 26.40,
      "hum": 68.50,
      "shock_x": 0.112,
      "shock_y": -0.045,
      "shock_z": 9.802,
      "vibration": 0.015,
      "tilt": 1.250,
      "lat": 0.0,
      "lon": 0.0,
      "flags": []
    }'