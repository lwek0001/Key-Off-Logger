
# KOL Logger

## Overview

An ESP32-S3-based automotive Key-Off Load (KOL) data logger designed to
monitor, visualise and record vehicle battery current during parasitic
current testing.

The system features an embedded TFT display, a wireless measurement
dashboard, local data storage and a FreeRTOS-based firmware architecture.
The project includes both embedded firmware development and custom PCB design.

## Implemented Features

### Measurement and Data Processing
- Simulated current measurements generated approximately every second
- Timestamped measurement data based on elapsed time since startup
- Time dependent current thresholds for KOL testing
- Automatic PASS/FAIL indication
- Automatic current unit formatting (mA/A)

### Wireless Communication and Web Interface
- ESP32-S3 operating as a Wi-Fi Access Point (SoftAP)
- Embedded HTTP web server
- Dynamic web dashboard accessible from mobile devices and computers
- Live measurement, timestamp, current threshold and PASS/FAIL updates
- JavaScript-based periodic data retrieval without refreshing the webpage
- No external network or internet connection required

### LCD and User Interface
- SPI based ILI9341 TFT LCD interface (240 x 320 pixels)
- Real-time current measurement display
- Rolling five-minute measurement graph
- Dynamic graph Y-axis scaling
- Colour-coded current threshold indication
- Hardware reset button using a GPIO interrupt service routine (ISR)

### Data Logging and Storage
- SPI-based microSD card interface
- Timestamped measurement logging in CSV format
- Shared SPI bus between the LCD and microSD card
- Automatic SD card unmounting after a predefined number of measurements
- Measurement logging and graph history reset functionality

### Embedded Firmware Architecture
- Developed using ESP-IDF and C
- FreeRTOS-based multitasking architecture
- Concurrent tasks for measurement generation, display updates and reset handling
- Mutex protection for shared measurement data
- FreeRTOS queues for inter-task communication
- Interrupt-driven task notification

## Planned Features

### Measurement and Communication
- Integration with an external precision current sensor
- Galvanically isolated CAN communication
- DS3231M real-time clock with battery backup
- Absolute measurement timestamps

### User Interface
- Dedicated START/STOP measurement buttons
- Audible test status indication using an onboard buzzer
- Improved measurement dashboard and LCD interface

### Data Logging
- Extended measurement logging for full KOL test durations
- Improved SD card file management
- Safe termination of measurement logging

### Hardware
- Finalisation of custom PCB design, rough design pictured below
  
  ![PCB 3D View](PCB_img.png)




