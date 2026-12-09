
# SmartHome Guardian

SmartHome Guardian is an IoT-based smart home security and automation system developed using ESP32-C3, ESP-IDF, FreeRTOS and ESP RainMaker.

The system integrates automated lighting, home security, environmental monitoring and cloud-based device control into a single embedded platform.

## Key Features

- Motion-activated outdoor lighting
- Remote indoor lighting and door lock control
- Unauthorized entry detection and security alarms
- Temperature and humidity monitoring
- High-temperature warning and heat hazard alarm
- Mobile push notifications
- Amazon Alexa voice control
- Automatic Wi-Fi recovery
- Manual Wi-Fi reset and BLE provisioning
- Over-the-Air (OTA) firmware updates
- System monitoring using ESP Insights

## Hardware Configuration

| Component | GPIO |
|---|---|
| SG90 Servo Motor | 0 |
| Indoor White LED | 1 |
| Outdoor Blue LED | 2 |
| DHT22 Sensor | 3 |
| Buzzer | 4 |
| Wi-Fi Reset Button | 5 |
| HC-SR501 PIR Sensor | 6 |
| SSD1306 OLED (SCL) | 8 |
| SSD1306 OLED (SDA) | 9 |
| KY-021 Magnetic Sensor | 10 |

An Arduino Uno R3 provides 5V power to the servo motor and PIR sensor. All application processing is performed by the ESP32-C3.

## FreeRTOS Architecture

| Task | Priority | Loop Delay |
|---|---:|---:|
| Security | 5 | 20 ms |
| Environmental Monitoring | 3 | 2500 ms |
| OLED Display | 2 | 500 ms |

FreeRTOS queues, mutexes and event-driven network handling support concurrent operations and shared resource management.

## Build and Flash

Requires ESP-IDF v6.1 and an ESP32-C3 development board.

```bash
git clone https://github.com/jingying0401/SmartHome-Guardian.git
cd SmartHome-Guardian
idf.py build
idf.py -p COM4 flash monitor
```

Replace COM4 with the appropriate serial port.

## Project Documentation

- [Project Website](https://jingying0401.github.io/SmartHome-Guardian/)
- [Demonstration Video](https://youtu.be/HIHppryCzps)

The project website provides detailed hardware diagrams, firmware architecture, functional demonstrations, experimental results and development insights.

## Future Improvements

- Dedicated smoke and gas detection
- Custom PCB and protective enclosure
- Cloud communication optimization
- Offline alert buffering
- Backup power supply

This prototype demonstrates temperature-based hazard detection and is not a certified fire or security system.
