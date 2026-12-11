# Smart IoT Mobile Inspection Robot

A Wi-Fi controlled, obstacle-avoiding 2WD robot built on an **ESP32**. Two BO motors are driven through an **L298N** motor driver. An ultrasonic sensor avoids obstacles, an **MPU6050** measures acceleration and a **DHT11** measures temperature and humidity. A 16×2 LCD on the robot shows the readings, and a **laptop dashboard** shows everything and controls the robot over Wi-Fi.

> Mini Project, IIOT Lab, 5th Semester (Session 2026-2027)
> Department of Robotics and AI Engineering, Ramdeobaba University, Nagpur

---

## Features

- Manual driving from the laptop dashboard: forward, backward, left, right, stop, plus a speed slider (PWM)
- Auto mode: drives forward and avoids obstacles using an HC-SR04 ultrasonic sensor
- Live readings of distance, temperature, humidity and acceleration
- Local 16×2 I2C LCD showing acceleration, temperature and humidity
- Fail-safe: motors stop if no command is received for about one second (manual mode)
- Modular design: sensors and features can be added without redesigning the circuit

## Hardware

| Component | Quantity | Purpose |
|---|---|---|
| ESP32 DevKit (30-pin) | 1 | Main controller with Wi-Fi |
| L298N dual H-bridge driver | 1 | Drives the two motors |
| BO motors with wheels (2WD chassis) | 2 | Locomotion |
| HC-SR04 ultrasonic sensor | 1 | Obstacle distance |
| MPU6050 | 1 | Acceleration (I2C) |
| DHT11 module | 1 | Temperature and humidity |
| 16×2 LCD with I2C backpack | 1 | Local display |
| 4×AA battery holder + cells | 1 | Motor power (6 V) |
| 1 kΩ and 2 kΩ resistors | 1 each | ECHO voltage divider |
| Breadboard and jumper wires | – | Prototyping |

## System overview

```
 HC-SR04 ──┐
 MPU6050 ──┼──►  ESP32  ──►  L298N ──► BO motors
 DHT11   ──┘       │  ▲
                   │  └── commands (Wi-Fi) ── Laptop dashboard
                   ├──► 16×2 I2C LCD
                   └──► live data (Wi-Fi) ──► Laptop dashboard
```

## Pin connections (ESP32 DevKit, 30-pin)

| Device | Pin | ESP32 pin |
|---|---|---|
| L298N | ENA (PWM) | D25 |
| L298N | IN1 | D26 |
| L298N | IN2 | D27 |
| L298N | IN3 | D33 |
| L298N | IN4 | D32 |
| L298N | ENB (PWM) | D23 |
| HC-SR04 | TRIG | D18 |
| HC-SR04 | ECHO | D19 (through divider) |
| MPU6050 and LCD | SDA | D21 |
| MPU6050 and LCD | SCL | D22 |
| DHT11 | DATA | D4 |

Left motor: L298N OUT1/OUT2. Right motor: L298N OUT3/OUT4.

### Power

| Rail | Source | Feeds |
|---|---|---|
| 5 V (VIN pin) | ESP32 via USB (power bank) | HC-SR04, LCD |
| 3.3 V (3V3 pin) | ESP32 | MPU6050, DHT11 |
| 6 V | 4×AA pack | L298N VS only |
| GND | Common | ESP32, L298N, battery negative, all modules |

### Important wiring notes

- **ECHO divider:** the HC-SR04 ECHO pin outputs 5 V and the ESP32 is 3.3 V only. Use 1 kΩ from ECHO to D19 and 2 kΩ from D19 to GND (about 3.3 V at the pin).
- **ENA/ENB jumpers:** remove the two jumpers on the L298N so PWM from D25 and D23 controls the speed.
- **Do not connect the motor battery to the ESP32.** Powering the ESP32 VIN from the 6 V pack would put 6 V on the 5 V rail.
- **L298N 5 V pin:** leave it unconnected.
- **L298N voltage drop:** the driver drops about 2 V, so the motors receive roughly 4 V from a 6 V pack.
- **LCD pull-ups:** many I2C backpacks pull SDA and SCL up to 5 V. Remove those pull-ups or use a level shifter so the ESP32 pins stay at 3.3 V.
- **Motor noise:** a 100 nF ceramic capacitor across each motor's terminals is recommended.

## Getting started

### 1. Software

1. Install the [Arduino IDE](https://www.arduino.cc/en/software).
2. Add the ESP32 board package (Espressif Systems) in Boards Manager and select **ESP32 Dev Module**.
3. Install these libraries in the Library Manager:
   - LiquidCrystal I2C
   - DHT sensor library (Adafruit) and Adafruit Unified Sensor
4. `WiFi`, `WebServer` and `Wire` are included with the ESP32 board package.

### 2. Wi-Fi credentials

Keep your Wi-Fi name and password out of version control. Create `secrets.h` next to the sketch (it is listed in `.gitignore`):

```cpp
#define WIFI_SSID "your-wifi-name"
#define WIFI_PASS "your-wifi-password"
```

### 3. Upload and run

1. Wire the circuit as shown above.
2. Power the ESP32 over USB and the motors from the 4×AA pack.
3. Upload the sketch and open the Serial Monitor at **115200 baud**.
4. Note the IP address printed in the Serial Monitor (it also appears on the LCD).
5. On a laptop connected to the **same Wi-Fi network**, open the dashboard and connect to the robot's IP address.

## Using the dashboard

| Control | Action |
|---|---|
| FORWARD / BACKWARD / LEFT / RIGHT | Drive the robot (manual mode) |
| STOP | Stop both motors |
| Speed slider | Sets PWM duty on ENA/ENB |
| Mode switch | Toggle between Manual and Auto (obstacle avoidance) |

The dashboard shows distance, temperature, humidity and acceleration, and refreshes about once per second.

## How obstacle avoidance works

1. The ESP32 sends a 10 µs pulse on TRIG and measures the ECHO pulse width.
2. Distance in cm is about `echo width (µs) / 58`.
3. If the distance is below the limit (default 20 cm), the robot stops, reverses briefly and turns away.
4. Otherwise it keeps moving forward. The check repeats about every 100 ms.

## Motor control truth table

| Motion | IN1 | IN2 | IN3 | IN4 |
|---|---|---|---|---|
| Forward | 1 | 0 | 1 | 0 |
| Backward | 0 | 1 | 0 | 1 |
| Turn left | 0 | 1 | 1 | 0 |
| Turn right | 1 | 0 | 0 | 1 |
| Stop | 0 | 0 | 0 | 0 |

## Troubleshooting

| Problem | What to check |
|---|---|
| LCD is blank | Adjust the contrast screw on the backpack; check the I2C address (0x27 or 0x3F) |
| Distance always shows `--` | Check the ECHO divider and the TRIG/ECHO pins (D18/D19) |
| Motors do not move | Check the ENA/ENB jumpers are removed, the battery is connected to VS, and grounds are common |
| Motors run slowly | Expected: the L298N drops about 2 V. Use fresh or rechargeable cells |
| ESP32 resets when motors start | Motor noise or low battery. Add 100 nF capacitors on the motors and keep the supplies separate |
| Cannot open the dashboard | Make sure the laptop and the robot are on the same Wi-Fi and use the IP from the Serial Monitor |
| Upload fails | Hold the BOOT button while uploading; use a data-capable USB cable |

## Future scope

- Camera feed on the dashboard for visual inspection
- Cloud and MQTT connectivity for remote access
- Wheel encoders for speed control and straight driving
- Autonomous navigation and mapping
- AI-based detection of abnormal vibration or heat
- Custom PCB to replace the breadboard

## Team

| Name | Roll No. |
|---|---|
| Arijit Shahu | 46 |
| Vivek Kumar | 54 |
| Tushar Singh | 58 |
| Yuvraaj Singh Thakur | 61 |

Batch A3, Section A, Group 3
Guide: Prof. Puja S. Agrawal

## License

No license has been chosen yet. Add a `LICENSE` file (for example MIT) before sharing the code publicly.
