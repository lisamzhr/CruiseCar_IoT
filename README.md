# CruiseCar_IoT

A distance-based adaptive cruise control prototype built on two ESP32 boards, FreeRTOS, BLE, and a Blynk dashboard.

## Overview

CruiseCar_IoT simulates the core behavior of an adaptive cruise control system on a bench setup. An ultrasonic sensor measures the distance to an object in front of the system, and a proportional controller adjusts the speed of a DC motor accordingly: the closer the object, the slower the motor, until it stops at a configurable safe distance. When the object moves away, the motor accelerates again, up to a target speed.

A second ESP32 acts as a handheld remote that sets the target speed and triggers an emergency stop over BLE. Live data and tuning parameters are exposed through a Blynk dashboard.

The prototype has no chassis or wheels. The motor is mounted on the bench, and the object ahead is simulated with a hand or a piece of cardboard.

## System Architecture

```
 +----------------+      BLE: [speed, e-stop]      +--------------------------------+
 |  ESP2 Remote   | -----------------------------> |  ESP1 Car                      |
 |  pot + button  |           every 100 ms         |                                |
 +----------------+                                |  HC-SR04 -> P control -> L298N |
                                                   |                          |     |
                                                   |                       DC motor |
                                                   +----------------+---------------+
                                                                    | WiFi
                                                              Blynk Cloud <-> Phone
```

### Control Law

The controller is proportional only:

```
error = distance - safe_distance
PWM   = clamp(Kp * error, 0, target_speed)
```

- If the distance is at or below the safe distance, PWM is 0 and the motor stops.
- A minimum PWM of 30% (`MIN_PCT`) prevents the motor from stalling at low duty cycles.
- A 1 cm deadband prevents jitter around the stopping point.

## Features

- Proportional distance control with Kp, safe distance, and target speed adjustable live from Blynk
- BLE remote with a potentiometer for target speed and a toggle button for emergency stop
- Automatic fallback: if the BLE link is silent for more than 1.5 seconds, the target speed is taken from the Blynk slider
- Motor control is independent of WiFi and Blynk, so a network failure does not affect operation
- Blynk event notification when the vehicle stops because an object is too close
- Serial log every 0.5 seconds for debugging

## Hardware

| ESP1 (Car) | ESP2 (Remote) |
|---|---|
| ESP32 DevKit | ESP32 DevKit |
| DC motor with L298N driver | Potentiometer |
| HC-SR04 ultrasonic sensor | Push button (emergency stop) |
| 1 kOhm and 2 kOhm resistors (ECHO voltage divider) | Power bank |
| 7-9 V battery pack (motor) and power bank (ESP32) | |

### Pin Assignment

**ESP1**

| Signal | GPIO | Notes |
|---|---|---|
| ENA | 25 | PWM output. Remove the ENA jumper on the L298N. |
| IN1 / IN2 | 26 / 27 | Direction control |
| TRIG | 5 | HC-SR04 trigger |
| ECHO | 18 | Through a divider: 1 kOhm in series, 2 kOhm to GND |
| HC-SR04 VCC | VIN (5 V) | |

**ESP2**

| Signal | GPIO | Notes |
|---|---|---|
| Potentiometer wiper | 34 | Outer pins to 3V3 and GND |
| Emergency stop button | 14 | Other terminal to GND, internal pull-up enabled |
| Status LED | 2 | Onboard LED, on when connected to ESP1 |

### Power Requirements

- Supply the motor from a 7-9 V battery connected to the L298N VS terminal.
- Power each ESP32 from a separate power bank, not from the motor supply.
- Connect all grounds together: battery, L298N, and both ESP32 boards.
- Do not connect the L298N 5 V pin to the ESP32, to avoid brownouts.

## Software Design (ESP1)

| Component | Responsibility |
|---|---|
| `taskSensor` | Reads the HC-SR04 using a 3-sample median and writes to a queue |
| `taskControl` | Woken by a 50 ms software timer, computes the control output, and sets PWM |
| `taskBlynk` | Runs WiFi and Blynk on core 0 and publishes data every 500 ms |
| Queue | Length 1, always holds the latest distance reading |
| Mutex | Protects shared state between control, BLE, and Blynk |
| BLE server | Receives target speed and emergency stop from ESP2 |
| Power management | CPU at 80 MHz with WiFi modem sleep |

## Getting Started

### 1. Configure Blynk

Create a Blynk template with the following datastreams and add an event with the code `jarak_kritis`.

| Pin | Function | Type |
|---|---|---|
| V0 | Distance (cm) | Double |
| V1 | PWM (%) | Integer |
| V2 | Target speed | Integer 0-100, slider |
| V3 | Safe distance | Integer 5-100, slider (default 20) |
| V4 | Kp | Double 0.5-10, slider (default 2) |
| V5 | Emergency stop | Integer 0-1, switch |
| V6 | Status | String |

### 2. Set Credentials

At the top of the ESP1 source, set `BLYNK_TEMPLATE_ID`, `BLYNK_AUTH_TOKEN`, `WIFI_SSID`, and `WIFI_PASS`. Do not commit real credentials to a public repository.

### 3. Build and Upload

**Arduino IDE**

- Install the *Blynk* library by Volodymyr Shymanskyy. The BLE library is included with the ESP32 core.
- For ESP1, select the *Huge APP* partition scheme.

**PlatformIO (ESP1)**

```ini
[env:esp32dev]
platform = espressif32
board = esp32dev
framework = arduino
monitor_speed = 115200
board_build.partitions = huge_app.csv
lib_deps =
    blynkkk/Blynk@^1.3.2
```

For ESP2, use the same configuration without `lib_deps` and without `board_build.partitions`.

### 4. Pair the Boards

1. Upload ESP1, open the serial monitor at 115200 baud, and copy the address printed on the line starting with `>>> BLE MAC ESP1`.
2. Paste it into `ESP1_MAC` in the ESP2 source and upload ESP2.
3. The ESP2 status LED turns on when the connection is established.

The service and characteristic UUIDs must match in both sources. They are identical by default.

### 5. Test Incrementally

1. With the remote off, spin the motor using the V2 slider in Blynk.
2. Move a hand in front of the sensor and verify that the distance on V0 is plausible.
3. Power on ESP2 and verify speed control and emergency stop.

## Tuning

| Symptom | Suggested action |
|---|---|
| Motor jumps abruptly when starting | Decrease Kp |
| Motor slows too late | Increase Kp or the safe distance |
| Motor hums but does not turn | Increase `MIN_PCT` in the source |
| Distance readings jump around | Check the ECHO divider and the common ground |

## Troubleshooting

| Problem | Likely cause |
|---|---|
| ESP32 resets when the motor runs | Motor and ESP32 share a supply. Separate them. |
| ESP2 cannot connect | Wrong MAC address, or ESP1 is not powered |
| ESP1 fails to compile due to size | Partition scheme is not set to Huge APP |
| Blynk does not connect but the motor works | Expected behavior. Check token, SSID, and that the network is 2.4 GHz. |

## Repository Structure

```
project/
  cruise_esp1/    Car firmware: motor, sensor, Blynk, BLE server
  cruise_esp2/    Remote firmware: potentiometer, button, BLE client
```

## Roadmap

- Add a derivative term if the response proves too coarse
- Mount the system on a chassis for a full driving demo
- Add an MQTT mode as an alternative to Blynk
