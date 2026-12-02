# ABPS Nandyal — Smart Drainage System (ESP32 Rover)

An ESP32-based smart drainage cleaning rover built with PlatformIO and the Arduino framework. It features a dark-mode Wi-Fi web dashboard, L298N DC motor speed/direction control, a servo-driven debris flipper/lifting arm, HC-SR04 ultrasonic obstacle auto-stop safety, a 16x2 I2C LCD status display, buzzer & Red/Green LED alerts, and timestamped Serial Monitor logging at `115200` baud.

---

## Features

- **Web Dashboard (`Port 9080`):** Mobile-friendly dark-mode control panel for driving (`FORWARD`, `STOP`, `BACKWARD`), PWM speed slider (`100–255`), debris flipper arm (`0°` / `45°`), live ultrasonic distance telemetry, and obstacle warning banner.
- **16x2 I2C LCD Status Display:**
  - Startup welcome screen (`ABPS Nandyal` / `Smart Drainage System`) and Wi-Fi IP display.
  - Auto-detects I2C address (`0x27` primary, `0x3F` fallback) on boot.
  - Live telemetry showing ultrasonic distance (`cm` / `OUT RNG`), system status (`READY`, `MOVING`, `REVERS`, `FLIP!`, `HOME`, `OBST!`, `OFFLN`), motor state (`FWD` / `REV` / `STP` / `BLK`), PWM speed, and servo angle.
- **Ultrasonic Safety Interlock:** Polls the HC-SR04 every `80 ms` and automatically stops forward motion (and blocks new forward commands) if an obstacle is detected within `2.0 – 10.0 cm`. Reverse remains active for safe retreat.
- **Buzzer & Red/Green LED Alerts (Non-blocking):**
  - **System Ready:** Solid Green LED (heartbeat pulse when running in offline mode without Wi-Fi).
  - **Drive Motor Active:** Confirmation beep + blinking Green LED.
  - **Servo Flipper / Lifting Arm:** Distinct alert beeps + alternating Red/Green LED flash on lift/flip (`> 0°`) and return home (`0°`).
  - **Obstacle Auto-Stop / Errors:** Urgent multi-beep alarm + rapid Red LED blink.
- **Serial Monitor Diagnostics (`115200` baud):** Timestamped `[INFO]`, `[WARN]`, and `[ERROR]` logs covering boot init, I2C bus scan, Wi-Fi status, HTTP requests/errors (`400`/`404`), sensor transitions, safety triggers, and a periodic `3 s` telemetry summary.
- **Offline Fallback:** If Wi-Fi fails to connect within `15 s`, the rover logs an error and continues operating locally with the LCD, ultrasonic safety interlock, buzzer, and LEDs active.

---

## Hardware & Wiring Guide

> **Important:** Ensure all components share a **Common Ground (GND)** and set the LM2596 buck converter output to **5.0V** before connecting the ESP32 and peripherals.

### Power Distribution
| Source | Destination |
|---|---|
| 12V Battery (`+12V`) | L298N `+12V` & LM2596 `+Vin` |
| 12V Battery (`GND`) | L298N `GND` & LM2596 `-Vin` |
| LM2596 `+Vout` (`5.0V`) | ESP32 `VIN`, Servo `VCC`, HC-SR04 `VCC`, I2C LCD `VCC` |
| LM2596 `-Vout` | Common `GND` (ESP32, L298N, Servo, HC-SR04, LCD, Buzzer, LEDs) |

### ESP32 Pinout (`esp32dev`)
| Component | Pin | ESP32 GPIO | Notes |
|---|---|---|---|
| **L298N Motor Driver** | `ENA` | `GPIO 14` | PWM Speed Control (remove ENA jumper on L298N) |
| | `IN1` | `GPIO 27` | Motor direction A |
| | `IN2` | `GPIO 26` | Motor direction B |
| **Servo Flipper Arm** | `Signal` | `GPIO 32` | 50 Hz PWM (`500–2400 µs`), boots at `0°` |
| **HC-SR04 Ultrasonic** | `TRIG` | `GPIO 18` | Trigger output |
| | `ECHO` | `GPIO 19` | Use a `1k + 2k Ω` voltage divider to step 5V down to 3.3V |
| **16x2 I2C LCD** | `SDA` | `GPIO 21` | Default I2C SDA (`0x27` / `0x3F`) |
| | `SCL` | `GPIO 22` | Default I2C SCL |
| **Buzzer** | `(+)` | `GPIO 25` | Active buzzer by default (`BUZZER_PASSIVE = false`) |
| **Red Status LED** | `Anode (+)` | `GPIO 33` | Connect through a `220–330 Ω` resistor |
| **Green Status LED** | `Anode (+)` | `GPIO 23` | Connect through a `220–330 Ω` resistor |

All pin numbers are defined in the `USER PIN CONFIGURATION` section of [src/main.cpp](src/main.cpp).

---

## Getting Started

### 1. Prerequisites
- [PlatformIO](https://platformio.org/) (CLI or VS Code extension)
- ESP32 Dev Module (`esp32dev`)

### 2. Configure Wi-Fi Credentials
Edit `SECRET_WIFI_SSID` and `SECRET_WIFI_PASSWORD` in [include/secrets.h](include/secrets.h):
```cpp
#define SECRET_WIFI_SSID     "YOUR_WIFI_NAME"
#define SECRET_WIFI_PASSWORD "YOUR_WIFI_PASSWORD"
```
Optionally adjust `SERVER_PORT` (`9080`) or set `BUZZER_PASSIVE = true` (if using a passive piezo buzzer instead of an active buzzer module) in [src/main.cpp](src/main.cpp).

### 3. Build, Upload & Monitor
```bash
# Build firmware
pio run

# Upload to ESP32
pio run --target upload

# Open Serial Monitor at 115200 baud
pio device monitor -b 115200
```

Once booted, the LCD and Serial Monitor will display the assigned IP address (e.g., `http://<ESP32_IP>:9080/`). Open that URL in any browser on the same network to control the rover.

---

## HTTP API Endpoints

| Method & Path | Description |
|---|---|
| `GET /` | Serves the web control dashboard |
| `GET /distance` | Returns JSON telemetry (`dist`, `motor`, `speed`, `servo`, `autostop`) |
| `GET /motor?dir=forward\|backward\|stop` | Controls drive motor direction |
| `GET /speed?val=0..255` | Sets motor PWM duty cycle |
| `GET /servo?angle=0..180` | Sets servo flipper arm angle |

---

## Dependencies

Configured in [platformio.ini](platformio.ini):
- `madhephaestus/ESP32Servo @ ^3.0.5`
- `marcoschwartz/LiquidCrystal_I2C @ ^1.1.4`
