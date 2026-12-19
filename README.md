# ABPS Nandyal — Smart Drainage System (ESP32)

An ESP32-based automated smart drainage cleaning system built with PlatformIO and the Arduino framework. It uses an HC-SR04 ultrasonic sensor to detect debris, lifts a collection mesh with an L298N + N20 geared motor, flips the debris off with a servo arm, lowers the mesh back down, and provides a Wi-Fi web dashboard, 16x2 I2C LCD live display, buzzer & Red/Green LED alerts, and `115200` baud Serial Monitor logging.

---

## How It Works

1. **Power-Up & Self-Check:**
   When powered on, the ESP32 initializes the buzzer, Red/Green status LEDs, and scans the I2C bus (`GPIO 21` / `22`) to auto-detect the 16x2 LCD (`0x27` or `0x3F`). It displays the welcome screen (`ABPS NANDYAL` → `Smart Drainage System`), attaches the servo flipper (`0` idle duty) and L298N lifting motor on separate LEDC PWM timers so they never interfere, runs an automated **Startup Self-Test** (LEDs & buzzer, 3 ultrasonic pings, servo `0° → 90° → 180°` test then stop, and `1 s` full-PWM motor `UP`/`DOWN` pulses with live progress on Serial Monitor and LCD), and then connects to Wi-Fi using the credentials in [include/secrets.h](include/secrets.h) (falling back cleanly to offline mode after `15 s` if Wi-Fi is unavailable).

2. **Continuous Drainage Monitoring:**
   While idle, the HC-SR04 ultrasonic sensor is polled via the `NewPing` library every `70 ms` with a non-blocking 3-sample median filter to smooth out noisy spikes. The live distance (`D:...cm`), system status (`ACTIVE` / `OFFLIN` / `MAN-MD`), N20 motor status (`N20:STP/UP/DN`), and servo angle (`Srv:0..180`) are displayed continuously on the 16x2 LCD, the Green LED stays lit, and a `[STAT]` summary is printed to the Serial Monitor every `2 s`.

3. **Automatic Debris Removal:**
   As soon as floating/solid debris comes within `15 cm` for `2` consecutive readings (filtering out single noisy spikes), the ESP32 triggers the automated cleaning sequence:
   - **Alert:** Flashes the Red LED, sounds 3 warning beeps, and shows `"Debris Detected!"` on the LCD.
   - **Lift:** Drives the N20 geared motor upward via the L298N to raise the collection mesh above the drain level.
   - **Dump / Flip:** Stops the lift motor and rotates the servo arm from `0°` to `180°` to tip the collected debris into the bin/collection tray, then returns the servo to `0°`.
   - **Reset:** Lowers the mesh back down into the drain channel, sounds a completion chime, and resumes monitoring after a short `1.5 s` cooldown.

4. **Remote Monitoring & Manual Override:**
   Because the entire cycle runs as a **non-blocking `millis()` state machine** rather than freezing inside `delay()`, the web server on port `9080` stays responsive at all times. From any phone or PC on the same Wi-Fi network, you can view live distance and cycle state, manually trigger a clean cycle, toggle Auto Mode (`ON`/`OFF`), adjust motor PWM speed, manually lift/lower the mesh or flip the servo when idle, or hit **EMERGENCY STOP** at any moment to immediately halt the motor and home the servo.

---

## Cleaning Algorithm (Non-Blocking State Machine)

1. **Monitoring (`IDLE`):** Polls the HC-SR04 via `NewPing` every `70 ms` (`200 cm` max range, 3-sample median filter) and displays `"System Active"` and live distance on the 16x2 LCD with the Green LED solid.
2. **Debris Detection (`DEBRIS_DETECTED`):** When `2` consecutive readings detect an object within `15 cm` (or triggered manually via the web dashboard), the LCD shows `"Debris Detected!"`, the Red LED blinks rapidly, and the buzzer sounds an alert.
3. **Raise Mesh (`RISING_UP`):** Runs the N20 motor **UP** for `3 s` (`moveMotorUp`) while displaying `"Rising up..."` on the LCD and blinking the status LEDs.
4. **Flip Mesh (`FLIPPING_MESH` → `SERVO_HOME`):** Stops the lifting motor, rotates the servo to `180°` for `1.5 s` (`"Flipping mesh"`), then returns it to `0°` (`1 s`) with buzzer and alternating Red/Green LED alerts.
5. **Lower Mesh (`LOWERING_MESH` → `COMPLETE`):** Runs the N20 motor **DOWN** for `3 s` (`moveMotorDown`, `"Lowering mesh"`), stops the motor, sounds a completion chime, and returns to `IDLE`.

---

## Features

- **16x2 I2C LCD Display:** Startup welcome screen (`ABPS NANDYAL` → `Smart Drainage System`), initial sensor + N20 + servo status screen, Wi-Fi IP display, auto-detection of `0x27` / `0x3F`, and flicker-free live telemetry (`D: ... ACTIVE` / `N20:STP  Srv:  0`).
- **Buzzer & Red/Green LEDs:** Non-blocking audio/visual alerts for startup, Wi-Fi status, debris detection, motor lift/lower, servo flip/home, and HTTP/system errors.
- **Web Dashboard (`Port 9080`):** Trigger a full clean cycle (`UP → FLIP → DOWN`), toggle Auto-Clean mode (`ON`/`OFF`), Emergency Stop, manual Lift Up / Lower Down, PWM speed slider (`100–255`), manual Servo `0°` / `90°` / `180°` & `STOP` (`350 ms` auto-release), non-overlapping `350 ms` telemetry polling, and an on-page command/connection status banner.
- **Serial Monitor Logging (`115200` baud):** `[INFO]`, `[WARN]`, and `[ERROR]` logs for boot init, I2C bus scan, startup self-test (`TEST`), Wi-Fi state, HTTP requests/errors (`400`/`404`/`409`), sensor transitions, cycle stages, and a `2 s` `[STAT]` summary (showing ultrasonic reading, N20 motor, servo angle, and portal URL).
- **Offline Fallback:** If Wi-Fi fails to connect within `15 s`, the system continues operating locally with the LCD, ultrasonic auto-cleaning, buzzer, and LEDs.

---

## LED & Buzzer Alert Reference

| System State / Event | Red LED | Green LED | Buzzer |
|---|---|---|---|
| **Ready (Wi-Fi Connected)** | Off | Solid On | — |
| **Ready (Offline Mode)** | Off | Heartbeat pulse (`200 ms / 1 s`) | — |
| **Debris Detected (`< 15 cm`)** | Rapid blink | Off | 3 urgent alert beeps |
| **Motor Lifting / Lowering** | Caution On | Blinking | Start chirp (2 beeps up / 1 beep down) |
| **Servo Flipping / Homing** | Alternating | Alternating | 2 flip beeps (`180°`) / 1 home beep (`0°`) |
| **Cycle Complete** | Off | Solid On | 2 completion chirps |
| **Error / Wi-Fi Fail / Invalid HTTP** | Rapid blink | Off | Error / warning beeps |

---

## Serial Monitor Logging (`115200` Baud)

All events, warnings, and errors are logged with severity levels (`[INFO ]`, `[WARN ]`, `[ERROR]`) and module tags:
- **Tags:** `BOOT`, `IO`, `I2C`, `LCD`, `TEST`, `MOTOR`, `USONC`, `SERVO`, `WIFI`, `WEB`, `HTTP`, `CYCLE`, `MODE`, `SPEED`, `STAT`
- **Periodic Telemetry (`STAT`):** Printed every `2 s` (and right after welcome screen & boot) with ultrasonic distance, N20 motor state & PWM speed, servo angle, cycle stage, auto mode, and portal URL.

---

## Hardware & Wiring Guide

> **Important:** Power the ESP32 and 5V peripherals from the **Breadboard Power Supply (`+5V` rail)**, power the **L298N motor driver from your LiPo battery**, and tie the **LiPo `(-)` / L298N `GND`** to the **Breadboard `GND` rail** so all components share a **Common Ground**.

### Power Distribution (Breadboard 5V + LiPo Battery for L298N)
| Power Rail | Connected Components |
|---|---|
| **Breadboard `+5V` Rail** | ESP32 `VIN` (or USB), Servo `VCC`, HC-SR04 `VCC`, I2C LCD `VCC` |
| **LiPo Battery `(+)`** | L298N `+12V / VMS` terminal |
| **Common `GND` Rail** | LiPo `(-)` + L298N `GND` + Breadboard `GND` + ESP32 `GND` + Servo `GND` + HC-SR04 `GND` + LCD `GND` + Buzzer `(-)` + LED Cathodes `(-)` |

### ESP32 Full Pin-by-Pin Wiring Table (`esp32dev`)
| Component | Component Pin | Connect To | Notes |
|---|---|---|---|
| **ESP32 DevKit** | `VIN` | Breadboard `+5V` Rail | Or power ESP32 via USB |
| | `GND` | Breadboard `GND` Rail | Must share common ground with all modules |
| **HC-SR04 Ultrasonic** | `VCC` | Breadboard `+5V` Rail | — |
| | `GND` | Breadboard `GND` Rail | — |
| | `TRIG` | ESP32 `GPIO 5` | Trigger output |
| | `ECHO` | ESP32 `GPIO 18` | Use a `1k + 2k Ω` voltage divider to step `5V` down to `3.3V` |
| **Servo Mesh Flipper** | `Signal` (Orange/Yellow) | ESP32 `GPIO 13` | `50 Hz` hardware LEDC PWM (`544–2400 µs`, 14-bit, Ch `0`) |
| | `VCC` (Red) | Breadboard `+5V` Rail | — |
| | `GND` (Brown/Black) | Breadboard `GND` Rail | — |
| **L298N Motor Driver** | `+12V / VMS` | LiPo Battery `(+)` | Dedicated motor power from LiPo |
| | `+5V` / `5V-EN` | Keep `5V-EN` jumper ON | Uses L298N onboard 5V regulator; do **not** connect to Breadboard `+5V` |
| | `GND` | LiPo `(-)` + Breadboard `GND` Rail | Shared common ground |
| | `ENA` | ESP32 `GPIO 23` | `1000 Hz` PWM on LEDC Ch `4`; remove `ENA` jumper |
| | `IN1` | ESP32 `GPIO 19` | Motor direction UP |
| | `IN2` | ESP32 `GPIO 4` | Motor direction DOWN (`GPIO 21` reserved for I2C SDA) |
| | `OUT1` | N20 Motor `(+)` | — |
| | `OUT2` | N20 Motor `(-)` | — |
| **16x2 I2C LCD** | `VCC` | Breadboard `+5V` Rail | — |
| | `GND` | Breadboard `GND` Rail | — |
| | `SDA` | ESP32 `GPIO 21` | Default I2C SDA (`0x27` / `0x3F`) |
| | `SCL` | ESP32 `GPIO 22` | Default I2C SCL |
| **Buzzer** | `(+)` | ESP32 `GPIO 25` | Active buzzer by default (`BUZZER_PASSIVE = false`) |
| | `(-)` | Breadboard `GND` Rail | — |
| **Red Status LED** | `Anode (+, long leg)` | ESP32 `GPIO 26` | Connect via a `220–330 Ω` resistor |
| | `Cathode (-, short leg)` | Breadboard `GND` Rail | — |
| **Green Status LED** | `Anode (+, long leg)` | ESP32 `GPIO 27` | Connect via a `220–330 Ω` resistor |
| | `Cathode (-, short leg)` | Breadboard `GND` Rail | — |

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

Once booted, the LCD and Serial Monitor will display the assigned IP address (e.g., `http://<ESP32_IP>:9080/`). Open that URL in any browser on the same network to monitor and control the system.

---

## HTTP API Endpoints

| Method & Path | Description |
|---|---|
| `GET /` | Serves the web control dashboard |
| `GET /distance` | Returns JSON telemetry (`dist`, `motor`, `speed`, `servo`, `cycle`, `auto`, `debris`) |
| `GET /cycle` | Starts the automated cleaning cycle (`UP → FLIP → DOWN`) |
| `GET /mode?auto=1\|0` | Enables or disables automatic ultrasonic cycle triggering |
| `GET /motor?dir=up\|down\|stop` | Manual lift/lower control or emergency stop |
| `GET /speed?val=0..255` | Sets motor PWM duty cycle |
| `GET /servo?angle=0..180` | Manual servo angle control when `IDLE` (`350 ms` auto-release; `409` if busy) |
| `GET /servo?stop=1` | Immediately stops servo PWM output |

---

## Project Structure

```
├── include/
│   └── secrets.h       # Wi-Fi SSID & password macros
├── src/
│   └── main.cpp        # Firmware: state machine, web server, LCD, buzzer, LEDs, logging
├── platformio.ini      # Board (esp32dev), baud rate (115200), library dependencies
└── README.md
```

---

## Key Tunable Parameters ([src/main.cpp](src/main.cpp))

| Constant | Default | Purpose |
|---|---|---|
| `DISTANCE_THRESHOLD_CM` | `15.0` | Distance threshold (cm) to trigger cleaning |
| `DEBRIS_CONFIRM_COUNT` | `2` | Consecutive `< 15 cm` readings required to auto-trigger |
| `MAX_DISTANCE_CM` | `200` | `NewPing` max sensing range (`cm`) |
| `NO_ECHO_CONFIRM_COUNT` | `3` | Consecutive missed pings before reporting out-of-range |
| `LIFT_DURATION_MS` | `3000` | Duration to raise the mesh (`moveMotorUp`) |
| `FLIP_HOLD_MS` | `1500` | Hold time at `SERVO_FLIP_ANGLE` (`180°`) |
| `LOWER_DURATION_MS` | `3000` | Duration to lower the mesh (`moveMotorDown`) |
| `BUZZER_PASSIVE` | `false` | `false` for active buzzer, `true` for passive piezo |
| `RUN_STARTUP_SELF_TEST` | `true` | Runs ultrasonic, servo, motor, LED & buzzer test on boot |
| `SERVER_PORT` | `9080` | Web dashboard HTTP port |

---

## Dependencies

Configured in [platformio.ini](platformio.ini):
- `marcoschwartz/LiquidCrystal_I2C @ ^1.1.4` (Servo & Motor PWM use ESP32 native hardware LEDC)
- `teckel12/NewPing @ ^1.9.7`
