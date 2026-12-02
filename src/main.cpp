/*
================================================================================
                SMART DRAINAGE SYSTEM - ESP32 ROVER
                   WIRING & CONNECTION GUIDE
================================================================================
  IMPORTANT:
  - All pin numbers are defined in the "USER PIN CONFIGURATION" section below.
  - Change the GPIO numbers there if your physical wiring differs.
  - Make sure ALL components share a COMMON GROUND (GND).

  1. POWER DISTRIBUTION (12V Battery + LM2596 Buck Converter)
     - Battery (+12V)  ---> L298N (+12V) & LM2596 (+Vin)
     - Battery (GND)   ---> L298N (GND)  & LM2596 (-Vin)
     - LM2596 (+Vout)  ---> Set to 5.0V! Connect to:
                            * ESP32 VIN (5V)
                            * Servo VCC
                            * HC-SR04 VCC (5V)
     - LM2596 (-Vout)  ---> Common GND (ESP32 GND, L298N GND, Servo GND, HC-SR04 GND)

  2. L298N MOTOR DRIVER & N20 GEARED MOTOR
     - L298N OUT1      ---> N20 Motor Terminal (+)
     - L298N OUT2      ---> N20 Motor Terminal (-)
     - L298N ENA       ---> ESP32 PIN_MOTOR_ENA (Remove ENA jumper on L298N)
     - L298N IN1       ---> ESP32 PIN_MOTOR_IN1
     - L298N IN2       ---> ESP32 PIN_MOTOR_IN2

  3. SERVO FLIPPER ARM
     - Servo Signal    ---> ESP32 PIN_SERVO
     - Servo VCC       ---> 5V (from LM2596 +Vout)
     - Servo GND       ---> Common GND

  4. HC-SR04 ULTRASONIC SENSOR
     - HC-SR04 VCC     ---> 5V (from LM2596 +Vout)
     - HC-SR04 GND     ---> Common GND
     - HC-SR04 TRIG    ---> ESP32 PIN_TRIG
     - HC-SR04 ECHO    ---> ESP32 PIN_ECHO
       *TIP: ESP32 GPIOs are 3.3V logic. Use a voltage divider (1k + 2k ohm)
             on ECHO to protect the ESP32 pin from 5V.
================================================================================
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESP32Servo.h>

// ============================================================================
//                         WI-FI & SERVER CONFIGURATION
// ============================================================================
const char* WIFI_SSID     = "YOUR_WIFI_NAME";      // <-- Change to your Wi-Fi SSID
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";  // <-- Change to your Wi-Fi Password
const uint16_t SERVER_PORT = 9080;                 // <-- Custom Port (e.g., 8080 or 80)

// ============================================================================
//                USER PIN CONFIGURATION (CHANGE PINS HERE)
// ============================================================================
// Note: These are easily editable; update them to match your actual wiring.
#define PIN_MOTOR_ENA   14   // L298N ENA (PWM Speed Control)
#define PIN_MOTOR_IN1   27   // L298N IN1
#define PIN_MOTOR_IN2   26   // L298N IN2

#define PIN_SERVO       32   // Servo Flipper Signal

#define PIN_TRIG        18   // HC-SR04 Trigger
#define PIN_ECHO        19   // HC-SR04 Echo

// ============================================================================
//                      SYSTEM CONSTANTS & PARAMETERS
// ============================================================================
const int PWM_FREQ            = 1000;   // 1000 Hz PWM for L298N
const int PWM_RESOLUTION      = 8;      // 8-bit (0-255)
const int PWM_CHANNEL         = 2;      // Use channel 2 to avoid Servo Timer 0

const unsigned long SENSOR_INTERVAL_MS = 80;     // ~12.5 Hz polling
const unsigned long ECHO_TIMEOUT_US    = 25000;  // 25 ms timeout -> returns 999.0 cm

const float AUTO_STOP_MIN_CM  = 2.0;
const float AUTO_STOP_MAX_CM  = 10.0;

const int SERVO_MIN_US        = 500;
const int SERVO_MAX_US        = 2400;
const int SERVO_HOME_ANGLE    = 0;      // Back (0 deg)

// ============================================================================
//                           GLOBAL STATE VARIABLES
// ============================================================================
WebServer server(SERVER_PORT);
Servo flipperServo;

int currentSpeed      = 200;       // Default cruising speed (100 - 255)
int currentServoAngle = SERVO_HOME_ANGLE;
String motorState     = "stop";    // "forward", "backward", "stop"
float currentDistance = 999.0;     // Latest ultrasonic reading in cm
bool autoStopped      = false;     // True when 10 cm safety interlock triggers

unsigned long lastSensorRead = 0;

// ============================================================================
//                           MOTOR CONTROL HELPERS
// ============================================================================
void writeMotorPWM(int dutyCycle) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_MOTOR_ENA, dutyCycle);
#else
  ledcWrite(PWM_CHANNEL, dutyCycle);
#endif
}

void stopMotor() {
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  writeMotorPWM(0);
  motorState = "stop";
}

void moveForward() {
  // Block forward motion if an obstacle is within 2.0 - 10.0 cm
  if (currentDistance >= AUTO_STOP_MIN_CM && currentDistance <= AUTO_STOP_MAX_CM) {
    stopMotor();
    autoStopped = true;
    return;
  }
  autoStopped = false;
  digitalWrite(PIN_MOTOR_IN1, HIGH);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  writeMotorPWM(currentSpeed);
  motorState = "forward";
}

void moveBackward() {
  // Reverse always remains active for safe retreat
  autoStopped = false;
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, HIGH);
  writeMotorPWM(currentSpeed);
  motorState = "backward";
}

// ============================================================================
//                          ULTRASONIC SENSOR LOGIC
// ============================================================================
float readUltrasonicCM() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);

  unsigned long duration = pulseIn(PIN_ECHO, HIGH, ECHO_TIMEOUT_US);
  if (duration == 0) {
    return 999.0;  // Out of range / timeout
  }
  return (duration * 0.0343f) / 2.0f;
}

void updateSensorAndSafety() {
  unsigned long now = millis();
  if (now - lastSensorRead >= SENSOR_INTERVAL_MS) {
    lastSensorRead = now;
    currentDistance = readUltrasonicCM();

    // 10 cm Auto-Stop Safety Interlock
    bool obstacleNear = (currentDistance >= AUTO_STOP_MIN_CM && currentDistance <= AUTO_STOP_MAX_CM);
    if (obstacleNear && motorState == "forward") {
      stopMotor();
      autoStopped = true;
      Serial.println("[SAFETY] Obstacle within 10 cm! Forward motion auto-stopped.");
    } else if (!obstacleNear) {
      autoStopped = false;
    }
  }
}

// ============================================================================
//                       DARK-MODE WEB DASHBOARD (HTML)
// ============================================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>Smart Drainage Rover</title>
  <style>
    * { box-sizing: border-box; margin: 0; padding: 0; font-family: system-ui, -apple-system, sans-serif; }
    body {
      background-color: #121212;
      color: #ffffff;
      display: flex;
      justify-content: center;
      padding: 20px 14px;
      min-height: 100vh;
    }
    .container {
      width: 100%;
      max-width: 440px;
      background: #1e1e1e;
      border-radius: 16px;
      padding: 20px;
      box-shadow: 0 8px 24px rgba(0, 0, 0, 0.5);
    }
    h1 { text-align: center; font-size: 1.4rem; margin-bottom: 16px; color: #e0e0e0; }
    .alert-banner {
      display: none;
      background: #d32f2f;
      color: #fff;
      font-weight: 700;
      text-align: center;
      padding: 12px;
      border-radius: 10px;
      margin-bottom: 16px;
      font-size: 0.9rem;
    }
    .telemetry-card {
      background: #252525;
      border-radius: 12px;
      padding: 16px;
      text-align: center;
      margin-bottom: 20px;
    }
    .telemetry-label { font-size: 0.85rem; color: #aaaaaa; text-transform: uppercase; letter-spacing: 1px; }
    .distance-val { font-size: 2.4rem; font-weight: 800; color: #4DD0E1; margin-top: 6px; }
    .status-row {
      display: flex;
      justify-content: space-around;
      margin-top: 12px;
      font-size: 0.85rem;
      color: #cccccc;
    }
    .section-title { font-size: 0.9rem; color: #aaaaaa; margin: 16px 0 10px; text-transform: uppercase; letter-spacing: 0.8px; }
    .btn-grid { display: grid; gap: 10px; }
    .btn-row { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }
    button {
      border: none;
      border-radius: 10px;
      padding: 15px;
      font-size: 1rem;
      font-weight: 700;
      color: #ffffff;
      cursor: pointer;
      transition: opacity 0.15s, transform 0.1s;
    }
    button:active { transform: scale(0.97); opacity: 0.85; }
    .btn-forward { background: #2e7d32; }
    .btn-stop    { background: #c62828; }
    .btn-back    { background: #1565c0; }
    .btn-servo   { background: #0277bd; }
    .slider-box {
      background: #252525;
      padding: 14px;
      border-radius: 12px;
      margin-top: 10px;
    }
    .slider-header { display: flex; justify-content: space-between; margin-bottom: 8px; font-size: 0.9rem; }
    input[type="range"] { width: 100%; accent-color: #4DD0E1; cursor: pointer; }
  </style>
</head>
<body>
  <div class="container">
    <h1>Smart Drainage Rover</h1>

    <div id="alertBanner" class="alert-banner">
      WARNING: OBSTACLE WITHIN 10 CM (AUTO-STOPPED)
    </div>

    <div class="telemetry-card">
      <div class="telemetry-label">Ultrasonic Distance</div>
      <div id="distVal" class="distance-val">--.- cm</div>
      <div class="status-row">
        <span>Motor: <strong id="motorStat">STOP</strong></span>
        <span>Servo: <strong id="servoStat">0°</strong></span>
      </div>
    </div>

    <div class="section-title">Drive Controls</div>
    <div class="btn-grid">
      <button class="btn-forward" onclick="sendMotor('forward')">FORWARD</button>
      <button class="btn-stop" onclick="sendMotor('stop')">STOP</button>
      <button class="btn-back" onclick="sendMotor('backward')">BACKWARD</button>
    </div>

    <div class="section-title">Speed Control (PWM)</div>
    <div class="slider-box">
      <div class="slider-header">
        <span>Motor Speed</span>
        <strong id="speedVal">200</strong>
      </div>
      <input type="range" id="speedSlider" min="100" max="255" value="200"
             oninput="document.getElementById('speedVal').innerText = this.value"
             onchange="sendSpeed(this.value)" />
    </div>

    <div class="section-title">Debris Flipper Arm</div>
    <div class="btn-row">
      <button class="btn-servo" onclick="sendServo(0)">BACK (0°)</button>
      <button class="btn-servo" onclick="sendServo(45)">FLIP (45°)</button>
    </div>
  </div>

  <script>
    function sendMotor(dir) {
      fetch('/motor?dir=' + dir).catch(() => {});
    }
    function sendSpeed(val) {
      fetch('/speed?val=' + val).catch(() => {});
    }
    function sendServo(angle) {
      fetch('/servo?angle=' + angle).catch(() => {});
    }

    async function pollTelemetry() {
      try {
        const res = await fetch('/distance');
        const data = await res.json();

        const distEl = document.getElementById('distVal');
        if (data.dist >= 999.0) {
          distEl.innerText = 'Out of Range';
        } else {
          distEl.innerText = data.dist.toFixed(1) + ' cm';
        }

        document.getElementById('motorStat').innerText = data.motor.toUpperCase();
        document.getElementById('servoStat').innerHTML = data.servo + '°';

        const banner = document.getElementById('alertBanner');
        banner.style.display = data.autostop ? 'block' : 'none';
      } catch (e) {
        // Ignore transient network errors
      }
    }

    setInterval(pollTelemetry, 300);
    pollTelemetry();
  </script>
</body>
</html>
)rawliteral";

// ============================================================================
//                            HTTP ROUTE HANDLERS
// ============================================================================
void handleRoot() {
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleDistance() {
  String json = "{\"dist\":" + String(currentDistance, 1) +
                ",\"motor\":\"" + motorState + "\"" +
                ",\"speed\":" + String(currentSpeed) +
                ",\"servo\":" + String(currentServoAngle) +
                ",\"autostop\":" + String(autoStopped ? "true" : "false") + "}";
  server.send(200, "application/json", json);
}

void handleMotor() {
  if (!server.hasArg("dir")) {
    server.send(400, "text/plain", "Missing dir parameter");
    return;
  }
  String dir = server.arg("dir");
  if (dir == "forward") {
    moveForward();
  } else if (dir == "backward") {
    moveBackward();
  } else {
    stopMotor();
  }
  server.send(200, "text/plain", "OK");
}

void handleSpeed() {
  if (!server.hasArg("val")) {
    server.send(400, "text/plain", "Missing val parameter");
    return;
  }
  currentSpeed = constrain(server.arg("val").toInt(), 0, 255);
  if (motorState == "forward" || motorState == "backward") {
    writeMotorPWM(currentSpeed);
  }
  server.send(200, "text/plain", "OK");
}

void handleServo() {
  if (!server.hasArg("angle")) {
    server.send(400, "text/plain", "Missing angle parameter");
    return;
  }
  currentServoAngle = constrain(server.arg("angle").toInt(), 0, 180);
  flipperServo.write(currentServoAngle);
  server.send(200, "text/plain", "OK");
}

// ============================================================================
//                               SETUP & LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n--- Smart Drainage System Booting ---");

  // 1. Motor Driver Pins & PWM Setup
  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_MOTOR_ENA, PWM_FREQ, PWM_RESOLUTION);
#else
  ledcSetup(PWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(PIN_MOTOR_ENA, PWM_CHANNEL);
#endif
  stopMotor();

  // 2. Ultrasonic Sensor Pins
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);

  // 3. Servo Setup (50 Hz, 500-2400 us, boots at 0 deg)
  ESP32PWM::allocateTimer(0);
  flipperServo.setPeriodHertz(50);
  flipperServo.attach(PIN_SERVO, SERVO_MIN_US, SERVO_MAX_US);
  flipperServo.write(SERVO_HOME_ANGLE);

  // 4. Connect to Local Wi-Fi (STA Mode)
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWi-Fi Connected!");
  Serial.print("Dashboard URL: http://");
  Serial.print(WiFi.localIP());
  if (SERVER_PORT != 80) {
    Serial.print(":");
    Serial.print(SERVER_PORT);
  }
  Serial.println("/");

  // 5. Start Web Server
  server.on("/", HTTP_GET, handleRoot);
  server.on("/distance", HTTP_GET, handleDistance);
  server.on("/motor", HTTP_GET, handleMotor);
  server.on("/speed", HTTP_GET, handleSpeed);
  server.on("/servo", HTTP_GET, handleServo);
  server.begin();
  Serial.println("WebServer started.");
}

void loop() {
  server.handleClient();
  updateSensorAndSafety();
}