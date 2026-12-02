/*
================================================================================
                ABPS NANDYAL - SMART DRAINAGE SYSTEM - ESP32 ROVER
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
                            * I2C LCD VCC (5V)
     - LM2596 (-Vout)  ---> Common GND (ESP32, L298N, Servo, HC-SR04, LCD,
                            Buzzer, Red LED, Green LED)

  2. L298N MOTOR DRIVER & N20 GEARED MOTOR
     - L298N OUT1      ---> N20 Motor Terminal (+)
     - L298N OUT2      ---> N20 Motor Terminal (-)
     - L298N ENA       ---> ESP32 PIN_MOTOR_ENA (Remove ENA jumper on L298N)
     - L298N IN1       ---> ESP32 PIN_MOTOR_IN1
     - L298N IN2       ---> ESP32 PIN_MOTOR_IN2

  3. SERVO FLIPPER / LIFTING ARM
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

  5. 16x2 I2C LCD DISPLAY (PCF8574 BACKPACK)
     - LCD VCC         ---> 5V (from LM2596 +Vout)
     - LCD GND         ---> Common GND
     - LCD SDA         ---> ESP32 PIN_I2C_SDA (GPIO 21)
     - LCD SCL         ---> ESP32 PIN_I2C_SCL (GPIO 22)

  6. BUZZER (ALERT SOUNDER)
     - Buzzer (+)      ---> ESP32 PIN_BUZZER (GPIO 25)
     - Buzzer (-)      ---> Common GND
       *Set BUZZER_PASSIVE to true if using a passive piezo buzzer.

  7. STATUS LEDs (RED & GREEN)
     - Red LED Anode (+ via 220-330 ohm resistor)   ---> ESP32 PIN_LED_RED (GPIO 33)
     - Green LED Anode (+ via 220-330 ohm resistor) ---> ESP32 PIN_LED_GREEN (GPIO 23)
     - LED Cathodes (-)                             ---> Common GND
================================================================================
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// ============================================================================
//                         WI-FI & SERVER CONFIGURATION
// ============================================================================
const char* WIFI_SSID     = "YOUR_WIFI_NAME";      // <-- Change to your Wi-Fi SSID
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";  // <-- Change to your Wi-Fi Password
const uint16_t SERVER_PORT = 9080;                 // <-- Custom Port (e.g., 8080 or 80)
const unsigned long WIFI_CONNECT_TIMEOUT_MS = 15000;

// ============================================================================
//                USER PIN CONFIGURATION (CHANGE PINS HERE)
// ============================================================================
// Note: These are easily editable; update them to match your actual wiring.
#define PIN_MOTOR_ENA   14   // L298N ENA (PWM Speed Control)
#define PIN_MOTOR_IN1   27   // L298N IN1
#define PIN_MOTOR_IN2   26   // L298N IN2

#define PIN_SERVO       32   // Servo Flipper / Lift Signal

#define PIN_TRIG        18   // HC-SR04 Trigger
#define PIN_ECHO        19   // HC-SR04 Echo

#define PIN_I2C_SDA     21   // I2C LCD SDA
#define PIN_I2C_SCL     22   // I2C LCD SCL

#define PIN_BUZZER      25   // Buzzer (+)
#define PIN_LED_RED     33   // Red Status / Alert LED
#define PIN_LED_GREEN   23   // Green Status / Ready LED

// ============================================================================
//                      SYSTEM CONSTANTS & PARAMETERS
// ============================================================================
const uint32_t SERIAL_BAUD    = 115200;

const uint8_t LCD_I2C_ADDR          = 0x27;  // Primary I2C address
const uint8_t LCD_I2C_FALLBACK_ADDR = 0x3F;  // Common alternate address
const uint8_t LCD_COLS              = 16;
const uint8_t LCD_ROWS              = 2;

const bool BUZZER_PASSIVE     = false;  // false = active buzzer (HIGH/LOW), true = passive (tone)

const int PWM_FREQ            = 1000;   // 1000 Hz PWM for L298N
const int PWM_RESOLUTION      = 8;      // 8-bit (0-255)
const int PWM_CHANNEL         = 2;      // Use channel 2 to avoid Servo Timer 0

const unsigned long SENSOR_INTERVAL_MS   = 80;     // ~12.5 Hz polling
const unsigned long ECHO_TIMEOUT_US      = 25000;  // 25 ms timeout -> returns 999.0 cm
const unsigned long LCD_REFRESH_MS       = 200;    // 5 Hz LCD update
const unsigned long TELEMETRY_LOG_MS     = 3000;   // Periodic Serial telemetry log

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
LiquidCrystal_I2C* lcd = nullptr;
bool lcdReady = false;

int currentSpeed      = 200;       // Default cruising speed (100 - 255)
int currentServoAngle = SERVO_HOME_ANGLE;
String motorState     = "stop";    // "forward", "backward", "stop"
float currentDistance = 999.0;     // Latest ultrasonic reading in cm
bool autoStopped      = false;     // True when 10 cm safety interlock triggers
bool obstacleNear     = false;     // True when obstacle is within 2.0 - 10.0 cm
bool sensorTimedOut   = false;     // Tracks transition into ultrasonic timeout
bool wifiConnected    = false;

unsigned long lastSensorRead   = 0;
unsigned long lastLcdUpdate    = 0;
unsigned long lastTelemetryLog = 0;

// LCD state & temporary event banner
char lastLcdLine0[17] = "";
char lastLcdLine1[17] = "";
String lcdTempStatus  = "";
unsigned long lcdTempStatusUntil = 0;

// Non-blocking Buzzer sequencer state
uint8_t buzzRemaining     = 0;
unsigned long buzzOnMs    = 0;
unsigned long buzzOffMs   = 0;
uint16_t buzzFreqHz       = 2000;
bool buzzPinHigh          = false;
unsigned long buzzTimerMs = 0;

// Non-blocking LED alert windows
unsigned long servoAlertUntil = 0;
unsigned long errorAlertUntil = 0;

// ============================================================================
//                           SERIAL LOGGING HELPERS
// ============================================================================
enum LogLevel {
  LOG_INFO,
  LOG_WARN,
  LOG_ERROR
};

void logMsg(LogLevel level, const char* tag, const String& message) {
  const char* levelStr = "INFO ";
  if (level == LOG_WARN) {
    levelStr = "WARN ";
  } else if (level == LOG_ERROR) {
    levelStr = "ERROR";
  }
  Serial.printf("[%8lu ms][%s][%-5s] %s\n", millis(), levelStr, tag, message.c_str());
}

// ============================================================================
//                      BUZZER & LED ALERT CONTROLLER
// ============================================================================
void setBuzzerHardware(bool on, uint16_t freqHz) {
  if (BUZZER_PASSIVE) {
    if (on) {
      tone(PIN_BUZZER, freqHz);
    } else {
      noTone(PIN_BUZZER);
    }
  } else {
    digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
  }
}

void triggerBuzzerPattern(uint8_t count, unsigned long onMs, unsigned long offMs, uint16_t freqHz) {
  if (count == 0) return;
  buzzRemaining = count;
  buzzOnMs      = onMs;
  buzzOffMs     = offMs;
  buzzFreqHz    = freqHz;
  buzzPinHigh   = true;
  buzzTimerMs   = millis();
  setBuzzerHardware(true, freqHz);
}

void updateBuzzer() {
  if (buzzRemaining == 0) {
    if (buzzPinHigh) {
      buzzPinHigh = false;
      setBuzzerHardware(false, 0);
    }
    return;
  }

  unsigned long now = millis();
  unsigned long elapsed = now - buzzTimerMs;

  if (buzzPinHigh) {
    if (elapsed >= buzzOnMs) {
      setBuzzerHardware(false, 0);
      buzzPinHigh = false;
      buzzTimerMs = now;
      if (buzzRemaining > 0) {
        buzzRemaining--;
      }
    }
  } else {
    if (buzzRemaining > 0 && elapsed >= buzzOffMs) {
      setBuzzerHardware(true, buzzFreqHz);
      buzzPinHigh = true;
      buzzTimerMs = now;
    }
  }
}

void waitWithBuzzer(unsigned long ms) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    updateBuzzer();
    delay(10);
  }
}

void updateStatusLEDs() {
  unsigned long now = millis();
  bool redOn = false;
  bool greenOn = false;

  if (obstacleNear || autoStopped) {
    // Priority 1: Safety / obstacle alert -> Red blinks rapidly if auto-stopped, solid if idle near obstacle
    redOn = autoStopped ? ((now / 150) % 2 == 0) : true;
    greenOn = false;
  } else if (now < errorAlertUntil) {
    // Priority 2: Error / warning flash -> Red blinks
    redOn = ((now / 120) % 2 == 0);
    greenOn = false;
  } else if (now < servoAlertUntil) {
    // Priority 3: Servo / flipper lift action -> Alternating Red & Green
    bool phase = ((now / 100) % 2 == 0);
    redOn = phase;
    greenOn = !phase;
  } else if (motorState == "forward" || motorState == "backward") {
    // Priority 4: Drive motor active -> Green blinks steadily
    redOn = false;
    greenOn = ((now / 250) % 2 == 0);
  } else {
    // Priority 5: System ready / idle
    redOn = false;
    if (wifiConnected) {
      greenOn = true;  // Solid Green = Ready & Connected
    } else {
      // Heartbeat pulse when running offline without Wi-Fi
      greenOn = ((now % 1000) < 200);
    }
  }

  digitalWrite(PIN_LED_RED, redOn ? HIGH : LOW);
  digitalWrite(PIN_LED_GREEN, greenOn ? HIGH : LOW);
}

// ============================================================================
//                            I2C LCD HELPERS
// ============================================================================
void lcdWriteLines(const char* line0, const char* line1) {
  if (!lcdReady || lcd == nullptr) return;

  char buf0[17];
  char buf1[17];
  snprintf(buf0, sizeof(buf0), "%-16.16s", line0);
  snprintf(buf1, sizeof(buf1), "%-16.16s", line1);

  if (strncmp(buf0, lastLcdLine0, 16) != 0) {
    lcd->setCursor(0, 0);
    lcd->print(buf0);
    strncpy(lastLcdLine0, buf0, 17);
  }
  if (strncmp(buf1, lastLcdLine1, 16) != 0) {
    lcd->setCursor(0, 1);
    lcd->print(buf1);
    strncpy(lastLcdLine1, buf1, 17);
  }
}

void setLcdTempStatus(const String& status, unsigned long durationMs) {
  lcdTempStatus = status;
  lcdTempStatusUntil = millis() + durationMs;
}

void initLCD() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  logMsg(LOG_INFO, "I2C", "Scanning I2C bus (SDA=" + String(PIN_I2C_SDA) + ", SCL=" + String(PIN_I2C_SCL) + ")...");

  bool foundPrimary = false;
  bool foundFallback = false;
  uint8_t deviceCount = 0;

  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    if (err == 0) {
      deviceCount++;
      char hexAddr[8];
      snprintf(hexAddr, sizeof(hexAddr), "0x%02X", addr);
      logMsg(LOG_INFO, "I2C", String("Found I2C device at ") + hexAddr);
      if (addr == LCD_I2C_ADDR) foundPrimary = true;
      if (addr == LCD_I2C_FALLBACK_ADDR) foundFallback = true;
    }
  }

  if (deviceCount == 0) {
    logMsg(LOG_ERROR, "LCD", "No I2C devices found! Check LCD VCC(5V), GND, SDA, SCL wiring.");
    lcdReady = false;
    return;
  }

  uint8_t selectedAddr = 0;
  if (foundPrimary) {
    selectedAddr = LCD_I2C_ADDR;
  } else if (foundFallback) {
    selectedAddr = LCD_I2C_FALLBACK_ADDR;
    logMsg(LOG_WARN, "LCD", "Primary 0x27 not found; using fallback I2C address 0x3F.");
  } else {
    logMsg(LOG_ERROR, "LCD", "I2C LCD not detected at 0x27 or 0x3F. LCD output disabled.");
    lcdReady = false;
    return;
  }

  lcd = new LiquidCrystal_I2C(selectedAddr, LCD_COLS, LCD_ROWS);
  lcd->init();
  lcd->backlight();
  lcd->clear();
  lcdReady = true;

  char addrStr[8];
  snprintf(addrStr, sizeof(addrStr), "0x%02X", selectedAddr);
  logMsg(LOG_INFO, "LCD", String("16x2 I2C LCD initialized at ") + addrStr);
}

void showWelcomeScreen() {
  logMsg(LOG_INFO, "BOOT", "================================================");
  logMsg(LOG_INFO, "BOOT", "   ABPS Nandyal Smart Drainage System");
  logMsg(LOG_INFO, "BOOT", "================================================");

  if (!lcdReady) return;

  lcdWriteLines("  ABPS Nandyal  ", " Smart Drainage ");
  delay(2000);
  lcdWriteLines(" Smart Drainage ", "     System     ");
  delay(1500);
}

void updateLCD() {
  if (!lcdReady) return;

  unsigned long now = millis();
  if (now - lastLcdUpdate < LCD_REFRESH_MS) return;
  lastLcdUpdate = now;

  // Determine 6-char status label for Line 0
  String statusLabel;
  if (autoStopped) {
    statusLabel = "OBST! ";
  } else if (obstacleNear) {
    statusLabel = "WARN! ";
  } else if (now < lcdTempStatusUntil && lcdTempStatus.length() > 0) {
    statusLabel = lcdTempStatus;
  } else if (motorState == "forward") {
    statusLabel = "MOVING";
  } else if (motorState == "backward") {
    statusLabel = "REVERS";
  } else if (!wifiConnected) {
    statusLabel = "OFFLN ";
  } else {
    statusLabel = "READY ";
  }

  char line0[17];
  if (autoStopped && ((now / 1000) % 2 == 1)) {
    // Alternate Line 0 every second during auto-stop so the alert is unmistakable
    snprintf(line0, sizeof(line0), "!AUTO-STOP <10cm");
  } else if (currentDistance >= 999.0f) {
    snprintf(line0, sizeof(line0), "D:OUT RNG %-6.6s", statusLabel.c_str());
  } else {
    snprintf(line0, sizeof(line0), "D:%5.1fcm %-6.6s", currentDistance, statusLabel.c_str());
  }

  const char* motorTag = "STP";
  if (autoStopped) {
    motorTag = "BLK";
  } else if (motorState == "forward") {
    motorTag = "FWD";
  } else if (motorState == "backward") {
    motorTag = "REV";
  }

  char line1[17];
  snprintf(line1, sizeof(line1), "M:%-3s %3d SV:%3d", motorTag, currentSpeed, currentServoAngle);

  lcdWriteLines(line0, line1);
}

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

void stopMotor(bool fromUser = false) {
  String prevState = motorState;
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  writeMotorPWM(0);
  motorState = "stop";

  if (fromUser && prevState != "stop") {
    logMsg(LOG_INFO, "MOTOR", "Motor STOPPED.");
    triggerBuzzerPattern(1, 60, 0, 1200);
    setLcdTempStatus("STOP  ", 900);
  }
}

void moveForward() {
  // Block forward motion if an obstacle is within 2.0 - 10.0 cm
  if (currentDistance >= AUTO_STOP_MIN_CM && currentDistance <= AUTO_STOP_MAX_CM) {
    stopMotor();
    autoStopped = true;
    errorAlertUntil = millis() + 1200;
    triggerBuzzerPattern(3, 140, 90, 2800);
    setLcdTempStatus("BLOCKD", 1500);
    logMsg(LOG_WARN, "SAFE", "Forward blocked! Obstacle at " + String(currentDistance, 1) + " cm.");
    return;
  }

  autoStopped = false;
  digitalWrite(PIN_MOTOR_IN1, HIGH);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  writeMotorPWM(currentSpeed);
  motorState = "forward";

  triggerBuzzerPattern(1, 90, 0, 1800);
  setLcdTempStatus("FWD   ", 800);
  logMsg(LOG_INFO, "MOTOR", "Moving FORWARD at PWM speed " + String(currentSpeed));
}

void moveBackward() {
  // Reverse always remains active for safe retreat
  autoStopped = false;
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, HIGH);
  writeMotorPWM(currentSpeed);
  motorState = "backward";

  triggerBuzzerPattern(1, 90, 0, 1500);
  setLcdTempStatus("REV   ", 800);
  logMsg(LOG_INFO, "MOTOR", "Moving BACKWARD at PWM speed " + String(currentSpeed));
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

    // Log sensor timeout / echo recovery only on state transitions
    if (currentDistance >= 999.0f) {
      if (!sensorTimedOut) {
        sensorTimedOut = true;
        logMsg(LOG_WARN, "USONC", "No echo (out of range >4m or sensor disconnected).");
      }
    } else if (sensorTimedOut) {
      sensorTimedOut = false;
      logMsg(LOG_INFO, "USONC", "Echo restored: " + String(currentDistance, 1) + " cm.");
    }

    // 10 cm Auto-Stop Safety Interlock
    bool prevObstacleNear = obstacleNear;
    obstacleNear = (currentDistance >= AUTO_STOP_MIN_CM && currentDistance <= AUTO_STOP_MAX_CM);

    if (obstacleNear && !prevObstacleNear) {
      logMsg(LOG_WARN, "SAFE", "Obstacle entered safety zone: " + String(currentDistance, 1) + " cm.");
    } else if (!obstacleNear && prevObstacleNear) {
      logMsg(LOG_INFO, "SAFE", "Obstacle cleared (" + String(currentDistance, 1) + " cm).");
    }

    if (obstacleNear && motorState == "forward") {
      stopMotor();
      autoStopped = true;
      errorAlertUntil = now + 2000;
      triggerBuzzerPattern(4, 150, 100, 2800);
      setLcdTempStatus("OBST! ", 1500);
      logMsg(LOG_ERROR, "SAFE", "Obstacle within 10 cm (" + String(currentDistance, 1) + " cm)! Forward auto-stopped.");
    } else if (!obstacleNear) {
      autoStopped = false;
    }
  }
}

void updatePeriodicTelemetryLog() {
  unsigned long now = millis();
  if (now - lastTelemetryLog >= TELEMETRY_LOG_MS) {
    lastTelemetryLog = now;
    String distStr = (currentDistance >= 999.0f) ? "OUT_OF_RANGE" : (String(currentDistance, 1) + "cm");
    logMsg(
      LOG_INFO,
      "STAT",
      "Dist=" + distStr +
      " | Motor=" + motorState +
      " | Speed=" + String(currentSpeed) +
      " | Servo=" + String(currentServoAngle) + "deg" +
      " | AutoStop=" + String(autoStopped ? "YES" : "NO") +
      " | WiFi=" + String(wifiConnected ? "OK" : "OFFLINE")
    );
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
  <title>ABPS Nandyal - Smart Drainage Rover</title>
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
    h1 { text-align: center; font-size: 1.35rem; margin-bottom: 4px; color: #e0e0e0; }
    .subtitle { text-align: center; font-size: 0.85rem; color: #4DD0E1; margin-bottom: 16px; }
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
    <h1>Smart Drainage System</h1>
    <div class="subtitle">ABPS Nandyal</div>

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

    <div class="section-title">Debris Flipper / Lift Arm</div>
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
  logMsg(LOG_INFO, "HTTP", "Dashboard requested by " + server.client().remoteIP().toString());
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
    logMsg(LOG_ERROR, "HTTP", "400 Bad Request on /motor: missing 'dir' parameter.");
    errorAlertUntil = millis() + 600;
    triggerBuzzerPattern(2, 160, 80, 900);
    server.send(400, "text/plain", "Missing dir parameter");
    return;
  }

  String dir = server.arg("dir");
  if (dir == "forward") {
    moveForward();
  } else if (dir == "backward") {
    moveBackward();
  } else if (dir == "stop") {
    stopMotor(true);
  } else {
    logMsg(LOG_WARN, "HTTP", "Unknown motor dir '" + dir + "'; stopping motor safely.");
    stopMotor(true);
  }
  server.send(200, "text/plain", "OK");
}

void handleSpeed() {
  if (!server.hasArg("val")) {
    logMsg(LOG_ERROR, "HTTP", "400 Bad Request on /speed: missing 'val' parameter.");
    errorAlertUntil = millis() + 600;
    triggerBuzzerPattern(2, 160, 80, 900);
    server.send(400, "text/plain", "Missing val parameter");
    return;
  }

  int rawVal = server.arg("val").toInt();
  int clamped = constrain(rawVal, 0, 255);
  if (rawVal != clamped) {
    logMsg(LOG_WARN, "SPEED", "Requested speed " + String(rawVal) + " clamped to " + String(clamped));
  }
  currentSpeed = clamped;
  if (motorState == "forward" || motorState == "backward") {
    writeMotorPWM(currentSpeed);
  }

  setLcdTempStatus("SPD   ", 700);
  logMsg(LOG_INFO, "SPEED", "Motor PWM speed set to " + String(currentSpeed));
  server.send(200, "text/plain", "OK");
}

void handleServo() {
  if (!server.hasArg("angle")) {
    logMsg(LOG_ERROR, "HTTP", "400 Bad Request on /servo: missing 'angle' parameter.");
    errorAlertUntil = millis() + 600;
    triggerBuzzerPattern(2, 160, 80, 900);
    server.send(400, "text/plain", "Missing angle parameter");
    return;
  }

  int rawAngle = server.arg("angle").toInt();
  int clamped = constrain(rawAngle, 0, 180);
  if (rawAngle != clamped) {
    logMsg(LOG_WARN, "SERVO", "Requested angle " + String(rawAngle) + " clamped to " + String(clamped));
  }

  currentServoAngle = clamped;
  flipperServo.write(currentServoAngle);

  // Trigger LED & Buzzer alert for every servo/flipper lift or return action
  servoAlertUntil = millis() + 700;
  if (currentServoAngle > SERVO_HOME_ANGLE) {
    triggerBuzzerPattern(2, 100, 70, 2400);
    setLcdTempStatus("FLIP! ", 1000);
    logMsg(LOG_INFO, "SERVO", "Flipper/Lift arm moved to " + String(currentServoAngle) + " deg (ALERT triggered).");
  } else {
    triggerBuzzerPattern(1, 80, 0, 1600);
    setLcdTempStatus("HOME  ", 900);
    logMsg(LOG_INFO, "SERVO", "Flipper/Lift arm returned HOME (0 deg).");
  }

  server.send(200, "text/plain", "OK");
}

void handleNotFound() {
  logMsg(LOG_WARN, "HTTP", "404 Not Found: " + server.uri());
  server.send(404, "text/plain", "Not Found");
}

// ============================================================================
//                               SETUP & LOOP
// ============================================================================
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(200);
  Serial.println();
  logMsg(LOG_INFO, "BOOT", "Serial Monitor initialized at " + String(SERIAL_BAUD) + " baud.");

  // 1. Buzzer & Status LEDs Setup (run brief startup self-test)
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  setBuzzerHardware(false, 0);
  digitalWrite(PIN_LED_RED, HIGH);
  digitalWrite(PIN_LED_GREEN, HIGH);
  logMsg(LOG_INFO, "IO", "Buzzer (GPIO " + String(PIN_BUZZER) + "), Red LED (GPIO " + String(PIN_LED_RED) + "), Green LED (GPIO " + String(PIN_LED_GREEN) + ") initialized.");

  // 2. I2C LCD Setup & Welcome Screen
  initLCD();
  showWelcomeScreen();

  // 3. Motor Driver Pins & PWM Setup
  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_MOTOR_ENA, PWM_FREQ, PWM_RESOLUTION);
#else
  ledcSetup(PWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(PIN_MOTOR_ENA, PWM_CHANNEL);
#endif
  stopMotor();
  logMsg(LOG_INFO, "MOTOR", "L298N Motor Driver ready (ENA=" + String(PIN_MOTOR_ENA) + ", IN1=" + String(PIN_MOTOR_IN1) + ", IN2=" + String(PIN_MOTOR_IN2) + ").");

  // 4. Ultrasonic Sensor Pins
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);
  logMsg(LOG_INFO, "USONC", "HC-SR04 ready (TRIG=" + String(PIN_TRIG) + ", ECHO=" + String(PIN_ECHO) + ").");

  // 5. Servo Setup (50 Hz, 500-2400 us, boots at 0 deg)
  ESP32PWM::allocateTimer(0);
  flipperServo.setPeriodHertz(50);
  flipperServo.attach(PIN_SERVO, SERVO_MIN_US, SERVO_MAX_US);
  flipperServo.write(SERVO_HOME_ANGLE);
  logMsg(LOG_INFO, "SERVO", "Flipper Servo ready on GPIO " + String(PIN_SERVO) + " at " + String(SERVO_HOME_ANGLE) + " deg.");

  // 6. Connect to Local Wi-Fi (STA Mode) with timeout so offline bench operation still works
  if (String(WIFI_SSID) == "YOUR_WIFI_NAME") {
    logMsg(LOG_WARN, "WIFI", "WIFI_SSID is still set to placeholder 'YOUR_WIFI_NAME'. Update credentials in src/main.cpp!");
  }

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  logMsg(LOG_INFO, "WIFI", "Connecting to Wi-Fi SSID: " + String(WIFI_SSID));
  lcdWriteLines("Connecting WiFi ", WIFI_SSID);

  unsigned long wifiStart = millis();
  uint8_t dotPhase = 0;
  while (WiFi.status() != WL_CONNECTED && (millis() - wifiStart < WIFI_CONNECT_TIMEOUT_MS)) {
    digitalWrite(PIN_LED_GREEN, (dotPhase % 2 == 0) ? HIGH : LOW);
    digitalWrite(PIN_LED_RED, (dotPhase % 2 == 1) ? HIGH : LOW);
    Serial.print(".");
    dotPhase++;
    delay(400);
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    wifiConnected = true;
    String ipStr = WiFi.localIP().toString();
    String url = "http://" + ipStr + (SERVER_PORT != 80 ? (":" + String(SERVER_PORT)) : "") + "/";
    logMsg(LOG_INFO, "WIFI", "Wi-Fi Connected! IP=" + ipStr + " RSSI=" + String(WiFi.RSSI()) + " dBm");
    logMsg(LOG_INFO, "WEB", "Dashboard URL: " + url);

    lcdWriteLines("WiFi Connected! ", ipStr.c_str());
    digitalWrite(PIN_LED_RED, LOW);
    digitalWrite(PIN_LED_GREEN, HIGH);
    triggerBuzzerPattern(2, 90, 80, 2200);
    waitWithBuzzer(1800);
  } else {
    wifiConnected = false;
    logMsg(LOG_ERROR, "WIFI", "Wi-Fi connection timed out! Continuing in offline mode (LCD, sensor & safety active).");
    lcdWriteLines("WiFi Failed!    ", "Offline Mode    ");
    digitalWrite(PIN_LED_GREEN, LOW);
    digitalWrite(PIN_LED_RED, HIGH);
    triggerBuzzerPattern(3, 180, 120, 1000);
    waitWithBuzzer(1800);
  }

  // 7. Start Web Server
  server.on("/", HTTP_GET, handleRoot);
  server.on("/distance", HTTP_GET, handleDistance);
  server.on("/motor", HTTP_GET, handleMotor);
  server.on("/speed", HTTP_GET, handleSpeed);
  server.on("/servo", HTTP_GET, handleServo);
  server.onNotFound(handleNotFound);
  server.begin();
  logMsg(LOG_INFO, "WEB", "HTTP WebServer started on port " + String(SERVER_PORT) + ".");
  logMsg(LOG_INFO, "BOOT", "System READY.");
}

void loop() {
  // Monitor runtime Wi-Fi status transitions
  bool nowConnected = (WiFi.status() == WL_CONNECTED);
  if (nowConnected != wifiConnected) {
    wifiConnected = nowConnected;
    if (wifiConnected) {
      logMsg(LOG_INFO, "WIFI", "Wi-Fi reconnected! IP=" + WiFi.localIP().toString());
    } else {
      logMsg(LOG_WARN, "WIFI", "Wi-Fi connection lost! Entering offline mode.");
      errorAlertUntil = millis() + 1000;
      triggerBuzzerPattern(2, 150, 100, 1100);
    }
  }

  server.handleClient();
  updateSensorAndSafety();
  updateBuzzer();
  updateStatusLEDs();
  updateLCD();
  updatePeriodicTelemetryLog();
}
