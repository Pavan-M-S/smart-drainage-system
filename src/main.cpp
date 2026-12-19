/*
================================================================================
                ABPS NANDYAL - SMART DRAINAGE SYSTEM (ESP32)
                           WIRING & CONNECTION GUIDE
================================================================================
  IMPORTANT:
  - All pin numbers are defined in "USER PIN CONFIGURATION" below.
  - Wi-Fi credentials are stored in "include/secrets.h".
  - Make sure ALL components share a COMMON GROUND (GND).

  1. POWER DISTRIBUTION (Breadboard 5V Supply + LiPo Battery for L298N)
     - Power ESP32 & sensors/logic from the Breadboard (+5V & GND rails), and
       power the L298N motor driver from the LiPo Battery.
     - Breadboard +5V Rail ---> ESP32 VIN (5V) (or power ESP32 via USB)
     - Breadboard +5V Rail ---> Servo VCC (Red wire)
     - Breadboard +5V Rail ---> HC-SR04 VCC
     - Breadboard +5V Rail ---> I2C LCD VCC
     - LiPo Battery (+)    ---> L298N +12V / VMS Terminal
     - LiPo Battery (-)    ---> L298N GND Terminal
     - L298N GND Terminal  ---> Breadboard GND Rail (CRITICAL: Common Ground!)
     - Breadboard GND Rail ---> ESP32 GND
     - Breadboard GND Rail ---> Servo GND (Brown or Black wire)
     - Breadboard GND Rail ---> HC-SR04 GND
     - Breadboard GND Rail ---> I2C LCD GND
     - Breadboard GND Rail ---> Buzzer (-)
     - Breadboard GND Rail ---> Red LED Cathode (-, short leg)
     - Breadboard GND Rail ---> Green LED Cathode (-, short leg)

  2. L298N MOTOR DRIVER & N20 MESH LIFTING MOTOR (LiPo Powered)
     - L298N OUT1          ---> N20 Motor Terminal (+)
     - L298N OUT2          ---> N20 Motor Terminal (-)
     - L298N ENA           ---> ESP32 GPIO 23 (remove ENA jumper on L298N)
     - L298N IN1           ---> ESP32 GPIO 19
     - L298N IN2           ---> ESP32 GPIO 4  (GPIO 21 reserved for I2C SDA)
     - L298N +12V / VMS    ---> LiPo Battery (+)
     - L298N GND           ---> LiPo Battery (-) AND Breadboard GND Rail
     - L298N +5V / 5V-EN   ---> Keep 5V-EN jumper ON (L298N regulates its own 5V
                                logic; do NOT connect L298N +5V to Breadboard +5V)

  3. SERVO MESH FLIPPER ARM
     - Servo Signal (Orange/Yellow) ---> ESP32 GPIO 13
     - Servo VCC    (Red)           ---> Breadboard +5V Rail
     - Servo GND    (Brown/Black)   ---> Breadboard GND Rail

  4. HC-SR04 ULTRASONIC SENSOR
     - HC-SR04 VCC         ---> Breadboard +5V Rail
     - HC-SR04 GND         ---> Breadboard GND Rail
     - HC-SR04 TRIG        ---> ESP32 GPIO 5
     - HC-SR04 ECHO        ---> ESP32 GPIO 18
       *TIP: Use a 1k + 2k ohm voltage divider on ECHO to step 5V down to 3.3V.

  5. 16x2 I2C LCD DISPLAY (PCF8574 BACKPACK)
     - LCD VCC             ---> Breadboard +5V Rail
     - LCD GND             ---> Breadboard GND Rail
     - LCD SDA             ---> ESP32 GPIO 21
     - LCD SCL             ---> ESP32 GPIO 22

  6. BUZZER (ALERT SOUNDER)
     - Buzzer (+)          ---> ESP32 GPIO 25
     - Buzzer (-)          ---> Breadboard GND Rail
       *Set BUZZER_PASSIVE to true if using a passive piezo buzzer.

  7. STATUS LEDs (RED & GREEN)
     - Red LED Anode   (+, long leg, via 220-330 ohm resistor) ---> ESP32 GPIO 26
     - Red LED Cathode (-, short leg)                           ---> Breadboard GND Rail
     - Green LED Anode (+, long leg, via 220-330 ohm resistor) ---> ESP32 GPIO 27
     - Green LED Cathode (-, short leg)                         ---> Breadboard GND Rail
================================================================================
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <NewPing.h>
#include "secrets.h"

// --- Wi-Fi & Server Configuration ---
const char* WIFI_SSID     = SECRET_WIFI_SSID;
const char* WIFI_PASSWORD = SECRET_WIFI_PASSWORD;
const uint16_t SERVER_PORT = 9080;
const unsigned long WIFI_CONNECT_TIMEOUT_MS = 15000;

// --- User Pin Configuration (Change Pins Here) ---
#define PIN_TRIG        5    // HC-SR04 Trigger
#define PIN_ECHO        18   // HC-SR04 Echo
#define PIN_SERVO       13   // Mesh Flipper Servo Signal
#define PIN_MOTOR_ENA   23   // L298N ENA (PWM Speed Control)
#define PIN_MOTOR_IN1   19   // L298N IN1
#define PIN_MOTOR_IN2   4    // L298N IN2 (GPIO 21 reserved for I2C SDA)
#define PIN_I2C_SDA     21   // I2C LCD SDA
#define PIN_I2C_SCL     22   // I2C LCD SCL
#define PIN_BUZZER      25   // Buzzer (+)
#define PIN_LED_RED     26   // Red Alert / Active LED
#define PIN_LED_GREEN   27   // Green Ready / Motor LED

// --- System Constants & Parameters ---
const uint32_t SERIAL_BAUD          = 115200;
const uint8_t LCD_I2C_ADDR          = 0x27;
const uint8_t LCD_I2C_FALLBACK_ADDR = 0x3F;
const uint8_t LCD_COLS              = 16;
const uint8_t LCD_ROWS              = 2;
const bool BUZZER_PASSIVE           = false;  // false = active buzzer, true = passive piezo

const int PWM_FREQ                  = 1000;
const int PWM_RESOLUTION            = 8;
const int PWM_CHANNEL               = 4;      // Isolated Timer 2 channel for Motor

const int SERVO_PWM_FREQ            = 50;     // Standard 50 Hz (20 ms) servo period
const int SERVO_PWM_RES             = 14;     // 14-bit resolution (16384 ticks)
const int SERVO_PWM_CHANNEL         = 0;      // Isolated Timer 0 channel for Servo
const int SERVO_MIN_US              = 544;    // Standard Arduino Servo min pulse
const int SERVO_MAX_US              = 2400;   // Standard Arduino Servo max pulse
const int SERVO_HOME_ANGLE          = 0;
const int SERVO_FLIP_ANGLE          = 180;

const unsigned int MAX_DISTANCE_CM  = 200;    // NewPing max sense range (~11.4 ms timeout)
const float DISTANCE_THRESHOLD_CM   = 15.0;
const uint8_t DEBRIS_CONFIRM_COUNT  = 2;      // Consecutive <15cm filtered reads before auto-trigger
const uint8_t NO_ECHO_CONFIRM_COUNT = 3;      // Consecutive missed pings before reporting out-of-range
const unsigned long SENSOR_INTERVAL_MS  = 70; // Non-blocking NewPing sample rate (~14 Hz)
const unsigned long DETECT_HOLD_MS      = 1000;
const unsigned long LIFT_DURATION_MS    = 3000;
const unsigned long FLIP_HOLD_MS        = 1500;
const unsigned long SERVO_RETURN_MS     = 1000;
const unsigned long LOWER_DURATION_MS   = 3000;
const unsigned long CYCLE_COOLDOWN_MS   = 1500;
const unsigned long LCD_REFRESH_MS      = 200;
const unsigned long TELEMETRY_LOG_MS    = 2000;
const unsigned long SERVO_IDLE_RELEASE_MS = 350; // Short pulse window so servo moves without spinning many times

const bool RUN_STARTUP_SELF_TEST        = true;   // Set false to skip boot hardware test
const int TEST_MOTOR_PWM                = 255;    // Full PWM for reliable L298N N20 startup under load
const unsigned long TEST_MOTOR_MS       = 1000;   // Pulse duration for UP/DOWN motor test

// --- Cleaning Cycle State Machine ---
enum CycleState {
  CYCLE_IDLE, CYCLE_DEBRIS_DETECTED, CYCLE_RAISING,
  CYCLE_FLIPPING, CYCLE_SERVO_HOME, CYCLE_LOWERING, CYCLE_COMPLETE
};

const char* cycleStateName(CycleState s) {
  switch (s) {
    case CYCLE_IDLE:            return "IDLE";
    case CYCLE_DEBRIS_DETECTED: return "DEBRIS_DETECTED";
    case CYCLE_RAISING:         return "RISING_UP";
    case CYCLE_FLIPPING:        return "FLIPPING_MESH";
    case CYCLE_SERVO_HOME:      return "SERVO_HOME";
    case CYCLE_LOWERING:        return "LOWERING_MESH";
    case CYCLE_COMPLETE:        return "COMPLETE";
    default:                    return "UNKNOWN";
  }
}

// --- Global State Variables ---
WebServer server(SERVER_PORT);
NewPing sonar(PIN_TRIG, PIN_ECHO, MAX_DISTANCE_CM);
LiquidCrystal_I2C* lcd = nullptr;
bool lcdReady = false;
bool servoReady = false;

CycleState cycleState       = CYCLE_IDLE;
unsigned long stageStartedMs = 0;
unsigned long lastCycleEndMs = 0;

bool autoCleanEnabled   = true;
int currentSpeed        = 200;
int currentServoAngle   = SERVO_HOME_ANGLE;
String motorState       = "stop";     // "up", "down", "stop"
float currentDistance   = 999.0;
float pingRing[3]       = { 999.0, 999.0, 999.0 };
uint8_t pingRingIdx     = 0;
uint8_t pingValidCount  = 0;
uint8_t noEchoStreak    = 0;
bool debrisInRange      = false;
uint8_t debrisHitStreak = 0;
bool sensorTimedOut     = false;
bool wifiConnected      = false;

unsigned long lastSensorRead = 0, lastLcdUpdate = 0, lastTelemetryLog = 0;
char lastLcdLine0[17] = "", lastLcdLine1[17] = "";

uint8_t buzzRemaining = 0;
unsigned long buzzOnMs = 0, buzzOffMs = 0, buzzTimerMs = 0;
uint16_t buzzFreqHz = 2000;
bool buzzPinHigh = false;
unsigned long servoAlertUntil = 0, errorAlertUntil = 0;
unsigned long servoReleaseAtMs = 0;
bool servoSignalActive = false;

// --- Serial Logging Helpers ---
enum LogLevel { LOG_INFO, LOG_WARN, LOG_ERROR };

void logMsg(LogLevel level, const char* tag, const String& message) {
  const char* lvl = (level == LOG_WARN) ? "WARN " : (level == LOG_ERROR ? "ERROR" : "INFO ");
  Serial.printf("[%s][%-5s] %s\n", lvl, tag, message.c_str());
}

// --- Buzzer & LED Alert Controller ---
void setBuzzerHardware(bool on, uint16_t freqHz) {
  if (BUZZER_PASSIVE) {
    if (on) tone(PIN_BUZZER, freqHz);
    else noTone(PIN_BUZZER);
  } else {
    digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
  }
}

void triggerBuzzerPattern(uint8_t count, unsigned long onMs, unsigned long offMs, uint16_t freqHz) {
  if (count == 0) return;
  buzzRemaining = count;
  buzzOnMs = onMs;
  buzzOffMs = offMs;
  buzzFreqHz = freqHz;
  buzzPinHigh = true;
  buzzTimerMs = millis();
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
  if (buzzPinHigh && elapsed >= buzzOnMs) {
    setBuzzerHardware(false, 0);
    buzzPinHigh = false;
    buzzTimerMs = now;
    if (buzzRemaining > 0) buzzRemaining--;
  } else if (!buzzPinHigh && buzzRemaining > 0 && elapsed >= buzzOffMs) {
    setBuzzerHardware(true, buzzFreqHz);
    buzzPinHigh = true;
    buzzTimerMs = now;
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
  bool redOn = false, greenOn = false;

  if (now < errorAlertUntil) {
    redOn = ((now / 120) % 2 == 0);
  } else if (cycleState == CYCLE_DEBRIS_DETECTED) {
    redOn = ((now / 140) % 2 == 0);
  } else if (cycleState == CYCLE_FLIPPING || cycleState == CYCLE_SERVO_HOME || now < servoAlertUntil) {
    bool phase = ((now / 100) % 2 == 0);
    redOn = phase;
    greenOn = !phase;
  } else if (cycleState == CYCLE_RAISING || cycleState == CYCLE_LOWERING || motorState != "stop") {
    redOn = true;
    greenOn = ((now / 200) % 2 == 0);
  } else if (debrisInRange) {
    redOn = true;
  } else {
    greenOn = wifiConnected ? true : ((now % 1000) < 200);
  }

  digitalWrite(PIN_LED_RED, redOn ? HIGH : LOW);
  digitalWrite(PIN_LED_GREEN, greenOn ? HIGH : LOW);
}

// --- I2C LCD Helpers ---
void lcdWriteLines(const char* line0, const char* line1) {
  if (!lcdReady || lcd == nullptr) return;
  char buf0[17], buf1[17];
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

void initLCD() {
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setTimeOut(50);
  logMsg(LOG_INFO, "I2C", "Scanning I2C bus (SDA=" + String(PIN_I2C_SDA) + ", SCL=" + String(PIN_I2C_SCL) + ")...");

  bool foundPrimary = false, foundFallback = false;
  uint8_t deviceCount = 0;
  char hexAddr[8];

  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      deviceCount++;
      snprintf(hexAddr, sizeof(hexAddr), "0x%02X", addr);
      logMsg(LOG_INFO, "I2C", String("Found I2C device at ") + hexAddr);
      if (addr == LCD_I2C_ADDR) foundPrimary = true;
      if (addr == LCD_I2C_FALLBACK_ADDR) foundFallback = true;
    }
  }

  if (deviceCount == 0) {
    logMsg(LOG_ERROR, "LCD", "No I2C devices found! Check LCD VCC(5V), GND, SDA, SCL wiring.");
    return;
  }

  uint8_t selectedAddr = foundPrimary ? LCD_I2C_ADDR : (foundFallback ? LCD_I2C_FALLBACK_ADDR : 0);
  if (selectedAddr == 0) {
    logMsg(LOG_ERROR, "LCD", "I2C LCD not detected at 0x27 or 0x3F. LCD output disabled.");
    return;
  }
  if (!foundPrimary) logMsg(LOG_WARN, "LCD", "Primary 0x27 not found; using fallback 0x3F.");

  lcd = new LiquidCrystal_I2C(selectedAddr, LCD_COLS, LCD_ROWS);
  lcd->init();
  lcd->backlight();
  lcd->clear();
  lcdReady = true;

  snprintf(hexAddr, sizeof(hexAddr), "0x%02X", selectedAddr);
  logMsg(LOG_INFO, "LCD", String("16x2 I2C LCD initialized at ") + hexAddr);
}

void showWelcomeScreen() {
  logMsg(LOG_INFO, "BOOT", "================================================");
  logMsg(LOG_INFO, "BOOT", "   ABPS NANDYAL - Smart Drainage System");
  logMsg(LOG_INFO, "BOOT", "================================================");
  if (!lcdReady) return;
  lcdWriteLines("  ABPS NANDYAL  ", "                ");
  delay(2000);
  lcdWriteLines("Smart Drainage  ", "System          ");
  delay(2500);
}

void renderTelemetryToLCD() {
  if (!lcdReady) return;
  char distPart[10];
  if (currentDistance >= 999.0f) {
    snprintf(distPart, sizeof(distPart), "D:OUT RNG");
  } else {
    snprintf(distPart, sizeof(distPart), "D:%5.1fcm", currentDistance);
  }

  const char* statusTag = "ACTIVE";
  if (cycleState == CYCLE_DEBRIS_DETECTED)      statusTag = "DEBRIS";
  else if (cycleState == CYCLE_RAISING)         statusTag = "RISING";
  else if (cycleState == CYCLE_FLIPPING)        statusTag = "FLIP! ";
  else if (cycleState == CYCLE_SERVO_HOME)      statusTag = "HOMING";
  else if (cycleState == CYCLE_LOWERING)        statusTag = "LOWER ";
  else if (cycleState == CYCLE_COMPLETE)        statusTag = "DONE! ";
  else if (motorState != "stop")                statusTag = "MANUAL";
  else if (!autoCleanEnabled)                   statusTag = "MAN-MD";
  else if (!wifiConnected)                      statusTag = "OFFLIN";

  const char* n20Tag = (motorState == "up") ? "UP " : ((motorState == "down") ? "DN " : "STP");

  char line0[17], line1[17];
  snprintf(line0, sizeof(line0), "%-9.9s %-6.6s", distPart, statusTag);
  snprintf(line1, sizeof(line1), "N20:%-3.3s  Srv:%3d", n20Tag, currentServoAngle);
  lcdWriteLines(line0, line1);
}

void updateLCD() {
  if (!lcdReady) return;
  unsigned long now = millis();
  if (now - lastLcdUpdate < LCD_REFRESH_MS) return;
  lastLcdUpdate = now;
  renderTelemetryToLCD();
}

// --- L298N & N20 Mesh Lifting Motor Helpers ---
void writeMotorPWM(int dutyCycle) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if (!ledcWrite(PIN_MOTOR_ENA, dutyCycle)) {
    logMsg(LOG_ERROR, "MOTOR", "ledcWrite failed on ENA GPIO " + String(PIN_MOTOR_ENA));
  }
#else
  ledcWrite(PWM_CHANNEL, dutyCycle);
#endif
}

void moveMotorUp(int speed) {
  digitalWrite(PIN_MOTOR_IN1, HIGH);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  writeMotorPWM(speed);
  motorState = "up";
}

void moveMotorDown(int speed) {
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, HIGH);
  writeMotorPWM(speed);
  motorState = "down";
}

void stopMotor() {
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, LOW);
  writeMotorPWM(0);
  motorState = "stop";
}

// --- Direct Hardware LEDC Servo Helpers (50 Hz, 14-bit) ---
void releaseServo() {
  if (!servoReady || !servoSignalActive) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_SERVO, 0);
#else
  ledcWrite(SERVO_PWM_CHANNEL, 0);
#endif
  servoSignalActive = false;
  servoReleaseAtMs = 0;
  logMsg(LOG_INFO, "SERVO", "Servo PWM stopped (idle/released).");
}

void writeServoAngle(int angle, bool autoRelease = true) {
  int clamped = constrain(angle, 0, 180);
  currentServoAngle = clamped;
  if (!servoReady) {
    logMsg(LOG_ERROR, "SERVO", "Cannot write angle; servo LEDC not initialized.");
    return;
  }
  uint32_t pulseUs = map(clamped, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  uint32_t duty = (uint32_t)(((uint64_t)pulseUs * (1UL << SERVO_PWM_RES)) / 20000ULL);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if (!ledcWrite(PIN_SERVO, duty)) {
    logMsg(LOG_ERROR, "SERVO", "ledcWrite failed on GPIO " + String(PIN_SERVO));
  }
#else
  ledcWrite(SERVO_PWM_CHANNEL, duty);
#endif
  servoSignalActive = true;
  servoReleaseAtMs = autoRelease ? (millis() + SERVO_IDLE_RELEASE_MS) : 0;
  logMsg(LOG_INFO, "SERVO", "Angle=" + String(clamped) + " deg (pulse=" + String(pulseUs) + " us, duty=" + String(duty) + ")");
}

void updateServoAutoRelease() {
  if (servoSignalActive && servoReleaseAtMs > 0 && millis() >= servoReleaseAtMs) {
    releaseServo();
  }
}

void initServo() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  servoReady = ledcAttachChannel(PIN_SERVO, SERVO_PWM_FREQ, SERVO_PWM_RES, SERVO_PWM_CHANNEL);
  if (servoReady) ledcWrite(PIN_SERVO, 0);
#else
  servoReady = (ledcSetup(SERVO_PWM_CHANNEL, SERVO_PWM_FREQ, SERVO_PWM_RES) > 0);
  if (servoReady) {
    ledcAttachPin(PIN_SERVO, SERVO_PWM_CHANNEL);
    ledcWrite(SERVO_PWM_CHANNEL, 0);
  }
#endif
  if (servoReady) {
    logMsg(LOG_INFO, "SERVO", "Hardware LEDC Servo ready on GPIO " + String(PIN_SERVO) +
           " (ch=" + String(SERVO_PWM_CHANNEL) + ", 50 Hz, 14-bit, idle=0 duty).");
  } else {
    logMsg(LOG_ERROR, "SERVO", "Failed to attach hardware LEDC servo on GPIO " + String(PIN_SERVO) + "!");
  }
}

// --- Cleaning Cycle State Machine ---
void startCleaningCycle(const char* source) {
  if (cycleState != CYCLE_IDLE) {
    logMsg(LOG_WARN, "CYCLE", String("Ignored start from ") + source + "; active (" + cycleStateName(cycleState) + ").");
    return;
  }
  cycleState = CYCLE_DEBRIS_DETECTED;
  stageStartedMs = millis();
  triggerBuzzerPattern(3, 130, 80, 2600);
  logMsg(LOG_WARN, "CYCLE", String("Debris Detected [") + source + "] at " + String(currentDistance, 1) + " cm! Starting cycle.");
}

void abortCleaningCycle(const char* reason) {
  stopMotor();
  writeServoAngle(SERVO_HOME_ANGLE);
  cycleState = CYCLE_IDLE;
  lastCycleEndMs = millis();
  errorAlertUntil = lastCycleEndMs + 800;
  triggerBuzzerPattern(2, 160, 80, 1000);
  logMsg(LOG_WARN, "CYCLE", String("Cleaning cycle aborted: ") + reason);
}

void updateCleaningCycle() {
  unsigned long now = millis();
  unsigned long elapsed = now - stageStartedMs;

  switch (cycleState) {
    case CYCLE_DEBRIS_DETECTED:
      if (elapsed >= DETECT_HOLD_MS) {
        cycleState = CYCLE_RAISING;
        stageStartedMs = now;
        moveMotorUp(currentSpeed);
        triggerBuzzerPattern(2, 90, 60, 1900);
        logMsg(LOG_INFO, "CYCLE", "Step 1: Raising mesh (Motor UP, PWM=" + String(currentSpeed) + ").");
      }
      break;
    case CYCLE_RAISING:
      if (elapsed >= LIFT_DURATION_MS) {
        stopMotor();
        cycleState = CYCLE_FLIPPING;
        stageStartedMs = now;
        writeServoAngle(SERVO_FLIP_ANGLE, false);
        servoAlertUntil = now + 700;
        triggerBuzzerPattern(2, 110, 70, 2400);
        logMsg(LOG_INFO, "CYCLE", "Step 2: Flipping mesh (Servo -> " + String(SERVO_FLIP_ANGLE) + " deg).");
      }
      break;
    case CYCLE_FLIPPING:
      if (elapsed >= FLIP_HOLD_MS) {
        cycleState = CYCLE_SERVO_HOME;
        stageStartedMs = now;
        writeServoAngle(SERVO_HOME_ANGLE, true);
        servoAlertUntil = now + 500;
        triggerBuzzerPattern(1, 80, 0, 1600);
        logMsg(LOG_INFO, "CYCLE", "Step 2b: Returning servo home (" + String(SERVO_HOME_ANGLE) + " deg).");
      }
      break;
    case CYCLE_SERVO_HOME:
      if (elapsed >= SERVO_RETURN_MS) {
        cycleState = CYCLE_LOWERING;
        stageStartedMs = now;
        moveMotorDown(currentSpeed);
        triggerBuzzerPattern(1, 100, 0, 1500);
        logMsg(LOG_INFO, "CYCLE", "Step 3: Lowering mesh (Motor DOWN, PWM=" + String(currentSpeed) + ").");
      }
      break;
    case CYCLE_LOWERING:
      if (elapsed >= LOWER_DURATION_MS) {
        stopMotor();
        cycleState = CYCLE_COMPLETE;
        stageStartedMs = now;
        triggerBuzzerPattern(2, 80, 70, 2200);
        logMsg(LOG_INFO, "CYCLE", "Cleaning cycle COMPLETE. Mesh lowered and ready.");
      }
      break;
    case CYCLE_COMPLETE:
      if (elapsed >= 800) {
        cycleState = CYCLE_IDLE;
        lastCycleEndMs = now;
      }
      break;
    default:
      break;
  }
}

// --- Ultrasonic Sensor Logic (NewPing + Non-Blocking 3-Sample Median) ---
float medianOf3(float a, float b, float c) {
  if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
  if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
  return c;
}

void updateSensorAndAutoTrigger() {
  unsigned long now = millis();
  if (now - lastSensorRead < SENSOR_INTERVAL_MS) return;
  lastSensorRead = now;

  unsigned int echoUs = sonar.ping();
  if (echoUs == NO_ECHO) {
    if (noEchoStreak < 255) noEchoStreak++;
    if (noEchoStreak >= NO_ECHO_CONFIRM_COUNT) {
      currentDistance = 999.0;
      pingValidCount = 0;
      if (!sensorTimedOut) {
        sensorTimedOut = true;
        logMsg(LOG_WARN, "USONC", "No echo (out of range >" + String(MAX_DISTANCE_CM) + " cm or sensor disconnected).");
      }
    }
  } else {
    noEchoStreak = 0;
    float sampleCm = (echoUs * 0.0343f) / 2.0f;
    pingRing[pingRingIdx] = sampleCm;
    pingRingIdx = (pingRingIdx + 1) % 3;
    if (pingValidCount < 3) pingValidCount++;

    if (pingValidCount >= 3) {
      currentDistance = medianOf3(pingRing[0], pingRing[1], pingRing[2]);
    } else {
      currentDistance = sampleCm;
    }

    if (sensorTimedOut) {
      sensorTimedOut = false;
      logMsg(LOG_INFO, "USONC", "Echo restored: " + String(currentDistance, 1) + " cm.");
    }
  }

  bool prevDebris = debrisInRange;
  debrisInRange = (currentDistance > 0.0f && currentDistance < DISTANCE_THRESHOLD_CM);
  debrisHitStreak = debrisInRange ? (debrisHitStreak < 255 ? debrisHitStreak + 1 : 255) : 0;

  if (debrisInRange && !prevDebris) {
    logMsg(LOG_WARN, "USONC", "Object within threshold (<" + String(DISTANCE_THRESHOLD_CM, 0) + " cm): " + String(currentDistance, 1) + " cm.");
  } else if (!debrisInRange && prevDebris) {
    logMsg(LOG_INFO, "USONC", "Zone cleared (" + String(currentDistance, 1) + " cm).");
  }

  if (autoCleanEnabled && cycleState == CYCLE_IDLE && motorState == "stop" &&
      debrisHitStreak >= DEBRIS_CONFIRM_COUNT && (now - lastCycleEndMs >= CYCLE_COOLDOWN_MS)) {
    debrisHitStreak = 0;
    startCleaningCycle("AUTO-SENSOR");
  }
}

String getPortalUrl() {
  if (!wifiConnected) return "OFFLINE";
  return "http://" + WiFi.localIP().toString() + (SERVER_PORT != 80 ? (":" + String(SERVER_PORT)) : "") + "/";
}

void logTelemetrySnapshot() {
  String distStr = (currentDistance >= 999.0f) ? "OUT_OF_RANGE" : (String(currentDistance, 1) + "cm");
  String n20Str = motorState;
  n20Str.toUpperCase();
  logMsg(LOG_INFO, "STAT",
    "Ultrasonic=" + distStr + " | N20_Motor=" + n20Str + " (PWM=" + String(currentSpeed) + ")" +
    " | Servo=" + String(currentServoAngle) + "deg | Cycle=" + String(cycleStateName(cycleState)) +
    " | Auto=" + String(autoCleanEnabled ? "ON" : "OFF") + " | Portal=" + getPortalUrl());
}

void updatePeriodicTelemetryLog() {
  unsigned long now = millis();
  if (now - lastTelemetryLog < TELEMETRY_LOG_MS) return;
  lastTelemetryLog = now;
  logTelemetrySnapshot();
}

// --- Dark-Mode Web Dashboard (HTML) ---
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>ABPS Nandyal - Smart Drainage System</title>
  <style>
    * { box-sizing: border-box; margin: 0; padding: 0; font-family: system-ui, -apple-system, sans-serif; }
    body { background: #121212; color: #fff; display: flex; justify-content: center; padding: 20px 14px; min-height: 100vh; }
    .container { width: 100%; max-width: 440px; background: #1e1e1e; border-radius: 16px; padding: 20px; box-shadow: 0 8px 24px rgba(0,0,0,.5); }
    h1 { text-align: center; font-size: 1.35rem; margin-bottom: 4px; color: #e0e0e0; }
    .subtitle { text-align: center; font-size: 0.85rem; color: #4DD0E1; margin-bottom: 16px; }
    .alert-banner { display: none; background: #d32f2f; color: #fff; font-weight: 700; text-align: center; padding: 12px; border-radius: 10px; margin-bottom: 16px; font-size: 0.9rem; }
    .telemetry-card { background: #252525; border-radius: 12px; padding: 16px; text-align: center; margin-bottom: 16px; }
    .telemetry-label { font-size: 0.82rem; color: #aaa; text-transform: uppercase; letter-spacing: 1px; }
    .distance-val { font-size: 2.3rem; font-weight: 800; color: #4DD0E1; margin-top: 6px; }
    .cycle-pill { display: inline-block; margin-top: 8px; padding: 4px 12px; border-radius: 999px; background: #2e3b4e; color: #80deea; font-size: 0.8rem; font-weight: 700; }
    .status-row { display: flex; justify-content: space-around; margin-top: 12px; font-size: 0.85rem; color: #ccc; }
    .section-title { font-size: 0.85rem; color: #aaa; margin: 16px 0 8px; text-transform: uppercase; letter-spacing: 0.8px; }
    .btn-grid { display: grid; gap: 10px; }
    .btn-row { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }
    .btn-row3 { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 8px; }
    button { border: none; border-radius: 10px; padding: 14px; font-size: 0.95rem; font-weight: 700; color: #fff; cursor: pointer; transition: opacity .15s, transform .1s; }
    button:active { transform: scale(0.97); opacity: 0.85; }
    .btn-clean { background: #00897b; } .btn-auto { background: #5e35b1; } .btn-up { background: #2e7d32; }
    .btn-down { background: #1565c0; } .btn-stop { background: #c62828; } .btn-servo { background: #0277bd; }
    .slider-box { background: #252525; padding: 14px; border-radius: 12px; margin-top: 8px; }
    .slider-header { display: flex; justify-content: space-between; margin-bottom: 8px; font-size: 0.9rem; }
    input[type="range"] { width: 100%; accent-color: #4DD0E1; cursor: pointer; }
    .cmd-status { margin-top: 14px; padding: 10px 12px; border-radius: 10px; background: #252525; color: #b0bec5; font-size: 0.82rem; text-align: center; min-height: 36px; }
    .cmd-status.err { background: #4a1c1c; color: #ff8a80; }
    .cmd-status.ok { background: #1b3a2b; color: #a5d6a7; }
  </style>
</head>
<body>
  <div class="container">
    <h1>Smart Drainage System</h1>
    <div class="subtitle">ABPS NANDYAL</div>
    <div id="alertBanner" class="alert-banner">DEBRIS DETECTED (&lt; 15 CM)</div>
    <div class="telemetry-card">
      <div class="telemetry-label">Ultrasonic Distance</div>
      <div id="distVal" class="distance-val">--.- cm</div>
      <div id="cycleBadge" class="cycle-pill">IDLE</div>
      <div class="status-row">
        <span>Motor: <strong id="motorStat">STOP</strong></span>
        <span>Servo: <strong id="servoStat">0°</strong></span>
        <span>Auto: <strong id="autoStat">ON</strong></span>
      </div>
    </div>
    <div class="section-title">Cleaning Automation</div>
    <div class="btn-grid">
      <button class="btn-clean" onclick="sendCmd('/cycle','Clean cycle')">RUN CLEAN CYCLE (UP &rarr; FLIP &rarr; DOWN)</button>
      <div class="btn-row">
        <button class="btn-auto" id="autoBtn" onclick="sendCmd('/mode?auto='+(isAuto?'0':'1'),'Auto mode')">AUTO: ON</button>
        <button class="btn-stop" onclick="sendCmd('/motor?dir=stop','Motor STOP')">EMERGENCY STOP</button>
      </div>
    </div>
    <div class="section-title">Manual Mesh Lift (N20 Motor)</div>
    <div class="btn-row">
      <button class="btn-up" onclick="sendCmd('/motor?dir=up','Motor UP')">LIFT UP</button>
      <button class="btn-down" onclick="sendCmd('/motor?dir=down','Motor DOWN')">LOWER DOWN</button>
    </div>
    <div class="section-title">Motor Speed (PWM)</div>
    <div class="slider-box">
      <div class="slider-header"><span>Lift Speed</span><strong id="speedVal">200</strong></div>
      <input type="range" id="speedSlider" min="100" max="255" value="200"
             oninput="document.getElementById('speedVal').innerText=this.value"
             onchange="sendCmd('/speed?val='+this.value,'Speed '+this.value)" />
    </div>
    <div class="section-title">Manual Mesh Flipper (Servo)</div>
    <div class="btn-row3">
      <button class="btn-servo" onclick="sendCmd('/servo?angle=0','Servo 0 deg')">0&deg; (HOME)</button>
      <button class="btn-servo" onclick="sendCmd('/servo?angle=90','Servo 90 deg')">90&deg; (MID)</button>
      <button class="btn-servo" onclick="sendCmd('/servo?angle=180','Servo 180 deg')">180&deg; (FLIP)</button>
    </div>
    <div class="btn-grid" style="margin-top:8px;">
      <button class="btn-stop" onclick="sendCmd('/servo?stop=1','Servo STOP')">STOP SERVO</button>
    </div>
    <div id="cmdStatus" class="cmd-status">Connected</div>
  </div>
  <script>
    let isAuto = true;
    function setCmdStatus(msg, kind) {
      const el = document.getElementById('cmdStatus');
      el.innerText = msg;
      el.className = 'cmd-status' + (kind ? ' ' + kind : '');
    }
    async function sendCmd(url, label) {
      try {
        const res = await fetch(url, { cache: 'no-store' });
        const text = await res.text();
        setCmdStatus(res.ok ? label + ': OK' : label + ' blocked: ' + text + ' (HTTP ' + res.status + ')', res.ok ? 'ok' : 'err');
        await pollOnce();
      } catch (e) { setCmdStatus(label + ' failed: connection error', 'err'); }
    }
    async function pollOnce() {
      const ctrl = new AbortController(), timer = setTimeout(() => ctrl.abort(), 2000);
      try {
        const res = await fetch('/distance', { cache: 'no-store', signal: ctrl.signal });
        if (!res.ok) throw new Error('HTTP ' + res.status);
        const d = await res.json();
        document.getElementById('distVal').innerText = (d.dist >= 999.0) ? 'Out of Range' : d.dist.toFixed(1) + ' cm';
        document.getElementById('cycleBadge').innerText = d.cycle;
        document.getElementById('motorStat').innerText = d.motor.toUpperCase();
        document.getElementById('servoStat').innerHTML = d.servo + '°';
        isAuto = !!d.auto;
        document.getElementById('autoStat').innerText = isAuto ? 'ON' : 'OFF';
        document.getElementById('autoBtn').innerText = 'AUTO: ' + (isAuto ? 'ON' : 'OFF');
        document.getElementById('alertBanner').style.display = d.debris ? 'block' : 'none';
        if (document.getElementById('cmdStatus').innerText.startsWith('Telemetry')) setCmdStatus('Connected', 'ok');
      } catch (e) {
        setCmdStatus('Telemetry connection hiccup - retrying...', 'err');
      } finally { clearTimeout(timer); }
    }
    (async function pollLoop() { await pollOnce(); setTimeout(pollLoop, 350); })();
  </script>
</body>
</html>
)rawliteral";

// --- HTTP Route Handlers ---
bool requireArg(const char* argName, const char* route) {
  if (server.hasArg(argName)) return true;
  logMsg(LOG_ERROR, "HTTP", String("400 Bad Request on ") + route + ": missing '" + argName + "' parameter.");
  errorAlertUntil = millis() + 600;
  triggerBuzzerPattern(2, 150, 80, 900);
  server.send(400, "text/plain", String("Missing ") + argName + " parameter");
  return false;
}

void handleRoot() {
  logMsg(LOG_INFO, "HTTP", "Dashboard requested by " + server.client().remoteIP().toString());
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleDistance() {
  String json = "{\"dist\":" + String(currentDistance, 1) + ",\"motor\":\"" + motorState +
                "\",\"speed\":" + String(currentSpeed) + ",\"servo\":" + String(currentServoAngle) +
                ",\"cycle\":\"" + String(cycleStateName(cycleState)) + "\",\"auto\":" +
                String(autoCleanEnabled ? "true" : "false") + ",\"debris\":" + String(debrisInRange ? "true" : "false") + "}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

void handleCycle() {
  logMsg(LOG_INFO, "HTTP", "Manual clean cycle requested.");
  startCleaningCycle("WEB-DASHBOARD");
  server.send(200, "text/plain", "OK");
}

void handleMode() {
  if (!requireArg("auto", "/mode")) return;
  autoCleanEnabled = (server.arg("auto").toInt() != 0);
  triggerBuzzerPattern(1, 60, 0, autoCleanEnabled ? 2000 : 1200);
  logMsg(LOG_INFO, "MODE", String("Auto-clean mode set to ") + (autoCleanEnabled ? "ON" : "OFF"));
  server.send(200, "text/plain", "OK");
}

void handleMotor() {
  if (!requireArg("dir", "/motor")) return;
  String dir = server.arg("dir");
  if (dir == "stop") {
    if (cycleState != CYCLE_IDLE) {
      abortCleaningCycle("Emergency stop via /motor?dir=stop");
    } else {
      stopMotor();
      triggerBuzzerPattern(1, 60, 0, 1200);
      logMsg(LOG_INFO, "MOTOR", "Motor STOPPED manually.");
    }
  } else if (cycleState != CYCLE_IDLE) {
    logMsg(LOG_WARN, "MOTOR", "Manual motor '" + dir + "' ignored while cleaning cycle is active.");
  } else if (dir == "up" || dir == "forward") {
    moveMotorUp(currentSpeed);
    triggerBuzzerPattern(1, 90, 0, 1900);
    logMsg(LOG_INFO, "MOTOR", "Manual Lift UP at PWM " + String(currentSpeed));
  } else if (dir == "down" || dir == "backward") {
    moveMotorDown(currentSpeed);
    triggerBuzzerPattern(1, 90, 0, 1500);
    logMsg(LOG_INFO, "MOTOR", "Manual Lower DOWN at PWM " + String(currentSpeed));
  } else {
    logMsg(LOG_WARN, "HTTP", "Unknown motor dir '" + dir + "'; stopping motor safely.");
    stopMotor();
  }
  server.send(200, "text/plain", "OK");
}

void handleSpeed() {
  if (!requireArg("val", "/speed")) return;
  int rawVal = server.arg("val").toInt();
  int clamped = constrain(rawVal, 0, 255);
  if (rawVal != clamped) logMsg(LOG_WARN, "SPEED", "Requested speed " + String(rawVal) + " clamped to " + String(clamped));
  currentSpeed = clamped;
  if (motorState == "up" || motorState == "down") writeMotorPWM(currentSpeed);
  logMsg(LOG_INFO, "SPEED", "Motor PWM speed set to " + String(currentSpeed));
  server.send(200, "text/plain", "OK");
}

void handleServo() {
  if (server.hasArg("stop")) {
    releaseServo();
    logMsg(LOG_INFO, "SERVO", "Servo stopped manually from dashboard.");
    server.send(200, "text/plain", "OK");
    return;
  }
  if (!requireArg("angle", "/servo")) return;
  if (cycleState != CYCLE_IDLE) {
    logMsg(LOG_WARN, "SERVO", "Manual servo ignored while cleaning cycle is active.");
    server.send(409, "text/plain", "Busy in cleaning cycle");
    return;
  }
  int rawAngle = server.arg("angle").toInt();
  int clamped = constrain(rawAngle, 0, 180);
  if (rawAngle != clamped) logMsg(LOG_WARN, "SERVO", "Requested angle " + String(rawAngle) + " clamped to " + String(clamped));

  writeServoAngle(clamped);
  servoAlertUntil = millis() + 700;
  if (currentServoAngle > SERVO_HOME_ANGLE) {
    triggerBuzzerPattern(2, 100, 70, 2400);
    logMsg(LOG_INFO, "SERVO", "Manual flip to " + String(currentServoAngle) + " deg (ALERT triggered).");
  } else {
    triggerBuzzerPattern(1, 80, 0, 1600);
    logMsg(LOG_INFO, "SERVO", "Manual return HOME (0 deg).");
  }
  server.send(200, "text/plain", "OK");
}

void handleNotFound() {
  logMsg(LOG_WARN, "HTTP", "404 Not Found: " + server.uri());
  server.send(404, "text/plain", "Not Found");
}

// --- Startup Hardware Self-Test ---
void runStartupSelfTest() {
  logMsg(LOG_INFO, "TEST", "================================================");
  logMsg(LOG_INFO, "TEST", "  Startup Hardware Self-Test IN PROGRESS...");
  logMsg(LOG_INFO, "TEST", "================================================");
  lcdWriteLines("Self-Test...    ", "Testing hardware");

  // Test 1: LEDs & Buzzer
  logMsg(LOG_INFO, "TEST", "[1/4] Testing Red LED, Green LED, and Buzzer...");
  lcdWriteLines("Test 1/4: IO    ", "LEDs & Buzzer   ");
  digitalWrite(PIN_LED_RED, HIGH);
  digitalWrite(PIN_LED_GREEN, LOW);
  delay(250);
  digitalWrite(PIN_LED_RED, LOW);
  digitalWrite(PIN_LED_GREEN, HIGH);
  delay(250);
  digitalWrite(PIN_LED_GREEN, LOW);
  triggerBuzzerPattern(1, 80, 0, 2000);
  waitWithBuzzer(200);
  logMsg(LOG_INFO, "TEST", "[1/4] LEDs & Buzzer test done.");

  // Test 2: Ultrasonic Sensor (NewPing)
  logMsg(LOG_INFO, "TEST", "[2/4] Testing HC-SR04 Ultrasonic (NewPing)...");
  lcdWriteLines("Test 2/4: Sensor", "Ultrasonic ping ");
  uint8_t validPings = 0;
  float lastValidCm = 0.0f;
  for (uint8_t i = 1; i <= 3; i++) {
    unsigned int echoUs = sonar.ping();
    if (echoUs == NO_ECHO) {
      logMsg(LOG_WARN, "TEST", "  Ping " + String(i) + "/3: NO ECHO (> " + String(MAX_DISTANCE_CM) + " cm or check wiring)");
    } else {
      float cm = (echoUs * 0.0343f) / 2.0f;
      lastValidCm = cm;
      validPings++;
      logMsg(LOG_INFO, "TEST", "  Ping " + String(i) + "/3: " + String(cm, 1) + " cm (" + String(echoUs) + " us)");
    }
    delay(70);
  }
  bool ultrasonicOk = (validPings > 0);
  if (ultrasonicOk) {
    currentDistance = lastValidCm;
    logMsg(LOG_INFO, "TEST", "[2/4] Ultrasonic PASS (" + String(validPings) + "/3 echoes, last=" + String(lastValidCm, 1) + " cm).");
    lcdWriteLines("Test 2/4: PASS  ", ("Dist: " + String(lastValidCm, 1) + " cm").c_str());
  } else {
    logMsg(LOG_WARN, "TEST", "[2/4] Ultrasonic WARN (0/3 echoes received).");
    lcdWriteLines("Test 2/4: WARN  ", "No Echo Found   ");
  }
  delay(600);

  // Test 3: Servo Flipper (0 -> 90 -> 180 deg, then release PWM)
  logMsg(LOG_INFO, "TEST", "[3/4] Testing Servo Flipper (GPIO " + String(PIN_SERVO) + ": 0 -> 90 -> 180 deg)...");
  if (servoReady) {
    lcdWriteLines("Test 3/4: Servo ", "0 -> 90 -> 180  ");
    int testAngles[] = { 0, 90, 180 };
    for (int a : testAngles) {
      logMsg(LOG_INFO, "TEST", "  Servo -> " + String(a) + " deg");
      writeServoAngle(a, false);
      delay(500);
    }
    releaseServo();
    logMsg(LOG_INFO, "TEST", "[3/4] Servo 0/90/180 test COMPLETE and stopped.");
  } else {
    logMsg(LOG_ERROR, "TEST", "[3/4] Servo FAIL (LEDC channel not attached).");
    lcdWriteLines("Test 3/4: FAIL  ", "Servo Not Ready ");
    delay(600);
  }

  // Test 4: L298N Lifting Motor (UP -> STOP -> DOWN -> STOP)
  logMsg(LOG_INFO, "TEST", "[4/4] Testing N20 Lifting Motor (L298N)...");
  lcdWriteLines("Test 4/4: Motor ", "Lift UP test... ");
  logMsg(LOG_INFO, "TEST", "  Motor UP (" + String(TEST_MOTOR_MS) + " ms at PWM " + String(TEST_MOTOR_PWM) + ")");
  moveMotorUp(TEST_MOTOR_PWM);
  delay(TEST_MOTOR_MS);
  stopMotor();
  delay(400);

  lcdWriteLines("Test 4/4: Motor ", "Lower DOWN...   ");
  logMsg(LOG_INFO, "TEST", "  Motor DOWN (" + String(TEST_MOTOR_MS) + " ms at PWM " + String(TEST_MOTOR_PWM) + ")");
  moveMotorDown(TEST_MOTOR_PWM);
  delay(TEST_MOTOR_MS);
  stopMotor();
  logMsg(LOG_INFO, "TEST", "[4/4] Motor UP/DOWN test COMPLETE.");

  // Summary
  logMsg(LOG_INFO, "TEST", "================================================");
  logMsg(LOG_INFO, "TEST", String("  Self-Test COMPLETE | Ultrasonic=") +
         (ultrasonicOk ? "OK" : "NO_ECHO") + " | Servo=" + (servoReady ? "OK" : "FAIL") + " | Motor=OK");
  logMsg(LOG_INFO, "TEST", "================================================");
  lcdWriteLines("Self-Test Done! ", "Starting WiFi...");
  triggerBuzzerPattern(2, 70, 60, 2200);
  waitWithBuzzer(700);
}

// --- Setup & Loop ---
void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(200);
  Serial.println();
  logMsg(LOG_INFO, "BOOT", "Serial Monitor initialized at " + String(SERIAL_BAUD) + " baud.");

  // 1. Buzzer & Status LEDs
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_LED_RED, OUTPUT);
  pinMode(PIN_LED_GREEN, OUTPUT);
  setBuzzerHardware(false, 0);
  digitalWrite(PIN_LED_RED, HIGH);
  digitalWrite(PIN_LED_GREEN, HIGH);
  logMsg(LOG_INFO, "IO", "Buzzer (GPIO " + String(PIN_BUZZER) + "), Red LED (GPIO " + String(PIN_LED_RED) + "), Green LED (GPIO " + String(PIN_LED_GREEN) + ") ready.");

  // 2. I2C LCD & Welcome Screen
  initLCD();
  showWelcomeScreen();

  // 3. Servo Setup FIRST (Timer 0 / Channel 0) via direct hardware LEDC
  initServo();

  // 4. Motor Driver Pins & Isolated PWM Channel (Channel 4 / Timer 2)
  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if (!ledcAttachChannel(PIN_MOTOR_ENA, PWM_FREQ, PWM_RESOLUTION, PWM_CHANNEL)) {
    logMsg(LOG_ERROR, "MOTOR", "ledcAttachChannel failed for ENA on GPIO " + String(PIN_MOTOR_ENA));
  }
#else
  ledcSetup(PWM_CHANNEL, PWM_FREQ, PWM_RESOLUTION);
  ledcAttachPin(PIN_MOTOR_ENA, PWM_CHANNEL);
#endif
  stopMotor();
  logMsg(LOG_INFO, "MOTOR", "L298N Mesh Lifter ready (ENA=" + String(PIN_MOTOR_ENA) + " ch=" + String(PWM_CHANNEL) + ", IN1=" + String(PIN_MOTOR_IN1) + ", IN2=" + String(PIN_MOTOR_IN2) + ").");

  // 5. Ultrasonic Sensor (configured by NewPing)
  logMsg(LOG_INFO, "USONC", "NewPing HC-SR04 ready (TRIG=" + String(PIN_TRIG) + ", ECHO=" + String(PIN_ECHO) +
         ", Max=" + String(MAX_DISTANCE_CM) + "cm, Threshold=" + String(DISTANCE_THRESHOLD_CM, 0) + "cm).");

  // Show initial ultrasonic + N20 + servo status right after welcome screen
  unsigned int initPingUs = sonar.ping();
  currentDistance = (initPingUs == NO_ECHO) ? 999.0f : ((initPingUs * 0.0343f) / 2.0f);
  renderTelemetryToLCD();
  logTelemetrySnapshot();
  delay(1500);

  // 5b. Automated Startup Self-Test (Ultrasonic, Servo, Motor, LEDs & Buzzer)
  if (RUN_STARTUP_SELF_TEST) {
    runStartupSelfTest();
  }

  // 6. Wi-Fi Connection (with timeout fallback to offline mode)
  if (String(WIFI_SSID) == "YOUR_WIFI_NAME") {
    logMsg(LOG_WARN, "WIFI", "SECRET_WIFI_SSID is still placeholder 'YOUR_WIFI_NAME'. Update include/secrets.h!");
  }
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  logMsg(LOG_INFO, "WIFI", "Connecting to Wi-Fi SSID: " + String(WIFI_SSID));
  lcdWriteLines("Connecting WiFi ", WIFI_SSID);

  unsigned long wifiStart = millis();
  for (uint8_t dot = 0; WiFi.status() != WL_CONNECTED && (millis() - wifiStart < WIFI_CONNECT_TIMEOUT_MS); dot++) {
    digitalWrite(PIN_LED_GREEN, (dot % 2 == 0) ? HIGH : LOW);
    digitalWrite(PIN_LED_RED, (dot % 2 == 1) ? HIGH : LOW);
    Serial.print(".");
    delay(400);
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    wifiConnected = true;
    String ipStr = WiFi.localIP().toString();
    logMsg(LOG_INFO, "WIFI", "Wi-Fi Connected! IP=" + ipStr + " RSSI=" + String(WiFi.RSSI()) + " dBm");
    logMsg(LOG_INFO, "WEB", "Portal Link: " + getPortalUrl());
    lcdWriteLines("WiFi Connected! ", ipStr.c_str());
    digitalWrite(PIN_LED_RED, LOW);
    digitalWrite(PIN_LED_GREEN, HIGH);
    triggerBuzzerPattern(2, 90, 80, 2200);
  } else {
    wifiConnected = false;
    logMsg(LOG_ERROR, "WIFI", "Wi-Fi connection timed out! Continuing in offline mode.");
    lcdWriteLines("WiFi Failed!    ", "Offline Mode    ");
    digitalWrite(PIN_LED_GREEN, LOW);
    digitalWrite(PIN_LED_RED, HIGH);
    triggerBuzzerPattern(3, 180, 120, 1000);
  }
  waitWithBuzzer(1800);

  // 7. Start Web Server
  server.on("/", HTTP_GET, handleRoot);
  server.on("/distance", HTTP_GET, handleDistance);
  server.on("/cycle", HTTP_GET, handleCycle);
  server.on("/mode", HTTP_GET, handleMode);
  server.on("/motor", HTTP_GET, handleMotor);
  server.on("/speed", HTTP_GET, handleSpeed);
  server.on("/servo", HTTP_GET, handleServo);
  server.onNotFound(handleNotFound);
  server.begin();
  logMsg(LOG_INFO, "WEB", "HTTP WebServer started on port " + String(SERVER_PORT) + ". Portal Link: " + getPortalUrl());
  logMsg(LOG_INFO, "BOOT", "System Active.");
  renderTelemetryToLCD();
  logTelemetrySnapshot();
}

void loop() {
  bool nowConnected = (WiFi.status() == WL_CONNECTED);
  if (nowConnected != wifiConnected) {
    wifiConnected = nowConnected;
    if (wifiConnected) {
      logMsg(LOG_INFO, "WIFI", "Wi-Fi reconnected! Portal Link: " + getPortalUrl());
    } else {
      logMsg(LOG_WARN, "WIFI", "Wi-Fi connection lost! Entering offline mode.");
      errorAlertUntil = millis() + 1000;
      triggerBuzzerPattern(2, 150, 100, 1100);
    }
  }

  server.handleClient();
  updateSensorAndAutoTrigger();
  updateCleaningCycle();
  updateServoAutoRelease();
  updateBuzzer();
  updateStatusLEDs();
  updateLCD();
  updatePeriodicTelemetryLog();
}
